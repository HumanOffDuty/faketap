"""Osmo Pocket BLE control session (DUML over fff5/fff4) on top of app/att.py.

CLI:  python3 app/osmo_ble.py pair        # pair, read SoftAP creds -> state/osmo.json
      python3 app/osmo_ble.py listen 10   # pair then dump unsolicited frames for N s
"""
import json
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import duml  # noqa: E402
from att import Att  # noqa: E402

STATE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "state", "osmo.json")
ENV_ADDR = "FAKETAP_OSMO_ADDR"   # optional override, e.g. FAKETAP_OSMO_ADDR=AA:BB:CC:DD:EE:FF
UUID_FFF4 = struct.pack("<H", 0xFFF4)
UUID_FFF5 = struct.pack("<H", 0xFFF5)
UUID_CCCD = struct.pack("<H", 0x2902)


def load_state():
    try:
        with open(STATE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_state(**kw):
    st = load_state()
    st.update(kw)
    os.makedirs(os.path.dirname(STATE), exist_ok=True)
    fd = os.open(STATE, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w") as f:
        json.dump(st, f, indent=1)
    return st


def scan_for_osmo(secs=15.0, log=lambda *a: None):
    """Return the BLE address of the first Osmo Pocket 4P advertising nearby, or None.

    To switch to another camera later, delete "addr" from state/osmo.json or set $FAKETAP_OSMO_ADDR.

    Scanning goes through BlueZ (bleak), which is fine; only *connecting* through BlueZ fails
    on the 4P (see notes/HANDOFF.md), so the connection itself still uses att.py."""
    import asyncio
    from bleak import BleakScanner

    found = {}

    async def run():
        ev = asyncio.Event()

        def cb(d, adv):
            name = d.name or adv.local_name or ""
            if name.startswith("OsmoPocket4P") and "addr" not in found:
                found["addr"], found["name"] = d.address, name
                ev.set()

        async with BleakScanner(cb):
            try:
                await asyncio.wait_for(ev.wait(), secs)
            except asyncio.TimeoutError:
                pass

    log("BLE scan for an Osmo Pocket (%.0fs)" % secs)
    asyncio.run(run())
    if found:
        log("found %s at %s" % (found["name"], found["addr"]))
    return found.get("addr")


def resolve_addr(log=lambda *a: None, scan_secs=15.0):
    """Camera address: $FAKETAP_OSMO_ADDR, else the one saved in state/osmo.json, else a BLE scan
    (the result is saved so later starts skip the scan)."""
    addr = os.environ.get(ENV_ADDR) or load_state().get("addr")
    if addr:
        return addr.upper()
    addr = scan_for_osmo(scan_secs, log)
    if not addr:
        raise RuntimeError("no Osmo Pocket 4P found over BLE; turn it on nearby or set %s" % ENV_ADDR)
    save_state(addr=addr.upper())
    return addr.upper()


class OsmoBle:
    PACE = 0.12  # fff5 writes are without response and drop if not paced

    def __init__(self, addr=None, log=None):
        self.log = log or (lambda *a: None)
        self.att = Att(addr or resolve_addr(self.log))
        self.parser = duml.StreamParser()
        self.frames = []  # received, not yet consumed
        self.h_fff4 = self.h_fff5 = None
        self._last_tx = 0.0
        self._last_keepalive = 0.0
        self.trace = False   # log every received frame

    # ---- link ---------------------------------------------------------------
    def open(self, timeout=20.0, attempts=4):
        a = self.att
        # HCI 0x3e "connection failed to be established" surfaces as ENOSYS; it is
        # transient (peer missed the first connection events) -> retry a few times.
        for attempt in range(attempts):
            try:
                a.connect(timeout)
                break
            except OSError as e:
                self.log("LE connect attempt %d failed: %s" % (attempt + 1, e))
                if attempt == attempts - 1:
                    raise
                time.sleep(0.7)
        a.on_notify = self._on_notify
        a.exchange_mtu(517)
        attrs = a.find_information()
        cccd = {}
        last = None
        for h, u in attrs:
            if u in (UUID_FFF4, UUID_FFF5):
                last = u
                if u == UUID_FFF4:
                    self.h_fff4 = h
                else:
                    self.h_fff5 = h
            elif u == UUID_CCCD and last:
                cccd[last] = h
                last = None
            elif u == struct.pack("<H", 0x2803):
                last = None
        if not self.h_fff4 or not self.h_fff5:
            raise RuntimeError("camera has no DUML service (fff4/fff5)")
        a.write(cccd[UUID_FFF4], b"\x01\x00")
        try:
            a.write(cccd[UUID_FFF5], b"\x01\x00")
        except Exception as e:  # optional
            self.log("fff5 cccd:", e)
        a.write(self.h_fff4, b"\x01\x00")  # arm pairing
        return self

    def close(self):
        self.att.close()

    def _on_notify(self, handle, value):
        for f in self.parser.feed(value):
            if self.trace:
                self.log("ble rx", duml.fmt(f)[:120])
            if f.flags == duml.F_REQ:
                # The camera expects an answer to every request (pairing approval 07/46,
                # identity 00/81, ...). Kaze-for-DJI: unanswered requests end the session.
                try:
                    self.send(duml.response_to(f))
                except OSError as e:
                    self.log("ble: could not answer %02x/%02x: %s" % (f.cmd_set, f.cmd_id, e))
            self.frames.append(f)

    def send(self, frame):
        wait = self.PACE - (time.monotonic() - self._last_tx)
        if wait > 0:
            self.att.poll(wait)
        self.att.write_cmd(self.h_fff5, frame)
        self._last_tx = time.monotonic()

    def pump(self, timeout=0.0):
        """Receive for `timeout` seconds, sending the 1 Hz BLE keepalive when due."""
        end = time.monotonic() + timeout
        while True:
            now = time.monotonic()
            if self._last_keepalive and now - self._last_keepalive >= 1.0:
                self._last_keepalive = now
                self.send(duml.session_keepalive())
            left = end - time.monotonic()
            self.att.poll(max(0.0, min(left, 0.2)))
            if left <= 0:
                return

    def start_keepalive(self):
        self._last_keepalive = time.monotonic()

    def wait(self, keys, timeout=3.0, flags=None):
        """First frame whose (set, cmd) is in `keys` (and flags match if given); else None."""
        if isinstance(keys, tuple) and isinstance(keys[0], int):
            keys = [keys]
        end = time.monotonic() + timeout
        while True:
            for i, f in enumerate(self.frames):
                if (f.cmd_set, f.cmd_id) in keys and (flags is None or f.flags == flags):
                    return self.frames.pop(i)
            if time.monotonic() >= end:
                return None
            self.pump(0.05)

    def request(self, frame, key, timeout=3.0, retries=1):
        for _ in range(retries + 1):
            self.send(frame)
            f = self.wait(key, timeout)
            if f:
                return f
        return None

    # ---- session ------------------------------------------------------------
    def pair(self, approval_timeout=90.0, on_need_approval=None):
        """App-level pairing. Returns 'paired' / 'approved'."""
        self.send(duml.session_wake())
        self.send(duml.set_pairing_pin("osmo"))
        f = self.wait([(0x07, 0x45), (0x07, 0x46)], 10.0)
        if f is None:
            raise TimeoutError("no reply to SetPairingPIN")
        self.log("pair reply:", duml.fmt(f))
        result = "paired"
        if f.cmd_id == 0x45 and len(f.payload) >= 2 and f.payload[1] == 0x02:
            if on_need_approval:
                on_need_approval()
            self.start_keepalive()
            if self.wait((0x07, 0x46), approval_timeout) is None:
                raise TimeoutError("pairing not approved on the camera")
            result = "approved"
        elif f.cmd_id == 0x45 and f.payload[:2] == b"\x00\x03":
            # Observed on the 4P while it is powered off (sleep state: AP + sensor up, gimbal parked).
            # It then drops BLE within a few seconds, so callers should use cached Wi-Fi credentials.
            result = "asleep"
        elif f.cmd_id == 0x45 and (len(f.payload) < 2 or f.payload[0] != 0 or f.payload[1] != 0x01):
            raise RuntimeError("pairing refused: " + f.payload.hex(" "))
        self.start_keepalive()
        return result

    def wifi_wake(self):
        f = self.request(duml.session_5310(), (0x53, 0x10), 2.0, retries=0)
        return f.payload if f else None

    def wifi_creds(self):
        self.pump(0.2)
        self.wifi_wake()
        self.pump(0.6)
        s = self.request(duml.get_wifi_ssid(), (0x07, 0x07), 3.0)
        p = self.request(duml.get_wifi_password(), (0x07, 0x0E), 3.0)
        if not s or not p:
            raise TimeoutError("no Wi-Fi credential reply (ssid=%s pw=%s)" % (bool(s), bool(p)))
        if s.payload[:1] != b"\x00" or p.payload[:1] != b"\x00":
            raise RuntimeError("cred status ssid=%s pw=%s" % (s.payload[:1].hex(), p.payload[:1].hex()))
        return duml.unpack_status_string(s.payload), duml.unpack_status_string(p.payload)

    def wifi_mode(self):
        f = self.request(duml.get_wifi_mode(), (0x07, 0x39), 3.0)
        return f.payload if f else None

    def station_join(self, ssid, password):
        """Move the camera from its own AP onto a shared Wi-Fi (07/48 01 then 07/47).
        Returns the join reply payload. Sequence from OpenCine StationJoin (Pocket 4 Pro)."""
        role = self.wifi_mode()
        self.log("station: role before =", role.hex(" ") if role is not None else None)
        if role != b"\x00\x01":
            f = self.request(duml.set_wifi_mode(True), (0x07, 0x48), 5.0, retries=0)
            self.log("station: 07/48 01 ->", f.payload.hex(" ") if f else None)
            for _ in range(6):
                self.pump(2.0)
                role = self.wifi_mode()
                self.log("station: role =", role.hex(" ") if role is not None else None)
                if role == b"\x00\x01":
                    break
        self.log("station: settling 10 s")
        self.pump(10.0)
        reply = None
        for attempt in range(1, 4):
            f = self.request(duml.join_wifi(ssid, password), (0x07, 0x47), 45.0, retries=0)
            reply = f.payload if f else None
            self.log("station: join attempt %d ->" % attempt, reply.hex(" ") if reply is not None else None)
            if reply in (b"\x00\x00", b"\x00\x00\x00"):
                break
            if reply is not None and reply != b"\x01\xff":
                break
            self.pump(5.0)
        return reply

    def station_leave(self):
        """Back to the camera's own access point (07/48 00)."""
        f = self.request(duml.set_wifi_mode(False), (0x07, 0x48), 5.0, retries=0)
        return f.payload if f else None


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "pair"
    t0 = time.monotonic()

    def log(*a):
        print("[%5.1f]" % (time.monotonic() - t0), *a, flush=True)

    o = OsmoBle(log=log).open()
    log("GATT ready, mtu", o.att.mtu, "fff4=0x%04x fff5=0x%04x" % (o.h_fff4, o.h_fff5))
    try:
        r = o.pair(on_need_approval=lambda: log(">>> カメラ画面で接続を承認してください (90秒以内)"))
        log("pairing:", r)
        ssid, pw = o.wifi_creds()
        save_state(addr=o.att.addr, ssid=ssid, password=pw)
        log("SoftAP SSID:", ssid, "password: %d chars (saved to state/osmo.json)" % len(pw))
        m = o.wifi_mode()
        log("wifi mode (07/39):", m.hex(" ") if m is not None else None, "(00 00=AP, 00 01=STA)")
        if cmd == "listen":
            secs = float(sys.argv[2]) if len(sys.argv) > 2 else 8
            o.frames.clear()
            o.pump(secs)
            seen = {}
            for f in o.frames:
                k = "%02x/%02x fl=%02x snd=%02x len=%d" % (f.cmd_set, f.cmd_id, f.flags, f.sender, len(f.payload))
                seen.setdefault(k, [0, f.payload])[0] += 1
            for k, (n, p) in sorted(seen.items()):
                log("%3d x %s  %s" % (n, k, p[:24].hex(" ")))
    finally:
        o.close()


if __name__ == "__main__":
    main()
