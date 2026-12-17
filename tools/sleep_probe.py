"""Probe what a sleeping / stowed Osmo Pocket 4P does, and what changes when it wakes.

Run in the user-manager context (it switches wlan0 to the Osmo AP and ALWAYS comes back):
    systemd-run --user --collect --unit frametap-probe python3 ~/frametap/tools/sleep_probe.py [watch_s] [gimbal,pids]

Timeline:
  BLE: 00/2B wake -> 07/45 pair (reply logged, NOT fatal) -> keepalive -> 53/10 -> creds (cached fallback)
  Wi-Fi: join the SoftAP -> datalink (normal subscriptions + cam_sensor_aspect_ratio) -> live view
  Read-only queries: 04/50 gimbal params GET, 02/8E GET pid 0x0046 (Action 6 "frame policy")
  Watch `watch_s` seconds (default 60) logging, once a second, whether the gimbal is alive
  (04/05 attitude rate + mode byte), the orientation property and the video rate.
  -> press the 4P shutter once / rotate the screen during the watch to capture the wake transition.
Outputs: logs/probe-<ts>.log, logs/probe-<ts>.bin (all DUML frames, softap_test format),
         logs/probe-<ts>.h265 (first ~8 s of video, for analysis on the PC).
Sends nothing beyond the commands FakeTap already uses, plus the two GETs above.
"""
import os, struct, sys, threading, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import duml, wifi  # noqa: E402
from osmo_ble import OsmoBle, load_state, save_state  # noqa: E402
from datalink import Datalink, SUB_KEYS  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TS = time.strftime("%H%M%S")
LOG = open(os.path.join(ROOT, "logs", "probe-%s.log" % TS), "w", buffering=1)
t0 = time.monotonic()


def log(*a):
    line = "[%6.1f] " % (time.monotonic() - t0) + " ".join(str(x) for x in a)
    LOG.write(line + "\n")
    try:
        print(line, flush=True)
    except OSError:
        pass


def prop(p):
    """Decode a 00/99 property push -> (name, value) or None (layout from Kaze-for-DJI)."""
    if len(p) < 23 or p[0] != 2 or p[1] != 6:
        return None
    nl = p[13] | (p[14] << 8)
    vo = 15 + nl + 6
    if vo + 2 > len(p):
        return None
    vl = p[vo] | (p[vo + 1] << 8)
    return p[15:15 + nl].decode("ascii", "replace"), bytes(p[vo + 2:vo + 2 + vl])


watch_s = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
ACTS = set(sys.argv[2].split(",")) if len(sys.argv) > 2 else set()   # "gimbal", "pids"
last_att = [None]
last_27 = [None]
home = wifi.active_wifi()
log("home connection:", home, "ip", wifi.ipv4())
if not home or home == wifi.PROFILE:
    home = load_state().get("home_wifi") or home
if not home:
    log("no home wifi known; abort")
    sys.exit(1)
log("revert timer:", wifi.arm_revert(home, int(watch_s) + 150))

bin_f = open(os.path.join(ROOT, "logs", "probe-%s.bin" % TS), "wb")
h265 = open(os.path.join(ROOT, "logs", "probe-%s.h265" % TS), "wb")
lock = threading.Lock()
kinds = {}
props = {}                      # name -> last value
gim = {"n": 0, "mode": None, "first": None}
vid = {"n": 0, "bytes": 0, "first": None}
ble = None
dl = None
ble_run = [True]
ok = False


def record(src, f):
    now = time.monotonic() - t0
    with lock:
        bin_f.write(struct.pack("<dBBHBBBH", now, f.sender, f.receiver, f.seq, f.flags, f.cmd_set, f.cmd_id,
                                len(f.payload)) + f.payload)
        k = (src, f.cmd_set, f.cmd_id, f.sender, f.flags, len(f.payload))
        e = kinds.setdefault(k, [0, None, now])
        e[0] += 1
        e[1] = f.payload
    if f.cmd_set == 0x04 and f.cmd_id == 0x27:
        last_27[0] = bytes(f.payload)
    if f.cmd_set == 0x04 and f.cmd_id == 0x05:
        if len(f.payload) == 50:
            last_att[0] = bytes(f.payload)
        gim["n"] += 1
        if len(f.payload) > 6:
            gim["mode"] = f.payload[6]
        if gim["first"] is None:
            gim["first"] = now
            log("** first 04/05 gimbal attitude (%s, len %d, mode %s)" % (src, len(f.payload), gim["mode"]))
    if f.cmd_set == 0x00 and f.cmd_id == 0x99:
        pv = prop(f.payload)
        if pv:
            name, val = pv
            if props.get(name) != val:
                if name in ("cam_sensor_aspect_ratio", "cam_status", "cam_video_param_v2") or name not in props:
                    log("prop %s = %s" % (name, val[:24].hex(" ")))
                props[name] = val


def on_au(au):
    now = time.monotonic() - t0
    if vid["first"] is None:
        vid["first"] = now
        log("** first video AU (%d bytes, starts %s)" % (len(au), au[:6].hex(" ")))
    vid["n"] += 1
    vid["bytes"] += len(au)
    # Save 8 s starting at the first VPS (an IRAP group), so the file decodes on its own.
    if vid.get("vps") is None and b"\x00\x00\x01\x40\x01" in au[:64]:
        vid["vps"] = now
        log("** first VPS/IRAP at %.1f" % now)
    if vid.get("vps") is not None and now - vid["vps"] < 8.0:
        h265.write(au)


try:
    # ---- BLE -----------------------------------------------------------------------------
    st = load_state()
    ssid, pw = st.get("ssid"), st.get("password")
    try:
        ble = OsmoBle(log=log).open(timeout=10.0, attempts=3)
        ble.send(duml.session_wake())
        ble.send(duml.set_pairing_pin("osmo"))
        f = ble.wait([(0x07, 0x45), (0x07, 0x46)], 10.0)
        log("BLE pair reply:", duml.fmt(f) if f else None)
        ble.start_keepalive()
        ble.pump(0.5)
        log("BLE 53/10 reply:", (ble.wifi_wake() or b"").hex(" ") or None)
        ble.pump(0.6)
        try:
            s2, p2 = ble.wifi_creds()
            ssid, pw = s2, p2
            save_state(ssid=ssid, password=pw)
            log("BLE creds ok (ssid %s)" % ssid)
        except Exception as e:
            log("BLE creds failed:", repr(e), "-> cached", bool(ssid and pw))
        log("BLE wifi role 07/39:", (ble.wifi_mode() or b"").hex(" ") or None)
        for fr in ble.frames:
            record("ble", fr)
        ble.frames.clear()

        def ble_loop():
            while ble_run[0]:
                try:
                    ble.pump(0.5)
                    while ble.frames:
                        record("ble", ble.frames.pop(0))
                except Exception as e:
                    log("ble loop ended:", repr(e))
                    return
        threading.Thread(target=ble_loop, daemon=True).start()
    except Exception as e:
        log("BLE failed:", repr(e))
    if not (ssid and pw):
        raise RuntimeError("no SoftAP credentials")

    # ---- Wi-Fi + datalink ------------------------------------------------------------------
    if not wifi.join_osmo(ssid, pw, log):
        raise RuntimeError("could not join the Osmo AP")
    dl = Datalink("192.168.2.1", on_frame=lambda f: record("dl", f), on_au=on_au, log=log)
    dl.open(register=False)
    dl.register()
    dl.subscribe(SUB_KEYS if "cam_sensor_aspect_ratio" in SUB_KEYS else SUB_KEYS + ["cam_sensor_aspect_ratio"])
    time.sleep(1.0)
    dl.start_live_view()
    log("-> live view enable")
    time.sleep(1.5)
    r = dl.request(duml.RX_GIMBAL, 0x04, 0x50, b"\x01\x04\x05", timeout=2.0)
    log("04/50 gimbal params GET ->", duml.fmt(r) if r else None)
    r = dl.request(duml.RX_CAMERA, 0x02, 0x8E, b"\x00\x01\x46\x00", timeout=2.0)
    log("02/8E GET pid 0x0046 ->", duml.fmt(r) if r else None)

    if "pids" in ACTS:
        # Read-only GET sweep of the 02/8E parameter store (GETs never change anything).
        found = []
        for pid in range(0x00, 0x80):
            r = dl.request(duml.RX_CAMERA, 0x02, 0x8E, b"\x00\x01" + struct.pack("<H", pid), timeout=0.6)
            if r is not None and r.payload[:1] != bytes([0xE0]):
                found.append(pid)
                log("pid 0x%04x -> %s" % (pid, r.payload.hex(" ")))
        log("pids answered:", " ".join("%04x" % p for p in found))

    if "record" in ACTS:
        # Same commands FakeTap uses. 02/80 byte0 >> 6: 0 idle, 1 starting, 2 recording, 3 stopping.
        def rec_state():
            with lock:
                e = kinds.get(("dl", 0x02, 0x80, 0x01, 0x00, 60))
            return (e[1][0] >> 6, e[1][29] | (e[1][30] << 8)) if e else None
        log("record: state before", rec_state())
        r = dl.record(True)
        log("record start ->", duml.fmt(r) if r else None)
        for _ in range(5):
            time.sleep(1.0)
            log("record: state", rec_state())
        r = dl.record(False)
        log("record stop ->", duml.fmt(r) if r else None)
        time.sleep(2.0)
        log("record: state after", rec_state(), "cam_record_time", (props.get("cam_record_time") or b"").hex(" "))
    if "stick" in ACTS:
        # FakeTap's own joystick commands (04/01): pan right, back left, tilt up, then recenter.
        def att():
            a = last_att[0]
            return None if a is None else (struct.unpack_from("<h", a, 4)[0] / 10, -struct.unpack_from("<h", a, 20)[0] / 10)
        log("stick: yaw/pitch before", att())
        for label, pan, tilt, secs in (("pan +0.6", 0.6, 0, 1.2), ("pan -0.6", -0.6, 0, 1.2), ("tilt +0.6", 0, 0.6, 1.0)):
            dl.stick(pan, tilt)
            time.sleep(secs)
            dl.stick(0, 0)
            time.sleep(0.8)
            log("stick: after %s -> yaw/pitch %s" % (label, att()))
        r = dl.gimbal_recenter()
        time.sleep(1.5)
        log("stick: recenter ->", duml.fmt(r) if r else None, "yaw/pitch", att())
    if "sleep45" in ACTS:
        # General 0x00/0x45 "Sleep Control" (name from o-gs/dji-firmware-tools; payload undocumented).
        # Try payload 01 on likely receivers one at a time; stop at the first that is not rejected,
        # then watch whether the gimbal/video stop (= the camera went to sleep).
        for rx in (duml.RX_CAMERA, duml.RX_DM368, duml.RX_DM368_1):
            r = dl.request(rx, 0x00, 0x45, bytes([0x01]), timeout=1.5)
            log("00/45 [01] -> rx %02x: %s" % (rx, duml.fmt(r) if r else None))
            if r is not None and r.payload[:1] != bytes([0xE0]):
                break
            time.sleep(0.5)
    if "keyprobe" in ACTS:
        # DJI R SDK (official remote protocol, not documented for the 4P):
        #   00/11 key report [key_code, mode, key_value u16]; key_code 0x00 is not a key, so a
        #   reply only tells us whether the receiver knows the opcode - nothing is pressed.
        for rx in (duml.RX_CAMERA, duml.RX_DM368, duml.RX_DM368_1):
            r = dl.request(rx, 0x00, 0x11, b"\x00\x01\x00\x00", timeout=1.5)
            log("00/11 key_code=00 -> rx %02x: %s" % (rx, duml.fmt(r) if r else None))
            time.sleep(0.3)
    if "power" in ACTS:
        #   00/1A power mode [0x00 normal | 0x03 sleep]  -> ask for "normal" = wake.
        for rx in (duml.RX_CAMERA, duml.RX_DM368, duml.RX_DM368_1):
            r = dl.request(rx, 0x00, 0x1A, b"\x00", timeout=1.5)
            log("00/1A power_mode=00 -> rx %02x: %s" % (rx, duml.fmt(r) if r else None))
            time.sleep(1.5)

    # ---- watch -----------------------------------------------------------------------------
    log("=== watching %.0f s: press the 4P shutter once (or rotate its screen) now ===" % watch_s)
    end = time.monotonic() + watch_s
    pg, pv, pb = 0, 0, 0
    last_idr = time.monotonic()
    start_w = time.monotonic()
    # Documented gimbal commands only (Kaze: 04/4C 01 00 = back to follow/unlocked, physically
    # confirmed on Pocket 3; FE 08 = Mimo recenter). Sent once each at fixed times in the watch.
    steps = [(5, "04/4C 01 00 (unlock/follow)", duml.RX_GIMBAL, 0x04, 0x4C, b"\x01\x00"),
             (15, "04/4C FE 08 (recenter)", duml.RX_GIMBAL, 0x04, 0x4C, b"\xfe\x08")] if "gimbal" in ACTS else []
    # On the 4P, 04/4C 01 00 selects FPV (mode byte 0x86 -> 0x46). "follow" puts it back
    # with Mimo's Follow command 04/4C 02 08 (handbook gimbal-command table).
    if "follow" in ACTS:
        steps.append((3, "04/4C 02 08 (Follow)", duml.RX_GIMBAL, 0x04, 0x4C, b"\x02\x08"))
    while time.monotonic() < end:
        time.sleep(1.0)
        el = time.monotonic() - start_w
        while steps and el >= steps[0][0]:
            _, label, rx, cs, ci, pl = steps.pop(0)
            r = dl.request(rx, cs, ci, pl, timeout=2.0)
            log(">>> %s -> %s" % (label, duml.fmt(r) if r else None))
        att = last_att[0]
        if att:
            log("    att pitch@0=%.1f yaw@4=%.1f tilt@20=%.1f 04/27=%s" % (
                struct.unpack_from("<h", att, 0)[0] / 10, struct.unpack_from("<h", att, 4)[0] / 10,
                struct.unpack_from("<h", att, 20)[0] / 10, last_27[0].hex(" ") if last_27[0] else "-"))
        asp = props.get("cam_sensor_aspect_ratio")
        log("tick gimbal=%d/s mode=%s aspect=%s video=%d AU/s %d kB/s" % (
            gim["n"] - pg, ("%02x" % gim["mode"]) if gim["mode"] is not None else "-",
            asp.hex() if asp else "-", vid["n"] - pv, (vid["bytes"] - pb) // 1024))
        pg, pv, pb = gim["n"], vid["n"], vid["bytes"]
        if time.monotonic() - dl.last_video > 3.0 and time.monotonic() - last_idr > 3.0:
            dl.request_idr()
            last_idr = time.monotonic()
    r = dl.request(duml.RX_GIMBAL, 0x04, 0x50, b"\x01\x04\x05", timeout=2.0)
    log("04/50 gimbal params GET (end) ->", duml.fmt(r) if r else None)

    # ---- summary ---------------------------------------------------------------------------
    for k, (n, p, first) in sorted(kinds.items()):
        log("%5d x %-3s %02x/%02x snd=%02x fl=%02x len=%-3d first@%.1f  %s" % (n, *k, first, p[:28].hex(" ")))
    for name, val in sorted(props.items()):
        log("final prop %s (%d) %s" % (name, len(val), val[:32].hex(" ")))
    ok = True
except Exception as e:
    import traceback
    log("FAILED:", repr(e))
    LOG.write(traceback.format_exc())
finally:
    try:
        if dl:
            dl.close()
    except Exception as e:
        log("dl close", repr(e))
    back = wifi.join_home(home, log)
    for _ in range(40):
        ip = wifi.ipv4()
        if ip and not ip.startswith("192.168.2."):
            break
        time.sleep(0.5)
    log("back on home wifi:", back, "ip", wifi.ipv4())
    if back:
        log("disarm revert timer:", wifi.disarm_revert())
    ble_run[0] = False
    try:
        if ble:
            ble.close()
    except Exception:
        pass
    bin_f.close()
    h265.close()
    log("DONE ok=%s" % ok)
    LOG.close()
