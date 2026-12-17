"""DUML-over-UDP datalink client for DJI Osmo Pocket (control + live view on UDP 9004).

Ported from OpenCine (DumlTransport.swift / DatalinkDriver.kt, Apache-2.0).
Copyright 2026 Erik Sutton and OpenCine contributors (original); modifications by HumanOffDuty.
Ported to Python and modified. Licensed under the Apache License, Version 2.0 (see LICENSE-APACHE-2.0
and NOTICE); unlike the rest of this project, this file is not under the MIT License.

Wire: [8B transport hdr][payload]
  transport hdr = u16le 0x8000|total, u16le session, u16le seq, u8 pktType, u8 xor(prev 7)
  pktType 0x00 handshake, 0x01 telemetry, 0x02 video, 0x03 acked data (cmd replies),
          0x04 window ack (ours, ~40 Hz), 0x05 command = [12B routing hdr][DUML frame]
Sequence:
  TCP :7001 poke (SetPairingPIN, keep socket open) -> UDP handshake until pktType 0x00 comes
  back AND the first 34-byte telemetry gives the command window -> register (00/81, 00/88,
  03/DA) -> subscribe (00/99 xN) -> ack pump 40 Hz, 00/88 every second (video stops ~10 s
  after the last registration) -> 02/68 + 09/a8 once to start HEVC.
"""
import os
import random
import select
import socket
import struct
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import duml  # noqa: E402

PORT = 9004
POKE_PORT = 7001
SOFTAP_HOST = "192.168.2.1"

SUB_KEYS = [
    "camcap_mode_profile", "camcap_video_format", "camcap_fov", "camcap_iso", "camcap_shutter",
    "camcap_photo_storage_format", "camcap_color_mode", "cam_storage", "cam_status",
    "timecode_info", "cam_expo_param", "cam_video_param_v2", "cam_record_time",
    "cam_image_effect", "cam_lens_state", "cam_fov", "cam_audio_status_v2",
    "cam_sensor_aspect_ratio",   # appended last so the other subscription ids do not move
]

_HANDSHAKE = bytes([
    0x00, 0x00, 0x64, 0x00, 0x64, 0x00, 0xC0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00, 0x00, 0x01, 0x90,
    0x01, 0xC0, 0x05, 0x14, 0x00, 0x00, 0x64, 0x00, 0x14, 0x00, 0x64, 0x00, 0xC0, 0x05, 0x14, 0x00,
    0x00, 0x64, 0x00, 0x01, 0x01, 0x04, 0x01, 0x02,
])


def transport_header(pkt_type, payload_len, session_id, seq):
    b = struct.pack("<HHHB", 0x8000 | ((8 + payload_len) & 0x3FFF), session_id, seq, pkt_type)
    x = 0
    for c in b:
        x ^= c
    return b + bytes([x])


def routing_header(seq, counter):
    return struct.pack("<HH", (seq - 8) & 0xFFFF, seq) + bytes([0, 0, 0, 0, counter, 1, 0, 0])


def ack_payload(video, acked, extra):
    def grp(v):
        return struct.pack("<HH", v, v) + b"\x00\x00\x00\x00"
    return grp(video) + grp(acked) + grp(extra) + b"\x00\x00"


def _forward(candidate, current):
    d = (candidate - current) & 0xFFFF
    return d != 0 and d < 0x8000


class Depacketizer:
    """pktType 0x02 fragments -> Annex-B access units (DJI 16-byte sized header)."""
    MAX = 4 * 1024 * 1024

    def __init__(self):
        self.expected = None
        self.buf = bytearray()
        self.last_seq = None
        self.dropped = 0

    def feed(self, d):
        if len(d) <= 20:
            return None
        seq = d[4] | (d[5] << 8)
        if seq == self.last_seq:
            return None
        body = memoryview(d)[20:]
        if len(body) >= 16 and body[:4] == b"\x00\x00\x01\xff":
            if self.expected is not None:
                self.dropped += 1
            self.buf.clear()
            size = int.from_bytes(body[4:8], "little")
            self.expected = size + 16 if 0 < size <= self.MAX else None
            self.last_seq = None
        if self.expected is None:
            return None
        if self.last_seq is not None and seq != (self.last_seq + 8) & 0xFFFF:
            self.dropped += 1
            self.expected = None
            self.buf.clear()
            self.last_seq = seq
            return None
        self.last_seq = seq
        if len(body) > self.expected - len(self.buf):
            self.dropped += 1
            self.expected = None
            self.buf.clear()
            return None
        self.buf += body
        if len(self.buf) != self.expected:
            return None
        au = bytes(self.buf[16:])
        self.buf.clear()
        self.expected = None
        return au


class Datalink:
    ACK_INTERVAL = 0.025
    STICK_INTERVAL = 0.05
    CENTER = 1024

    def __init__(self, host=SOFTAP_HOST, on_frame=None, on_au=None, log=None):
        self.host = host
        self.on_frame = on_frame      # callback(Frame) for every DUML frame from the camera
        self.on_au = on_au            # callback(bytes) for every complete video access unit
        self.log = log or (lambda *a: None)
        self.sock = None
        self.poke = None
        self.running = False
        self.tx_lock = threading.Lock()
        self.depack = Depacketizer()
        self.session_id = self.base_seq = 0
        self.udp_seq = 0
        self.duml_seq = 0xA000
        self.cmd_counter = 0
        self.acked = False
        self.window = None
        self.peer_cursor = 0
        self.has_video_seq = False
        self.acked_cursor = 0
        self.has_acked = False
        self.extra_cursor = 0
        self.has_extra = False
        self.n_in = self.n_video = self.n_au = self.n_status = 0
        self.last_video = self.last_status = 0.0
        self.gimbal_hb_at = 0.0       # last 04/50 heartbeat reply from the gimbal
        self._waiters = {}            # duml seq -> [event, frame]
        self._stick = (self.CENTER, self.CENTER)
        self._stick_held = False
        self._stick_rest = False
        self._threads = []

    # ---- open / close -------------------------------------------------------
    def open(self, timeout=12.0, register=True):
        deadline = time.monotonic() + timeout
        try:
            p = socket.create_connection((self.host, POKE_PORT), timeout=2.0)
            p.sendall(duml.set_pairing_pin("osmo"))
            self.poke = p
            time.sleep(0.4)
            self.log("datalink: TCP 7001 poke ready")
        except OSError as e:
            self.log("datalink: TCP 7001 poke failed (%s) - trying UDP anyway" % e)
        self.session_id = random.randrange(0x1000, 0xFFFE)
        self.base_seq = random.randrange(0x1000, 0xF000) & 0xFFF8
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        s.connect((self.host, PORT))
        self.sock = s
        self.running = True
        t = threading.Thread(target=self._rx_loop, name="dl-rx", daemon=True)
        t.start()
        self._threads.append(t)
        hs = bytearray(_HANDSHAKE)
        hs[0:2] = struct.pack("<H", self.base_seq)
        sends = 0
        while not (self.acked and self.window is not None):
            if time.monotonic() >= deadline:
                raise TimeoutError("datalink: no handshake (acked=%s window=%s inbound=%d)" % (
                    self.acked, self.window is not None, self.n_in))
            if not self.acked and sends < 20:
                self._send_raw(0x00, bytes(hs))
                sends += 1
            end = time.monotonic() + 0.35
            while time.monotonic() < end and not (self.acked and self.window is not None):
                time.sleep(0.02)
        self.log("datalink: handshake acked session=%04x window=%04x after %d sends" % (
            self.session_id, self.window, sends))
        with self.tx_lock:
            self.udp_seq = self.window
        self.send_window_ack()
        if register:
            self.register()
            self.subscribe()
        t = threading.Thread(target=self._pump_loop, name="dl-pump", daemon=True)
        t.start()
        self._threads.append(t)
        time.sleep(0.15)
        return self

    def close(self):
        if self.running and (self._stick_held or self._stick_rest):
            self._stick_held = self._stick_rest = False
            self._send_stick(self.CENTER, self.CENTER)   # never leave the gimbal drifting
        self.running = False
        for t in self._threads:
            if t is not threading.current_thread():
                t.join(1.5)
        self._threads = []
        for s in (self.sock, self.poke):
            try:
                if s:
                    s.close()
            except OSError:
                pass
        self.sock = self.poke = None

    # ---- tx -----------------------------------------------------------------
    def _write(self, data):
        s = self.sock
        if s is None:
            return False
        try:
            s.send(data)
            return True
        except OSError:
            return False

    def _send_raw(self, pkt_type, payload):
        with self.tx_lock:
            self._write(transport_header(pkt_type, len(payload), self.session_id, self.udp_seq) + payload)
            self.udp_seq = (self.udp_seq + 8) & 0xFFFF

    def send(self, receiver, cmd_set, cmd_id, payload=b"", flags=duml.F_REQ, _slot=None):
        """Send one DUML command; returns its DUML seq (for reply matching)."""
        with self.tx_lock:
            seq = self.duml_seq
            if _slot is not None:
                self._waiters[seq] = _slot
            frame = duml.encode(receiver, cmd_set, cmd_id, payload, seq, flags)
            self.cmd_counter = (self.cmd_counter + 1) & 0xFF
            routing = routing_header(self.udp_seq, self.cmd_counter)
            hdr = transport_header(0x05, len(routing) + len(frame), self.session_id, self.udp_seq)
            self._write(hdr + routing + frame)
            self.duml_seq = (self.duml_seq + 1) & 0xFFFF
            self.udp_seq = (self.udp_seq + 8) & 0xFFFF
            return seq

    def request(self, receiver, cmd_set, cmd_id, payload=b"", timeout=1.5):
        """Send and wait for the reply frame with the same DUML seq. None on timeout."""
        slot = [threading.Event(), None]
        seq = self.send(receiver, cmd_set, cmd_id, payload, _slot=slot)
        slot[0].wait(timeout)
        self._waiters.pop(seq, None)
        return slot[1]

    def send_window_ack(self):
        acked = self.acked_cursor if self.has_acked else self.base_seq
        extra = self.extra_cursor if self.has_extra else self.base_seq
        p = ack_payload(self.peer_cursor, acked, extra)
        self._write(transport_header(0x04, len(p), self.session_id, 0) + p)

    def register(self):
        b = bytearray(62)
        b[1:4] = b"APP"
        b[41] = 0x02
        b[50] = 0x02
        b[51] = 0x08
        self.send(duml.RX_DM368_2, 0x00, 0x81, b, flags=0x80)
        self.send_window_ack()
        self.presence()
        self.send(duml.RX_GIMBAL_INIT, 0x03, 0xDA, b"\x05\xff\xff\xff\xff")
        self.send_window_ack()

    def presence(self):
        self.send(duml.RX_DM368_1, 0x00, 0x88, duml.APP_PRESENCE)
        self.send_window_ack()

    def subscribe(self, keys=SUB_KEYS):
        sub_id = duml.FIRST_SUB_ID
        for key in keys:
            nb = key.encode()
            p = b"\x02\x02\x00\x00" + struct.pack("<I", sub_id) + b"\x00\x00\x00"
            p += struct.pack("<HH", len(nb) + 6, len(nb)) + nb + b"\x00\x00\x00\x00"
            self.send(duml.RX_DM368_1, 0x00, 0x99, p)
            sub_id += 1
        self.send_window_ack()

    # ---- high-level commands -------------------------------------------------
    def start_live_view(self):
        self.send(duml.RX_CAMERA, 0x02, 0x68, b"\x08")
        self.send(duml.RX_DM368, 0x09, 0xA8, bytes([0, 4, 2, 0, 0, 0, 0, 0, 0, 0]))

    def request_idr(self):
        self.send(duml.RX_DM368, 0x09, 0xA8, bytes([0, 4, 2, 0, 0, 0, 0, 0, 0, 0]))

    def record(self, start):
        return self.request(duml.RX_CAMERA, 0x02, 0x02, b"\x01" if start else b"\x00")

    def gimbal_recenter(self):
        return self.request(duml.RX_GIMBAL, 0x04, 0x4C, b"\xfe\x08")

    def gimbal_flip(self):
        return self.request(duml.RX_GIMBAL, 0x04, 0x4C, b"\xfe\x09")

    def zoom_rate(self, speed, increasing):
        self.send(duml.RX_CAMERA, 0x02, 0xB8, bytes([0x01, speed, 1 if increasing else 0, 0]))

    def zoom_to(self, factor):
        """Absolute zoom: 0x02/0xB8 slider `0A 4E` + u16-LE lens position, 217 per x on the
        Pocket 4 Pro (217 = 1x, 651 = 3x; OpenPocketCine handbook). D-Log2 rejects zoom SETs."""
        pos = int(round(217 * factor))
        return self.request(duml.RX_CAMERA, 0x02, 0xB8, bytes([0x0A, 0x4E, pos & 0xFF, pos >> 8]))

    def zoom_stop(self):
        self.send(duml.RX_CAMERA, 0x02, 0xB8, b"\xff\x00\x00\x00")

    def stick(self, pan, tilt):
        """pan/tilt in -1.0..1.0; (0, 0) releases. Re-sent at 20 Hz by the pump while held.
        Measured on a Pocket 4P: wire axis0 = tilt (+ looks up), axis1 = pan (+ yaw)."""
        if not pan and not tilt:
            if self._stick_held:
                self._stick_rest = True
            self._stick_held = False
            return
        self._stick = (self.CENTER + int(max(-1, min(1, tilt)) * 550),
                       self.CENTER + int(max(-1, min(1, pan)) * 550))
        self._stick_held = True
        self._stick_rest = False

    def _send_stick(self, a0, a1):
        p = struct.pack("<HHH", a0, 0, a1) + b"\x00\x80\x22\x00"
        self.send(duml.RX_GIMBAL, 0x04, 0x01, p, flags=duml.F_NOTIFY)

    # ---- threads ------------------------------------------------------------
    def _pump_loop(self):
        last_presence = time.monotonic()
        last_stick = 0.0
        while self.running:
            now = time.monotonic()
            self.send_window_ack()
            if now - last_presence >= 1.0:
                last_presence = now
                self.send(duml.RX_DM368_1, 0x00, 0x88, duml.APP_PRESENCE)
                # Gimbal heartbeat (04/50 GET 01 04 05), as Kaze-for-DJI sends at 1 Hz. Without it
                # the 4P froze its gimbal and then dropped back to sleep 50-100 s into a session.
                self.send(duml.RX_GIMBAL, 0x04, 0x50, bytes([0x01, 0x04, 0x05]))
            if now - last_stick >= self.STICK_INTERVAL:
                if self._stick_held:
                    last_stick = now
                    self._send_stick(*self._stick)
                elif self._stick_rest:
                    self._stick_rest = False
                    last_stick = now
                    self._send_stick(self.CENTER, self.CENTER)
            time.sleep(self.ACK_INTERVAL)

    def _rx_loop(self):
        s = self.sock
        while self.running:
            try:
                r, _, _ = select.select([s], [], [], 0.5)
                if not r:
                    continue
                d = s.recv(2048)
            except (OSError, ValueError):
                if self.running:
                    time.sleep(0.05)
                    continue
                break
            try:
                self._ingest(d)
            except Exception as e:  # never let a parse error kill rx
                self.log("datalink: ingest error", repr(e))

    def _ingest(self, d):
        n = len(d)
        if n < 8:
            return
        self.n_in += 1
        pkt = d[6]
        if pkt == 0x02:
            self.peer_cursor = d[4] | (d[5] << 8)
            self.has_video_seq = True
            self.n_video += 1
            self.last_video = time.monotonic()
            au = self.depack.feed(d)
            if au is not None:
                self.n_au += 1
                if self.on_au:
                    self.on_au(au)
            return
        if pkt == 0x00:
            self.acked = True
        elif pkt == 0x01 and n >= 34:
            if n == 34 and self.window is None:
                self.window = ((d[8] | (d[9] << 8)) + 8) & 0xFFFF
            self._advance_acked(d[18] | (d[19] << 8))
            self.extra_cursor = d[26] | (d[27] << 8)
            self.has_extra = True
            if n == 34 and not self.has_video_seq:
                self.peer_cursor = d[10] | (d[11] << 8)
        elif pkt == 0x03:
            self._advance_acked(d[4] | (d[5] << 8))
        if n <= 34 and pkt in (0x00, 0x01, 0x04):
            return
        frames = duml.scan_frames(d)
        if not frames:
            return
        self.n_status += 1
        self.last_status = time.monotonic()
        for f in frames:
            if f.cmd_set == 0x04 and f.cmd_id == 0x50 and f.flags & 0x80:
                self.gimbal_hb_at = time.monotonic()
            if f.flags & 0x80:
                slot = self._waiters.get(f.seq)
                if slot is not None and slot[1] is None:
                    slot[1] = f
                    slot[0].set()
            if self.on_frame:
                self.on_frame(f)

    def _advance_acked(self, candidate):
        if not self.has_acked:
            self.acked_cursor = candidate
            self.has_acked = True
        elif _forward(candidate, self.acked_cursor):
            self.acked_cursor = candidate
