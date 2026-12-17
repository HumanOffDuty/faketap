"""DUML framing + command builders for DJI Osmo Pocket (ported from OpenCine, Apache-2.0).

Copyright 2026 Erik Sutton and OpenCine contributors (original); modifications by HumanOffDuty.
Ported to Python and modified. Licensed under the Apache License, Version 2.0 (see LICENSE-APACHE-2.0
and NOTICE); unlike the rest of this project, this file is not under the MIT License.

Frame: 55 | len_lo | (ver<<2)|len_hi | crc8(hdr[0:3]) | sender | receiver | seq:u16le |
       flags | cmdSet | cmdId | payload | crc16:u16le          (total = 13 + len(payload))
Plaintext, no crypto. Same frame on BLE (fff5 write / fff4 notify) and on UDP 9004
(there wrapped in an 8-byte transport header + 12-byte routing header).
"""
import struct
from collections import namedtuple

SENDER_APP = 0x02
RX_CAMERA = 0x01
RX_GIMBAL = 0x04
RX_WIFI = 0x07
RX_DM368 = 0x08          # type 8 id 0 (live view enable)
RX_DM368_1 = 0x28        # type 8 id 1 (app presence / subscribe)
RX_DM368_2 = 0x48        # type 8 id 2 (device info)
RX_GIMBAL_INIT = 0x03
RX_1C = 0x1C
RX_SESSION = 0xF0

F_REQ = 0x40
F_RSP = 0xC0
F_NOTIFY = 0x00
F_ACK80 = 0x80

DEFAULT_IDENTIFIER = "284ae5b8d76b3375a04a6417ad71bea3"

Frame = namedtuple("Frame", "sender receiver seq flags cmd_set cmd_id payload")


def _mk_table(poly, bits):
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = (c >> 1) ^ poly if c & 1 else c >> 1
        t.append(c)
    return t


_T8 = _mk_table(0x8C, 8)
_T16 = _mk_table(0x8408, 16)


def crc8(data):
    c = 0x77
    for b in data:
        c = _T8[(c ^ b) & 0xFF]
    return c


def crc16(data):
    c = 0x3692
    for b in data:
        c = (c >> 8) ^ _T16[(c ^ b) & 0xFF]
    return c


def encode(receiver, cmd_set, cmd_id, payload=b"", seq=0, flags=F_REQ, sender=SENDER_APP):
    payload = bytes(payload)
    total = 13 + len(payload)
    b = bytearray([0x55, total & 0xFF, (1 << 2) | ((total >> 8) & 0x03)])
    b.append(crc8(b))
    b += bytes([sender, receiver, seq & 0xFF, (seq >> 8) & 0xFF, flags, cmd_set, cmd_id])
    b += payload
    b += struct.pack("<H", crc16(b))
    return bytes(b)


def _try_frame(raw, i, n):
    """Returns (Frame, total) if a CRC-valid frame starts at raw[i], else None.
    Returns False if more bytes are needed (header looked valid but frame is incomplete)."""
    if n - i < 4:
        return False
    total = raw[i + 1] | ((raw[i + 2] & 0x03) << 8)
    if raw[i + 2] >> 2 != 1 or total < 13 or crc8(raw[i:i + 3]) != raw[i + 3]:
        return None
    if i + total > n:
        return False
    end = i + total
    if crc16(raw[i:end - 2]) != (raw[end - 2] | (raw[end - 1] << 8)):
        return None
    return Frame(raw[i + 4], raw[i + 5], raw[i + 6] | (raw[i + 7] << 8), raw[i + 8],
                 raw[i + 9], raw[i + 10], bytes(raw[i + 11:end - 2])), total


def scan_frames(raw):
    """Every CRC-valid DUML frame inside a datagram (tolerates wrapping headers)."""
    out = []
    i, n = 0, len(raw)
    while i + 13 <= n:
        if raw[i] != 0x55:
            i += 1
            continue
        r = _try_frame(raw, i, n)
        if r:
            out.append(r[0])
            i += r[1]
        else:
            i += 1
    return out


class StreamParser:
    """Reassembles DUML frames from a byte stream (BLE notifications are not frame-aligned)."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\x55")
            if i < 0:
                self.buf.clear()
                break
            if i:
                del self.buf[:i]
            r = _try_frame(self.buf, 0, len(self.buf))
            if r is False:
                if len(self.buf) > 2048:
                    del self.buf[:1]
                    continue
                break
            if r is None:
                del self.buf[:1]
                continue
            out.append(r[0])
            del self.buf[:r[1]]
        return out


def pack_string(s):
    b = s.encode()
    return bytes([len(b)]) + b


def unpack_status_string(p):
    if len(p) < 2:
        return ""
    return p[2:2 + p[1]].decode("utf-8", "replace")


SECRET_CMDS = {(0x07, 0x07), (0x07, 0x0E), (0x07, 0x47)}  # SoftAP SSID / password, STA credentials


def fmt(f):
    """One-line frame description for logs. Payloads that carry Wi-Fi credentials are redacted."""
    if (f.cmd_set, f.cmd_id) in SECRET_CMDS:
        body = "<%d bytes redacted>" % len(f.payload)
    else:
        body = f.payload.hex(" ")
    return "%02x/%02x snd=%02x rcv=%02x seq=%04x fl=%02x [%s]" % (
        f.cmd_set, f.cmd_id, f.sender, f.receiver, f.seq, f.flags, body)


# ---- BLE session ----------------------------------------------------------------
def session_wake(seq=0x802B):
    return encode(RX_SESSION, 0x00, 0x2B, b"\x04\x00", seq)


def session_keepalive(seq=0x802B):
    return encode(RX_SESSION, 0x00, 0x2B, b"\x01\x01", seq)


def set_pairing_pin(pin="osmo", identifier=DEFAULT_IDENTIFIER, seq=0x8092):
    return encode(RX_WIFI, 0x07, 0x45, pack_string(identifier) + pack_string(pin), seq)


def pair_approval_ack(seq):
    return encode(RX_WIFI, 0x07, 0x46, b"\x00", seq, flags=F_RSP)


def session_5310(seq=0x8053):
    return encode(RX_1C, 0x53, 0x10, b"\x00\x00\x00\x00", seq)


def get_wifi_ssid(seq=0x8007):
    return encode(RX_WIFI, 0x07, 0x07, b"", seq)


def get_wifi_password(seq=0x800E):
    return encode(RX_WIFI, 0x07, 0x0E, b"", seq)


def get_wifi_mode(seq=0x8039):
    return encode(RX_WIFI, 0x07, 0x39, b"\x00", seq)


def set_wifi_mode(sta, seq=0x8048):
    return encode(RX_WIFI, 0x07, 0x48, b"\x01" if sta else b"\x00", seq)


def join_wifi(ssid, password, seq=0x8047):
    return encode(RX_WIFI, 0x07, 0x47, pack_string(ssid) + pack_string(password), seq)


# ---- datalink registration --------------------------------------------------------
def app_device_info_payload():
    b = bytearray(62)
    b[1:4] = b"APP"
    b[41] = 0x02
    b[50] = 0x02
    b[51] = 0x08
    return bytes(b)


def app_device_info(seq):
    return encode(RX_DM368_2, 0x00, 0x81, app_device_info_payload(), seq, flags=0x80)


def response_to(f):
    """Answer a camera request (flags 0x40) the way Mimo/Osmosis/Kaze do: same cmd and seq,
    flags 0xC0, back to the sender; 00/81 (who are you?) gets our device info, anything else
    is echoed. 07/46 (pairing approved) is acknowledged with 00."""
    if (f.cmd_set, f.cmd_id) == (0x07, 0x46):
        payload = b"\x00"
    elif (f.cmd_set, f.cmd_id) == (0x00, 0x81):
        payload = app_device_info_payload()
    else:
        payload = f.payload
    return encode(f.sender, f.cmd_set, f.cmd_id, payload, f.seq, flags=F_RSP)


APP_PRESENCE = bytes([0x17, 0x00, 0x46, 0x23, 0x7C, 0x41, 0x50, 0x50, 0, 0, 0, 0, 0, 0x02])


def app_presence(seq):
    return encode(RX_DM368_1, 0x00, 0x88, APP_PRESENCE, seq)


def gimbal_init(seq):
    return encode(RX_GIMBAL_INIT, 0x03, 0xDA, b"\x05\xff\xff\xff\xff", seq)


FIRST_SUB_ID = 0x69DF


def subscribe(key, sub_id, seq):
    nb = key.encode()
    p = b"\x02\x02\x00\x00" + struct.pack("<I", sub_id) + b"\x00\x00\x00"
    p += struct.pack("<HH", len(nb) + 6, len(nb)) + nb + b"\x00\x00\x00\x00"
    return encode(RX_DM368_1, 0x00, 0x99, p, seq)


# ---- camera / live view -----------------------------------------------------------
def live_view_prepare(seq=0):
    return encode(RX_CAMERA, 0x02, 0x68, b"\x08", seq)


def live_view_enable(seq=0):
    return encode(RX_DM368, 0x09, 0xA8, bytes([0, 4, 2, 0, 0, 0, 0, 0, 0, 0]), seq)


def record(start, seq=0):
    return encode(RX_CAMERA, 0x02, 0x02, b"\x01" if start else b"\x00", seq)


def zoom_rate(speed, increasing, seq=0):
    return encode(RX_CAMERA, 0x02, 0xB8, bytes([0x01, speed, 1 if increasing else 0, 0]), seq)


def zoom_stop(seq=0):
    return encode(RX_CAMERA, 0x02, 0xB8, b"\xff\x00\x00\x00", seq)


# ---- gimbal (rcv 0x04) ------------------------------------------------------------
def gimbal_recenter(seq=0):
    return encode(RX_GIMBAL, 0x04, 0x4C, b"\xfe\x08", seq)


def gimbal_flip(seq=0):
    return encode(RX_GIMBAL, 0x04, 0x4C, b"\xfe\x09", seq)


def gimbal_stick(axis0, axis1, seq=0):
    """Axes u16, centre 1024 +-550. axis0 = pan, axis1 = tilt. No ACK (flags 0x00)."""
    p = struct.pack("<HHH", axis0, 0, axis1) + b"\x00\x80\x22\x00"
    return encode(RX_GIMBAL, 0x04, 0x01, p, seq, flags=F_NOTIFY)
