"""Minimal BLE GATT client over a raw L2CAP ATT socket (no bluetoothd, no root).

Why not bleak/BlueZ D-Bus: the Osmo Pocket 4P advertises Flags=0x1a (no
"BR/EDR Not Supported" bit), so bluetoothd treats it as dual-mode and
Device1.Connect() pages it over BR/EDR, which always times out. An L2CAP
socket bound to the ATT fixed channel (CID 4) with an LE address type makes
the kernel open a real LE link.
"""
import ctypes
import errno
import os
import select
import socket
import struct
import time

AF_BLUETOOTH = 31
BTPROTO_L2CAP = 0
BDADDR_LE_PUBLIC = 1
BDADDR_LE_RANDOM = 2
ATT_CID = 4

_libc = ctypes.CDLL(None, use_errno=True)


def _sockaddr_l2(addr, cid, addr_type, psm=0):
    raw = bytes(reversed(bytes.fromhex(addr.replace(":", ""))))
    # struct sockaddr_l2 { u16 family; le16 psm; u8 bdaddr[6]; le16 cid; u8 bdaddr_type; } (+1 pad)
    return struct.pack("<HH6sHB", AF_BLUETOOTH, psm, raw, cid, addr_type) + b"\x00"


class AttError(Exception):
    pass


class Att:
    def __init__(self, addr, addr_type=BDADDR_LE_PUBLIC):
        self.addr = addr
        self.addr_type = addr_type
        self.sock = None
        self.mtu = 23
        self.on_notify = None  # callback(handle, value)
        self._pending = []  # unsolicited PDUs received while waiting for a response

    # ---- link -------------------------------------------------------------
    def connect(self, timeout=20.0):
        s = socket.socket(AF_BLUETOOTH, socket.SOCK_SEQPACKET, BTPROTO_L2CAP)
        fd = s.fileno()
        local = _sockaddr_l2("00:00:00:00:00:00", ATT_CID, BDADDR_LE_PUBLIC)
        if _libc.bind(fd, local, len(local)) != 0:
            e = ctypes.get_errno()
            s.close()
            raise OSError(e, "bind: " + os.strerror(e))
        s.setblocking(False)
        remote = _sockaddr_l2(self.addr, ATT_CID, self.addr_type)
        if _libc.connect(fd, remote, len(remote)) != 0:
            e = ctypes.get_errno()
            if e not in (errno.EINPROGRESS, errno.EAGAIN):
                s.close()
                raise OSError(e, "connect: " + os.strerror(e))
        _, w, _ = select.select([], [s], [], timeout)
        if not w:
            s.close()
            raise TimeoutError("LE connect timed out after %.0fs" % timeout)
        err = s.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if err:
            s.close()
            raise OSError(err, "connect: " + os.strerror(err))
        self.sock = s
        return self

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            finally:
                self.sock = None

    def fileno(self):
        return self.sock.fileno()

    # ---- raw PDU I/O ------------------------------------------------------
    def _send(self, pdu):
        self.sock.send(pdu)

    def _recv(self, timeout):
        r, _, _ = select.select([self.sock], [], [], timeout)
        if not r:
            return None
        data = self.sock.recv(1024)
        if not data:
            raise ConnectionError("ATT link closed")
        return data

    def _handle_unsolicited(self, pdu):
        """Returns True if the PDU was consumed (notification / server request)."""
        op = pdu[0]
        if op == 0x1B:  # Handle Value Notification
            h = struct.unpack_from("<H", pdu, 1)[0]
            if self.on_notify:
                self.on_notify(h, pdu[3:])
            else:
                self._pending.append((h, pdu[3:]))
            return True
        if op == 0x1D:  # Indication -> confirm
            h = struct.unpack_from("<H", pdu, 1)[0]
            self._send(b"\x1e")
            if self.on_notify:
                self.on_notify(h, pdu[3:])
            else:
                self._pending.append((h, pdu[3:]))
            return True
        if op == 0x02:  # peer asks for our MTU
            self._send(struct.pack("<BH", 0x03, 517))
            return True
        if op in (0x04, 0x06, 0x08, 0x0A, 0x0C, 0x0E, 0x10, 0x12, 0x16, 0x18, 0x20):
            # peer acting as GATT client towards us: we expose nothing
            h = struct.unpack_from("<H", pdu, 1)[0] if len(pdu) >= 3 else 0
            code = 0x0A if op in (0x04, 0x06, 0x08, 0x10) else 0x06
            self._send(struct.pack("<BBHB", 0x01, op, h, code))
            return True
        return False

    def _request(self, pdu, rsp_op, timeout=5.0):
        self._send(pdu)
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise TimeoutError("ATT request 0x%02x timed out" % pdu[0])
            data = self._recv(left)
            if data is None:
                continue
            if data[0] == rsp_op:
                return data
            if data[0] == 0x01 and len(data) >= 5 and data[1] == pdu[0]:
                raise AttError("ATT error 0x%02x for op 0x%02x handle 0x%04x" % (
                    data[4], data[1], struct.unpack_from("<H", data, 2)[0]))
            self._handle_unsolicited(data)

    def poll(self, timeout=0.0):
        """Pump incoming PDUs (notifications) for up to `timeout` seconds."""
        end = time.monotonic() + timeout
        n = 0
        while True:
            left = max(0.0, end - time.monotonic())
            data = self._recv(left)
            if data is None:
                return n
            self._handle_unsolicited(data)
            n += 1
            if left <= 0:
                return n

    # ---- GATT procedures --------------------------------------------------
    def exchange_mtu(self, mtu=517):
        rsp = self._request(struct.pack("<BH", 0x02, mtu), 0x03)
        self.mtu = min(mtu, struct.unpack_from("<H", rsp, 1)[0])
        return self.mtu

    def find_information(self, start=1, end=0xFFFF):
        """Yields (handle, uuid_bytes_le) for every attribute."""
        out = []
        while start <= end:
            try:
                rsp = self._request(struct.pack("<BHH", 0x04, start, end), 0x05)
            except AttError:
                break
            fmt = rsp[1]
            step = 4 if fmt == 1 else 18
            body = rsp[2:]
            last = start
            for i in range(0, len(body) - step + 1, step):
                h = struct.unpack_from("<H", body, i)[0]
                out.append((h, bytes(body[i + 2:i + step])))
                last = h
            if last >= 0xFFFF:
                break
            start = last + 1
        return out

    def read_by_type(self, uuid16, start=1, end=0xFFFF):
        """Returns [(handle, value)] for attributes of the given 16-bit type."""
        out = []
        while start <= end:
            try:
                rsp = self._request(struct.pack("<BHHH", 0x08, start, end, uuid16), 0x09)
            except AttError:
                break
            ln = rsp[1]
            body = rsp[2:]
            last = start
            for i in range(0, len(body) - ln + 1, ln):
                h = struct.unpack_from("<H", body, i)[0]
                out.append((h, bytes(body[i + 2:i + ln])))
                last = h
            if last >= 0xFFFF:
                break
            start = last + 1
        return out

    def characteristics(self):
        """Returns [(decl_handle, props, value_handle, uuid_bytes_le)]."""
        out = []
        for h, v in self.read_by_type(0x2803):
            props = v[0]
            vh = struct.unpack_from("<H", v, 1)[0]
            out.append((h, props, vh, v[3:]))
        return out

    def read(self, handle):
        return self._request(struct.pack("<BH", 0x0A, handle), 0x0B)[1:]

    def write(self, handle, value):
        self._request(struct.pack("<BH", 0x12, handle) + bytes(value), 0x13)

    def write_cmd(self, handle, value):
        self._send(struct.pack("<BH", 0x52, handle) + bytes(value))


def uuid_str(u):
    if len(u) == 2:
        return "%04x" % struct.unpack("<H", u)[0]
    return bytes(reversed(u)).hex()


if __name__ == "__main__":
    import sys
    if len(sys.argv) < 2:
        sys.exit("usage: python3 app/att.py <BLE address, e.g. AA:BB:CC:DD:EE:FF> [timeout]")
    addr = sys.argv[1]
    t0 = time.monotonic()
    a = Att(addr).connect(timeout=float(sys.argv[2]) if len(sys.argv) > 2 else 25)
    print("LE connected in %.1fs" % (time.monotonic() - t0))
    print("MTU", a.exchange_mtu())
    for h, p, vh, u in a.characteristics():
        print("char decl 0x%04x props 0x%02x value 0x%04x uuid %s" % (h, p, vh, uuid_str(u)))
    for h, u in a.find_information():
        print("attr 0x%04x %s" % (h, uuid_str(u)))
    a.close()
