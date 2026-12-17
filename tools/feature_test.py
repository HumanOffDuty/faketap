"""On-device check of FakeTap's zoom (L/M), using the app's Session.

    systemd-run --user --collect --unit frametap-featuretest python3 ~/frametap/tools/feature_test.py

Zoom x3 then x1 (reply + the cam_fov zoom push changing). Always returns to the home Wi-Fi.
"""
import os
import struct
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import frametap as ft  # noqa: E402
import wifi  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = open(os.path.join(ROOT, "logs", "feature_test-%s.log" % time.strftime("%H%M%S")), "w", buffering=1)
t0 = time.monotonic()


def log(*a):
    line = "[%6.1f] " % (time.monotonic() - t0) + " ".join(str(x) for x in a)
    LOG.write(line + "\n")
    print(line, flush=True)


ft.log = log


class CountingDecoder:
    wait_idr = False
    q = ()
    resyncs = 0

    def __init__(self):
        self.aus = 0

    def alive(self):
        return True

    def start(self):
        pass

    def stop(self):
        pass

    def resync(self):
        pass

    def feed(self, au):
        self.aus += 1


fov = {"v": None}


def wait_live(sess, dec, secs=60):
    end = time.monotonic() + secs
    n0 = dec.aus
    while (sess.status is not None or dec.aus < n0 + 30) and time.monotonic() < end:
        time.sleep(0.2)
    return sess.status is None and dec.aus >= n0 + 30


home = wifi.active_wifi()
if not home or home == wifi.PROFILE:
    home = ft.load_state().get("home_wifi") or home
log("home:", home, "revert timer:", wifi.arm_revert(home, 240)[0])
dec = CountingDecoder()
sess = ft.Session(dec)
orig_on_frame = sess._on_frame


def on_frame(f):
    p = f.payload
    if f.cmd_set == 0x00 and f.cmd_id == 0x99 and len(p) > 23 and p[0] == 2 and p[1] == 6:
        nl = p[13] | (p[14] << 8)
        if p[15:15 + nl] == b"cam_fov":
            vo = 15 + nl + 6
            fov["v"] = struct.unpack_from("<I", p, vo + 2)[0]
    orig_on_frame(f)


sess._on_frame = on_frame
results = []
try:
    sess.start()
    if not wait_live(sess, dec):
        raise RuntimeError("no video (status=%s)" % sess.status)
    time.sleep(1.0)
    log("live, cam_fov zoom value", fov["v"])
    for factor in (3, 1):
        before = fov["v"]
        r = sess.dl.zoom_to(factor)
        time.sleep(2.0)
        ok = r is not None and r.payload[:1] == bytes([0]) and fov["v"] != before
        results.append(("zoom x%d" % factor, ok))
        log("zoom x%d -> reply %s, cam_fov %s -> %s  %s" % (
            factor, r.payload.hex(" ") if r else None, before, fov["v"], "OK" if ok else "NG"))

    log("RESULT:", "PASS" if all(o for _, o in results) else "FAIL", results)
except Exception as e:
    import traceback
    log("FAILED:", repr(e))
    LOG.write(traceback.format_exc())
finally:
    sess.shutdown()
    back = wifi.join_home(home, log)
    log("back home:", back, wifi.ipv4())
    if back:
        wifi.disarm_revert()
    log("DONE")
