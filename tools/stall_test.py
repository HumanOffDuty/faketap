"""Check that FakeTap recovers when the picture stops but camera status keeps flowing.

    systemd-run --user --collect --unit frametap-stalltest python3 ~/frametap/tools/stall_test.py

Connects like the app (Session), waits for video, then makes the current datalink drop every
video packet (as if the camera stopped streaming). The session must notice, reconnect, and get
video again on the new link. Always returns to the home Wi-Fi.
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import frametap as ft  # noqa: E402
import wifi  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = open(os.path.join(ROOT, "logs", "stall_test-%s.log" % time.strftime("%H%M%S")), "w", buffering=1)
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


home = wifi.active_wifi()
if not home or home == wifi.PROFILE:
    home = ft.load_state().get("home_wifi") or home
log("home:", home, "revert timer:", wifi.arm_revert(home, 200)[0])
dec = CountingDecoder()
sess = ft.Session(dec)
ok = False
try:
    sess.start()
    end = time.monotonic() + 60
    while (sess.status is not None or dec.aus < 30) and time.monotonic() < end:
        time.sleep(0.2)
    if dec.aus < 30:
        raise RuntimeError("no video to start with (status=%s)" % sess.status)
    log("video flowing: %d AUs" % dec.aus)
    dl = sess.dl
    orig = dl._ingest

    def drop_video(d):
        if len(d) > 6 and d[6] == 0x02:
            return                              # swallow video, keep status
        orig(d)
    dl._ingest = drop_video
    log("=== video packets now dropped on link %x" % id(dl))
    stalled_at = dec.aus
    end = time.monotonic() + 40
    reconnected = False
    while time.monotonic() < end:
        time.sleep(0.5)
        if sess.dl is not None and sess.dl is not dl:
            if not reconnected:
                log("new link %x (status=%s)" % (id(sess.dl), sess.status))
                reconnected = True
            if dec.aus > stalled_at + 30:
                log("video back: %d AUs since the stall" % (dec.aus - stalled_at))
                ok = True
                break
    log("RESULT:", "PASS" if ok else "FAIL", "(reconnected=%s, AUs after stall=%d)" % (reconnected, dec.aus - stalled_at))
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
