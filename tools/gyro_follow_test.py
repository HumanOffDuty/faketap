"""Closed-loop check of FakeTap's gyro gimbal control against the real camera, with a scripted
"Cardputer" instead of the IMU (the IMU axes are checked by hand; see notes/GYRO.md).

Run in the user-manager context (switches wlan0 to the Osmo AP and back):
    systemd-run --user --collect --unit frametap-gyrotest python3 ~/frametap/tools/gyro_follow_test.py

Script: wait for the reference -> yaw +30 -> pitch +20 -> back to 0 -> recenter (gimbal) ->
new reference -> yaw +30 again. Logs target vs. gimbal attitude for each step.
"""
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import frametap as ft  # noqa: E402
import wifi  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = open(os.path.join(ROOT, "logs", "gyro_follow_test-%s.log" % time.strftime("%H%M%S")), "w", buffering=1)
t0 = time.monotonic()


def log(*a):
    line = "[%6.1f] " % (time.monotonic() - t0) + " ".join(str(x) for x in a)
    LOG.write(line + "\n")
    print(line, flush=True)


ft.log = log


class FakeGyro:
    ok = True

    def __init__(self):
        self.yaw = self.pitch = 0.0
        self.resets = 0

    def angles(self):
        return self.yaw, self.pitch

    def reset(self):
        self.yaw = self.pitch = 0.0
        self.resets += 1


class NoDecoder:
    """Session wants a decoder; the test does not need video."""
    wait_idr = False
    q = ()
    resyncs = 0

    def alive(self):
        return True

    def start(self):
        pass

    def stop(self):
        pass

    def resync(self):
        pass

    def feed(self, au):
        pass


home = wifi.active_wifi()
if not home or home == wifi.PROFILE:
    home = ft.load_state().get("home_wifi") or home
log("home:", home, "revert timer:", wifi.arm_revert(home, 200)[0])
sess = ft.Session(NoDecoder())
gyro = FakeGyro()
follow = ft.GyroFollow(gyro)
follow.absolute = "relative" not in sys.argv[1:]
log("mode:", "absolute (camera direction in the world)" if follow.absolute else "relative (gimbal joints)")


def meas():
    if follow.absolute:
        return sess.world_heading, sess.world_elev
    return sess.yaw, sess.pitch
results = []
stop = [False]


def control():
    last = (0.0, 0.0)
    while not stop[0]:
        s = follow.step(sess, False)
        stick = s if s is not None else (0.0, 0.0)
        if stick != last and sess.dl:
            sess.dl.stick(*stick)
            last = stick
        time.sleep(0.05)


def wait_ref(timeout=20.0):
    end = time.monotonic() + timeout
    while follow.ref is None and time.monotonic() < end:
        time.sleep(0.1)
    return follow.ref


def settle(label, ty, tp, secs=4.0):
    time.sleep(secs)
    my, mp = meas()
    ey = (ty - my + 180) % 360 - 180
    ep = tp - mp
    ok = abs(ey) <= 2.5 and abs(ep) <= 2.5
    results.append((label, ok))
    log("%-28s target yaw=%6.1f pitch=%6.1f | gimbal yaw=%6.1f pitch=%6.1f | err %5.1f %5.1f  %s" % (
        label, ty, tp, my, mp, ey, ep, "OK" if ok else "NG"))


try:
    sess.start()
    end = time.monotonic() + 60
    while (sess.status is not None or sess.yaw is None) and time.monotonic() < end:
        time.sleep(0.2)
    if sess.yaw is None:
        raise RuntimeError("no gimbal attitude (status=%s error=%s)" % (sess.status, sess.error))
    threading.Thread(target=control, daemon=True).start()
    ref = wait_ref()
    log("reference:", ref, "fake-gyro resets:", gyro.resets)
    y0, p0 = ref
    gyro.yaw = 30.0
    settle("Cardputer right 30", y0 + 30, p0)
    gyro.pitch = 20.0
    settle("Cardputer right 30 + up 20", y0 + 30, p0 + 20)
    gyro.yaw, gyro.pitch = 0.0, 0.0
    settle("Cardputer back to start", y0, p0)
    gyro.yaw = -25.0
    settle("Cardputer left 25", y0 - 25, p0)
    log("recenter (Backspace)")
    sess.recenter()
    time.sleep(0.5)
    ref2 = wait_ref(10.0)
    log("new reference:", ref2, "fake-gyro resets:", gyro.resets, "(fake Cardputer zeroed:", gyro.angles(), ")")
    results.append(("re-reference after recenter", ref2 is not None and gyro.resets >= 2 and gyro.angles() == (0.0, 0.0)))
    y1, p1 = ref2
    gyro.yaw = 30.0
    settle("after recenter: right 30", y1 + 30, p1)
    gyro.yaw = 0.0
    settle("after recenter: back", y1, p1)
    log("gimbal mode during the test: %s (0 = Direction Lock), original %s" % (sess.gimbal_mode, sess._orig_gimbal_mode))
    log("RESULT:", "PASS" if all(ok for _, ok in results) else "FAIL", results)
except Exception as e:
    import traceback
    log("FAILED:", repr(e))
    LOG.write(traceback.format_exc())
finally:
    stop[0] = True
    try:
        if sess.dl:
            sess.dl.stick(0, 0)
            time.sleep(0.2)
    except Exception:
        pass
    sess.shutdown()
    back = wifi.join_home(home, log)
    log("back home:", back, wifi.ipv4())
    if back:
        wifi.disarm_revert()
    log("DONE")
