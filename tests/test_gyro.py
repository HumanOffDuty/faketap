"""Synthetic check of app/gyro.py Orientation: steep pitch + twist must not leave a yaw offset.
    python tests/test_gyro.py"""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import gyro as G

def qaxis(axis, deg):
    a = math.radians(deg) / 2; s = math.sin(a); u = G._norm(axis)
    return [math.cos(a), u[0]*s, u[1]*s, u[2]*s]

def true_angles(q, fwd):
    f = G._qrot(q, fwd)
    return math.degrees(math.atan2(f[1], f[0])), math.degrees(math.asin(max(-1, min(1, f[2]))))

def run(up_body, fwd="-z", steps_per_s=100):
    fb = G._axis(fwd)
    qt = G._q_from_up(up_body)           # true orientation (body->world)
    o = G.Orientation(fwd); o.reset(up_body)
    h0, p0 = true_angles(qt, fb)
    yaw_true = 0.0
    def move(world_axis_fn, deg, secs=1.0):
        nonlocal qt, yaw_true
        n = int(secs * steps_per_s); dt = 1.0 / steps_per_s
        for _ in range(n):
            ax = world_axis_fn(qt)
            r = qaxis(ax, deg / n)
            h_before, _ = true_angles(qt, fb)
            qt = G._qmul(r, qt)
            h_after, pt = true_angles(qt, fb)
            if abs(pt) < 85: yaw_true += -G._wrap(h_after - h_before)
            # body angular rate: world rotation axis expressed in the body frame
            wb = G._qrot_inv(qt, [c * math.radians(deg / n) / dt for c in G._norm(ax)])
            o.update(wb, G._qrot_inv(qt, [0, 0, 1]), dt)
    up = lambda q: [0, 0, 1]
    right_axis = lambda q: G._norm(G._cross(G._qrot(q, fb), [0, 0, 1]))   # pitch-up axis
    fwd_axis = lambda q: G._qrot(q, fb)
    report = []
    def check(label, *_):
        h, p = true_angles(qt, fb)
        exp_yaw = None if abs(p) > 85 else -G._wrap(h - h0)
        report.append((label, o.yaw, exp_yaw, o.pitch, p - p0))
    move(up, -30); check("right 30", 30, 0)
    move(right_axis, 88); check("up 88")
    move(fwd_axis, 40); check("twist 40 while vertical")
    move(right_axis, -88); check("back down")
    move(fwd_axis, -40); check("untwist")      # about forward, now horizontal: a roll
    move(right_axis, -88); check("down 88")
    move(right_axis, 88); check("back up")
    move(up, 30); check("left 30 (to start)")
    return report

def over_the_top(up_body, fwd="-z"):
    """Point up past vertical (120 deg) and back: yaw must not jump by 180, and rezero is instant."""
    fb = G._axis(fwd); qt = G._q_from_up(up_body); o = G.Orientation(fwd); o.reset(up_body)
    def move(axis_fn, deg, secs=1.0, n=100):
        nonlocal qt
        dt = secs / n
        for _ in range(n):
            ax = axis_fn(qt); r = qaxis(ax, deg / n); qt = G._qmul(r, qt)
            wb = G._qrot_inv(qt, [c * math.radians(deg / n) / dt for c in G._norm(ax)])
            o.update(wb, G._qrot_inv(qt, [0, 0, 1]), dt)
    up = lambda q: [0, 0, 1]
    move(up, -20); y_before = o.yaw
    pitch_axis = G._norm(G._cross(G._qrot(qt, fb), [0, 0, 1]))     # fixed world axis for the whole swing
    move(lambda q: pitch_axis, 120, secs=2.0); y_top = o.yaw
    move(lambda q: pitch_axis, -120, secs=2.0); y_back = o.yaw
    o.rezero(); z = (o.yaw, o.pitch)
    move(up, -20); y_after = o.yaw
    res = [("yaw before swing", y_before, 20.0), ("over the top (120 up)", y_top, 20.0),
           ("back down", y_back, 20.0), ("rezero -> yaw", z[0], 0.0), ("rezero -> pitch", z[1], 0.0),
           ("right 20 after rezero", y_after, 20.0)]
    return res

def fast_swing(gate, up_body=(0, 1, 0), fwd="-z"):
    """Right 30, then a fast swing down to -85 and back (0.5 s each way) while the hand's own
    acceleration (up to 0.4 g, sideways) is added to the accelerometer. Returns the yaw error."""
    old = G.ACC_GATE
    G.ACC_GATE = gate
    try:
        fb = G._axis(fwd); qt = G._q_from_up(list(up_body)); o = G.Orientation(fwd); o.reset(list(up_body))
        def move(axis_fn, deg, secs, n, lin=0.0):
            nonlocal qt
            dt = secs / n
            for k in range(n):
                ax = axis_fn(qt); qt = G._qmul(qaxis(ax, deg / n), qt)
                wb = G._qrot_inv(qt, [c * math.radians(deg / n) / dt for c in G._norm(ax)])
                a_world = [lin * math.sin(math.pi * k / n), 0.0, 1.0]     # sideways push + gravity
                o.update(wb, G._qrot_inv(qt, a_world), dt, 1.0)
        move(lambda q: [0, 0, 1], -30, 1.0, 100)
        axis = G._norm(G._cross(G._qrot(qt, fb), [0, 0, 1]))
        move(lambda q: axis, -85, 0.5, 50, lin=0.4)
        move(lambda q: axis, 85, 0.5, 50, lin=-0.4)
        move(lambda q: [0, 0, 1], 0, 1.0, 100)       # settle
        return o.yaw - 30.0
    finally:
        G.ACC_GATE = old

ok = True
for up_body in ([0, 1, 0], [0, 0.5, 0.866], [-1, 0, 0]):
    print("== device 'up' axis in body frame:", up_body)
    for label, y, ey, p, ep in run(up_body):
        bad = (ey is not None and abs(y - ey) > 1.5) or abs(p - ep) > 1.5
        ok &= not bad
        print("  %-26s yaw %7.1f (true %s)  pitch %6.1f (true %6.1f)  %s" % (
            label, y, "%.1f" % ey if ey is not None else "  -  ", p, ep, "NG" if bad else "ok"))
for up_body in ([0, 1, 0], [-1, 0, 0]):
    print("== over the top, up axis", up_body)
    for label, v, exp in over_the_top(up_body):
        bad = abs(v - exp) > 1.5
        ok &= not bad
        print("  %-26s %7.1f (expect %6.1f)  %s" % (label, v, exp, "NG" if bad else "ok"))
def mag_recovery(up_body=(0, 1, 0), fwd="-z"):
    """Turn right 30 while the gyro only catches 70% of it (missed samples); then hold still with the
    magnetometer at 10 Hz. Yaw must come back to the true 30."""
    fb = G._axis(fwd); qt = G._q_from_up(list(up_body)); o = G.Orientation(fwd); o.reset(list(up_body))
    field_w = [math.cos(math.radians(49)), 0.0, -math.sin(math.radians(49))]   # Japan: dip ~49 deg
    def mag_step(dt):
        o.mag_update(G._qrot_inv(qt, field_w), dt, 0.0, 1.0)
    for _ in range(10): mag_step(0.1)                         # reference while still
    n = 100; dt = 0.01
    for k in range(n):                                         # true turn 30 deg in 1 s
        r = qaxis([0, 0, 1], -30.0 / n); qt = G._qmul(r, qt)
        wb = G._qrot_inv(qt, [0, 0, math.radians(-30.0) / (n * dt) * 0.7])   # gyro sees only 70%
        o.update(wb, G._qrot_inv(qt, [0, 0, 1]), dt, 1.0)
    after_turn = o.yaw
    hist = []
    for k in range(80):                                        # 8 s still, magnetometer at 10 Hz
        for _ in range(10): o.update([0, 0, 0], G._qrot_inv(qt, [0, 0, 1]), 0.01, 1.0)
        mag_step(0.1)
        hist.append(o.yaw)
    return after_turn, hist

def mag_disturbed(up_body=(0, 1, 0), fwd="-z"):
    """Still, then a steel structure nearby: field 30% stronger and turned 25 deg. Yaw must not move."""
    qt = G._q_from_up(list(up_body)); o = G.Orientation(fwd); o.reset(list(up_body))
    dip = math.radians(49)
    good = [math.cos(dip), 0.0, -math.sin(dip)]
    bad = [1.3 * math.cos(dip) * math.cos(math.radians(25)), 1.3 * math.cos(dip) * math.sin(math.radians(25)),
           -1.3 * math.sin(dip)]
    for _ in range(10): o.mag_update(G._qrot_inv(qt, good), 0.1, 0.0)
    for _ in range(80):
        for _ in range(10): o.update([0, 0, 0], G._qrot_inv(qt, [0, 0, 1]), 0.01, 1.0)
        o.mag_update(G._qrot_inv(qt, bad), 0.1, 0.0)
    return o.yaw

e_off = fast_swing(gate=1e9)
e_on = fast_swing(gate=G.ACC_GATE)
print("== fast swing to -85 and back with 0.4 g hand acceleration")
print("  yaw error without accel gating %6.1f deg" % e_off)
print("  yaw error with accel gating    %6.1f deg  %s" % (e_on, "ok" if abs(e_on) <= 2.0 else "NG"))
ok &= abs(e_on) <= 2.0
a, h = mag_recovery()
print("== missed 30% of a 30 deg turn, then still with the magnetometer")
print("  yaw right after the turn %5.1f (true 30)   after 2 s %5.1f   4 s %5.1f   8 s %5.1f  %s" % (
    a, h[19], h[39], h[79], "ok" if abs(h[79] - 30) < 1.0 and abs(a - 21) < 1.5 else "NG"))
ok &= abs(h[79] - 30) < 1.0
d = mag_disturbed()
print("== disturbed field (steel nearby: +30%, turned 25 deg) while still")
print("  yaw after 8 s %5.1f (expect 0, correction suspended)  %s" % (d, "ok" if abs(d) < 0.5 else "NG"))
ok &= abs(d) < 0.5
print("RESULT", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
