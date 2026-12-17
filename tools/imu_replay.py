"""Replay a raw IMU recording (logs/imu-last.bin, written when FAKETAP_IMU_LOG is set) through
app/gyro.py's Orientation filter on a PC, to see where a yaw/pitch error came from.

    python tools/imu_replay.py imu-last.bin [--every 0.5] [--rezero T ...] [--gate X] [--kp X]

Prints time, yaw, pitch, |a|/g and the gyro rate magnitude. --rezero T re-zeroes at time T
(use the reference times from frametap.log). Bias = mean of the first 0.6 s if the device was
still then, else the --bias values (deg/s) or zero.
"""
import argparse
import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import gyro as G  # noqa: E402


def load(path):
    """Returns gyro scale, accel scale, rows of (t, gx, gy, gz, ax, ay, az[, mx, my, mz, flags])."""
    d = open(path, "rb").read()
    magic = d[:4]
    if magic == b"IMU1":
        _, gs, as_ = struct.unpack_from("<4sdd", d, 0)
        fmt, off0 = "<f6h", 20
    elif magic == b"IMU2":
        _, gs, as_, _ms = struct.unpack_from("<4sddd", d, 0)
        fmt, off0 = "<f9hB", 28
    else:
        raise SystemExit("unknown file format")
    rec = struct.calcsize(fmt)
    rows = [struct.unpack_from(fmt, d, off) for off in range(off0, len(d) - rec + 1, rec)]
    return gs, as_, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--every", type=float, default=0.5)
    ap.add_argument("--rezero", type=float, nargs="*", default=[])
    ap.add_argument("--gate", type=float, default=None, help="override ACC_GATE (1e9 = off)")
    ap.add_argument("--kp", type=float, default=None)
    ap.add_argument("--bias", type=float, nargs=3, default=None, help="deg/s")
    ap.add_argument("--mag", default=None, help="magnetometer calibration json (enables the heading aid)")
    ap.add_argument("--mag-observe", action="store_true", help="with --mag: report the magnetic heading error only")
    ap.add_argument("--start", type=float, default=0.0)
    ap.add_argument("--end", type=float, default=1e9)
    a = ap.parse_args()
    if a.gate is not None:
        G.ACC_GATE = a.gate
    if a.kp is not None:
        G.KP = a.kp
    gs, as_, rows = load(a.path)
    mcal = None
    if a.mag:
        import json
        c = json.load(open(a.mag))
        ms = struct.unpack_from("<4sddd", open(a.path, "rb").read(28), 0)[3]
        mcal = (c["offset"], c["map"], c.get("field"), ms)
    last_mag = rows[0][0]
    merr = None
    head = [r for r in rows if r[0] < rows[0][0] + 0.6]
    mean = [sum(r[1 + i] for r in head) / len(head) for i in range(3)]
    spread = math.degrees(max(abs(r[1 + i] - mean[i]) for r in head for i in range(3)) * gs)
    if a.bias:
        bias = [math.radians(b) / gs for b in a.bias]
    elif spread < G.STILL_DPS * 4:
        bias = mean
    else:
        bias = [0.0, 0.0, 0.0]
    up = [sum(r[4 + i] for r in head) / len(head) for i in range(3)]
    g_raw = 9.80665 / as_
    o = G.Orientation()
    o.reset(up)
    print("samples %d  %.1f s  bias %s deg/s (start spread %.1f deg/s)" % (
        len(rows), rows[-1][0] - rows[0][0], [round(math.degrees(b * gs), 3) for b in bias], spread))
    rez = sorted(a.rezero)
    last_t, next_print = rows[0][0], 0.0
    for r in rows:
        t = r[0]
        dt = min(0.05, t - last_t)
        last_t = t
        while rez and t >= rez[0]:
            rez.pop(0)
            o.rezero()
            print("%7.2f  -- rezero" % t)
        w = [(r[1 + i] - bias[i]) * gs for i in range(3)]
        acc = r[4:7]
        fresh_acc = len(r) < 11 or r[10] & 1
        o.update(w, acc if fresh_acc else None, dt, g_raw)
        if mcal and len(r) > 10 and r[10] & 2:
            off, m, field, ms = mcal
            v = [r[7 + i] * ms - off[i] for i in range(3)]
            b = [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]
            if a.mag_observe:
                q_save, psi_save = list(o.q), o._psi_ref
                e = o.mag_update(b, t - last_mag, math.sqrt(sum(x * x for x in w)), field)
                o.q = q_save                                   # observe only: undo the correction
                if psi_save is None:
                    o._psi_ref = o._psi_ref
            else:
                e = o.mag_update(b, t - last_mag, math.sqrt(sum(x * x for x in w)), field)
            merr = e if e is not None else merr
            last_mag = t
        if a.start <= t <= a.end and t >= next_print:
            next_print = t + a.every
            am = math.sqrt(sum(c * c for c in acc)) / g_raw
            print("%7.2f  yaw %7.1f  pitch %6.1f   |a| %4.2f g  |w| %6.1f deg/s%s" % (
                t, o.yaw, o.pitch, am, math.degrees(math.sqrt(sum(x * x for x in w))),
                "   mag err %5.1f" % merr if merr is not None else ""))


if __name__ == "__main__":
    main()
