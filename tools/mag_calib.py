"""Magnetometer calibration for the CardputerZero (BMM150 behind the BMI270) from an IMU2 recording.

    python tools/mag_calib.py imu-last.bin [--end 25] [--out state/mag.json]

Needs a stretch where the device was turned slowly through many orientations (first ~20 s).
1. hard iron: least-squares sphere fit of the raw magnetometer samples (centre = offset)
2. axis mapping: the BMM150 axes are not guaranteed to match the BMI270's. For each of the 48
   signed axis permutations, rotate the calibrated field into the world frame with the gyro +
   accelerometer orientation; the right mapping keeps that world vector constant while the device
   turns, so pick the one with the smallest spread.
Writes {"offset": [...], "map": [[...],[...],[...]], "field": |B|, "spread_deg": ...}.
"""
import argparse
import itertools
import json
import math
import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import gyro as G  # noqa: E402


def load(path):
    d = open(path, "rb").read()
    if d[:4] != b"IMU2":
        raise SystemExit("needs an IMU2 recording (with magnetometer)")
    _, gs, as_, ms = struct.unpack_from("<4sddd", d, 0)
    rec = struct.calcsize("<f9hB")
    rows = [struct.unpack_from("<f9hB", d, off) for off in range(28, len(d) - rec + 1, rec)]
    return gs, as_, ms, rows


def solve(a, b):
    """Gaussian elimination for a small dense system a x = b."""
    n = len(b)
    m = [list(a[i]) + [b[i]] for i in range(n)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(m[r][c]))
        m[c], m[p] = m[p], m[c]
        if abs(m[c][c]) < 1e-12:
            raise ValueError("singular")
        for r in range(n):
            if r != c:
                f = m[r][c] / m[c][c]
                m[r] = [m[r][k] - f * m[c][k] for k in range(n + 1)]
    return [m[i][n] / m[i][i] for i in range(n)]


def sphere_fit(pts):
    """|p - c|^2 = r^2  ->  2 c.p + (r^2 - |c|^2) = |p|^2, linear in (c, k)."""
    ata = [[0.0] * 4 for _ in range(4)]
    atb = [0.0] * 4
    for p in pts:
        row = [2 * p[0], 2 * p[1], 2 * p[2], 1.0]
        y = p[0] ** 2 + p[1] ** 2 + p[2] ** 2
        for i in range(4):
            atb[i] += row[i] * y
            for j in range(4):
                ata[i][j] += row[i] * row[j]
    cx, cy, cz, k = solve(ata, atb)
    r = math.sqrt(max(0.0, k + cx * cx + cy * cy + cz * cz))
    return [cx, cy, cz], r


def mappings():
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1, -1), repeat=3):
            m = [[0, 0, 0] for _ in range(3)]
            for i in range(3):
                m[i][perm[i]] = signs[i]
            yield m


def apply(m, v):
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--end", type=float, default=1e9, help="use samples up to this time (s)")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    gs, as_, ms, rows = load(a.path)
    rows = [r for r in rows if r[0] <= a.end]
    mag = [(r[0], [r[7] * ms, r[8] * ms, r[9] * ms]) for r in rows if r[10] & 2]
    print("samples %d, magnetometer samples %d, %.1f s" % (len(rows), len(mag), rows[-1][0] - rows[0][0]))
    if len(mag) < 50:
        raise SystemExit("not enough magnetometer samples")
    centre, radius = sphere_fit([m for _, m in mag])
    spread = [max(m[i] for _, m in mag) - min(m[i] for _, m in mag) for i in range(3)]
    print("hard iron offset %s, field %.3f (range per axis %s)" % (
        [round(c, 3) for c in centre], radius, [round(x, 3) for x in spread]))
    if min(spread) < 0.5 or min(spread) < radius:
        print("WARNING: the device did not turn through enough orientations for a reliable fit")

    # orientation along the recording (gyro + accelerometer), sampled at each magnetometer time
    head = [r for r in rows if r[0] < rows[0][0] + 0.6]
    bias = [sum(r[1 + i] for r in head) / len(head) for i in range(3)]
    up0 = [sum(r[4 + i] for r in head) / len(head) for i in range(3)]
    o = G.Orientation()
    o.reset(up0)
    g_raw = 9.80665 / as_
    quats = {}
    last = rows[0][0]
    for r in rows:
        dt = min(0.05, r[0] - last)
        last = r[0]
        w = [(r[1 + i] - bias[i]) * gs for i in range(3)]
        o.update(w, r[4:7] if r[10] & 1 else None, dt, g_raw)
        if r[10] & 2:
            quats[r[0]] = list(o.q)

    best = None
    for m in mappings():
        world = []
        for t, v in mag:
            b = apply(m, [v[i] - centre[i] for i in range(3)])
            world.append(G._norm(G._qrot(quats[t], b)))
        mean = G._norm([sum(w[i] for w in world) / len(world) for i in range(3)])
        dev = [math.degrees(math.acos(max(-1.0, min(1.0, sum(w[i] * mean[i] for i in range(3)))))) for w in world]
        score = sorted(dev)[int(len(dev) * 0.9)]           # 90th percentile angle from the mean
        if best is None or score < best[0]:
            best = (score, m, mean)
    score, m, mean = best
    dip = math.degrees(math.asin(max(-1.0, min(1.0, mean[2]))))
    print("best axis mapping %s: world field direction spread %.1f deg (90th pct), dip %.0f deg" % (m, score, dip))
    out = {"offset": centre, "map": m, "field": radius, "spread_deg": score, "dip_deg": dip}
    if a.out:
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1)
        print("written", a.out)


if __name__ == "__main__":
    main()
