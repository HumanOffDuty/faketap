"""Relative yaw/pitch of the CardputerZero from its BMI270 (Linux IIO, sysfs, no root).

The full 3-D orientation is tracked as a quaternion (gyro integration, with the accelerometer
pulling "up" back into place - a Mahony-style filter without magnetometer). From it:

    yaw   = heading of the device's FORWARD axis in the horizontal plane, relative to the reset
            (deg, + = turned right, unwrapped so it can exceed 180)
    pitch = elevation of FORWARD above the horizon, relative to the reset (deg, + = up)

Because yaw comes from the orientation (not from summing rotation rates about gravity), pointing
the device straight up/down, twisting it, and coming back does not leave a yaw offset.
Near +-90 deg pitch the heading is undefined; it is held there and picked up again on the way back.

    python3 app/gyro.py            # print yaw/pitch at 5 Hz (for axis checks)
"""
import json
import math
import os
import struct
import threading
import time

def _iio_by_name(name, fallback):
    """The iio:deviceN numbers change between boots (bmi270 was device0, later device1), so the
    sensors are found by their driver name."""
    base = "/sys/bus/iio/devices/"
    try:
        for d in sorted(os.listdir(base)):
            try:
                with open(base + d + "/name") as f:
                    if f.read().strip() == name:
                        return base + d + "/"
            except OSError:
                continue
    except OSError:
        pass
    return base + fallback + "/"


IIO = _iio_by_name("bmi270", "iio:device0")      # gyro + accelerometer
MAG = _iio_by_name("bmm150", "iio:device2")      # magnetometer (behind the BMI270), ~10 Hz
# Body axis the user points at the scene, in IMU coordinates (checked on the device 2026-11-20).
FORWARD = os.environ.get("FAKETAP_GYRO_FORWARD", "-z")
YAW_SIGN = float(os.environ.get("FAKETAP_GYRO_YAW_SIGN", "1"))
RATE_HZ = 200.0           # gyro reads per second (the BMI270 output rate); accel every ACC_EVERY-th
ACC_EVERY = 4
MAG_EVERY = 20            # -> 10 Hz, the magnetometer's own output rate
KP = 0.5                  # accelerometer correction gain (rad/s per unit tilt error)
ACC_GATE = 0.10           # skip the accelerometer while |a| is off 1 g by more than this (hand swinging)
STILL_DPS = 1.5           # bias is only re-measured if the device is this still
MAX_BIAS_DPS = 3.0        # a larger "bias" means the device was moving, not a sensor offset
HAND_DPS = 5.0            # handheld: tremor spread allowed for the slow bias update ...
HAND_MEAN_DPS = 0.4       # ... when the 1 s mean rate is this small (no deliberate turning)
RAW_LOG = os.environ.get("FAKETAP_IMU_LOG")    # path: record raw samples for offline replay
RAW_LOG_MAX = 20 << 20
MAG_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "state", "mag.json")
MAG_TAU = 2.0             # s: time constant for pulling the gyro heading back to the magnetic one
MAG_MAX_DPS = 60.0        # no magnetic correction while turning faster than this
MAG_FIELD_TOL = 0.15      # ... or while |B| is off this session's field by more than this (metal nearby)
MAG_DIP_TOL = 10.0        # ... or while the field's dip is off this session's by more than this (deg)
BIAS_FILE = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "state", "gyro.json")
VERTICAL = math.sin(math.radians(80))   # beyond +-80 deg pitch the heading is held (and re-synced on exit)
TAPER_FROM = 68.0         # deg: between here and 80 deg, heading changes count less and less


def _axis(name):
    s = -1.0 if name.startswith("-") else 1.0
    v = [0.0, 0.0, 0.0]
    v["xyz".index(name[-1])] = s
    return v


def _norm(v):
    n = math.sqrt(sum(c * c for c in v)) or 1.0
    return [c / n for c in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return [aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw]


def _qrot(q, v):
    """Rotate body vector v into the world frame (q: body -> world)."""
    p = _qmul(_qmul(q, [0.0] + list(v)), [q[0], -q[1], -q[2], -q[3]])
    return p[1:]


def _qrot_inv(q, v):
    """Rotate world vector v into the body frame."""
    p = _qmul(_qmul([q[0], -q[1], -q[2], -q[3]], [0.0] + list(v)), q)
    return p[1:]


def _q_from_up(up_body):
    """Quaternion (body -> world) that maps the measured body "up" onto world +Z."""
    u = _norm(up_body)
    z = [0.0, 0.0, 1.0]
    c = sum(u[i] * z[i] for i in range(3))
    if c < -0.999999:
        return [0.0, 1.0, 0.0, 0.0]          # upside down: 180 deg about X
    ax = _cross(u, z)
    q = [1.0 + c, ax[0], ax[1], ax[2]]
    n = math.sqrt(sum(x * x for x in q))
    return [x / n for x in q]


def _solve(a, b):
    """Small dense linear system a x = b (Gaussian elimination with pivoting)."""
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
    """Least-squares sphere through 3-D points -> (centre, radius, rms residual)."""
    ata = [[0.0] * 4 for _ in range(4)]
    atb = [0.0] * 4
    for p in pts:
        row = (2 * p[0], 2 * p[1], 2 * p[2], 1.0)
        y = p[0] * p[0] + p[1] * p[1] + p[2] * p[2]
        for i in range(4):
            atb[i] += row[i] * y
            for j in range(4):
                ata[i][j] += row[i] * row[j]
    cx, cy, cz, k = _solve(ata, atb)
    r = math.sqrt(max(0.0, k + cx * cx + cy * cy + cz * cz))
    res = math.sqrt(sum((math.sqrt((p[0] - cx) ** 2 + (p[1] - cy) ** 2 + (p[2] - cz) ** 2) - r) ** 2
                        for p in pts) / len(pts))
    return [cx, cy, cz], r, res


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Orientation:
    """The filter itself, independent of the sensor (unit-testable)."""

    def __init__(self, forward=FORWARD):
        self.fwd = _axis(forward)
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.yaw = 0.0
        self.pitch = 0.0
        self._heading = 0.0
        self._pitch0 = 0.0
        self._resync = False
        self._w_prev = None
        self._psi_ref = None
        self._field_ref = self._dip_ref = None

    def reset(self, up_body):
        self.q = _q_from_up(up_body)
        h, p = self._heading_pitch()
        self._heading = h if h is not None else 0.0
        self._resync = h is None
        self._pitch0 = p
        self.yaw = 0.0
        self.pitch = 0.0

    def mag_update(self, b_body, dt, w_mag, field=None):
        # field (from the calibration file) is only a fallback: the strength and dip that count as
        # "undisturbed" are taken where this session starts, since both change from place to place
        """Magnetometer heading aid. b_body: calibrated field in the IMU body frame; dt: time since
        the previous magnetometer sample; w_mag: current rotation rate (rad/s).
        The first good sample fixes the field's heading in the world frame; afterwards any change of
        it means the gyro-integrated heading has drifted (e.g. samples missed in a fast swing), and
        the world frame is turned back toward it with time constant MAG_TAU."""
        n = math.sqrt(sum(c * c for c in b_body))
        if n == 0 or math.degrees(w_mag) > MAG_MAX_DPS:
            return None
        bw = _qrot(self.q, b_body)
        dip = math.degrees(math.atan2(-bw[2], math.hypot(bw[0], bw[1])))
        if self._psi_ref is None:
            # session reference: heading, strength and dip of the local field (device held still)
            if math.hypot(bw[0], bw[1]) < 0.2 * n:
                return None
            self._psi_ref = math.atan2(bw[1], bw[0])
            self._field_ref, self._dip_ref = n, dip
            return 0.0
        if abs(n / self._field_ref - 1.0) > MAG_FIELD_TOL or abs(dip - self._dip_ref) > MAG_DIP_TOL:
            return None                                       # disturbed (steel, magnets nearby)
        if math.hypot(bw[0], bw[1]) < 0.2 * n:              # field nearly vertical: no heading
            return None
        psi = math.atan2(bw[1], bw[0])
        err = math.atan2(math.sin(psi - self._psi_ref), math.cos(psi - self._psi_ref))
        d = err * min(1.0, dt / MAG_TAU)
        # rotate the world frame about +Z by -d: q <- qz(-d) * q
        qz = [math.cos(-d / 2), 0.0, 0.0, math.sin(-d / 2)]
        self.q = _qmul(qz, self.q)
        return math.degrees(err)

    def rezero(self):
        """Make the current pose yaw = pitch = 0 (instant; keeps the tracked orientation)."""
        h, p = self._heading_pitch()
        if h is not None:
            self._heading = h
        self._resync = h is None
        self._pitch0 = p
        self.yaw = 0.0
        self.pitch = 0.0

    def _heading_pitch(self):
        f = _qrot(self.q, self.fwd)
        s = max(-1.0, min(1.0, f[2]))
        pitch = math.degrees(math.asin(s))
        if abs(s) > VERTICAL:
            return None, pitch
        return math.degrees(math.atan2(f[1], f[0])), pitch

    def update(self, w, acc, dt, g=None):
        """w: body angular rate (rad/s, bias removed); acc: accelerometer vector (points "up" at
        rest); g: its magnitude at rest in the same units (None = trust every sample)."""
        # accelerometer correction: rotate so that the predicted "up" moves toward the measured one,
        # but only while the accelerometer sees ~1 g - during a fast swing it also sees the hand's
        # acceleration, and correcting toward that tilts the estimate (which shows up as yaw error
        # once the device has been pointed steeply up/down).
        # trapezoidal integration: the rate over the step is the mean of its two end samples, which
        # halves the error when samples are far apart relative to how fast the rate changes
        w_now = list(w)
        if self._w_prev is not None:
            w = [(self._w_prev[i] + w_now[i]) * 0.5 for i in range(3)]
        self._w_prev = w_now
        wc = list(w)
        mag = math.sqrt(sum(c * c for c in acc)) if acc is not None else 0.0
        if mag > 0 and (g is None or abs(mag / g - 1.0) < ACC_GATE):
            pred = _qrot_inv(self.q, [0.0, 0.0, 1.0])
            e = _cross([c / mag for c in acc], pred)
            wc = [w[i] + KP * e[i] for i in range(3)]
        dq = _qmul(self.q, [0.0, wc[0], wc[1], wc[2]])
        q = [self.q[i] + 0.5 * dq[i] * dt for i in range(4)]
        n = math.sqrt(sum(x * x for x in q))
        self.q = [x / n for x in q]
        h, p = self._heading_pitch()
        if h is None:
            # pointing (nearly) straight up/down: the heading is undefined here -> hold yaw
            self._resync = True
        else:
            # Yaw always follows the true heading of FORWARD (no changes are thrown away, so it
            # cannot drift away from the orientation). Leaving the vertical zone, the net heading
            # change across it is applied, except for going over the top (device now facing
            # backwards, heading flipped by ~180): that flip is not a turn, so it is taken out.
            d = _wrap(h - self._heading)
            if self._resync:
                self._resync = False
                if abs(d) > 120.0:
                    d = _wrap(d - 180.0)
            self.yaw += YAW_SIGN * -d          # CCW heading grows to the left; + = right, unwrapped
            self._heading = h
        self.pitch = p - self._pitch0
        return self.yaw, self.pitch


class Gyro:
    def __init__(self, log=lambda *a: None):
        self.log = log
        self.ok = False
        self.ori = Orientation()
        self._bias = [0.0, 0.0, 0.0]
        self._have_bias = False
        self._still = []          # raw gyro samples while the device looks still (bias refinement)
        self._stop = False
        self._lock = threading.Lock()
        self._angles = (0.0, 0.0)
        self._g_raw = None
        self.rate = 0.0
        self._mcal = None
        self._mbuf = []
        try:
            with open(MAG_FILE) as f:
                c = json.load(f)
            self._mcal = (c["offset"], c["map"], c.get("field"))
        except (OSError, ValueError, KeyError):
            pass
        try:
            self._gf = [open(IIO + "in_anglvel_%s_raw" % a) for a in "xyz"]
            self._af = [open(IIO + "in_accel_%s_raw" % a) for a in "xyz"]
            try:
                self._mf = [open(MAG + "in_magn_%s_raw" % a) for a in "xyz"]
                self._ms = float(open(MAG + "in_magn_scale").read())
            except (OSError, ValueError):
                self._mf, self._ms = None, 0.0
            self._gs = float(open(IIO + "in_anglvel_scale").read())      # rad/s per LSB
            self._as = float(open(IIO + "in_accel_scale").read())        # m/s^2 per LSB
            self.ok = True
        except (OSError, ValueError) as e:
            log("gyro: IMU not available:", e)

    @staticmethod
    def _read(files):
        out = []
        for f in files:
            f.seek(0)
            out.append(int(f.read()))
        return out

    def start(self):
        if self.ok:
            threading.Thread(target=self._run, name="gyro", daemon=True).start()
        return self

    def stop(self):
        self._stop = True

    def reset(self):
        """Zero yaw and pitch at the current pose. Instant: after this returns, angles() is (0, 0)."""
        with self._lock:
            self.ori.rezero()
            self._angles = (0.0, 0.0)

    def angles(self):
        with self._lock:
            return self._angles

    def _load_bias(self):
        try:
            with open(BIAS_FILE) as f:
                b = json.load(f)["bias_raw"]
            if len(b) == 3 and self._plausible(b):
                self._bias = [float(x) for x in b]
                self._have_bias = True
                return True
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return False

    def _save_bias(self):
        try:
            os.makedirs(os.path.dirname(BIAS_FILE), exist_ok=True)
            with open(BIAS_FILE, "w") as f:
                json.dump({"bias_raw": self._bias, "bias_dps": [math.degrees(b * self._gs) for b in self._bias]}, f)
        except OSError:
            pass

    def _calibrate(self, secs=0.6):
        n, gs, acc = 0, [0.0] * 3, [0.0] * 3
        samples = []
        end = time.monotonic() + secs
        while time.monotonic() < end:
            g = self._read(self._gf)
            a = self._read(self._af)
            samples.append(g)
            for i in range(3):
                gs[i] += g[i]
                acc[i] += a[i]
            n += 1
            time.sleep(0.004)
        mean = [x / n for x in gs]
        spread = math.degrees(max(abs(s[i] - mean[i]) for s in samples for i in range(3)) * self._gs)
        loaded = self._load_bias()
        still = spread < STILL_DPS * 4 and self._plausible(mean)
        if still and loaded and max(abs(math.degrees((mean[i] - self._bias[i]) * self._gs)) for i in range(3)) > 0.3:
            # held in the hand and turning slowly (seen: -0.71 deg/s taken as bias -> 35 deg in a
            # minute). The BMI270's offset barely changes, so the saved value is the safer bet.
            still = False
        if still:
            self._bias = mean
            self._have_bias = True
            if spread < STILL_DPS:          # only a device resting on something is worth saving
                self._save_bias()
        # an accelerometer at rest reads +g along "up"
        up = [x / n for x in acc]
        self.ori.reset(up)
        # 1 g in raw accelerometer counts (from the scale if the start was not still)
        self._g_raw = math.sqrt(sum(c * c for c in up)) if still else 9.80665 / self._as
        with self._lock:
            self._angles = (0.0, 0.0)
        self.log("gyro: start (bias %s deg/s, still=%s, saved bias loaded=%s, magnetometer aid=%s)" % (
            [round(math.degrees(b * self._gs), 3) for b in self._bias], still, loaded, self._mcal is not None))

    def _hard_iron_track(self, v):
        """Keep the hard-iron offset up to date from ordinary use: collect field samples, and once
        they cover enough orientations, fit a sphere and move the offset part of the way to it."""
        buf = self._mbuf
        buf.append(v)
        if len(buf) < 300:                                   # ~30 s of magnetometer samples
            return
        self._mbuf = buf[150:]
        span = [max(p[i] for p in buf) - min(p[i] for p in buf) for i in range(3)]
        off, m, field = self._mcal
        ref = field or 0.5
        if min(span) < 1.2 * ref:                            # not enough orientations covered
            return
        try:
            c, r, res = sphere_fit(buf)
        except ValueError:
            return
        if res > 0.08 * r or abs(r / ref - 1.0) > 0.3:       # poor fit or implausible field
            return
        self._mcal = ([off[i] + 0.3 * (c[i] - off[i]) for i in range(3)], m, field)
        self.log("gyro: hard-iron offset refined to %s (fit r=%.3f rms=%.3f)" % (
            [round(x, 3) for x in self._mcal[0]], r, res))

    def _plausible(self, raw_mean):
        """A BMI270 at rest reads ~0.1 deg/s; anything near MAX_BIAS_DPS means it was moving."""
        return all(abs(math.degrees(m * self._gs)) < MAX_BIAS_DPS for m in raw_mean)

    def _refine_bias(self, raw, w):
        """Stillness is judged from the raw samples' own spread (not from w, which depends on the
        bias being right), so a wrong bias still gets corrected the first time the device rests.
        After ~1 s of rest the bias moves toward the mean (fully, the first time)."""
        self._still.append(raw)
        n = int(RATE_HZ)
        if len(self._still) < n:
            return
        win = self._still[-n:]
        self._still = []
        m = [sum(r[i] for r in win) / n for i in range(3)]
        spread = math.degrees(max(abs(r[i] - m[i]) for r in win for i in range(3)) * self._gs)
        if spread < STILL_DPS and self._plausible(m):            # resting on something
            k = 0.2 if self._have_bias else 1.0
            self._bias = [(1 - k) * self._bias[i] + k * m[i] for i in range(3)]
            self._have_bias = True
            self._save_bias()
        elif (spread < HAND_DPS and self._plausible(m) and
              all(abs(math.degrees((m[i] - self._bias[i]) * self._gs)) < HAND_MEAN_DPS for i in range(3))):
            # held in the hand, not being turned: tremor averages out, so creep toward the mean
            k = 0.05 if self._have_bias else 0.3
            self._bias = [(1 - k) * self._bias[i] + k * m[i] for i in range(3)]

    def _run(self, publish=None, poll_cmd=None):
        """Sampling loop. publish(epoch, yaw, pitch, rate_hz) is called ~50 Hz when given;
        poll_cmd() returns True when a re-zero was requested (child-process mode)."""
        epoch = 0
        n_samples, rate_t, rate = 0, time.monotonic(), 0.0
        last_pub = 0.0
        acc = None
        mag = [0, 0, 0]
        last_mag = time.monotonic()
        k = 0
        raw = None
        if RAW_LOG:
            try:
                raw = open(RAW_LOG, "wb")
                # header: gyro scale (rad/s/LSB), accel scale (m/s^2/LSB); records: t, gx gy gz, ax ay az
                # IMU2 header: gyro scale (rad/s/LSB), accel scale (m/s^2/LSB), mag scale;
                # records "<f9hB": t, gyro xyz, accel xyz, mag xyz, flags (1 = accel fresh, 2 = mag fresh)
                raw.write(struct.pack("<4sddd", b"IMU2", self._gs, self._as, self._ms))
            except OSError as e:
                self.log("gyro: raw log disabled:", e)
                raw = None
        t_start = last_flush = time.monotonic()
        self._calibrate()
        last = time.monotonic()
        period = 1.0 / RATE_HZ
        next_t = last
        while not self._stop:
            if poll_cmd is not None and poll_cmd():
                with self._lock:
                    self.ori.rezero()
                    self._angles = (0.0, 0.0)
                epoch += 1
            try:
                g = self._read(self._gf)
                fresh = k % ACC_EVERY == 0
                if fresh:
                    acc = self._read(self._af)
                k += 1
            except (OSError, ValueError):
                time.sleep(0.05)
                continue
            a = acc
            mag_fresh = False
            if self._mf is not None and k % MAG_EVERY == 1:
                try:
                    mag = self._read(self._mf)
                    mag_fresh = True
                except (OSError, ValueError):
                    pass
            now = time.monotonic()
            n_samples += 1
            if now - rate_t >= 2.0:
                rate, n_samples, rate_t = n_samples / (now - rate_t), 0, now
            dt = min(0.05, now - last)
            last = now
            if raw is not None:
                try:
                    raw.write(struct.pack("<f9hB", now - t_start, *g, *a, *mag,
                                          (1 if fresh else 0) | (2 if mag_fresh else 0)))
                    if now - last_flush > 1.0:          # survive the process being killed
                        raw.flush()
                        last_flush = now
                    if raw.tell() > RAW_LOG_MAX:
                        raw.close()
                        raw = None
                except OSError:
                    raw = None
            w = [(g[i] - self._bias[i]) * self._gs for i in range(3)]
            self._refine_bias(g, w)
            if mag_fresh and self._mcal is not None:
                self._hard_iron_track([mag[i] * self._ms for i in range(3)])
                off, m, field = self._mcal
                v = [mag[i] * self._ms - off[i] for i in range(3)]
                b = [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]
                with self._lock:
                    self.ori.mag_update(b, now - last_mag, math.sqrt(sum(x * x for x in w)), field)
                last_mag = now
            with self._lock:          # reset() re-zeroes from another thread
                self._angles = self.ori.update(w, a if fresh else None, dt, self._g_raw)
            self.rate = rate
            if publish is not None and now - last_pub >= 0.02:
                last_pub = now
                publish(epoch, self._angles[0], self._angles[1], rate)
            # fixed-rate schedule: sleep to the next slot, or not at all when running late
            next_t += period
            wait = next_t - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            elif wait < -0.05:
                next_t = time.monotonic()           # fell far behind: don't try to catch up


class GyroProcess:
    """Same interface as Gyro, but the sampling runs in its own Python process.

    Inside FakeTap the datalink handles hundreds of UDP packets a second in Python, and sharing
    the interpreter with it cut the IMU loop to ~64 Hz with jitter - too slow for fast swings
    (600-800 deg/s were recorded), which left yaw errors of 20-30 deg. A child process samples
    at ~200 Hz regardless. It is started with a fresh interpreter (not fork: FakeTap is
    multi-threaded by then) and talks over pipes:
        child -> parent:  "A <epoch> <yaw> <pitch> <rate>"  (~50 Hz)  |  "L <log text>"
        parent -> child:  "z"  (re-zero; bumps the epoch so stale lines are ignored)
    """

    def __init__(self, log=lambda *a: None):
        self.log = log
        self.ok = os.path.exists(IIO + "in_anglvel_x_raw")
        self.rate = 0.0
        self._epoch = 0
        self._angles = (0.0, 0.0)
        self._proc = None
        self._lock = threading.Lock()

    def start(self):
        if not self.ok:
            self.log("gyro: IMU not available")
            return self
        import subprocess
        import sys
        self._proc = subprocess.Popen([sys.executable, os.path.abspath(__file__), "--serve"],
                                      stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=subprocess.DEVNULL, bufsize=0)
        threading.Thread(target=self._reader, name="gyro-rx", daemon=True).start()
        return self

    def _reader(self):
        f = self._proc.stdout
        for line in iter(f.readline, b""):
            parts = line.decode("ascii", "replace").split(None, 1)
            if not parts:
                continue
            if parts[0] == "L" and len(parts) > 1:
                self.log(parts[1].rstrip())
            elif parts[0] == "A" and len(parts) > 1:
                try:
                    ep, y, p, r = parts[1].split()
                    ep, y, p, r = int(ep), float(y), float(p), float(r)
                except ValueError:
                    continue
                with self._lock:
                    self.rate = r
                    if ep == self._epoch:
                        self._angles = (y, p)
        self.log("gyro: sampler process ended")

    def angles(self):
        with self._lock:
            return self._angles

    def reset(self):
        with self._lock:
            self._epoch += 1
            self._angles = (0.0, 0.0)
        try:
            self._proc.stdin.write(b"z\n")
        except (OSError, AttributeError):
            pass

    def stop(self):
        p, self._proc = self._proc, None
        if p:
            try:
                p.terminate()
                p.wait(2)
            except Exception:
                pass


def _serve():
    """Child-process side of GyroProcess."""
    import select
    import sys
    out = sys.stdout

    def log(*a):
        out.write("L " + " ".join(str(x) for x in a) + "\n")
        out.flush()

    def publish(epoch, yaw, pitch, rate):
        try:
            out.write("A %d %.2f %.2f %.0f\n" % (epoch, yaw, pitch, rate))
            out.flush()
        except (BrokenPipeError, OSError):
            os._exit(0)                       # parent went away

    stdin = sys.stdin.buffer

    def poll_cmd():
        r, _, _ = select.select([stdin], [], [], 0)
        if not r:
            return False
        data = os.read(stdin.fileno(), 64)
        if not data:
            os._exit(0)                       # parent closed the pipe
        return b"z" in data

    gy = Gyro(log=log)
    if not gy.ok:
        return
    gy._run(publish=publish, poll_cmd=poll_cmd)


if __name__ == "__main__" and "--serve" in os.sys.argv:
    _serve()
elif __name__ == "__main__":
    gy = GyroProcess(log=print).start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < float(os.environ.get("SECS", "40")):
        time.sleep(0.2)
        y, p = gy.angles()
        print("t=%5.1f yaw=%7.1f pitch=%7.1f" % (time.monotonic() - t0, y, p), flush=True)
