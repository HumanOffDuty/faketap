#!/usr/bin/env python3
"""FakeTap: an unofficial wireless remote for the DJI Osmo Pocket 4P on a CardputerZero.

Live preview on /dev/fb0, gimbal pan/tilt from the keyboard or by pointing the Cardputer (gyro),
record start/stop.
BLE (pairing + Wi-Fi wake) -> join the camera's SoftAP -> DUML datalink on UDP 9004.
HEVC 720p is decoded in software by an ffmpeg child process (the SoC has no HEVC hardware).

Keys:  F/X tilt up/down, Z/C pan left/right (also arrows, ; , . /)  (hold)
       Enter or Space                      record start / stop
       Backspace                           recenter gimbal (also re-zeroes the gyro)
       G                                   gyro control on/off (on by default)
       A                                   gyro absolute (holds the direction when the 4P turns,
                                           default) / relative to the 4P body
       L / M                               zoom x3 / x1
       P                                   wake the camera over Bluetooth (by hand)
       1 / 2 / 3                           stick speed slow / mid / fast
       H                                   key list on/off
       Esc or Q                            quit (returns to the home Wi-Fi)
"""
import collections
import fcntl
import math
import mmap
import os
import select
import signal
import struct
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import duml  # noqa: E402
import wifi  # noqa: E402
from datalink import Datalink, SOFTAP_HOST  # noqa: E402
from osmo_ble import OsmoBle, load_state, save_state  # noqa: E402
from gyro import GyroProcess  # noqa: E402

W, H = 320, 170
FRAME = W * H * 2
FB_DEV = os.environ.get("APPLAUNCH_LINUX_FBDEV_DEVICE", "/dev/fb0")
KBD_DEVS = (os.environ.get("APPLAUNCH_LINUX_KEYBOARD_DEVICE"), "/dev/input/cardputer-zero-internal",
            "/dev/input/event3")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
# HEVC frame threads. The stream is 1 slice/picture with no WPP or tiles, so frame threading is
# the only parallelism; 3 leaves a core for the datalink ACKs and the UI. Adds ~(n-1) frames of latency.
DECODE_THREADS = os.environ.get("FRAMETAP_DECODE_THREADS", "3")
# Landscape (1280x720) fills the screen: 320x180 cropped to 320x170, as before.
# Portrait (720x1280, a stowed/folded 4P) keeps its shape: 96x170 centred with black bars.
# Expressions are re-evaluated if the camera changes resolution mid-stream.
VIDEO_FILTER = ("scale=w='if(gt(iw,ih),%d,-2)':h='if(gt(iw,ih),-2,%d)':flags=fast_bilinear,"
                "crop='min(iw,%d)':'min(ih,%d)',pad=%d:%d:(ow-iw)/2:(oh-ih)/2" % (W, H, W, H, W, H))
MAX_BACKLOG = 20         # access units queued for the decoder before we resync on a new IDR
GUARD_UNIT = "frametap-wifi-guard"
LOG_PATH = os.path.join(os.path.dirname(HERE), "logs", "frametap.log")
DEBUG = bool(os.environ.get("FRAMETAP_DEBUG"))

# evdev key codes
K_ESC, K_ENTER, K_SPACE = 1, 28, 57
K_UP, K_LEFT, K_RIGHT, K_DOWN = 103, 105, 106, 108
K_SEMI, K_COMMA, K_DOT, K_SLASH = 39, 51, 52, 53
K_F, K_Z, K_X, K_C, K_Q, K_H, K_BKSP, K_G = 33, 44, 45, 46, 16, 35, 14, 34
K_1, K_2, K_3 = 2, 3, 4
K_L, K_M, K_P, K_A = 38, 50, 25, 30

HELP_LINES = (
    "Z / C   pan left / right",
    "F / X   tilt up / down   (also arrows ; , . /)",
    "1 2 3   key speed   G  gyro on/off",
    "A   gyro absolute / relative (to the 4P body)",
    "BS      recenter (re-zeroes the gyro)",
    "L / M   zoom x3 / x1",
    "Enter / Space   record start / stop",
    "P   wake the camera (if it did not wake)",
    "H   this help   Esc / Q  quit",
)
UP_KEYS, DOWN_KEYS = {K_UP, K_SEMI, K_F}, {K_DOWN, K_DOT, K_X}
LEFT_KEYS, RIGHT_KEYS = {K_LEFT, K_COMMA, K_Z}, {K_RIGHT, K_SLASH, K_C}
SPEEDS = {K_1: 0.3, K_2: 0.6, K_3: 1.0}

BLACK, WHITE, RED, GREEN, YELLOW, GREY = (0, 0, 0), (255, 255, 255), (255, 40, 40), (60, 220, 90), (255, 210, 60), (150, 150, 150)

_t0 = time.monotonic()
_logf = None


def rotate_logs(keep=5):
    """frametap.log -> .1 -> .2 ... (and the raw IMU log with it), so an occasional failure, such as
    the gimbal not waking, can still be read after the next launch."""
    paths = [LOG_PATH]
    imu = os.environ.get("FAKETAP_IMU_LOG")
    if imu:
        paths.append(imu)
    for p in paths:
        for i in range(keep - 1, 0, -1):
            src = p if i == 1 else "%s.%d" % (p, i - 1)
            try:
                os.replace(src, "%s.%d" % (p, i))
            except OSError:
                pass


def log(*a):
    global _logf
    line = "[%7.1f] %s" % (time.monotonic() - _t0, " ".join(str(x) for x in a))
    try:
        if _logf is None:
            os.makedirs(os.path.dirname(LOG_PATH), exist_ok=True)
            rotate_logs()
            _logf = open(LOG_PATH, "w", buffering=1)
            _logf.write("# started %s\n" % time.strftime("%Y-%m-%d %H:%M:%S"))
        _logf.write(line + "\n")
    except OSError:
        pass


# ---- screen ---------------------------------------------------------------------------------
class Screen:
    def __init__(self):
        self.fd = os.open(FB_DEV, os.O_RDWR)
        try:
            self.stride = int(open("/sys/class/graphics/fb0/stride").read())
        except (OSError, ValueError):
            self.stride = W * 2
        self.mm = mmap.mmap(self.fd, self.stride * H)

    def show(self, frame):
        if self.stride == W * 2:
            self.mm[:FRAME] = frame
        else:
            for y in range(H):
                self.mm[y * self.stride:y * self.stride + W * 2] = frame[y * W * 2:(y + 1) * W * 2]

    def close(self):
        try:
            self.mm.close()
            os.close(self.fd)
        except (OSError, ValueError):
            pass


class Text:
    """Tiny RGB565 text sprites rendered once with PIL and cached."""

    def __init__(self):
        from PIL import Image, ImageDraw, ImageFont
        self.Image, self.ImageDraw = Image, ImageDraw
        self.fonts = {}
        self.ImageFont = ImageFont
        self.cache = {}

    def font(self, size):
        f = self.fonts.get(size)
        if f is None:
            try:
                f = self.ImageFont.truetype(FONT, size)
            except OSError:
                f = self.ImageFont.load_default()
            self.fonts[size] = f
        return f

    def sprite(self, text, fg=WHITE, bg=BLACK, size=11, dot=None):
        key = (text, fg, bg, size, dot)
        s = self.cache.get(key)
        if s is not None:
            return s
        f = self.font(size)
        l, t, r, b = f.getbbox(text or " ")
        lead = (size + 2) if dot else 0
        w, h = (r - l) + 6 + lead, size + 5
        img = self.Image.new("RGB", (w, h), bg)
        d = self.ImageDraw.Draw(img)
        if dot:
            dd = size - 3
            y0 = (h - dd) // 2
            d.ellipse((3, y0, 3 + dd, y0 + dd), fill=dot)
        d.text((3 + lead - l, 1), text, font=f, fill=fg)
        px = img.tobytes()
        rows = []
        for y in range(h):
            row = bytearray(w * 2)
            o = y * w * 3
            for x in range(w):
                rr, gg, bb = px[o], px[o + 1], px[o + 2]
                o += 3
                v = ((rr & 0xF8) << 8) | ((gg & 0xFC) << 3) | (bb >> 3)
                row[x * 2] = v & 0xFF
                row[x * 2 + 1] = v >> 8
            rows.append(bytes(row))
        if len(self.cache) > 300:
            self.cache.clear()
        s = self.cache[key] = (w, h, rows)
        return s


def blit(frame, x, y, sprite):
    """x/y < 0 anchor from the right/bottom edge."""
    w, h, rows = sprite
    if x < 0:
        x = W + x - w
    if y < 0:
        y = H + y - h
    if x < 0 or x + w > W:
        return
    for i in range(h):
        yy = y + i
        if 0 <= yy < H:
            o = (yy * W + x) * 2
            frame[o:o + w * 2] = rows[i]


# ---- video decoder --------------------------------------------------------------------------
class Decoder:
    """Annex-B HEVC access units in -> 320x170 RGB565 frames out (ffmpeg child, software)."""

    def __init__(self, on_resync):
        self.on_resync = on_resync   # called when we fell behind and need a fresh IDR
        self.proc = None
        self.q = collections.deque()
        self.ev = threading.Event()
        self.wait_idr = True
        self.running = False
        self.resyncs = 0
        self.buf = bytearray(FRAME)
        self.pos = 0

    def start(self):
        self.stop()
        cmd = ["ffmpeg", "-v", "error", "-nostdin", "-probesize", "32", "-analyzeduration", "0",
               # No "-flags low_delay": libavcodec turns frame threading off when it is set,
               # which left the decoder on a single core (~16fps). See notes/DECODE.md.
               "-fflags", "nobuffer", "-threads", DECODE_THREADS, "-thread_type", "frame",
               "-skip_loop_filter", "all",
               "-f", "hevc", "-i", "pipe:0",
               "-vf", VIDEO_FILTER,
               "-pix_fmt", "rgb565le", "-fps_mode", "passthrough", "-flush_packets", "1",
               "-f", "rawvideo", "pipe:1"]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.DEVNULL, bufsize=0)
        try:
            fcntl.fcntl(self.proc.stdout.fileno(), 1031, 1 << 20)  # F_SETPIPE_SZ
        except OSError:
            pass
        os.set_blocking(self.proc.stdout.fileno(), False)
        self.q.clear()
        self.wait_idr = True
        self.pos = 0
        self.running = True
        threading.Thread(target=self._feeder, args=(self.proc,), name="dec-feed", daemon=True).start()

    def stop(self):
        self.running = False
        self.ev.set()
        p, self.proc = self.proc, None
        if p:
            try:
                p.kill()
                p.wait(2)
            except (OSError, subprocess.TimeoutExpired):
                pass
            for f in (p.stdin, p.stdout):
                try:
                    f.close()
                except OSError:
                    pass

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def resync(self):
        """Drop queued input and wait for the next IDR (new link / new stream)."""
        self.q.clear()
        self.wait_idr = True

    def feed(self, au):
        """Called on the datalink rx thread for every access unit."""
        if not self.running:
            return
        if self.wait_idr:
            if b"\x00\x00\x01\x40\x01" not in au[:48]:   # VPS marks the start of an IDR group
                return
            self.wait_idr = False
        elif len(self.q) > MAX_BACKLOG:
            # Decoder is behind: every picture is a reference P-frame, so the only way to
            # catch up is to drop the backlog and restart from a fresh IDR.
            self.q.clear()
            self.wait_idr = True
            self.resyncs += 1
            self.on_resync()
            return
        self.q.append(au)
        self.ev.set()

    def _feeder(self, proc):
        fd = proc.stdin
        while self.running and proc is self.proc:
            if not self.q:
                self.ev.clear()
                if not self.q:
                    self.ev.wait(0.5)
                continue
            try:
                fd.write(self.q.popleft())
            except (OSError, ValueError, IndexError):
                break

    def fileno(self):
        return self.proc.stdout.fileno() if self.proc else -1

    def read_frame(self):
        """Non-blocking. Returns the newest complete frame (bytearray, reused) or None."""
        if not self.proc:
            return None
        fd = self.proc.stdout.fileno()
        got = None
        mv = memoryview(self.buf)
        while True:
            try:
                n = os.readv(fd, [mv[self.pos:]])
            except BlockingIOError:
                break
            except OSError:
                break
            if n == 0:
                break
            self.pos += n
            if self.pos == FRAME:
                self.pos = 0
                got = self.buf     # keep looping: if another full frame is queued, show that one
                try:
                    avail = struct.unpack("i", fcntl.ioctl(fd, 0x541B, b"\0\0\0\0"))[0]  # FIONREAD
                except OSError:
                    avail = 0
                if avail < FRAME:
                    break
        return got


# ---- camera session -------------------------------------------------------------------------
class Session:
    """Owns BLE + Wi-Fi + datalink. Connects (and reconnects) on its own thread."""

    def __init__(self, decoder):
        self.dec = decoder
        self.dl = None
        self.ble = None
        self.status = "Starting"       # None while live
        self.error = None
        self.stop = False
        self.rec_state = 0             # 0 idle, 1 starting, 2 recording, 3 stopping
        self.rec_secs = 0
        self.battery = None
        self.yaw = self.pitch = None
        self.stowed = None             # screen folded / camera "off" (04/27 bit 0x80), log only
        self.portrait = None           # camera shooting 9:16 (cam_sensor_aspect_ratio)
        self.recenter_at = 0.0
        self.zoom_factor = 1
        self.att_at = 0.0
        self._seen = {}
        self.world_heading = self.world_elev = None
        self._body_prev = None
        self._heading_drift = 0.0
        self.gimbal_mode = None
        self._orig_gimbal_mode = None
        self._mode_sent = 0.0              # last gimbal attitude (04/05) - goes stale if the camera sleeps
        self.msg = (0.0, "")
        self._last_idr = 0.0
        self._ble_ok = False
        self._ble_busy = False
        self.thread = threading.Thread(target=self._run, name="session", daemon=True)

    def start(self):
        self.thread.start()

    def say(self, text, secs=2.0):
        self.msg = (time.monotonic() + secs, text)

    # -- frames from the camera (datalink rx thread)
    def _watch(self, key, value):
        """Log when a piece of camera state changes (to see what the 4P does before it stalls)."""
        if self._seen.get(key) != value:
            if key in self._seen or key in ("04/27", "cam_status"):
                log("cam: %s %s -> %s" % (key, self._seen.get(key, b"").hex(" ") or "-", value.hex(" ")))
            self._seen[key] = value

    def _on_frame(self, f):
        p = f.payload
        if f.cmd_set == 0x04 and f.cmd_id == 0x05 and len(p) == 50:
            self._watch("gimbal-mode", p[6:7])
        elif f.cmd_set == 0x04 and f.cmd_id == 0x27:
            self._watch("04/27", bytes(p))
        elif f.cmd_set == 0x02 and f.cmd_id == 0x80 and len(p) >= 4:
            self._watch("02/80[0:4]", bytes(p[:4]))
        elif f.cmd_set == 0x00 and f.cmd_id == 0x99 and len(p) >= 23 and p[0] == 2 and p[1] == 6:
            nl = p[13] | (p[14] << 8)
            if p[15:15 + nl] in (b"cam_status", b"cam_sensor_aspect_ratio"):
                vo = 15 + nl + 6
                if vo + 2 <= len(p):
                    vl = p[vo] | (p[vo + 1] << 8)
                    self._watch(p[15:15 + nl].decode(), bytes(p[vo + 2:vo + 2 + vl]))
        if f.cmd_set == 0x02 and f.cmd_id == 0x80 and len(p) >= 31:
            self.rec_state = p[0] >> 6
            self.rec_secs = p[29] | (p[30] << 8)
        elif f.cmd_set == 0x0D and f.cmd_id == 0x02 and len(p) >= 21:
            self.battery = p[20]
        elif f.cmd_set == 0x04 and f.cmd_id == 0x05 and len(p) == 50:
            self.yaw = struct.unpack_from("<h", p, 4)[0] / 10
            self.pitch = -struct.unpack_from("<h", p, 20)[0] / 10
            self.gimbal_mode = p[6] >> 6          # 0 Direction Lock, 1 FPV, 2 Follow (handbook)
            # @24: unit quaternion x, w, y, z mapping world -> camera (camera x forward, y up).
            # Camera forward in the world = q^-1 (1,0,0); heading in the horizontal x-z plane
            # (+ = right, same sense as the joint yaw), elevation (+ = up). Checked on the 4P.
            x, w, y, z = struct.unpack_from("<4f", p, 24)
            fx = 1 - 2 * (y * y + z * z)
            fy = 2 * (x * y - w * z)
            fz = 2 * (x * z + w * y)
            raw_heading = math.degrees(math.atan2(fz, fx))
            # The gimbal's own world heading drifts (no compass): ~0.12 deg/s measured with
            # everything still, so Direction Lock slowly turned the camera. While the 4P body is
            # still (mode byte bit 0x04), its heading in that world frame (= camera heading minus
            # joint yaw) cannot really change, so any change there is drift and is taken out.
            body = raw_heading - self.yaw
            if p[6] & 0x04 and self._body_prev is not None:
                self._heading_drift += (body - self._body_prev + 180.0) % 360.0 - 180.0
            self._body_prev = body
            self.world_heading = raw_heading - self._heading_drift
            self.world_elev = math.degrees(math.asin(max(-1.0, min(1.0, fy))))
            self.att_at = time.monotonic()
        elif f.cmd_set == 0x04 and f.cmd_id == 0x27 and len(p) >= 2:
            # Byte 1 bit 0x80: set while the 4P's screen is folded (powered "off"), clear when it is
            # open. The gimbal still answers the joystick with it set (probe 2026-11-20).
            self.stowed = bool(p[1] & 0x80)
        elif f.cmd_set == 0x00 and f.cmd_id == 0x99 and len(p) >= 23 and p[0] == 2 and p[1] == 6:
            nl = p[13] | (p[14] << 8)
            if p[15:15 + nl] == b"cam_sensor_aspect_ratio":
                vo = 15 + nl + 6
                if vo + 2 < len(p):
                    self.portrait = p[vo + 2] == 0x01   # 00 landscape / 01 portrait

    def request_idr(self):
        now = time.monotonic()
        dl = self.dl
        if dl and now - self._last_idr >= 2.0:
            self._last_idr = now
            dl.request_idr()

    # -- connection lifecycle
    def _ble_loop(self, ble):
        while not self.stop and ble is self.ble:
            try:
                ble.pump(0.5)
            except Exception as e:
                log("ble loop ended:", repr(e))
                break
        self._ble_ok = False

    def _hold_wake(self, ble, secs=10.0):
        """Keep a sleeping camera's BLE session up, answering its requests, until it wakes and
        drops the link (or `secs` pass). Runs alongside the Wi-Fi join."""
        t = time.monotonic()
        try:
            ble.request(duml.session_5310(), (0x53, 0x10), 2.0, retries=0)
            end = t + secs
            while not self.stop and time.monotonic() < end:
                ble.pump(0.5)
            log("ble-wake: held %.1fs" % (time.monotonic() - t))
        except OSError as e:
            log("ble-wake: camera dropped the link after %.1fs (%s)" % (time.monotonic() - t, e))
        finally:
            try:
                ble.close()
            except Exception:
                pass

    # -- Bluetooth: pairing, Wi-Fi credentials, waking a sleeping camera
    def _ble_once(self):
        """One BLE session. Awake camera: read the SoftAP credentials and keep the session (keepalive
        loop). Sleeping camera (pair 00 03): answer its requests until it wakes. Raises on failure."""
        self._close_ble()
        ble = OsmoBle(log=log)
        ble.trace = DEBUG       # log every BLE frame (FRAMETAP_DEBUG=1): tells why a wake sometimes fails
        try:
            ble.open(timeout=15.0, attempts=4)   # a sleeping 4P advertises slowly
            r = ble.pair(on_need_approval=lambda: setattr(self, "status", "Approve on the camera screen"))
            if r == "asleep":
                # The powered-off 4P asks us 00/2B [04 00]; answering it (OsmoBle does) wakes the
                # camera and its gimbal (2026-11-20).
                log("camera asleep (pair 00 03) - waking it over BLE")
                self._hold_wake(ble)
                return "woke"
            ssid, pw = ble.wifi_creds()
            save_state(ssid=ssid, password=pw)
            self.ble = ble
            self._ble_ok = True
            threading.Thread(target=self._ble_loop, args=(ble,), name="ble", daemon=True).start()
            return "paired"
        except Exception:
            if ble is not self.ble:
                try:
                    ble.close()
                except Exception:
                    pass
            raise

    def _ble_worker(self, attempts=4):
        """Runs alongside the Wi-Fi join: retries BLE until the camera is paired or its gimbal is
        reporting (a sleeping 4P sometimes drops the first connection right after it is made)."""
        try:
            for n in range(1, attempts + 1):
                if self.stop:
                    return
                if time.monotonic() - self.att_at < 2.0:
                    # the gimbal is reporting: the camera is awake already (pairing then answers
                    # 00 06 while our datalink is up), nothing left for Bluetooth to do
                    log("ble: camera awake (gimbal reporting) - done")
                    return
                try:
                    r = self._ble_once()
                    log("ble: attempt %d -> %s" % (n, r))
                    if r == "paired":
                        return
                    # woke: give the gimbal a moment to start reporting before deciding
                    for _ in range(30):
                        if self.stop or self.yaw is not None:
                            return
                        time.sleep(0.1)
                    log("ble: gimbal still silent after the wake - trying again")
                except Exception as e:
                    log("ble: attempt %d failed: %r" % (n, e))
                    time.sleep(1.5)
            log("ble: giving up after %d attempts" % attempts)
        finally:
            self._ble_busy = False

    def start_ble_worker(self):
        if not self._ble_busy:
            self._ble_busy = True
            threading.Thread(target=self._ble_worker, name="ble-worker", daemon=True).start()

    def _connect(self):
        st = load_state()
        ssid, pw = st.get("ssid"), st.get("password")
        if ssid and pw:
            # Known camera: Bluetooth (pairing / waking it up) runs in the background with retries,
            # and the Wi-Fi join starts right away (a sleeping 4P already has its AP up).
            self.status = "Waking camera"
            self.start_ble_worker()
        else:
            # First run: the SoftAP credentials have to come over Bluetooth first.
            self.status = "Bluetooth: pairing"
            try:
                r = self._ble_once()
            except Exception as e:
                raise RuntimeError("Bluetooth failed: %s" % e)
            if r != "paired":
                raise RuntimeError("camera asleep and no saved Wi-Fi credentials yet - retrying")
            st = load_state()
            ssid, pw = st.get("ssid"), st.get("password")
        if self.stop:
            return
        ip = wifi.ipv4()
        if not (ip and ip.startswith("192.168.2.") and wifi.active_wifi() == wifi.PROFILE):
            self.status = "Wi-Fi: joining " + ssid
            if not wifi.join_osmo(ssid, pw, log, should_stop=lambda: self.stop):
                raise RuntimeError("Could not join camera Wi-Fi")
        if self.stop:
            return
        self.status = "Camera link: handshake"
        if self.dec.alive():
            self.dec.resync()
        else:
            self.dec.start()
        dl = Datalink(SOFTAP_HOST, on_frame=self._on_frame, on_au=self.dec.feed, log=log)
        try:
            dl.open(timeout=12.0)
        except Exception:
            dl.close()
            raise
        self.dl = dl
        dl.start_live_view()
        self._last_idr = time.monotonic()
        self.status = None
        self.error = None
        log("live")

    def _close_ble(self):
        ble, self.ble = self.ble, None
        if ble:
            try:
                ble.close()
            except Exception:
                pass

    def _close_link(self):
        dl, self.dl = self.dl, None
        if dl:
            try:
                dl.stick(0, 0)
                dl.close()
            except Exception:
                pass

    def _run(self):
        while not self.stop:
            try:
                self._connect()
            except Exception as e:
                log("connect failed:", repr(e))
                self.error = str(e)
                self._close_link()
                for _ in range(30):
                    if self.stop:
                        return
                    time.sleep(0.1)
                continue
            # monitor the live link
            live_since = time.monotonic()
            hb_warned = False
            while not self.stop:
                time.sleep(0.5)
                dl = self.dl
                now = time.monotonic()
                if dl is None:
                    break
                att_quiet = now - max(self.att_at, live_since)
                if att_quiet > 6.0 and not self._ble_busy:
                    # no gimbal attitude (never, or it stopped): the camera is (back) asleep, e.g.
                    # its gimbal protection cut in after being driven into something -> wake it
                    log("gimbal silent %.0fs - BLE wake again" % att_quiet)
                    live_since = now
                    self.start_ble_worker()
                quiet = now - max(dl.last_status, dl.last_video)
                if quiet > 5.0:
                    log("link lost (quiet %.1fs)" % quiet)
                    self.status = "Link lost - reconnecting"
                    break
                hb_quiet = now - max(dl.gimbal_hb_at, live_since)
                if hb_quiet > 3.0 and not hb_warned:
                    hb_warned = True
                    log("gimbal heartbeat: no 04/50 reply for %.1fs" % hb_quiet)
                elif hb_quiet <= 3.0 and hb_warned:
                    hb_warned = False
                    log("gimbal heartbeat: replies again")
                video_quiet = now - max(dl.last_video, live_since)
                if video_quiet > 6.0:
                    # status still flowing but the picture stopped (seen after the camera dropped
                    # back to sleep): IDR requests alone never brought it back -> start over
                    log("video stalled %.1fs (status still flowing) - reconnecting" % video_quiet)
                    self.status = "Video lost - reconnecting"
                    break
                if not self.dec.alive():
                    log("decoder died - restarting")
                    self.dec.start()
                    self.request_idr()
                elif self.dec.wait_idr or now - dl.last_video > 3.0:
                    self.request_idr()
            self._close_link()

    def shutdown(self):
        self.restore_gimbal_mode()
        self.stop = True
        self._close_link()
        self._close_ble()
        if self.thread.is_alive():
            self.thread.join(10.0)   # let an in-flight Wi-Fi join finish before we leave
        self._close_link()

    # -- user actions (run on short worker threads so the UI never blocks)
    def toggle_record(self):
        def work():
            dl = self.dl
            if not dl:
                return
            start = self.rec_state != 2
            r = dl.record(start)
            if r is None:
                self.say("REC: no reply")
            elif r.payload[:1] != b"\x00":
                self.say("REC refused (%s)" % r.payload[:1].hex())
            else:
                self.say("REC start" if start else "REC stop")
        threading.Thread(target=work, daemon=True).start()

    def zoom(self, factor):
        def work():
            dl = self.dl
            if not dl:
                return
            r = dl.zoom_to(factor)
            if r is None:
                self.say("Zoom: no reply")
            elif r.payload[:1] != bytes([0]):
                self.say("Zoom refused (%s)" % r.payload[:1].hex())   # e.g. D-Log2
            else:
                self.zoom_factor = factor
                self.say("Zoom x%d" % factor, 1.2)
        threading.Thread(target=work, daemon=True).start()

    def camera_on(self):
        """P: wake the camera over Bluetooth by hand (startup already does it automatically)."""
        if self.status is None and time.monotonic() - self.att_at < 2.0:
            self.say("Camera is on", 1.2)
            return
        log("camera wake requested")
        self.say("Waking camera", 2.0)
        self.start_ble_worker()

    GIMBAL_MODE_CMD = {0: bytes([0x00, 0x08]), 1: bytes([0x01, 0x08]), 2: bytes([0x02, 0x08])}  # DirLock/FPV/Follow

    def want_gimbal_mode(self, mode):
        """Ask for a gimbal mode (None = the user's own). The first change remembers the mode the
        camera had, so it can be put back when gyro absolute mode ends or FakeTap quits."""
        if mode is None:
            mode = self._orig_gimbal_mode
        cur = self.gimbal_mode
        if mode is None or cur is None or cur == mode or self.dl is None:
            return
        now = time.monotonic()
        if now - self._mode_sent < 2.0:
            return
        self._mode_sent = now
        if self._orig_gimbal_mode is None:
            self._orig_gimbal_mode = cur
        log("gimbal mode %s -> %s" % (cur, mode))
        dl = self.dl
        threading.Thread(target=lambda: dl.request(duml.RX_GIMBAL, 0x04, 0x4C, self.GIMBAL_MODE_CMD[mode]),
                         daemon=True).start()

    def restore_gimbal_mode(self):
        dl, orig = self.dl, self._orig_gimbal_mode
        if dl is not None and orig is not None and self.gimbal_mode not in (None, orig):
            log("gimbal mode restore -> %s" % orig)
            try:
                dl.request(duml.RX_GIMBAL, 0x04, 0x4C, self.GIMBAL_MODE_CMD[orig], timeout=1.0)
            except Exception:
                pass

    def recenter(self):
        self.recenter_at = time.monotonic()
        def work():
            dl = self.dl
            if dl:
                r = dl.gimbal_recenter()
                self.say("Recenter" if r is not None else "Recenter: no reply")
        threading.Thread(target=work, daemon=True).start()


# ---- gyro -> gimbal -------------------------------------------------------------------------
class GyroFollow:
    """Point the gimbal by pointing the Cardputer: relative angles from a shared reference.

    Reference = (gimbal yaw/pitch, Cardputer yaw/pitch = 0) taken once the camera link is up and
    the gimbal reports its attitude, and after manual key moves (so the gimbal stays where the keys
    left it). On a recenter the Cardputer is zeroed at the key press and the gimbal side is taken as
    soon as the gimbal has settled at centre (0.6-2.5 s); turns made in between are kept. Target = reference + Cardputer delta; the error
    against the gimbal's own attitude (04/05, 10 Hz) drives the joystick proportionally."""

    GAIN = 1 / 18.0        # stick per degree of error (full stick at 18 deg)
    DEADBAND = 0.5         # deg
    MIN_STICK = 0.07       # smallest stick that still moves the gimbal
    PITCH_LIMIT = 60.0     # clamp the pitch target to what the gimbal can do comfortably
    RECENTER_MIN = 0.6     # s: after a recenter, earliest re-reference ...
    RECENTER_STEADY = 0.3  # ... once the gimbal has held still this long (within STEADY_DEG) ...
    RECENTER_MAX = 2.5     # ... or at the latest
    STEADY_DEG = 0.3
    STALL_S = 0.8          # pushing an axis this long without it moving = blocked (stop pushing)
    STALL_DEG = 0.5

    def __init__(self, gyro):
        self.gyro = gyro
        self.enabled = gyro.ok
        self.ref = None        # (gimbal_yaw, gimbal_pitch)
        self.manual = False
        self.last_stick = (0.0, 0.0)
        self._steady = None    # (yaw, pitch, since) while waiting for the gimbal to settle
        self._push = [None, None]   # per axis: (sign, since, angle at start) while being pushed
        self._blocked = [0, 0]      # per axis: sign we stopped pushing in (0 = free)
        self._recenter_seen = 0.0
        self._recentering = False
        self.absolute = True        # default: hold the camera's direction in the world (A toggles)
        self._was_absolute = None

    def _stick(self, err):
        if abs(err) < self.DEADBAND:
            return 0.0
        v = max(-1.0, min(1.0, err * self.GAIN))
        return math.copysign(max(abs(v), self.MIN_STICK), v)

    def step(self, sess, keys_held):
        """Returns the stick (pan, tilt) to send, or None when gyro control is not driving."""
        dl = sess.dl
        if not self.enabled or dl is None or sess.status is not None or sess.yaw is None:
            self.ref = None
            if dl is not None and sess.status is None:
                sess.want_gimbal_mode(None)          # gyro off: give the user's gimbal mode back
            return None
        absolute = self.absolute and sess.world_heading is not None
        # Absolute: steer the camera's direction in the world (gimbal quaternion), with the gimbal
        # in Direction Lock so it holds that direction itself when the 4P body turns.
        # Relative: steer the gimbal joints, i.e. the direction relative to the 4P body.
        sess.want_gimbal_mode(0 if absolute else None)
        if absolute != self._was_absolute:
            self._was_absolute = absolute
            self.ref = None                          # angles mean something else now
        if absolute:
            my, mp = sess.world_heading, sess.world_elev
        else:
            my, mp = sess.yaw, sess.pitch
        now = time.monotonic()
        gy, gp = self.gyro.angles()
        if sess.recenter_at != self._recenter_seen:
            # Backspace: zero the Cardputer *now*, where the user is pointing it. The gimbal
            # reference follows once the gimbal has reached centre; whatever the Cardputer turns
            # meanwhile is kept, so moving straight away does not leave an offset.
            self._recenter_seen = sess.recenter_at
            self.gyro.reset()
            gy, gp = 0.0, 0.0
            self.ref = None
            self._recentering = True
            self._steady = None
            self._push, self._blocked = [None, None], [0, 0]
        if self._recentering:
            since = now - sess.recenter_at
            st = self._steady
            if st is None or abs(sess.yaw - st[0]) > self.STEADY_DEG or abs(sess.pitch - st[1]) > self.STEADY_DEG:
                self._steady = st = (sess.yaw, sess.pitch, now)
            settled = since >= self.RECENTER_MIN and now - st[2] >= self.RECENTER_STEADY
            if not settled and since < self.RECENTER_MAX:
                return None
            self._recentering = False
            self._steady = None
            self.manual = False
            self.ref = (my, mp)                  # gyro was zeroed at the key press
            log("gyro: recentred - reference gimbal yaw=%.1f pitch=%.1f after %.1fs (Cardputer moved %.1f, %.1f)" % (
                self.ref[0], self.ref[1], since, gy, gp))
        if keys_held:
            self.manual = True
            return None
        if self.ref is None:
            # only reference a gimbal that has stopped moving (it may still be waking/unfolding)
            st = self._steady
            if st is None or abs(sess.yaw - st[0]) > 0.5 or abs(sess.pitch - st[1]) > 0.5:
                self._steady = (sess.yaw, sess.pitch, now)
                return None
            if now - st[2] < 1.0:
                return None
            self._steady = None
            self.gyro.reset()
            self.ref = (my, mp)
            log("gyro: reference (%s) yaw=%.1f pitch=%.1f" % ("absolute" if absolute else "relative",
                                                              self.ref[0], self.ref[1]))
            return (0.0, 0.0)
        if self.manual:                          # keep the pose the keys left the gimbal in
            self.manual = False
            self.ref = (my - gy, mp - gp)
            return (0.0, 0.0)
        if now - sess.att_at > 1.0:
            return (0.0, 0.0)                    # no fresh attitude: never drive blind
        ty = self.ref[0] + gy
        tp = max(-self.PITCH_LIMIT, min(self.PITCH_LIMIT, self.ref[1] + gp))
        ey = (ty - my + 180.0) % 360.0 - 180.0
        ep = tp - mp
        return (self._guard(0, self._stick(ey), my, now),
                self._guard(1, self._stick(ep), mp, now))

    def _guard(self, axis, v, angle, now):
        """Stop pushing an axis that does not move. Driving the gimbal into an obstacle (seen: the
        folded screen, at yaw ~90 / pitch -45) or its end stop at full stick made the 4P cut the
        gimbal and drop back to sleep. Released when the stick reverses."""
        sign = (v > 0) - (v < 0)
        if self._blocked[axis]:
            if sign == self._blocked[axis]:
                return 0.0
            self._blocked[axis] = 0
        if abs(v) < 0.3:
            self._push[axis] = None
            return v
        p = self._push[axis]
        if p is None or p[0] != sign:
            self._push[axis] = (sign, now, angle)
            return v
        if abs(angle - p[2]) > self.STALL_DEG:
            self._push[axis] = (sign, now, angle)  # it is moving
            return v
        if now - p[1] > self.STALL_S:
            self._blocked[axis] = sign
            self._push[axis] = None
            log("gyro: %s blocked at %.1f - not pushing further that way" % (("yaw", "pitch")[axis], angle))
            return 0.0
        return v


# ---- Wi-Fi guard ----------------------------------------------------------------------------
def arm_guard(home):
    """A transient systemd unit that rejoins the home Wi-Fi once this process is gone,
    however it died (the launcher force-kills apps when Esc is held)."""
    wifi._run(["systemctl", "--user", "stop", GUARD_UNIT + ".service"])
    wifi._run(["systemctl", "--user", "reset-failed", GUARD_UNIT + ".service"])
    script = ('while kill -0 %d 2>/dev/null; do sleep 1; done; '
              'for i in 1 2 3 4 5; do nmcli --wait 40 connection up "$1" && exit 0; sleep 3; done' % os.getpid())
    rc, out = wifi._run(["systemd-run", "--user", "--collect", "--unit", GUARD_UNIT,
                         "/bin/sh", "-c", script, "sh", home])
    log("wifi guard:", rc, out[-100:])
    return rc == 0


# ---- main -----------------------------------------------------------------------------------
def open_keyboard():
    for dev in KBD_DEVS:
        if not dev:
            continue
        try:
            return os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        except OSError:
            continue
    return -1


def main():
    stop = {"flag": False}

    def on_signal(*_):
        stop["flag"] = True
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(s, on_signal)

    screen = Screen()
    text = Text()
    kbd = open_keyboard()

    # remember which Wi-Fi to return to
    home = wifi.active_wifi()
    if home in (None, wifi.PROFILE):
        home = load_state().get("home_wifi")
    elif home:
        save_state(home_wifi=home)
    guarded = arm_guard(home) if home else False
    log("home wifi:", "known" if home else None, "guard:", guarded)

    sess = Session(Decoder(on_resync=lambda: None))
    sess.dec.on_resync = sess.request_idr
    dec = sess.dec
    dec.start()
    sess.start()

    gyro = GyroProcess(log=log).start()   # own process: ~200 Hz regardless of the video load
    follow = GyroFollow(gyro)
    log("gyro:", "on" if follow.enabled else "IMU not available")

    held = set()
    speed = SPEEDS[K_2]
    show_help_until = time.monotonic() + 6.0
    help_on = False
    blank = bytes(FRAME)
    last_frame_at = 0.0
    fps, fps_n, fps_t = 0, 0, time.monotonic()
    last_status_draw = None
    last_stick = (0.0, 0.0)

    def draw_hud(frame, now):
        if sess.rec_state == 2:
            blit(frame, 3, 3, text.sprite("REC %02d:%02d" % (sess.rec_secs // 60, sess.rec_secs % 60), WHITE, BLACK, 11, dot=RED))
        elif sess.rec_state in (1, 3):
            blit(frame, 3, 3, text.sprite("REC ...", YELLOW, BLACK, 11))
        else:
            blit(frame, 3, 3, text.sprite("STBY", GREEN, BLACK, 11))
        if sess.battery is not None:
            blit(frame, -3, 3, text.sprite("%d%%" % sess.battery, WHITE, BLACK, 11))
        if sess.portrait:
            # Folded screen + [Auto-rotate] gives a parked portrait picture; [Landscape] fixes it.
            blit(frame, 3, 18, text.sprite("Portrait: set 4P to Landscape lock", YELLOW, BLACK, 10))
        until, m = sess.msg
        if now < until and m:
            blit(frame, 3, -3, text.sprite(m, YELLOW, BLACK, 11))
        elif now < show_help_until and not help_on:
            blit(frame, 3, -3, text.sprite("H: key list", WHITE, BLACK, 10))
        if help_on:
            draw_help(frame)
        blit(frame, -3, -3, text.sprite("%dfps" % fps, GREY, BLACK, 9))
        if follow.enabled:
            blit(frame, -3, 18, text.sprite("GYRO-A" if follow.absolute else "GYRO-R",
                                            GREEN if follow.ref else GREY, BLACK, 9))

    def draw_help(frame):
        y = 22
        for line in HELP_LINES:
            blit(frame, 4, y, text.sprite(line, WHITE, BLACK, 10))
            y += 15

    def draw_status(now):
        frame = bytearray(blank)
        blit(frame, 8, 10, text.sprite("FakeTap for Osmo Pocket", WHITE, BLACK, 14))
        blit(frame, 8, 44, text.sprite(sess.status or "Waiting for video", YELLOW, BLACK, 12))
        if sess.error:
            blit(frame, 8, 66, text.sprite(sess.error[:44], RED, BLACK, 10))
            blit(frame, 8, 82, text.sprite("retrying...", GREY, BLACK, 10))
        blit(frame, 8, -8, text.sprite("H: keys   Esc: quit", GREY, BLACK, 10))
        blit(frame, -8, -8, text.sprite("." * (1 + int(now * 2) % 3), GREY, BLACK, 10))
        if help_on:
            frame[:] = blank
            draw_help(frame)
        screen.show(frame)

    try:
        while not stop["flag"]:
            now = time.monotonic()
            rl = [kbd] if kbd >= 0 else []
            dfd = dec.fileno()
            if dfd >= 0:
                rl.append(dfd)
            try:
                ready, _, _ = select.select(rl, [], [], 0.05)
            except (OSError, ValueError):
                ready = []
                time.sleep(0.02)

            # keyboard
            if kbd in ready:
                try:
                    data = os.read(kbd, 24 * 32)
                except OSError:
                    data = b""
                for i in range(0, len(data) - 23, 24):
                    etype, code, value = struct.unpack_from("<HHi", data, i + 16)
                    if etype != 1:
                        continue
                    if value == 0:
                        held.discard(code)
                        continue
                    if value != 1:
                        continue
                    held.add(code)
                    if code in (K_ESC, K_Q):
                        stop["flag"] = True
                    elif code in (K_ENTER, K_SPACE):
                        sess.toggle_record()
                    elif code == K_BKSP:
                        sess.recenter()
                    elif code in SPEEDS:
                        speed = SPEEDS[code]
                        sess.say("Speed %d" % (code - K_1 + 1), 1.2)
                    elif code == K_H:
                        help_on = not help_on
                        show_help_until = 0
                    elif code == K_A and gyro.ok:
                        follow.absolute = not follow.absolute
                        sess.say("Gyro: absolute (holds direction)" if follow.absolute
                                 else "Gyro: relative to the 4P body", 1.5)
                    elif code == K_L:
                        sess.zoom(3)
                    elif code == K_M:
                        sess.zoom(1)
                    elif code == K_P:
                        sess.camera_on()
                    elif code == K_G and gyro.ok:
                        follow.enabled = not follow.enabled
                        follow.ref = None
                        sess.say("Gyro ON" if follow.enabled else "Gyro OFF", 1.2)

            # gimbal stick from held keys
            pan = (1 if held & RIGHT_KEYS else 0) - (1 if held & LEFT_KEYS else 0)
            tilt = (1 if held & UP_KEYS else 0) - (1 if held & DOWN_KEYS else 0)
            stick = (pan * speed, tilt * speed)
            g = follow.step(sess, bool(pan or tilt))
            if g is not None:
                stick = g
            if stick != last_stick:
                last_stick = stick
                dl = sess.dl
                if dl:
                    dl.stick(*stick)

            # video
            frame = dec.read_frame() if dfd >= 0 else None
            now = time.monotonic()
            if frame is not None and sess.status is None:
                draw_hud(frame, now)
                screen.show(frame)
                last_frame_at = now
                fps_n += 1
                last_status_draw = None
            elif sess.status is not None or now - last_frame_at > 2.5:
                key = (sess.status, sess.error, int(now * 2), help_on)
                if key != last_status_draw:
                    last_status_draw = key
                    draw_status(now)
            if now - fps_t >= 1.0:
                fps, fps_n, fps_t = fps_n, 0, now
                if DEBUG and sess.status is None:
                    dl = sess.dl
                    gy_, gp_ = gyro.angles()
                    log("fps=%d rx_au=%s backlog=%d resyncs=%d rec=%d batt=%s portrait=%s | gyro=%s cp=(%.1f,%.1f) "
                        "gimbal=(%s,%s) ref=%s stick=(%.2f,%.2f) imu=%.0fHz drift=%.1f" % (
                            fps, dl.n_au if dl else "-", len(dec.q), dec.resyncs, sess.rec_state, sess.battery,
                            sess.portrait, follow.enabled, gy_, gp_, sess.yaw, sess.pitch, follow.ref, *last_stick,
                            gyro.rate, sess._heading_drift))
    finally:
        log("exiting")
        try:
            frame = bytearray(blank)
            blit(frame, 8, 70, text.sprite("Closing...", WHITE, BLACK, 12))
            screen.show(frame)
        except Exception:
            pass
        gyro.stop()
        sess.shutdown()
        dec.stop()
        if home and not guarded:
            wifi.join_home(home, log)   # no guard unit: restore the home Wi-Fi ourselves
        try:
            screen.show(blank)
        except Exception:
            pass
        screen.close()
        if kbd >= 0:
            os.close(kbd)
        log("bye")


if __name__ == "__main__":
    main()
