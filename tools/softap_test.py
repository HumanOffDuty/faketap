"""Autonomous SoftAP verification. Run in the user-manager context:
    systemd-run --user --wait --pipe --unit frametap-test python3 ~/frametap/tools/softap_test.py
BLE pair -> join the Osmo AP -> datalink handshake -> status / live view / record / gimbal ->
ALWAYS return to the home AP (finally + independent systemd timer). Logs under logs/."""
import os, struct, sys, threading, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import duml, wifi
from osmo_ble import OsmoBle, save_state
from datalink import Datalink

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TS = time.strftime("%H%M%S")
LOG = open(os.path.join(ROOT, "logs", "softap_test-%s.log" % TS), "w", buffering=1)
t0 = time.monotonic()
def log(*a):
    line = "[%6.1f] " % (time.monotonic() - t0) + " ".join(str(x) for x in a)
    LOG.write(line + "\n")
    try: print(line, flush=True)
    except OSError: pass

live_secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
home = wifi.active_wifi()
log("home connection:", home, "ip", wifi.ipv4())
if not home:
    log("no active wifi connection; abort"); sys.exit(1)
log("revert timer:", wifi.arm_revert(home, 240))

ble = None; dl = None; ble_run = [True]; ok = False
frames_bin = open(os.path.join(ROOT, "logs", "frames-%s.bin" % TS), "wb")
h265 = open(os.path.join(ROOT, "logs", "live-%s.h265" % TS), "wb")
kinds = {}; att = []; au_sizes = []; au_times = []
def on_frame(f):
    now = time.monotonic() - t0
    frames_bin.write(struct.pack("<dBBHBBBH", now, f.sender, f.receiver, f.seq, f.flags, f.cmd_set, f.cmd_id, len(f.payload)) + f.payload)
    k = (f.cmd_set, f.cmd_id, f.sender, f.flags, len(f.payload))
    e = kinds.setdefault(k, [0, None]); e[0] += 1; e[1] = f.payload
    if f.cmd_set == 0x04 and f.cmd_id == 0x05 and len(f.payload) == 50:
        att.append((now, struct.unpack_from("<h", f.payload, 4)[0] / 10, struct.unpack_from("<h", f.payload, 20)[0] / 10))
def on_au(au):
    au_sizes.append(len(au)); au_times.append(time.monotonic() - t0); h265.write(au)
def yaw(): return att[-1][1:] if att else None
try:
    ble = OsmoBle(log=log).open()
    log("ble pair:", ble.pair())
    ssid, pw = ble.wifi_creds()
    save_state(ssid=ssid, password=pw)
    log("creds ssid", ssid, "pw len", len(pw), "role", (ble.wifi_mode() or b"").hex(" "))
    def ble_loop():
        while ble_run[0]:
            try: ble.pump(0.5)
            except Exception as e:
                log("ble loop ended:", repr(e)); return
    threading.Thread(target=ble_loop, daemon=True).start()
    if not wifi.join_osmo(ssid, pw, log):
        raise RuntimeError("could not join the Osmo AP")
    dl = Datalink("192.168.2.1", on_frame=on_frame, on_au=on_au, log=log)
    dl.open()
    time.sleep(1.5)
    log("after open: in=%d status=%d videoPkts=%d aus=%d" % (dl.n_in, dl.n_status, dl.n_video, dl.n_au))
    dl.start_live_view(); log("-> live view enable")
    time.sleep(live_secs)
    log("live: videoPkts=%d aus=%d dropped=%d bytes=%d" % (dl.n_video, dl.n_au, dl.depack.dropped, sum(au_sizes)))
    r = dl.record(True); log("-> record start reply:", duml.fmt(r) if r else None)
    time.sleep(3.0)
    r = dl.record(False); log("-> record stop reply:", duml.fmt(r) if r else None)
    time.sleep(1.0)
    log("attitude before stick (yaw, pitch):", yaw())
    dl.stick(0.6, 0); time.sleep(1.2); dl.stick(0, 0); time.sleep(0.6)
    log("after pan +0.6 x1.2s:", yaw())
    dl.stick(-0.6, 0); time.sleep(1.2); dl.stick(0, 0); time.sleep(0.6)
    log("after pan -0.6 x1.2s:", yaw())
    dl.stick(0, 0.6); time.sleep(1.0); dl.stick(0, 0); time.sleep(0.6)
    log("after tilt +0.6 x1.0s:", yaw())
    r = dl.gimbal_recenter(); log("-> recenter reply:", duml.fmt(r) if r else None)
    time.sleep(1.5)
    log("after recenter:", yaw())
    log("totals: in=%d status=%d videoPkts=%d aus=%d dropped=%d bytes=%d" % (
        dl.n_in, dl.n_status, dl.n_video, dl.n_au, dl.depack.dropped, sum(au_sizes)))
    if au_times:
        log("AU: first at %.2f last at %.2f, sizes first=%s max=%d" % (au_times[0], au_times[-1], au_sizes[:5], max(au_sizes)))
    for k, (n, p) in sorted(kinds.items()):
        log("%5d x %02x/%02x snd=%02x fl=%02x len=%d  %s" % (n, *k, p[:32].hex(" ")))
    ok = True
except Exception as e:
    import traceback
    log("FAILED:", repr(e)); LOG.write(traceback.format_exc())
finally:
    try:
        if dl: dl.close()
    except Exception as e: log("dl close", repr(e))
    back = wifi.join_home(home, log)
    for _ in range(40):
        ip = wifi.ipv4()
        if ip and not ip.startswith("192.168.2."): break
        time.sleep(0.5)
    log("back on home wifi:", back, "ip", wifi.ipv4())
    if back: log("disarm revert timer:", wifi.disarm_revert())
    ble_run[0] = False
    try:
        if ble: ble.close()
    except Exception: pass
    frames_bin.close(); h265.close()
    log("DONE ok=%s" % ok)
    LOG.close()
