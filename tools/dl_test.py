"""Datalink probe: python3 tools/dl_test.py HOST [secs] [live] [rec] [gimbal]
Logs DUML frame kinds, saves live view to logs/live.h265, optionally toggles record / nudges gimbal."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import duml
from datalink import Datalink
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
host = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 8
flags = set(sys.argv[3:])
t0 = time.monotonic()
def log(*a): print("[%5.1f]" % (time.monotonic() - t0), *a, flush=True)
kinds = {}
def on_frame(f):
    k = (f.cmd_set, f.cmd_id, f.sender, f.flags, len(f.payload))
    e = kinds.setdefault(k, [0, None]); e[0] += 1; e[1] = f.payload
out = open(os.path.join(ROOT, "logs", "live.h265"), "wb") if "live" in flags else None
au_sizes = []
def on_au(au):
    au_sizes.append(len(au))
    if out: out.write(au)
d = Datalink(host, on_frame=on_frame, on_au=on_au, log=log)
d.open()
try:
    time.sleep(1.0)
    log("after open: in=%d status=%d video=%d" % (d.n_in, d.n_status, d.n_video))
    if "live" in flags:
        d.start_live_view(); log("-> live view enable")
    if "rec" in flags:
        time.sleep(2.0)
        r = d.record(True); log("-> record start reply:", duml.fmt(r) if r else None)
        time.sleep(3.0)
        r = d.record(False); log("-> record stop reply:", duml.fmt(r) if r else None)
    if "gimbal" in flags:
        time.sleep(1.0)
        log("-> stick pan +0.5 for 1 s"); d.stick(0.5, 0); time.sleep(1.0); d.stick(0, 0)
        time.sleep(0.5)
        log("-> stick pan -0.5 for 1 s"); d.stick(-0.5, 0); time.sleep(1.0); d.stick(0, 0)
        time.sleep(0.5)
        r = d.gimbal_recenter(); log("-> recenter reply:", duml.fmt(r) if r else None)
    while time.monotonic() - t0 < secs: time.sleep(0.2)
    log("totals: in=%d status=%d videoPkts=%d AUs=%d dropped=%d bytes=%d" % (
        d.n_in, d.n_status, d.n_video, d.n_au, d.depack.dropped, sum(au_sizes)))
    if au_sizes: log("AU sizes: first=%s max=%d" % (au_sizes[:6], max(au_sizes)))
    for k, (n, p) in sorted(kinds.items()):
        log("%4d x %02x/%02x snd=%02x fl=%02x len=%d  %s" % (n, *k, p[:28].hex(" ")))
finally:
    d.close()
    if out: out.close()
