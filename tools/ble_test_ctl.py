"""BLE-only control probe: record start/stop, gimbal recenter, stick. Prints replies."""
import sys, time, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import duml
from osmo_ble import OsmoBle
t0 = time.monotonic()
def log(*a): print("[%5.1f]" % (time.monotonic() - t0), *a, flush=True)
o = OsmoBle(log=log).open()
log("pair:", o.pair())
seq = [0x100]
def nxt():
    seq[0] += 1; return seq[0]
def show(tag, keys, secs):
    end = time.monotonic() + secs; got = 0
    while time.monotonic() < end:
        f = o.wait(keys, 0.2)
        if f: got += 1; log(tag, duml.fmt(f)[:110])
    return got
what = sys.argv[1:] or ["rec", "recenter", "stick"]
try:
    if "rec" in what:
        o.frames.clear()
        o.send(duml.record(True, nxt())); log("-> record start")
        show("  rec reply", [(0x02, 0x02)], 1.5)
        o.pump(2.5)
        o.send(duml.record(False, nxt())); log("-> record stop")
        show("  rec reply", [(0x02, 0x02)], 1.5)
    if "recenter" in what:
        o.frames.clear()
        o.send(duml.gimbal_recenter(nxt())); log("-> gimbal recenter")
        show("  gimbal reply", [(0x04, 0x4C)], 1.5)
    if "stick" in what:
        o.frames.clear()
        log("-> stick pan right 1.5s")
        for i in range(15):
            o.send(duml.gimbal_stick(1024 + 400, 1024, nxt())); o.pump(0.1)
        o.send(duml.gimbal_stick(1024, 1024, nxt()))
        att = [f for f in o.frames if f.cmd_set == 0x04]
        kinds = {}
        for f in att: kinds.setdefault((f.cmd_id, len(f.payload)), []).append(f.payload)
        for (c, n), ps in kinds.items(): log("  04/%02x len=%d x%d first=%s last=%s" % (c, n, len(ps), ps[0][:12].hex(" "), ps[-1][:12].hex(" ")))
    if "status" in what:
        o.frames.clear(); o.pump(3)
        kinds = {}
        for f in o.frames: kinds.setdefault((f.cmd_set, f.cmd_id, f.sender, len(f.payload)), []).append(f.payload)
        for k, ps in sorted(kinds.items()): log("  %02x/%02x snd=%02x len=%d x%d %s" % (*k, len(ps), ps[-1][:40].hex(" ")))
finally:
    o.close()
