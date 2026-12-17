"""Offline display-pipeline test: replay a captured .h265 through the app's Decoder onto /dev/fb0.
    python3 tools/replay_test.py logs/live-XXXX.h265 [secs] [out.png]
Restores the previous screen contents afterwards and saves a screenshot of the last frame."""
import os, re, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "app"))
import frametap as ft
path = sys.argv[1]; secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10; out = sys.argv[3] if len(sys.argv) > 3 else None
d = open(path, "rb").read()
cuts = [m.start() for m in re.finditer(b"\x00\x00\x00\x01\x46\x01", d)]
aus = [d[:cuts[0]]] + [d[a:b] for a, b in zip(cuts, cuts[1:] + [len(d)])]
del d
print("access units:", len(aus), "first sizes", [len(a) for a in aus[:4]])
ft.MAX_BACKLOG = 10 ** 6          # no live IDR to resync on in a replay: measure raw capacity
screen = ft.Screen(); text = ft.Text()
saved = bytes(screen.mm[:])
dec = ft.Decoder(on_resync=lambda: None); dec.start()
t0 = time.monotonic(); fed = 0; shown = 0; first = None; marks = []
try:
    while time.monotonic() - t0 < secs:
        now = time.monotonic() - t0
        while fed < len(aus) and fed < now * 30:      # camera sends ~30 AU/s
            dec.feed(aus[fed]); fed += 1
        f = dec.read_frame()
        if f is not None:
            if first is None: first = now
            ft.blit(f, 3, 3, text.sprite("REC 00:%02d" % int(now), ft.WHITE, ft.BLACK, 11, dot=ft.RED))
            ft.blit(f, -3, 3, text.sprite("100%", ft.WHITE, ft.BLACK, 11))
            ft.blit(f, 3, -17, text.sprite("Arrows:gimbal  Enter:REC  C:center", ft.WHITE, ft.BLACK, 10))
            ft.blit(f, 3, -3, text.sprite("1-3:speed  H:help  Esc:quit", ft.WHITE, ft.BLACK, 10))
            screen.show(f); shown += 1
        else:
            time.sleep(0.004)
        if int(now) > len(marks): marks.append((shown, len(dec.q)))
    print("first frame at %.1fs; fed %d, shown %d; per-second (shown, backlog): %s" % (first or -1, fed, shown, marks))
    if out:
        from PIL import Image
        raw = bytes(screen.mm[:ft.FRAME]); px = bytearray(ft.W * ft.H * 3)
        for i in range(ft.W * ft.H):
            v = raw[2 * i] | (raw[2 * i + 1] << 8)
            px[3 * i] = (v >> 8) & 0xF8; px[3 * i + 1] = (v >> 3) & 0xFC; px[3 * i + 2] = (v << 3) & 0xF8
        Image.frombytes("RGB", (ft.W, ft.H), bytes(px)).save(out); print("screenshot", out)
finally:
    dec.stop(); screen.mm[:] = saved; screen.close()
