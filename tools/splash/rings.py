#!/usr/bin/env python3
"""Strip of snapshots of the snowball's burst from tmp/walker_qa/burst_rings.csv.

    python3 tools/splash/rings.py [in.csv] [out.png] [--burst N] [--before S] [--after S] [--fps F] [--cols C] [--floor Y] [--wall X [--wall-h H]]

The CSV (written by walker_qa with BALL_BURST=1) holds, every tick, the closed ring of fine
particles of the ball (id 0) and of every piece (id 1..): control points 2i, 2i+1, 2i+2 are
one quadratic Bezier. Frames are taken from --before seconds before the first piece appears
to --after seconds after, F per second; each cell is centred on the burst, y is world (down).

A run that throws more than once keeps all its shots in one CSV (`THROWS=n` in
run_throw_scene.sh); `--burst N` picks the N-th burst (1-based, default 1).
"""
import csv, sys
from collections import defaultdict
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.path import Path
from matplotlib.patches import PathPatch

a = [x for x in sys.argv[1:]]
opt = {"--before": 0.05, "--after": 0.5, "--fps": 20.0, "--cols": 6, "--floor": 312.0, "--wall": None, "--wall-h": 220.0, "--burst": 1.0}
pos = []
i = 0
while i < len(a):
    if a[i] in opt:
        opt[a[i]] = float(a[i + 1]); i += 2
    else:
        pos.append(a[i]); i += 1
src = pos[0] if pos else "tmp/walker_qa/burst_rings.csv"
dst = pos[1] if len(pos) > 1 else "tmp/walker_qa/burst_strip.png"

import os
from matplotlib.transforms import Affine2D
from matplotlib.patches import Circle
bits = defaultdict(list)
bits_path = os.path.join(os.path.dirname(src), "burst_bits.csv")
if os.path.exists(bits_path):
    for r in csv.DictReader(open(bits_path)):
        bits[float(r["t"])].append(tuple(float(r[k]) for k in "abcdef"))
frames = defaultdict(lambda: defaultdict(list))
for r in csv.DictReader(open(src)):
    frames[float(r["t"])][int(r["id"])].append((float(r["x"]), float(r["y"])))
ts = sorted(frames)
# Every stretch of frames that has pieces (id > 0) is one burst; the ball alone
# (id 0) is the flight before it.
bursts, seen = [], False
for t in ts:
    has = any(k > 0 for k in frames[t])
    if has and not seen:
        bursts.append(t)
    seen = has
if not bursts:
    sys.exit("no pieces in the file: the ball did not burst")
which = int(opt["--burst"])
if which < 1 or which > len(bursts):
    sys.exit(f"--burst {which}: the file holds {len(bursts)} burst(s)")
t_burst = bursts[which - 1]
step = 1.0 / opt["--fps"]
want, t = [], t_burst - opt["--before"]
while t <= t_burst + opt["--after"]:
    want.append(min(ts, key=lambda u: abs(u - t))); t += step
want = list(dict.fromkeys(want))

def path_of(ring):
    n = len(ring)
    v, c = [ring[0]], [Path.MOVETO]
    for q in range(n // 2):
        v += [ring[2 * q + 1], ring[(2 * q + 2) % n]]; c += [Path.CURVE3, Path.CURVE3]
    v.append(ring[0]); c.append(Path.CLOSEPOLY)
    return Path(v, c)

cx = sum(x for ring in frames[t_burst].values() for x, _ in ring) / sum(len(r) for r in frames[t_burst].values())
cols = int(opt["--cols"]); rows = (len(want) + cols - 1) // cols
fig, axs = plt.subplots(rows, cols, figsize=(3 * cols, 2.4 * rows), squeeze=False)
cm = plt.get_cmap("tab10")
half = 150
for ax in axs.flat:
    ax.axis("off")
for ax, t in zip(axs.flat, want):
    ax.set_xlim(cx - half, cx + half); ax.set_ylim(opt["--floor"] + 20, opt["--floor"] - 2 * half * 0.8 + 20)
    ax.set_aspect("equal")
    ax.axhline(opt["--floor"], color="#888", lw=1)
    if opt["--wall"] is not None:
        w = opt["--wall"]; h = opt["--wall-h"]
        ax.add_patch(plt.Rectangle((w, opt["--floor"] - h), 40, h, fc="#adb5bd", ec="#868e96"))
    for k, ring in frames[t].items():
        ax.add_patch(PathPatch(path_of(ring), fc=("#e9ecef" if k == 0 else cm(k % 10)), ec="#212529", lw=0.8, alpha=0.9))
    if bits:
        tb = min(bits, key=lambda u: abs(u - t))
        for m in bits[tb]:
            c = Circle((0, 0), 3.0, fc="#f1f3f5", ec="#495057", lw=0.3, alpha=0.95)
            c.set_transform(Affine2D.from_values(*m) + ax.transData)
            ax.add_patch(c)
    ax.set_title(f"t={t:.3f} ({t - t_burst:+.3f})", fontsize=8)
fig.tight_layout()
fig.savefig(dst, dpi=110)
print("wrote", dst, len(want), "frames")
