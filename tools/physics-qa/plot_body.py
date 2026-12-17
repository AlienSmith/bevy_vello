#!/usr/bin/env python3
"""Whole-body snapshot strip for a walker_qa telemetry CSV, with the floor line.

Companion to plot_p3.py (hips and feet) and plot_upper.py (upper body). Draws
the full stick figure at evenly spaced instants: legs (hip P3 - knee - foot),
spine (P3 - waist P2 - chest P1), arms (chest - elbow - hand) and a head.

    python3 tools/physics-qa/plot_body.py in.csv [out.png] [--range T0 T1]
                                                [--mode NAME [--pad S]]
                                                [--frames N | --fps F]
                                                [--cols C] [--floor Y]

Which instants: `--frames N` takes N evenly spaced snapshots; `--fps F` takes F
snapshots per second of simulated time instead (a dense strip of a fast move).
`--mode NAME` restricts the range to the rows of that controller mode (for
example `mocap`), widened by `--pad` seconds (default 0.15) on each side.

Each cell is centred on the hip in x (so the pose is easy to read) but y is the
true world height, so the floor line is the real floor and a jump, a lifted
foot or a hip dropping to the ground shows as it happened. The label under each
cell is the time, the controller mode and the hip height above the floor.

--floor is the floor's y in the CSV's y-down coordinates; by default it is the
90th percentile of the lower foot's y over the file (the flat-map surface).
Pink = left limbs, blue = right limbs (PLLL/P40/P10/PLLA and PRLL/P41/P13/PRLA).
"""
import csv
import math
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

LEFT, RIGHT, SPINE = "#d6336c", "#1971c2", "#212529"
NEEDED = ["t", "mode", "P3x", "P3y", "P40x", "P40y", "P41x", "P41y",
          "PLLLx", "PLLLy", "PRLLx", "PRLLy", "P1x", "P1y", "P2x", "P2y",
          "P10x", "P10y", "P13x", "P13y", "PLLAx", "PLLAy", "PRLAx", "PRLAy"]
HEAD_R = 12.0  # px, drawn radius of the head circle


def parse_args(argv):
    pos, t_range, frames, cols, floor = [], None, 12, 6, None
    fps, mode, pad = None, None, 0.15
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--range" and i + 2 < len(argv):
            t_range = (float(argv[i + 1]), float(argv[i + 2]))
            i += 3
        elif a == "--frames" and i + 1 < len(argv):
            frames = int(argv[i + 1])
            i += 2
        elif a == "--cols" and i + 1 < len(argv):
            cols = int(argv[i + 1])
            i += 2
        elif a == "--fps" and i + 1 < len(argv):
            fps = float(argv[i + 1])
            i += 2
        elif a == "--mode" and i + 1 < len(argv):
            mode = argv[i + 1]
            i += 2
        elif a == "--pad" and i + 1 < len(argv):
            pad = float(argv[i + 1])
            i += 2
        elif a == "--floor" and i + 1 < len(argv):
            floor = float(argv[i + 1])
            i += 2
        else:
            pos.append(a)
            i += 1
    return pos, t_range, frames, cols, floor, fps, mode, pad


def load(path):
    rows = []
    with open(path) as f:
        r = csv.DictReader(f)
        missing = [c for c in NEEDED if c not in (r.fieldnames or [])]
        if missing:
            sys.exit(f"{path}: missing columns {missing}")
        for d in r:
            row = {"mode": d["mode"]}
            for c in NEEDED:
                if c != "mode":
                    row[c] = float(d[c])
            rows.append(row)
    return rows


def pt(row, name):
    return (row[name + "x"], row[name + "y"])


def main():
    pos, t_range, n_frames, cols, floor, fps, mode, pad = parse_args(sys.argv[1:])
    if not pos:
        sys.exit(__doc__)
    rows = load(pos[0])
    out = pos[1] if len(pos) > 1 else pos[0].rsplit(".", 1)[0] + ".body.png"
    if floor is None:
        # 90th percentile of the lower foot: ignores one-tick penetration spikes
        low = sorted(max(r["PLLLy"], r["PRLLy"]) for r in rows)
        floor = low[int(0.9 * (len(low) - 1))]
    t0, t1 = t_range or (rows[0]["t"], rows[-1]["t"])
    if mode is not None:
        ts = [r["t"] for r in rows if r["mode"] == mode]
        if not ts:
            sys.exit(f"no rows with mode {mode!r}")
        t0, t1 = max(t0, ts[0] - pad), min(t1, ts[-1] + pad)
    sel = [r for r in rows if t0 <= r["t"] <= t1 and r["P1x"] != 0.0]
    if not sel:
        sys.exit("no rows in range")
    if fps:
        # the row nearest to each k / fps, from the first selected time
        a = sel[0]["t"]
        want = [a + k / fps for k in range(int((sel[-1]["t"] - a) * fps) + 1)]
        picks = [min(sel, key=lambda r: abs(r["t"] - w)) for w in want]
        n_frames = len(picks)
    else:
        picks = [sel[round(k * (len(sel) - 1) / max(n_frames - 1, 1))] for k in range(n_frames)]

    n_rows = math.ceil(n_frames / cols)
    cell_w = 190.0  # px of world x per cell
    # y extent: from a bit under the floor to the highest point drawn
    top = min(min(r["PLLAy"], r["PRLAy"], r["P1y"]) for r in picks) - 2 * HEAD_R - 20
    fig, axes = plt.subplots(n_rows, 1, figsize=(2.1 * cols, 2.6 * n_rows), squeeze=False)

    for ri in range(n_rows):
        ax = axes[ri][0]
        ax.set_xlim(0, cell_w * cols)
        ax.set_ylim(floor + 14, top)  # y-down world: invert so up is up
        ax.set_aspect("equal", adjustable="box")
        ax.axhline(floor, color="#868e96", lw=2.0, zorder=1)
        ax.fill_between([0, cell_w * cols], floor, floor + 14, color="#e9ecef", zorder=0)
        ax.set_xticks([])
        ax.set_yticks([])
        for sp in ("top", "right", "bottom", "left"):
            ax.spines[sp].set_visible(False)
        for ci in range(cols):
            k = ri * cols + ci
            if k >= len(picks):
                break
            r = picks[k]
            cx = cell_w * (ci + 0.5) - r["P3x"]  # centre the hip in its cell

            def X(p):
                return p[0] + cx

            def line(names, color, lw=2.6):
                pts = [pt(r, n) for n in names]
                ax.plot([X(p) for p in pts], [p[1] for p in pts], color=color, lw=lw,
                        solid_capstyle="round", zorder=3)
                ax.plot([X(pts[-1])], [pts[-1][1]], "o", color=color, ms=4, zorder=4)

            line(["P3", "P40", "PLLL"], LEFT)
            line(["P3", "P41", "PRLL"], RIGHT)
            line(["P1", "P10", "PLLA"], LEFT, 2.0)
            line(["P1", "P13", "PRLA"], RIGHT, 2.0)
            line(["P3", "P2", "P1"], SPINE, 3.6)
            ax.plot([X(pt(r, "P3"))], [r["P3y"]], "s", color=SPINE, ms=5, zorder=5)
            # head: continue the waist->chest direction past the chest
            dx, dy = r["P1x"] - r["P2x"], r["P1y"] - r["P2y"]
            dl = math.hypot(dx, dy) or 1.0
            hx, hy = r["P1x"] + dx / dl * (HEAD_R + 6), r["P1y"] + dy / dl * (HEAD_R + 6)
            ax.add_patch(plt.Circle((hx + cx, hy), HEAD_R, fill=False, color=SPINE, lw=2.0, zorder=3))
            airborne = min(floor - r["PLLLy"], floor - r["PRLLy"]) > 6.0
            lab = f"{r['t']:.2f}s {r['mode']}\nhip {floor - r['P3y']:.0f} px up"
            if airborne:
                lab += "  AIR"
            ax.text(cell_w * (ci + 0.5), floor + 11, lab, ha="center", va="top",
                    fontsize=7, color="#c92a2a" if airborne else "#212529", zorder=6)
    fig.suptitle(f"{pos[0]}  whole body, t={t0:.2f}..{t1:.2f}s  (floor y={floor:.0f}; "
                 f"pink=left blue=right; AIR = both feet >6 px off the floor)", fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print("wrote", out)


if __name__ == "__main__":
    main()
