#!/usr/bin/env python3
"""Upper-body plot for a walker_qa telemetry CSV: hip chain, chest, waist, hands.

Companion to plot_p3.py (hips and feet). Draws only what the actuator drives
above the hip: the waist (P2), the chest / shoulder pivot (P1) and the two hands
(PLLA left, PRLA right). Elbows are deliberately not drawn.

    python3 tools/physics-qa/plot_upper.py in.csv [out.png] [--range T0 T1]
                                                  [--frames N] [--world]

Panels (shaded bands mark the controller mode):
  1. x graph  - four lines vs time: waist P2, chest P1, left hand PLLA, right hand PRLA
  2. y graph  - the same four lines, y up
  3. strip    - side-view snapshots, hip-relative: spine P3-P2-P1 and each hand
                joined to the chest by a straight line (no elbow is drawn)

Positions are relative to the hip P3 by default (world x climbs steadily while
walking and would flatten the upper-body motion); `--world` plots absolute
positions instead.

World y is Vello y-down in the CSV; plots flip it (up is up). Rows where the
upper-body columns read exactly 0,0 (not recorded) are masked out.
"""
import csv
import math
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

LEFT, RIGHT, WAIST, CHEST = "#d6336c", "#1971c2", "#2b8a3e", "#212529"
MODE_COLORS = {
    "mocap": "#ffd8a8",
    "airborne": "#ffc9c9",
    "walking": None,
    "standing": None,
}
NEEDED = ["t", "mode", "P3x", "P3y", "P1x", "P1y", "P2x", "P2y",
          "PLLAx", "PLLAy", "PRLAx", "PRLAy"]


def parse_args(argv):
    pos, t_range, frames, world = [], None, 10, False
    i = 0
    while i < len(argv):
        if argv[i] == "--range" and i + 2 < len(argv):
            t_range = (float(argv[i + 1]), float(argv[i + 2]))
            i += 3
        elif argv[i] == "--world":
            world = True
            i += 1
        elif argv[i] == "--frames" and i + 1 < len(argv):
            frames = int(argv[i + 1])
            i += 2
        else:
            pos.append(argv[i])
            i += 1
    return pos, t_range, frames, world


def load(path, t_range):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"{path}: no rows")
    missing = [c for c in NEEDED if c not in rows[0]]
    if missing:
        sys.exit(f"{path}: missing columns {missing} (CSV predates the upper-body telemetry)")
    out = []
    for r in rows:
        t = float(r["t"])
        if t_range and not (t_range[0] <= t <= t_range[1]):
            continue
        d = {"t": t, "mode": r["mode"]}
        for k in NEEDED[2:]:
            d[k] = float(r[k])
        out.append(d)
    if not out:
        sys.exit("no rows in the requested range")
    return out


def recorded(r):
    return not (r["P1x"] == 0.0 and r["P1y"] == 0.0)


def nan_if(r, v):
    return v if recorded(r) else float("nan")


def up(dy):
    """Vello y-down offset -> y-up."""
    return -dy


def tilt(r, key):
    """Angle of the P3->key segment from vertical, + toward +x."""
    dx = r[key + "x"] - r["P3x"]
    dy = r[key + "y"] - r["P3y"]
    return nan_if(r, math.atan2(dx, -dy))


def mode_spans(rows):
    spans, start = [], 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i]["mode"] != rows[start]["mode"]:
            spans.append((rows[start]["t"], rows[i - 1]["t"], rows[start]["mode"]))
            start = i
    return spans


def shade(ax, spans):
    for t0, t1, m in spans:
        c = MODE_COLORS.get(m)
        if c:
            ax.axvspan(t0, t1, color=c, alpha=0.45, lw=0)


def main():
    pos, t_range, n_frames, world = parse_args(sys.argv[1:])
    if not pos:
        sys.exit(__doc__)
    path = pos[0]
    out = pos[1] if len(pos) > 1 else path.rsplit(".", 1)[0] + ".upper_body.png"
    rows = load(path, t_range)
    t = [r["t"] for r in rows]
    spans = mode_spans(rows)

    fig = plt.figure(figsize=(15, 11))
    gs = fig.add_gridspec(3, 1, height_ratios=[1.2, 1.2, 1.4], hspace=0.4)
    axes = [fig.add_subplot(gs[i]) for i in range(2)]
    for ax in axes:
        ax.grid(alpha=0.3)
        shade(ax, spans)
    rel = "world" if world else "relative to the hip P3"
    axes[0].set_title(f"Upper-body positions ({rel}) - {path}")

    # Four lines per graph: waist, chest, left hand, right hand.
    series = (
        ("waist  P2", "P2", WAIST),
        ("chest  P1", "P1", CHEST),
        ("left hand  PLLA", "PLLA", LEFT),
        ("right hand  PRLA", "PRLA", RIGHT),
    )

    def val(r, name, axis):
        d = r[name + axis] - (0.0 if world else r["P3" + axis])
        return nan_if(r, d if axis == "x" else (-d if not world else -d))

    for ax, axis, lab in ((axes[0], "x", "x (px)"), (axes[1], "y", "y (px, up)")):
        for label, name, col in series:
            ax.plot(t, [val(r, name, axis) for r in rows], color=col, label=label)
        ax.axhline(0, color="gray", lw=0.6)
        ax.set_ylabel(lab + ("" if world else "  from hip"))
        ax.legend(loc="upper left", ncol=4)
    axes[1].set_xlabel("t (s)")
    axes[0].set_xlim(axes[1].get_xlim())

    # 5. snapshot strip, hip-relative, equal aspect
    good = [r for r in rows if recorded(r)]
    strip = fig.add_subplot(gs[2])
    strip.set_aspect("equal")
    strip.axis("off")
    if good:
        n = max(2, min(n_frames, len(good)))
        picks = [good[round(i * (len(good) - 1) / (n - 1))] for i in range(n)]
        span = max(
            max(abs(r["PLLAx"] - r["P3x"]) for r in picks),
            max(abs(r["PRLAx"] - r["P3x"]) for r in picks),
            max(abs(r["P1x"] - r["P3x"]) for r in picks),
            60.0,
        )
        pitch = 2.4 * span
        for i, r in enumerate(picks):
            ox = i * pitch
            p3 = (ox, 0.0)

            def to(name):
                return (ox + r[name + "x"] - r["P3x"], up(r[name + "y"] - r["P3y"]))

            p2, p1 = to("P2"), to("P1")
            strip.plot([p3[0], p2[0], p1[0]], [p3[1], p2[1], p1[1]], color=CHEST, lw=2.5)
            for name, col in (("PLLA", LEFT), ("PRLA", RIGHT)):
                h = to(name)
                strip.plot([p1[0], h[0]], [p1[1], h[1]], color=col, lw=1.6)
                strip.plot(*h, "o", color=col, ms=6)
            strip.plot(*p3, "s", color=CHEST, ms=5)
            strip.plot(*p2, "o", color=WAIST, ms=5)
            strip.plot(*p1, "o", color=CHEST, ms=5)
            strip.text(ox, -span * 0.55, f"{r['t']:.2f}s", ha="center", fontsize=8)
        strip.set_title("snapshots, hip-relative (square = hip P3, green = waist P2, "
                        "black dot = chest P1; arms drawn straight, no elbow)", fontsize=9)
    if good:
        ys = [-(r[k + "y"] - r["P3y"]) for r in picks for k in ("P1", "P2", "PLLA", "PRLA")]
        strip.set_ylim(min(ys + [0.0]) - span * 0.35, max(ys) + 15)
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
