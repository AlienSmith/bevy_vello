#!/usr/bin/env python3
"""Draw a stick-figure strip + quality plot from an Anim2d JSON.

    python3 -I tools/mocap/strip.py clip.anim2d.json out.png [--n 10] [--leg 110] [--arm 60]

Frame: y-down, character faces +x. Each pose is drawn from the proportion-free
frame data with nominal rig lengths: hip at the origin, both legs as straight
hip-to-foot lines (left = pink, right = blue, matching the QA plots), torso from
the hip to the shoulder, arms as straight shoulder-to-hand lines, a head dot.
"""

import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

LEFT, RIGHT, BODY = "#d6336c", "#1c7ed6", "#212529"


def draw(ax, f, ox, leg, arm):
    # y-down data -> plot y-up by negating y.
    def P(v, k=1.0, base=(0.0, 0.0)):
        return (ox + base[0] + v[0] * k, -(base[1] + v[1] * k))

    hip = P((0, 0))
    sh_off = (f["shoulder"][0] * leg, f["shoulder"][1] * leg)
    sh = P(sh_off)
    for i, c in enumerate((LEFT, RIGHT)):
        foot = P(f["feet"][i], leg)
        ax.plot([hip[0], foot[0]], [hip[1], foot[1]], color=c, lw=3, solid_capstyle="round")
        ax.plot(*foot, "o", color=c, ms=5)
    ax.plot([hip[0], sh[0]], [hip[1], sh[1]], color=BODY, lw=4, solid_capstyle="round")
    for i, c in enumerate((LEFT, RIGHT)):
        hand = P(f["hands"][i], arm, base=sh_off)
        ax.plot([sh[0], hand[0]], [sh[1], hand[1]], color=c, lw=2, ls="-" if i == 0 else "--")
        ax.plot(*hand, "o", color=c, ms=4)
    # head: continue the torso direction a little past the shoulder
    dx, dy = sh[0] - hip[0], sh[1] - hip[1]
    n = (dx * dx + dy * dy) ** 0.5 or 1.0
    head = (sh[0] + dx / n * 22, sh[1] + dy / n * 22)
    ax.plot(*head, "o", color=BODY, ms=11, mfc="white", mew=2)


def main():
    args = sys.argv[1:]
    if len(args) < 2:
        sys.exit(__doc__)
    src, out = args[0], args[1]
    n, leg, arm = 10, 110.0, 60.0
    i = 2
    while i < len(args):
        if args[i] == "--n":
            n = int(args[i + 1])
        elif args[i] == "--leg":
            leg = float(args[i + 1])
        elif args[i] == "--arm":
            arm = float(args[i + 1])
        i += 2
    with open(src) as fh:
        clip = json.load(fh)
    frames = clip["frames"]
    fps = clip["fps"]
    idx = [round(k * (len(frames) - 1) / max(n - 1, 1)) for k in range(n)]

    fig, (a1, a2) = plt.subplots(
        2, 1, figsize=(1.9 * n, 4.2), gridspec_kw={"height_ratios": [4, 1]}
    )
    spacing = 1.6 * leg
    for k, fi in enumerate(idx):
        ox = k * spacing
        draw(a1, frames[fi], ox, leg, arm)
        a1.text(ox, -leg * 1.25, f"{fi / fps:.2f}s", ha="center", fontsize=8)
    a1.axhline(-leg * 1.07, color="#adb5bd", lw=0.8)
    a1.set_aspect("equal")
    a1.set_xlim(-spacing * 0.6, (n - 1) * spacing + spacing * 0.6)
    a1.set_ylim(-leg * 1.4, leg * 1.5)
    a1.axis("off")
    a1.set_title(f"{clip['name']}  ({len(frames)} frames @ {fps:g} fps, {(len(frames)-1)/fps:.2f} s)  "
                 "pink = limb 0 (left), blue = limb 1 (right), faces right", fontsize=9)

    t = [i / fps for i in range(len(frames))]
    a2.plot(t, [f["quality"] for f in frames], color="#2b8a3e")
    for fi in idx:
        a2.axvline(fi / fps, color="#dee2e6", lw=0.8)
    a2.set_ylim(0, 1.02)
    a2.set_ylabel("in-plane\nquality", fontsize=8)
    a2.set_xlabel("s", fontsize=8)
    a2.set_xlim(0, t[-1] if t else 1)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print("wrote", out)


if __name__ == "__main__":
    main()
