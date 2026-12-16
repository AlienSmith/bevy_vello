#!/usr/bin/env python3
"""Plot the hip (P3) and both feet (PLLL/PRLL) position vs time from a
headless walk CSV.

Three time panels: x and y (flipped so up = positive), hip vx, with
gait-phase shading (pink = left swing, blue = right swing). Hip is black,
left foot a darker pink, right foot a darker blue, so foot/phase colors pair up.

Optionally pass `--terrain <terrain.csv>` (the walker's discovery-event
stream: `t,char,k,x,state,y`) to add a fourth, spatial panel: the terrain
surface as a continuous height profile against world x (DISTANCE), with the
hip and feet paths overlaid. The events are per-column samples, so they are
sorted by x and drawn as a step line to reconstruct the continuous ground.
Usage:

    python3 tools/physics-qa/plot_p3.py tmp/headless/viz/walk.csv [out.png] \
        [--terrain tmp/walker_qa/terrain.csv]
"""

import csv
import sys

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def load(path, targets):
    t, hip, lft, rft, gl, gr = [], [], [], [], [], []
    gnd = []  # `grounded`: 1 = the physics reports support, 0 = none
    has_gnd = False
    lt, rt = [], []  # commanded foot targets (x, y) if wanted
    plan_l, plan_r = [], []  # the placement LAW's swing target x (planLx/planRx)
    has_plan = False
    vx, vcmd = [], []  # measured hip vx (P3vx) + fiction commanded vx (cmd_vx)
    v_filt, v_des = [], []  # persistent filtered reality + desired velocity (new columns)
    has_filt = False  # column present only in CSVs from the HIP_V_MIX harness build
    with open(path) as f:
        for row in csv.DictReader(f):
            t.append(float(row["t"]))
            hip.append((float(row["P3x"]), -float(row["P3y"])))  # up is +
            lft.append((float(row["PLLLx"]), -float(row["PLLLy"])))
            rft.append((float(row["PRLLx"]), -float(row["PRLLy"])))
            vx.append(float(row.get("P3vx") or 0.0))
            vcmd.append(float(row.get("cmd_vx") or 0.0))
            if "v_filt" in row:
                has_filt = True
                v_filt.append(float(row.get("v_filt") or 0.0))
                v_des.append(float(row.get("v_des") or 0.0))
            if targets:
                lt.append((float(row["tPLLLx"]), -float(row["tPLLLy"])))
                rt.append((float(row["tPRLLx"]), -float(row["tPRLLy"])))
            if "planLx" in row:
                has_plan = True
                # The law's target is a world POINT (plant x, floor y), so both
                # panels can draw the aim it actually asked for.
                plan_l.append((float(row.get("planLx") or "nan"), -float(row.get("planLy") or "nan")))
                plan_r.append((float(row.get("planRx") or "nan"), -float(row.get("planRy") or "nan")))
            gl.append(int(row["gait_l"]))
            gr.append(int(row["gait_r"]))
            if "grounded" in row:
                has_gnd = True
                gnd.append(int(float(row.get("grounded") or 0)))
    hip = np.array(hip)
    lft = np.array(lft)
    rft = np.array(rft)
    return (
        np.array(t),
        hip,
        lft,
        rft,
        np.array(gl),
        np.array(gr),
        np.array(lt) if targets else None,
        np.array(rt) if targets else None,
        np.array(plan_l) if has_plan else None,
        np.array(plan_r) if has_plan else None,
        np.array(vx),
        np.array(vcmd),
        np.array(v_filt) if has_filt else None,
        np.array(v_des) if has_filt else None,
        np.array(gnd) if has_gnd else None,
    )


def load_terrain(path):
    """Turn the sparse terrain discovery events into a continuous profile.

    The CSV is `t,char,k,x,state,y` — one row per world column the sampler
    newly resolved (deduped by the Rust side). The terrain is a heightfield, a
    function of world x, NOT of time, so we key by x: keep the last sample per
    column (`solid` ⇒ surface y, `miss` ⇒ NaN), sort by x, and return
    `(x, y_up)` with y flipped up-positive to match the figure frame. Plotting
    the result with `steps-post` stitches the per-column samples into one
    continuous ground line.
    """
    prof = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            x = float(row["x"])
            st = (row.get("state") or "").strip()
            if st == "solid":
                prof[x] = -float(row["y"])  # Vello y-down ⇒ up positive
            elif st == "miss":
                prof[x] = float("nan")  # a hole: break the line
            # `unknown` is never emitted by the Rust side; ignore defensively.
    if not prof:
        return None
    xs = np.array(sorted(prof.keys()))
    ys = np.array([prof[x] for x in xs])
    return xs, ys


def parse_args(argv):
    """`--targets`, `--plan`, `--terrain PATH`, `--range T0 T1`, PATH [OUT.png].

    `--targets` draws the profile command (`tPLLLx/y`, the old 5-curve panel);
    `--plan` additionally draws the placement law's own aim (`planLx/y`);
    `--terrain` adds the spatial terrain-profile panel. They are separate
    switches so each panel can keep the legacy line count when that is what the
    reader expects.
    """
    targets = False
    show_plan = False
    t_range = None
    terrain_path = None
    rest = []
    i = 0
    while i < len(argv):
        a = argv[i]
        if a == "--targets":
            targets = True
            i += 1
        elif a == "--plan":
            show_plan = True
            i += 1
        elif a == "--terrain":
            if i + 1 >= len(argv):
                sys.exit("--terrain needs a path: --terrain terrain.csv")
            terrain_path = argv[i + 1]
            i += 2
        elif a == "--range":
            if i + 2 >= len(argv):
                sys.exit("--range needs two numbers: --range T0 T1")
            t_range = (float(argv[i + 1]), float(argv[i + 2]))
            i += 3
        else:
            rest.append(a)
            i += 1
    return rest, targets, show_plan, t_range, terrain_path


def main():
    args, targets, show_plan, t_range, terrain_path = parse_args(sys.argv[1:])
    if len(args) < 1:
        sys.exit(__doc__)
    path = args[0]
    out = args[1] if len(args) > 1 else path.rsplit(".", 1)[0] + ".p3.png"
    terrain = load_terrain(terrain_path) if terrain_path else None
    (
        t,
        hip,
        lft,
        rft,
        gl,
        gr,
        lt,
        rt,
        plan_l,
        plan_r,
        vx,
        vcmd,
        v_filt,
        v_des,
        gnd,
    ) = load(path, targets)

    # Optional window: everything below (curves, shading, summary) sees only
    # [t0, t1]. Used to zoom on transients (e.g. the 0–2.5 s entry where the
    # body leaves the boost and the speed runs away).
    if t_range is not None:
        t0, t1 = t_range
        m = (t >= t0) & (t <= t1)
        if not m.any():
            sys.exit(f"no rows in {t_range[0]}..{t_range[1]} s (data {t[0]:.2f}..{t[-1]:.2f})")

        def win(a):
            return None if a is None else a[m]

        t, hip, lft, rft = t[m], hip[m], lft[m], rft[m]
        gl, gr = gl[m], gr[m]
        lt, rt = win(lt), win(rt)
        plan_l, plan_r = win(plan_l), win(plan_r)
        vx, vcmd, v_filt, v_des = win(vx), win(vcmd), win(v_filt), win(v_des)
        gnd = win(gnd)

    # Three time-domain panels share the time axis; the optional terrain-profile
    # panel is spatial (world x, not time), so it gets its own, independent axis.
    nrows = 4 if terrain is not None else 3
    fig = plt.figure(figsize=(14, 12.5 if terrain is not None else 9.8))
    gs = fig.add_gridspec(nrows, 1)
    ax1 = fig.add_subplot(gs[0])
    ax2 = fig.add_subplot(gs[1], sharex=ax1)
    ax3 = fig.add_subplot(gs[2], sharex=ax1)
    ax_terrain = fig.add_subplot(gs[3]) if terrain is not None else None

    # Phase shading. A tick can be in exactly one of three states, and they must
    # be DISTINGUISHABLE at a glance — the old plot only drew the two swing
    # signals, so everything else was blank and "double support" (normal, 6 % of
    # a flat walk) looked identical to "no support at all" (a real fault):
    #
    #   left swing   pink
    #   right swing  blue
    #   DOUBLE SUPPORT  grey      — both feet down, the normal handover seam
    #   NO SUPPORT      red hatch — physics reports `grounded == 0` while a gait
    #                               phase is still assigned: the foot is not
    #                               holding the ground
    #
    # The swing fills go down first, then double support, then the fault layer on
    # top, so a no-support tick inside a double-support run still reads as red.
    def spans(ax, sig, color, alpha, hatch=None):
        d = np.diff(np.concatenate(([0], sig, [0])))
        for a, b in zip(np.where(d == 1)[0], np.where(d == -1)[0]):
            ax.axvspan(
                t[a], t[min(b, len(t) - 1)], color=color, alpha=alpha, lw=0, hatch=hatch
            )

    def shade(ax, legend=False):
        spans(ax, gl, "#ffc2d1", 0.35)
        spans(ax, gr, "#bfd4ff", 0.35)
        spans(ax, ((gl == 0) & (gr == 0)).astype(int), "#adb5bd", 0.55)
        if gnd is not None:
            spans(ax, (gnd == 0).astype(int), "#e03131", 0.55, hatch="///")
        if legend:
            from matplotlib.patches import Patch

            handles = [
                Patch(facecolor="#ffc2d1", alpha=0.6, label="left swing"),
                Patch(facecolor="#bfd4ff", alpha=0.6, label="right swing"),
                Patch(facecolor="#adb5bd", alpha=0.8, label="double support"),
            ]
            if gnd is not None:
                handles.append(
                    Patch(facecolor="#e03131", alpha=0.6, hatch="///", label="no support")
                )
            ax.legend(handles=handles, loc="lower left", fontsize=7, ncol=4, framealpha=0.85)

    def curves(ax, col, ylab, title=None):
        shade(ax, legend=(col == 1))  # bands first, so the curves draw on top
        ax.plot(t, hip[:, col], lw=1.4, color="k", label="hip P3")
        ax.plot(t, lft[:, col], lw=1.0, color="#d6336c", label="L foot (physics)")
        ax.plot(t, rft[:, col], lw=1.0, color="#1971c2", label="R foot (physics)")
        if show_plan and plan_l is not None:
            # The placement law's OWN target (DebugInfo left/right_target_x at
            # the config floor), drawn on BOTH axes together with the commanded
            # profile target so "the law aimed wrong" and "the leg did not reach
            # the aim" are visually separable. Opt-in (`--plan`) so a plain
            # `--targets` plot keeps the legacy five curves per panel.
            # Same hue per side as the physics foot (left = pink family,
            # right = blue family); only the line style/weight distinguishes
            # physics / actuator / dcm, so a side is one colour.
            ax.plot(t, plan_l[:, col], lw=1.2, ls=":", color="#8a1c42", label="L dcm")
            ax.plot(t, plan_r[:, col], lw=1.2, ls=":", color="#0b3d66", label="R dcm")
        if targets:
            ax.plot(
                t,
                lt[:, col],
                lw=0.8,
                ls="--",
                color="#d6336c",
                alpha=0.7,
                label="L actuator",
            )
            ax.plot(
                t,
                rt[:, col],
                lw=0.8,
                ls="--",
                color="#1971c2",
                alpha=0.7,
                label="R actuator",
            )
        ax.grid(alpha=0.3)
        ax.legend(loc="upper left", ncol=3)
        ax.set_ylabel(ylab)
        if title:
            ax.set_title(title)

    curves(ax1, 0, "x (px)", f"Hip + feet position vs time — {path}")
    curves(ax2, 1, "y (px, up +)")
    # Hip x-velocity panel: measured P3vx (black) vs fiction command (green),
    # so speed changes and brake/launch transients read directly off the plot.
    # When the harness records them (HIP_V_MIX builds), also draw the
    # PERSISTENT signals the placement law brakes against: v_filt = EMA of the
    # measured CoM velocity (the stable reality the DCM sees) and v_des = the
    # rate-limited desired command. The transient per-frame fiction (cmd_vx) is
    # drawn thin/behind; the filtered reality leads visually (thick blue).
    shade(ax3)
    ax3.plot(t, vx, lw=1.4, color="k", alpha=0.5, label="P3vx (measured)")
    if v_filt is not None:
        ax3.plot(t, v_des, lw=1.0, ls="--", color="#e8590c", label="v_des (desired cmd)")
        ax3.plot(t, v_filt, lw=2.0, color="#1971c2", label="v_filt (filtered reality)")
        ax3.plot(t, vcmd, lw=0.7, color="#2f9e44", alpha=0.6, label="cmd_vx (transient fiction)")
    else:
        ax3.plot(t, vcmd, lw=1.0, color="#2f9e44", alpha=0.8, label="cmd_vx (fiction)")
    ax3.axhline(0.0, color="gray", lw=0.6)
    ax3.grid(alpha=0.3)
    ax3.legend(loc="upper left", ncol=2)
    ax3.set_ylabel("hip vx (px/s)")
    ax3.set_xlabel("t (s)")

    # Terrain profile against DISTANCE (world x), not time: the discovery events
    # are per-column (x, surface-y) samples, so sort-by-x + step line reconstructs
    # the continuous ground. The hip and feet paths are overlaid in the same x-y
    # spatial frame — a side view of the walk over the terrain it measured.
    if terrain is not None and ax_terrain is not None:
        tx, ty = terrain
        ax_terrain.plot(
            tx, ty, drawstyle="steps-post", color="#2b8a3e", lw=1.8,
            label="terrain surface (discovered)",
        )
        ax_terrain.plot(hip[:, 0], hip[:, 1], color="k", lw=1.1, alpha=0.9, label="hip path")
        ax_terrain.plot(lft[:, 0], lft[:, 1], color="#d6336c", lw=0.8, alpha=0.8, label="L foot path")
        ax_terrain.plot(rft[:, 0], rft[:, 1], color="#1971c2", lw=0.8, alpha=0.8, label="R foot path")
        ax_terrain.grid(alpha=0.3)
        ax_terrain.legend(loc="upper left", ncol=4)
        ax_terrain.set_xlabel("world x (px, distance)")
        ax_terrain.set_ylabel("y (px, up +)")
        ax_terrain.set_title("Terrain profile vs distance (world x) + body paths")

    if t_range is not None:
        ax1.set_xlim(t_range)
        ax1.set_title(
            f"Hip + feet position vs time — {path}  [{t_range[0]:.2f}..{t_range[1]:.2f} s]"
        )

    fig.tight_layout()
    fig.savefig(out, dpi=110)

    dur = t[-1] - t[0]
    print(f"wrote {out}")
    for nm, a in (("hip", hip), ("L foot", lft), ("R foot", rft)):
        print(
            f"{nm}: x {a[0,0]:7.1f} -> {a[-1,0]:7.1f}  "
            f"y min {a[:,1].min():7.1f} max {a[:,1].max():6.1f}"
        )
    print(f"avg hip speed {(hip[-1,0]-hip[0,0])/dur:.1f} px/s over {dur:.1f} s")


if __name__ == "__main__":
    main()
