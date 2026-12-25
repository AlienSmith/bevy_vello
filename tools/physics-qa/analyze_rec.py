#!/usr/bin/env python3
"""Analyze a walker_qa recording (rec.csv + optional rec.terrain.csv).

Built to test the "pinning feet to the ground on a backward walk after
stepping onto a stair" report. It checks:

  1. When the command reverses (forward -> backward).
  2. Whether the gait controller keeps alternating swing legs during the
     backward walk, or gets stuck in double support.
  3. Whether the commanded foot targets (`tPLLL*`/`tPRLL*`) and the
     placement-law aims (`planL*`/`planR*`) keep updating, or freeze at
     the last planted location -- the smoking gun for stale commands.
  4. The foot-to-hip reach offset and foot clearance above the local
     terrain surface while walking backward.
  5. The release "snap": hip y jumping when the input is let go.

Usage: tools/physics-qa/analyze_rec.py [rec.csv] [rec.terrain.csv]
Read the CSV in physics y-down: +x forward for facing>0, +y down (smaller
y = higher). Foot clearance = terrain_y - foot_y (positive = above floor).
"""
import csv
import math
import statistics
import sys
from collections import Counter

CSV = sys.argv[1] if len(sys.argv) > 1 else "tmp/walker_qa/rec.csv"
TERRAIN = sys.argv[2] if len(sys.argv) > 2 else "tmp/walker_qa/rec.terrain.csv"


def num(row, key):
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return math.nan


def load_terrain(path):
    """Latest solid y per world column: static-map support profile."""
    surf = {}
    try:
        rows = list(csv.DictReader(open(path)))
    except OSError:
        return surf
    for r in rows:
        if r["state"] == "solid":
            surf[round(float(r["x"]), 1)] = float(r["y"])
    return surf


def ground_at(surf, x):
    if not surf:
        return math.nan
    c = min(surf, key=lambda v: abs(v - x))
    return surf[c]


def find_reversal(rows):
    """Index of the first tick whose cmd_vx turns strongly negative after
    the run has commanded a strong forward walk (tolerating the zero tick
    that the ramp passes through at the reversal)."""
    saw_forward = False
    for i, r in enumerate(rows):
        v = num(r, "cmd_vx")
        if v > 20:
            saw_forward = True
        elif saw_forward and v < -20:
            return i
    return None


def freeze_report(rows, i0, i1, col):
    """Distinct rounded values of a target column over [i0, i1] and the
    longest single-value span."""
    first, last = {}, {}
    for i in range(i0, i1 + 1):
        v = num(rows[i], col)
        if math.isnan(v):
            continue
        v = round(v, 1)
        first.setdefault(v, i)
        last[v] = i
    if not first:
        return None
    longest = max(first, key=lambda v: last[v] - first[v] + 1)
    return {
        "n_distinct": len(first),
        "lo": min(first),
        "hi": max(first),
        "longest_val": longest,
        "longest_span": (first[longest], last[longest]),
        "longest_len": last[longest] - first[longest] + 1,
    }


def airborne_runs(rows, key="grounded", want="0"):
    runs, start = [], None
    for i, r in enumerate(rows):
        hit = (num(r, key) == 0.0) if want == "0" else (math.nan_to_num(num(r, key)) > 0)
        if hit and start is None:
            start = i
        elif not hit and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, len(rows) - 1))
    return runs


def squash_report(rows, surf):
    """Detect vertical 'squash': the hip dipping toward the ground surface
    underneath it while a foot is still grounded (hip-to-surface height
    falling well below the normal walking height)."""
    if not surf:
        return
    n = len(rows)
    hip_above = [math.nan] * n
    grounded = [num(r, "grounded") == 1.0 for r in rows]
    for i, r in enumerate(rows):
        g = ground_at(surf, num(r, "P3x"))
        if not math.isnan(g):
            hip_above[i] = num(r, "P3y") - g  # negative (y-down): hip is above
    vals = [hip_above[i] for i in range(n)
            if grounded[i] and not math.isnan(hip_above[i])]
    if not vals:
        return
    normal = statistics.median(vals)                    # e.g. -88.5
    thr = normal + 0.20 * abs(normal)                   # 20% downward crunch
    print("\n== squash check (hip height above ground surface) ==")
    print(f"  baseline hip_above (median, grounded) = {normal:.1f}px  "
          f"({abs(normal):.1f}px above surface)")
    print(f"  squash threshold = {thr:.1f}px  "
          f"(hip_above above this = hip dropped >20% toward feet)")

    runs, start = [], None
    for i in range(n):
        q = (not math.isnan(hip_above[i])) and grounded[i] and hip_above[i] > thr
        if q and start is None:
            start = i
        elif not q and start is not None:
            runs.append((start, i - 1))
            start = None
    if start is not None:
        runs.append((start, n - 1))
    runs = [(a, b) for a, b in runs if b - a >= 2]
    if not runs:
        print("  no squash found")
        return
    for i0, i1 in runs:
        # deepest = largest hip_above (closest to 0, y-down)
        wi = max(range(i0, i1 + 1), key=lambda i: hip_above[i])
        deep = hip_above[wi]
        r = rows[wi]
        hx, hy = num(r, "P3x"), num(r, "P3y")
        print(f"  squash i={i0}..{i1}  "
              f"t={num(rows[i0], 't'):.3f}..{num(rows[i1], 't'):.3f}s  "
              f"deepest@{wi} hip_above={deep:.1f}px  "
              f"crunch={deep - normal:.1f}px  mode={rows[i0]['mode']}")
        for name, ix, iy in [("L", "PLLLx", "PLLLy"), ("R", "PRLLx", "PRLLy")]:
            x, y = num(r, ix), num(r, iy)
            g = ground_at(surf, x)
            print(f"    {name} foot=({x:.1f},{y:.1f}) surface={g:.1f} "
                  f"clearance={g - y:+.1f}px  leglen={math.hypot(x - hx, y - hy):.0f}px")
        print(f"    targets: tP3=({num(r, 'tP3x'):.0f},{num(r, 'tP3y'):.0f})  "
              f"tL=({num(r, 'tPLLLx'):.0f},{num(r, 'tPLLLy'):.0f})  "
              f"tR=({num(r, 'tPRLLx'):.0f},{num(r, 'tPRLLy'):.0f})")


def main():
    rows = list(csv.DictReader(open(CSV)))
    surf = load_terrain(TERRAIN)
    print(f"CSV: {CSV}  rows={len(rows)}  "
          f"t={num(rows[0], 't'):.4f}..{num(rows[-1], 't'):.4f}s")

    # --- mode / command timeline --------------------------------------
    print("\n== mode transitions ==")
    prev = None
    for i, r in enumerate(rows):
        if r["mode"] != prev:
            print(f"  i={i} t={num(r, 't'):.3f} mode={r['mode']} "
                  f"cmd_vx={num(r, 'cmd_vx'):.0f} P3x={num(r, 'P3x'):.1f} "
                  f"P3y={num(r, 'P3y'):.1f}")
            prev = r["mode"]

    squash_report(rows, surf)

    rev = find_reversal(rows)
    if rev is None:
        print("\n(no forward->backward reversal found)")
        return
    # backward walk ends when cmd_vx returns to ~0
    end = len(rows) - 1
    for i in range(rev, len(rows)):
        if abs(num(rows[i], "cmd_vx")) < 1 and i > rev + 30:
            end = i - 1
            break
    print(f"\n== reversal at i={rev} t={num(rows[rev], 't'):.3f}: "
          f"cmd_vx {num(rows[rev - 1], 'cmd_vx'):.0f} -> "
          f"{num(rows[rev], 'cmd_vx'):.0f} ==")
    print(f"== backward walk i={rev}..{end}  "
          f"t={num(rows[rev], 't'):.3f}..{num(rows[end], 't'):.3f}s ==")

    seg = rows[rev:end + 1]
    print("\n-- gait during backward walk --")
    print("  (gait_l,gait_r) counts:", dict(Counter(
        (r["gait_l"], r["gait_r"]) for r in seg)))
    print("  grounded counts:", dict(Counter(r["grounded"] for r in seg)))

    print("\n-- commanded targets: frozen? (one value => stale command) --")
    for col in ["tPLLLx", "tPLLLy", "tPRLLx", "tPRLLy",
                "planLx", "planLy", "planRx", "planRy"]:
        fr = freeze_report(rows, rev, end, col)
        if not fr:
            print(f"  {col}: all NaN")
            continue
        print(f"  {col}: distinct={fr['n_distinct']:2d}  range="
              f"[{fr['lo']:.1f}, {fr['hi']:.1f}]  longest single value="
              f"{fr['longest_val']:.1f} over i={fr['longest_span'][0]}.."
              f"{fr['longest_span'][1]} ({fr['longest_len']} ticks)")

    # --- feet dragged at max reach toward stale target ----------------
    print("\n-- body vs stale targets (forward/back reach) --")
    for i in range(rev, end + 1, max(1, (end - rev) // 8)):
        r = rows[i]
        print(f"  i={i:4d} t={num(r, 't'):5.2f} P3x={num(r, 'P3x'):7.1f}  "
              f"tL={num(r, 'tPLLLx'):6.1f} tR={num(r, 'tPRLLx'):6.1f}  "
              f"Lx={num(r, 'PLLLx'):7.1f} Rx={num(r, 'PRLLx'):7.1f}")

    off_l = [num(rows[i], "PLLLx") - num(rows[i], "P3x")
             for i in range(rev, end + 1)]
    off_r = [num(rows[i], "PRLLx") - num(rows[i], "P3x")
             for i in range(rev, end + 1)]
    print(f"  foot-hip x offset: L mean={statistics.mean(off_l):.1f} "
          f"(min {min(off_l):.1f} max {max(off_l):.1f});  "
          f"R mean={statistics.mean(off_r):.1f} "
          f"(min {min(off_r):.1f} max {max(off_r):.1f})  "
          f"[positive = feet trail behind the backward-moving hip]")

    # --- clearance above local floor ----------------------------------
    print("\n-- foot clearance above local terrain (terrain_y - foot_y, + = above) --")
    for name, ix, iy in [("L", "PLLLx", "PLLLy"), ("R", "PRLLx", "PRLLy")]:
        cl = []
        for i in range(rev, end + 1):
            x, y = num(rows[i], ix), num(rows[i], iy)
            g = ground_at(surf, x)
            if not math.isnan(g):
                cl.append(g - y)
        if cl:
            print(f"  {name}: mean={statistics.mean(cl):.1f}px  "
                  f"max={max(cl):.1f}px  min={min(cl):.1f}px  (n={len(cl)})")

    # --- release snap / jump ------------------------------------------
    print("\n-- after input release: target unfreeze + hip jump --")
    # find where mode becomes standing after the backward walk
    rel = end + 1
    for i in range(end + 1, len(rows)):
        if rows[i]["mode"] == "standing":
            rel = i
            break
    lo_y = min(num(rows[i], "P3y") for i in range(rel, len(rows)))
    hi_y = max(num(rows[i], "P3y") for i in range(rel, len(rows)))
    print(f"  standing from i={rel} t={num(rows[rel], 't'):.3f}; "
          f"P3y range after release: {hi_y:.1f} -> {lo_y:.1f} "
          f"(rise {hi_y - lo_y:.1f}px)")
    for i in range(rel, min(rel + 45, len(rows)), 3):
        r = rows[i]
        print(f"  i={i:4d} t={num(r, 't'):5.2f} P3y={num(r, 'P3y'):6.1f} "
              f"L=({num(r, 'PLLLx'):6.1f},{num(r, 'PLLLy'):6.1f}) "
              f"R=({num(r, 'PRLLx'):6.1f},{num(r, 'PRLLy'):6.1f}) "
              f"tLx={num(r, 'tPLLLx'):6.1f} tRx={num(r, 'tPRLLx'):6.1f}")


if __name__ == "__main__":
    main()
