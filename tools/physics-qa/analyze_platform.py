#!/usr/bin/env python3
"""Platform-game QA: did the walker hop onto the platform, walk it, drop off,
and take the next hop from the floor?

    tools/physics-qa/analyze_platform.py tmp/walker_qa/<tag>.csv

The layout comes from the same env keys the map uses (`PLAT_X`,
`PLAT_HALF_W`, `PLAT_RISE`), defaulting to the map's defaults, so a tuned run
and its analysis stay in sync:

    tools/physics-qa/run_jump_during_walk.sh oneplat MAP=platforms PLAT_X=540
    PLAT_X=540 python3 tools/physics-qa/analyze_platform.py tmp/walker_qa/oneplat.csv
"""

import csv
import os
import sys

FLOOR = 312.0
CENTER = float(os.environ.get("PLAT_X", "535"))
HALF_W = float(os.environ.get("PLAT_HALF_W", "80"))
RISE = float(os.environ.get("PLAT_RISE", "20"))
TOP = FLOOR - RISE
SPAN = (CENTER - HALF_W, CENTER + HALF_W)
FOOT_MARGIN = 8.0
FOOT_COLS = ("PLLL", "PRLL")

rows = list(csv.DictReader(open(sys.argv[1])))


def f(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError):
        return float("nan")


def stance(r, i):
    return (r["gait_l"], r["gait_r"])[i] == "0"


def support_feet(r):
    """(foot_x, foot_y) for every stance foot this tick.

    On the hop's release tick both feet are emitted as flight (`gait_* = 1`)
    while the body is still grounded, so fall back to the lower foot particle
    when no stance flag is set — it is the support the flight left from.
    """
    out = []
    for i in range(2):
        y = f(r, FOOT_COLS[i] + "y")
        if stance(r, i) and y == y:
            out.append((f(r, FOOT_COLS[i] + "x"), y))
    if not out:
        feet = [(f(r, c + "x"), f(r, c + "y")) for c in FOOT_COLS]
        feet = [(x, y) for x, y in feet if y == y]
        if feet:
            out.append(max(feet, key=lambda fx: fx[1]))
    return out


def on_platform(r):
    if f(r, "grounded") != 1.0:
        return False
    return any(
        abs(fy - TOP) <= 3.5 and SPAN[0] - FOOT_MARGIN <= fx <= SPAN[1] + FOOT_MARGIN
        for fx, fy in support_feet(r)
    )


def on_floor(r):
    if f(r, "grounded") != 1.0:
        return False
    return any(fy >= 305.0 for _, fy in support_feet(r))


plat = [i for i, r in enumerate(rows) if on_platform(r)]
floor_ = [i for i, r in enumerate(rows) if on_floor(r)]

# Airborne runs (same rule as run_jump_during_walk.sh).
runs, cur = [], None
for i, r in enumerate(rows):
    if f(r, "grounded") == 0.0:
        cur = [i, i] if cur is None else [cur[0], i]
    elif cur is not None:
        runs.append(tuple(cur))
        cur = None
if cur is not None:
    runs.append(tuple(cur))

jumps = []
for i0, i1 in runs:
    if i1 - i0 + 1 < 2:
        continue
    apex = min(f(r, "P3y") for r in rows[i0:i1 + 1])
    base = f(rows[i0 - 1], "P3y") if i0 > 0 else f(rows[i0], "P3y")
    if base - apex <= 2.0:
        continue
    before = rows[i0 - 1] if i0 > 0 else rows[i0]
    feet = [fy for _, fy in support_feet(before)]
    base_support = max(feet) if feet else float("nan")
    jumps.append(
        {
            "t": f(rows[i0], "t"),
            "t1": f(rows[i1], "t"),
            "rise": base - apex,
            "hipx0": f(rows[i0], "P3x"),
            "hipx1": f(rows[i1], "P3x"),
            "base_support": base_support,
            "on_floor": base_support >= 305.0,
            "on_platform": abs(base_support - TOP) <= 4.0,
        }
    )

print(f"platform: x {SPAN[0]:.0f}..{SPAN[1]:.0f}, top y {TOP:.0f} ({RISE:.0f} px above the floor)")
print(f"rows={len(rows)}  t={f(rows[0], 't'):.2f}..{f(rows[-1], 't'):.2f}")
if plat:
    print(f"on-platform ticks: {len(plat)}  t {f(rows[plat[0]], 't'):.2f}..{f(rows[plat[-1]], 't'):.2f}")
else:
    print("on-platform ticks: 0")
print(f"on-floor ticks: {len(floor_)}")
print("jumps:")
for k, j in enumerate(jumps, 1):
    if j["on_platform"]:
        where = "platform"
    elif j["on_floor"]:
        where = "floor"
    else:
        where = f"support y={j['base_support']:.0f}"
    print(
        f"  {k}: t {j['t']:.2f}..{j['t1']:.2f}  rise {j['rise']:.1f}  "
        f"hip x {j['hipx0']:.0f}->{j['hipx1']:.0f}  takeoff from {where}"
    )

ok = True


def check(name, cond, detail=""):
    global ok
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f" - {detail}" if detail else ""))
    ok = ok and cond


print("checks:")
if not jumps:
    check("found the first scripted jump", False)
else:
    j1 = jumps[0]
    after = [i for i in plat if f(rows[i], "t") > j1["t1"] - 0.05]
    check(
        "jump 1 lands on the platform",
        bool(after),
        f"first on-platform tick t={f(rows[after[0]], 't'):.2f} (hip x {f(rows[after[0]], 'P3x'):.0f})"
        if after
        else "never supported at platform height after the flight",
    )
    check(
        "walks on the platform",
        len(after) >= 20,
        f"{len(after)} ticks (~{len(after) / 90.0:.2f} s)",
    )
    j2 = next((j for j in jumps if j["t"] > 6.0), None)
    check("found the second scripted jump", j2 is not None)
    if j2 is not None:
        check(
            "second jump takes off from the floor",
            j2["on_floor"],
            f"support y={j2['base_support']:.0f} at t={j2['t']:.2f}",
        )
        last_plat_t = f(rows[plat[-1]], "t") if plat else None
        mid = (
            [
                i
                for i in floor_
                if last_plat_t is not None
                and last_plat_t < f(rows[i], "t") < j2["t"]
            ]
            if plat
            else []
        )
        check(
            "dropped to the floor before the second jump",
            len(mid) >= 10,
            f"{len(mid)} floor ticks between t={last_plat_t:.2f} and {j2['t']:.2f}"
            if plat
            else "never on the platform",
        )

sys.exit(0 if ok else 1)
