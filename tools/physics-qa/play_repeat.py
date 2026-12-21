#!/usr/bin/env python3
"""Compare repeated plays of a mocap clip tick-by-tick, hip-relative.

Replays a walker_qa CSV with two (or more) mocap segments and reports, for each
tracked particle, how far it sits from where the FIRST play put it at the same
tick, measured relative to the hip `P3` (so a constant world translation between
plays is not counted -- only a change of body *shape*).

    python3 tools/physics-qa/play_repeat.py tmp/walker_qa/run.csv

Particle map (v10 rig, from walker_control/src/telemetry.rs REALITY_PARTICLES):

    P1   chest        P2   waist        P3   hip (origin)
    P10  left elbow   P13  right elbow
    P40  left knee    P41  right knee
    PLLL left foot    PRLL right foot
    PLLA left hand    PRLA right hand

Each number is the distance, in physics px, between the two plays' hip-relative
position for that particle at the same tick into the clip:

    mean  average over the clip
    rms   sqrt(mean squared) -- weights the fast ticks
    max   worst single tick

A perfectly repeatable clip scores 0 on every particle; the numbers are effect
sizes from one run per setting, not variance estimates.
"""
import csv
import math
import statistics
import sys

# Hip-relative by construction: P3 is the origin, so it is omitted.
PARTS = ["P1", "P2", "P10", "P13", "P40", "P41", "PLLL", "PRLL", "PLLA", "PRLA"]
LABEL = {
    "P1": "chest",
    "P2": "waist",
    "P10": "L elbow",
    "P13": "R elbow",
    "P40": "L knee",
    "P41": "R knee",
    "PLLL": "L foot",
    "PRLL": "R foot",
    "PLLA": "L hand",
    "PRLA": "R hand",
}


def num(row, col):
    try:
        return float(row[col]) if row[col] else float("nan")
    except (KeyError, ValueError):
        return float("nan")


def mocap_segments(rows):
    """(first, last) row index of each contiguous `mode == mocap` span."""
    out, cur = [], None
    for i, row in enumerate(rows):
        if row["mode"] == "mocap":
            cur = [i, i] if cur is None else [cur[0], i]
        elif cur is not None:
            out.append(tuple(cur))
            cur = None
    if cur is not None:
        out.append(tuple(cur))
    return out


def hip_relative(rows, start, n, part):
    return [
        (num(rows[start + i], part + "x") - num(rows[start + i], "P3x"),
         num(rows[start + i], part + "y") - num(rows[start + i], "P3y"))
        for i in range(n)
    ]


def main(argv):
    if len(argv) != 2:
        sys.exit(__doc__)
    rows = list(csv.DictReader(open(argv[1])))
    segs = mocap_segments(rows)
    if len(segs) < 2:
        sys.exit(f"{argv[1]}: found {len(segs)} mocap segment(s); need at least two to compare")
    base = segs[0]
    for k, seg in enumerate(segs[1:], start=2):
        n = min(base[1] - base[0] + 1, seg[1] - seg[0] + 1)
        print(
            f"== play 1 (t={num(rows[base[0]], 't'):.2f}s) vs play {k} "
            f"(t={num(rows[seg[0]], 't'):.2f}s), hip-relative, {n} ticks"
        )
        print(f"{'particle':8} {'part':8} {'mean px':>9} {'rms px':>9} {'max px':>9}")
        for p in PARTS:
            if p + "x" not in rows[0]:
                continue
            a = hip_relative(rows, base[0], n, p)
            b = hip_relative(rows, seg[0], n, p)
            d = [math.hypot(ax - bx, ay - by) for (ax, ay), (bx, by) in zip(a, b)]
            rms = math.sqrt(sum(x * x for x in d) / len(d))
            print(f"{p:8} {LABEL[p]:8} {statistics.mean(d):9.3f} {rms:9.3f} {max(d):9.3f}")
        print()


if __name__ == "__main__":
    main(sys.argv)