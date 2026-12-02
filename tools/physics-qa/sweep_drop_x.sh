#!/usr/bin/env bash
# sweep_drop_x.sh — CCD drop test swept across horizontal spawn positions.
#
# Spawns the walker at DROP_Y (default 400, px above the floor) at a series of
# SPAWN_X values with the joint guard (JOINT_GUARD=1) ON, and reports per-X:
# realized foot penetration (the run_walker_qa summary), whether the CCD
# acquisition latched BOTH feet before/when they hit, and the first-touch
# foot plane height. All runs use plans/drop_script.json (5 s standing).
#
#   tools/physics-qa/sweep_drop_x.sh [X1 X2 ...]
#   XS='-2200 -1000 0 1000 2100 2350' tools/physics-qa/sweep_drop_x.sh
#
# Default X list sweeps the floor breadth (the rig's feet sit ~+140/+213 in x
# from the spawn root, so the right foot leaves the 4800 px slab past ~2187).
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
DROP_Y="${DROP_Y:-400}"
XS=(${XS:--2200 -1800 -1000 0 1000 1800 2100 2350})

echo "== CCD drop sweep: JOINT_GUARD=1, SPAWN_Y=$DROP_Y, X ∈ ${XS[*]}"
printf "%-7s %-7s %-7s %-8s %-7s %-8s\n" X pen_L pen_R over2px latched plane_y
for x in "${XS[@]}"; do
  tag="dropx_$(echo "$x" | tr -- - _)"
  tools/physics-qa/run_walker_qa.sh "$tag" \
    JOINT_GUARD=1 GUARD_LOG=1 \
    SCRIPT=plans/drop_script.json SPAWN_Y="$DROP_Y" SPAWN_X="$x" RUN_SECS=120 \
    >/dev/null 2>&1
  CSV="$ROOT/tmp/walker_qa/$tag.csv"
  LOG="$ROOT/tmp/walker_qa/$tag.log"
  [ -f "$CSV" ] || { printf "%-7s  NO_CSV\n" "$x"; continue; }
  read -r pl pr over latch plane < <(python3 - "$CSV" "$LOG" <<'PY'
import csv, re, sys
rows = list(csv.DictReader(open(sys.argv[1])))
def num(r, k): return float(r[k]) if r[k] else 0.0
def pen(r):
    try: return max(0.0, num(r,'PLLLy')-312.0, num(r,'PRLLy')-312.0)
    except KeyError: return 0.0
pl = max(pen(r) for r in rows)
pr = max(0.0, max(num(r,'PRLLy')-312.0 for r in rows))
over = 100*sum(1 for r in rows if pen(r) > 2)//max(1, len(rows))
log = open(sys.argv[2]).read()
n = log.count("LATCHED")
latched = "BOTH" if n >= 2 else ("ONE" if n == 1 else "none")
m = re.findall(r'plane_y=([-0-9.]+)', log)
plane = m[0] if m else "-"
print(f"{pl:.1f} {pr:.1f} {over} {latched} {plane}")
PY
)
  printf "%-7s %-7s %-7s %-8s %-7s %-8s\n" "$x" "$pl" "$pr" "$over" "$latched" "$plane"
done
echo "== done"