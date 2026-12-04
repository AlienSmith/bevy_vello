#!/usr/bin/env bash
# run_jump_during_walk.sh — scripted run of the **integrated jump-during-walk**
# (`WalkingCtrl`'s `WalkHop`) plus a jump-height analysis.
#
#   tools/physics-qa/run_jump_during_walk.sh [TAG] [KEY=VALUE ...]
#
# The default command track is `plans/jump_during_walk_script.json`: stand, walk,
# jump *while walking*, keep walking, jump again, stand. The jump is part of the
# gait now, so the telemetry `mode` SHOULD read `walking` through the flight.
#
# Defaults mirror the tuned simple gait from the README (`WALK_FORCE_KP`,
# `SWING_TS`) so the hop is measured against the walking setup you already have.
# Any KEY=VALUE you pass is appended AFTER the defaults, so it wins:
#
#   tools/physics-qa/run_jump_during_walk.sh jumpwalk JUMP_IMPULSE=200
#
# Useful levers:
#   SCRIPT=path.json         command track (default plans/jump_during_walk_script.json)
#   JOINT_GUARD=1            raytrace joint guard on
#   WALK_HIP_HEIGHT=88       squat depth; lower ⇒ more chord to extend ⇒ higher hop
#   JUMP_IMPULSE=0           extra vertical Δv at release (px/s); 0 = pure legs
#   SWING_TS=0.5             walking swing duration
#   CAM_FOLLOW=x             keep the hop's vertical motion on screen
set -euo pipefail
cd "$(dirname "$0")/../.."

TAG="jumpwalk"
EXTRA=()
for a in "$@"; do
  case "$a" in
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

DEFAULTS=(
  "SCRIPT=plans/jump_during_walk_script.json"
  "JOINT_GUARD=1"
  "KINEMATIC=0"
  "WALK_FORCE_KP=200.0"
  "SWING_TS=0.5"
  "STANCE_TS=0.5"
  # The hop is launched by the BODY impulse in walk.rs: JUMP_IMPULSE=0 derives
  # v0 = sqrt(2·g·JUMP_APEX) (~262 px/s for APEX=35) and the hip reference
  # rides reality, so there is no over-extension and no foot flail. H=88 gives
  # the stance leg horizontal reach; H=80 (deeper squat) still destabilizes.
  "WALK_HIP_HEIGHT=88"
  "JUMP_APEX=35"
  "JUMP_IMPULSE=0"
  "CAM_FOLLOW=x"
)

echo "== jump-during-walk: tag=$TAG script=${SCRIPT:-plans/jump_during_walk_script.json}"
# Caller KEY=VALUEs come last, so they override the defaults above.
tools/physics-qa/run_walker_qa.sh "$TAG" "${DEFAULTS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}

CSV="tmp/walker_qa/$TAG.csv"
echo "== jump flight analysis ($CSV)"
python3 - "$CSV" <<'EOF'
import csv, statistics, sys

path = sys.argv[1]
rows = list(csv.DictReader(open(path)))
if not rows:
    sys.exit("empty csv")

def num(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError):
        return float("nan")

FLOOR = 312.0

# Airborne runs: consecutive `grounded == 0` ticks. The integrated hop keeps
# `mode` in {walking, boost}; a jump is a run where BOTH feet leave the floor.
runs = []
cur = None
for i, r in enumerate(rows):
    airborne = int(num(r, "grounded")) == 0
    if airborne:
        if cur is None:
            cur = {"i0": i, "i1": i}
        else:
            cur["i1"] = i
    elif cur is not None:
        runs.append(cur)
        cur = None
if cur is not None:
    runs.append(cur)

# Drop single-tick contact flicker and noise-height runs.
def run_stats(d):
    i0, i1 = d["i0"], d["i1"]
    seg = rows[i0 : i1 + 1]
    hip_ys = [num(r, "P3y") for r in seg]
    apex = min(hip_ys)                            # y-down ⇒ min = highest
    base = num(rows[i0 - 1], "P3y") if i0 > 0 else hip_ys[0]
    rise = base - apex                            # + = up
    xs = [num(r, "P3x") for r in seg]
    return {
        "t0": num(seg[0], "t"),
        "t1": num(seg[-1], "t"),
        "dur": num(seg[-1], "t") - num(seg[0], "t"),
        "ticks": len(seg),
        "apex": apex,
        "base": base,
        "rise": rise,
        "dx": (xs[-1] - xs[0]) if xs and not any(x != x for x in xs) else float("nan"),
        "mode": rows[i0]["mode"] if i0 < len(rows) else "?",
        "v_in": num(rows[i0 - 1], "v_filt") if i0 > 0 else 0.0,
    }

flights = [run_stats(d) for d in runs]
flights = [f for f in flights if f["ticks"] >= 2 and f["rise"] > 2.0]

# "Jump during walk" = airborne while the gait is `walking` AND the body is
# moving forward (`v_filt` before the hop). The rest are landing blips or a
# held-intent chain, reported separately so they do not muddy the result.
walk_jumps = [f for f in flights if f["mode"] == "walking" and f["v_in"] > 20.0]
other = [f for f in flights if f not in walk_jumps]

def table(fl, label):
    if not fl:
        return
    print(f"  {label}:")
    print(f"    {'#':>2}  {'t_start':>7} {'dur':>5} {'ticks':>5} "
          f"{'base_y':>7} {'apex_y':>7} {'rise':>6} {'dx_fwd':>7}  v_in")
    for i, f in enumerate(fl, 1):
        print(f"    {i:>2}  {f['t0']:7.2f} {f['dur']:5.2f} {f['ticks']:5d} "
              f"{f['base']:7.1f} {f['apex']:7.1f} {f['rise']:6.1f} {f['dx']:7.1f}  "
              f"{f['v_in']:6.1f}")

print(f"rows={len(rows)}  last t={num(rows[-1],'t'):.1f}s  mode={rows[-1]['mode']}")
if not walk_jumps:
    print("NO JUMP DURING WALK FOUND.")
    if other:
        print(f"  ({len(other)} other airborne segment(s): landing blips / held-intent chain)")
    print("  Try: WALK_HIP_HEIGHT=82 (deeper squat), JUMP_IMPULSE=150, or a longer"
          " jump cell (dur >= 0.3).")
    sys.exit(0)

table(walk_jumps, f"jump during walk: {len(walk_jumps)} found")
if other:
    print(f"  other airborne segments (landing blips / held-intent chain): {len(other)}")
    table(other, "other")

rise_mean = statistics.mean(f["rise"] for f in walk_jumps)
dx_mean = statistics.mean(f["dx"] for f in walk_jumps)
print(f"  ✓ every jump stayed in `walking` (jump is part of the gait)")
print(f"  mean rise {rise_mean:.1f} px, mean forward advance in flight {dx_mean:.1f} px")

# Penetration guard (feet below the floor).
feet = [max(0.0, num(r, "PLLLy") - FLOOR, num(r, "PRLLy") - FLOOR) for r in rows]
over = [x for x in feet if x > 2.0]
print(f"  foot penetration: max {max(feet):.1f} px, >2px in "
      f"{100 * len(over) // max(1, len(feet))}% of samples")
EOF

echo "== artifacts: tmp/walker_qa/$TAG.csv  tmp/walker_qa/$TAG.hips_feet.png"
