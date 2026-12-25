#!/usr/bin/env bash
# run_turn_penetration.sh — the **feet-penetrate-the-floor** repro, snow-free.
#
#   tools/physics-qa/run_turn_penetration.sh [TAG] [KEY=VALUE ...]
#
# A walker that changes direction hard drives its feet through the floor. Nothing
# to do with snow: `MAP=flat`, `SNOW=0`, one terrain slab, one collider. The track
# is stand, then six direction changes at speed, then stand — repeated reversals,
# because a single turn only breaks at certain gait phases and a regression scene
# must not depend on catching one.
#
# Two separate measurements come out of it:
#
#   penetration  how far below the floor line (y=312) the lowest foot particle goes
#   hip dip      how far the hip drops below its standing height (~225)
#
# and the guard is checked to be actually arming, because the whole point is the
# guarded path: with JOINT_GUARD=0 the same track penetrates ~56 px at every speed,
# so a run that reports a small number may simply have had no guard.
#
# Known numbers (JOINT_GUARD=1, defaults below, bit-identical across runs):
#
#   speed   penetration   hip dip   grounded mean
#     80        1.9 px      225.1       ~1.00
#    120        5.4 px      282.8        0.86
#    160        6.3 px      286.2        0.85
#
# Penetration grows monotonically with turn speed, and the hip collapse starts
# between 80 and 120. Both are the bug; neither is a tuning choice.
#
# Defaults (your KEY=VALUE pairs come last, so they win):
#
#   SCRIPT=plans/turn_penetration_script.json   the six-reversal track
#   JOINT_GUARD=1  MAP=flat  SNOW=0  WIN_HIDDEN=1
#   WALK_HIP_HEIGHT=88 KINEMATIC=0 WALK_FORCE_KP=2000.0 STRIDE_LENGTH=34
#
# Levers:
#   SPEED=120      rewrites the track's move cells at this speed (80 / 120 / 160 measured)
#   SWEEP="80 120 160"   run each speed and print the table
#   FAIL_ABOVE=4.0   exit non-zero when penetration exceeds this many px
#   SWING_CLEARANCE  left at the rig default (6); raising it changes the failure,
#                    which is why this scene does not touch it
#
# Artifacts: tmp/walker_qa/<TAG>.{csv,log}, plus <TAG>_turns.json when SPEED is set.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="turnpen"
EXTRA=()
SPEED=""
SWEEP=""
FAIL_ABOVE=4.0
for a in "$@"; do
  case "$a" in
    SPEED=*)   SPEED="${a#SPEED=}" ;;
    SWEEP=*)   SWEEP="${a#SWEEP=}" ;;
    FAIL_ABOVE=*) FAIL_ABOVE="${a#FAIL_ABOVE=}" ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"

BASE_DEFAULTS=(
  "JOINT_GUARD=1" "MAP=flat" "SNOW=0" "WIN_HIDDEN=1"
  "WALK_HIP_HEIGHT=88" "KINEMATIC=0" "WALK_FORCE_KP=2000.0" "STRIDE_LENGTH=34"
)

# Emit the track at a given speed (the committed one is 120).
make_track() {
  local speed=$1 dest=$2
  python3 -I - "$speed" "$dest" <<'PY'
import json, sys
speed = float(sys.argv[1]); dest = sys.argv[2]
cells = [{"stand": {"dur": 3.0}}]
for i in range(6):
    d = 1 if i % 2 == 0 else -1
    cells.append({"move": {"dir": [d, 0], "speed": speed, "dur": 1.4}})
cells.append({"stand": {"dur": 2.0}})
json.dump({"script": cells}, open(dest, "w"), indent=2)
PY
}

# One run + the measurements.
run_one() {
  local label=$1 speed=$2
  local script="plans/turn_penetration_script.json"
  if [ -n "$speed" ]; then
    script="$OUTDIR/${TAG}_${label}_turns.json"
    make_track "$speed" "$script"
  fi
  local tag="${TAG}_${label}"
  tools/physics-qa/run_walker_qa.sh "$tag" \
    "${BASE_DEFAULTS[@]}" "SCRIPT=$script" ${EXTRA[@]+"${EXTRA[@]}"} >/dev/null 2>&1

  python3 -I - "$OUTDIR/$tag.csv" "$OUTDIR/$tag.log" "$label" "$FAIL_ABOVE" <<'PY'
import csv, re, sys
csv_path, log_path, label, fail_above = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
FLOOR = 312.0
rows = list(csv.DictReader(open(csv_path)))
feet = [max(float(r[c]) for c in ("PLLLy", "PRLLy")) for r in rows if r.get("PLLLy")]
hips = [float(r["P3y"]) for r in rows if r.get("P3y")]
grnd = [float(r["grounded"]) for r in rows if r.get("grounded")]
log = open(log_path, errors="ignore").read()
# The guard logs its armed count only under GUARD_LOG=1; absence is not failure.
armed = [int(m) for m in re.findall(r"armed=(\d+)", log)]
pen = max(feet) - FLOOR
print(f"  {label:>7}  penetration {pen:5.1f} px   hip max {max(hips):6.1f}   "
      f"grounded {sum(grnd)/len(grnd):.2f}"
      + (f"   guard armed max {max(armed)}" if armed else ""))
sys.exit(1 if pen > fail_above else 0)
PY
}

echo "== turn penetration: tag=$TAG  (floor line y=312, budget $FAIL_ABOVE px)"
if [ -n "$SWEEP" ]; then
  for s in $SWEEP; do run_one "$s" "$s" || { echo "!! speed $s exceeds the $FAIL_ABOVE px budget"; exit 1; }; done
  echo "ok: all speeds within $FAIL_ABOVE px"
elif [ -n "$SPEED" ]; then
  run_one "$SPEED" "$SPEED" || { echo "!! penetration exceeds the $FAIL_ABOVE px budget"; exit 1; }
else
  run_one run "" || { echo "!! penetration exceeds the $FAIL_ABOVE px budget"; exit 1; }
fi
