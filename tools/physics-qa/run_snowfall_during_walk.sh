#!/usr/bin/env bash
# run_snowfall_during_walk.sh — continuous snowfall under a walking character: does
# the support (and so the feet) keep rising while the snow keeps falling?
#
#   tools/physics-qa/run_snowfall_during_walk.sh [TAG] [KEY=VALUE ...] [--stand]
#
# The README's "Continuous snowfall: the support rises under the walker"
# (`snowrise_walk2`) run in one command, plus a rise analysis. `SNOW_TRIGGER_MODE=fall`
# spreads the deposit evenly over a strip around the lower foot so the ground the
# walker is about to step on rises too — with the default per-foot mode a moving foot
# leaves its mound behind and the character never climbs.
#
# Defaults (mirror the README; your KEY=VALUE pairs come last, so they win):
#
#   MAP=flat (chosen from outside like run_jump_during_walk.sh: a caller `MAP=fbm`
#   or an exported `MAP=fbm`), SNOW=1 SNOW_LAYER=60 SPAWN_Y=20
#   SCRIPT=plans/walk240_script.json          walk at 120 px/s for 15 s
#   JOINT_GUARD=1 GUARD_LOG=1
#   SNOW_TRIGGER=1 SNOW_TRIGGER_SECS=12       snowfall window: t=1..13
#   SNOW_TRIGGER_MODE=fall                    spread over a strip, not at each foot
#   SNOW_TRIGGER_AREA=1200                    px² per tick, in TOTAL
#   DEPOSIT_BUDGET=1200                       >= SNOW_TRIGGER_AREA or the backlog never drains
#   SNOW_FALL_BEHIND=100 SNOW_FALL_AHEAD=1300 strip must cover the ground ahead
#   WIN_HIDDEN=1
#
# `--stand` swaps to the standing variant (`snowrise_stand`): `plans/stop_script.json`,
# window at t=3, the default 200 px²/tick, and the default 100/200 strip + 200 budget.
#
# Read the artifacts: tmp/walker_qa/<TAG>.hips_feet.png (second panel: hip and feet y,
# up is more negative) and the log's `snow: support rose X px in one rebuild` lines.
#
# Exit: non-zero when the feet do not climb (see RISE_MIN, default 20 px) or the body
# spends more than MAX_AIR of the window airborne. The README notes the walking run
# goes erratic around t≈14 — the window ends at 13, so a well-behaved run does not see
# it; the mode column in the table says which side a run landed on.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="snowfall"
EXTRA=()
STAND=0
RISE_MIN=20
MAX_AIR=0.30
for a in "$@"; do
  case "$a" in
    --stand) STAND=1 ;;
    RISE_MIN=*) RISE_MIN="${a#RISE_MIN=}" ;;
    MAX_AIR=*) MAX_AIR="${a#MAX_AIR=}" ;;
    -h|--help) sed -n '2,38p' "$0"; exit 0 ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

# The walk defaults and the stand defaults differ; both leave every knob overridable
# because the caller's KEY=VALUE pairs are appended after them.
if [ "$STAND" = 1 ]; then
  DEFAULTS=(
    "SNOW=1" "SNOW_LAYER=60" "SPAWN_Y=20"
    "SCRIPT=plans/stop_script.json"
    "JOINT_GUARD=1"
    "SNOW_TRIGGER=3" "SNOW_TRIGGER_SECS=12" "SNOW_TRIGGER_MODE=fall"
    "SNOW_TRIGGER_AREA=200"
    "WIN_HIDDEN=0"
  )
else
  DEFAULTS=(
    "SNOW=1" "SNOW_LAYER=60" "SPAWN_Y=20"
    "SCRIPT=plans/walk240_script.json"
    "JOINT_GUARD=1" "GUARD_LOG=1"
    "SNOW_TRIGGER=1" "SNOW_TRIGGER_SECS=12" "SNOW_TRIGGER_MODE=fall"
    "SNOW_TRIGGER_AREA=1200" "DEPOSIT_BUDGET=1200"
    "SNOW_FALL_BEHIND=100" "SNOW_FALL_AHEAD=1300"
    "WIN_HIDDEN=0"
  )
fi

# `MAP` is chosen from outside, like run_jump_during_walk.sh does: either a
# caller `MAP=fbm`, or an exported `MAP=fbm tools/...`, and only `flat` when
# neither set it. It is not in DEFAULTS so the caller always has the last word.
if ! printf '%s\n' ${EXTRA[@]+"${EXTRA[@]}"} | grep -q '^MAP='; then
  DEFAULTS+=("MAP=${MAP:-flat}")
fi

echo "== snowfall: tag=$TAG mode=$([ "$STAND" = 1 ] && echo stand || echo walk)"
tools/physics-qa/run_walker_qa.sh "$TAG" "${DEFAULTS[@]}" ${EXTRA[@]+"${EXTRA[@]}"}

LOG="tmp/walker_qa/$TAG.log"
# A script that fails to parse is swallowed into keyboard intent: the run never
# self-exits (the 600 s backstop kills it) and the scene is not the commanded one.
# Say so instead of analysing a keyboard run.
if grep -qE "parse failed:.*falling back to keyboard intent" "$LOG"; then
  echo "!! the command script did not parse — walker_qa fell back to keyboard intent:" >&2
  grep -E "parse failed" "$LOG" >&2
  echo "!! fix the script or pass SCRIPT=<a valid track> (cells: stand/move/boost/jump/mocap)" >&2
  exit 2
fi
CSV="tmp/walker_qa/$TAG.csv"
echo "== snowfall rise analysis ($CSV)"
python3 - "$CSV" "$LOG" "$RISE_MIN" "$MAX_AIR" <<'EOF'
import csv, math, re, sys

csv_path, log_path = sys.argv[1], sys.argv[2]
rise_min, max_air = float(sys.argv[3]), float(sys.argv[4])

rows = list(csv.DictReader(open(csv_path)))
if not rows:
    sys.exit("empty csv")

def num(r, k):
    try:
        return float(r[k])
    except (KeyError, ValueError):
        return float("nan")

log = open(log_path, errors="ignore").read()
m = re.search(r"snow: trigger window t=([\d.]+)\.\.([\d.]+)", log)
if m:
    w0, w1 = float(m.group(1)), float(m.group(2))
else:
    # No window line: fall back to the first..last row so the table is still useful.
    w0, w1 = num(rows[0], "t"), num(rows[-1], "t")
    print("  (no `snow: trigger window` line in the log — is SNOW_TRIGGER set?)")

# `snow: support rose X px in one rebuild (new maximum)` — the largest single-rebuild
# step the support made, and how many rebuilds said the support actually moved.
rose = [float(x) for x in re.findall(r"support rose ([\d.]+) px", log)]
moved = len(re.findall(r"support moved", log))
held = len(re.findall(r"support held", log))

def feet_y(r):
    return (num(r, "PLLLy") + num(r, "PRLLy")) / 2.0

win = [r for r in rows if w0 <= num(r, "t") <= w1]
if not win:
    sys.exit(f"no telemetry rows inside the window t={w0:.2f}..{w1:.2f}")

base = win[0]
base_feet, base_hip = feet_y(base), num(base, "P3y")
# Rise is measured upward: physics y is down, so smaller = higher.
peak_feet = min(feet_y(r) for r in win)
peak_hip = min(num(r, "P3y") for r in win)

# Per-second table over the window.
print(f"  window t={w0:.2f}..{w1:.2f}  {len(win)} ticks")
print(f"    {'t':>6} {'hip_y':>7} {'feet_y':>7} {'grounded':>8} {'mode':>9}")
sec_marks = [w0 + i for i in range(int(math.floor(w0)), int(math.ceil(w1)) + 1)]
for s in sec_marks:
    near = min(win, key=lambda r: abs(num(r, "t") - s))
    if abs(num(near, "t") - s) > 0.5:
        continue
    print(f"    {num(near,'t'):6.2f} {num(near,'P3y'):7.1f} {feet_y(near):7.1f} "
          f"{int(num(near,'grounded')):8d} {near.get('mode','?'):>9}")

air = sum(1 for r in win if int(num(r, "grounded")) == 0) / len(win)
print(f"  window start: feet {base_feet:.1f}, hip {base_hip:.1f}")
print(f"  window peak:  feet {peak_feet:.1f}, hip {peak_hip:.1f}")
print(f"  feet rise {base_feet - peak_feet:+.1f} px   hip rise {base_hip - peak_hip:+.1f} px"
      f"   airborne {air:.2f}")
if rose:
    print(f"  support rebuilds: {moved} moved, {held} held, largest single-rebuild rise"
          f" {max(rose):.2f} px")
else:
    print("  support rebuilds: no `support rose` line (support never moved?)")

# Verdict.
ok = True
if base_feet - peak_feet < rise_min:
    print(f"  FAIL: feet rose {base_feet - peak_feet:.1f} px, want >= {rise_min:.0f}")
    ok = False
if air > max_air:
    print(f"  FAIL: airborne {air:.2f} of the window, want <= {max_air:.2f}")
    ok = False
if ok:
    print(f"  ✓ the feet climbed {base_feet - peak_feet:.1f} px under continuous snowfall")
sys.exit(0 if ok else 1)
EOF

echo "== artifacts: $CSV  tmp/walker_qa/$TAG.hips_feet.png  $LOG"
