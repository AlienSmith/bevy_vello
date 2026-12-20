#!/usr/bin/env bash
# run_kneel_lottery.sh — does the character ever end up **stuck on its knee** in the
# snowball scene? Run the same scene N times and count.
#
#   tools/physics-qa/run_kneel_lottery.sh [TAG] [KEY=VALUE ...]
#
# The failure this looks for is not the ordinary one-frame give the joint guard
# allows by design. It is a foot that goes deep — the whole lower leg below the
# floor, ~40 px — and stays there, the character standing on its knee particle
# forever. It was intermittent: it needs a snow deposit to rebuild the support
# colliders while a loaded foot is on one, and whether that lands in the bad
# window depends on where the burst bits fall. So the test is a lottery, and the
# statistic is how many tickets you draw.
#
# Each ticket is a *seed* run (PARTICLE_SEED=<i>), so a hit is reproducible: rerun
# the same seed to get the same scene back and debug it, rather than fishing for it.
#
# What counts as a kneel, per run:
#
#   deep ticks   ticks with the lowest foot particle more than DEPTH_FAIL px below
#                the surface, in a row  (>= RUN_TICKS => kneel)
#
# and each run also reports the guard-miss tally, because a miss is the state the
# kneel comes from: a guarded foot that crossed a surface and armed nothing. Since
# the engine exempts a guarded joint from soft collision only WHILE armed, a miss
# now degrades to ordinary collision — the count says how often that happens.
#
# Defaults (your KEY=VALUE pairs come last, so they win):
#
#   N=6                    tickets (seeds 1..N)
#   DEPTH_FAIL=20          px below the surface that counts as deep
#   RUN_TICKS=10           consecutive deep ticks that count as stuck (~0.11 s)
#   SURFACE=312            the flat map's floor line, physics y-down
#   plus everything run_throw_scene.sh defaults: BALL+SNOW+BURST, the pitch clip,
#   WIN_HIDDEN=1
#
# Levers:
#   N=12                  more tickets (each run is ~40 s)
#   SEEDS="3 11"          explicit seeds instead of 1..N
#   SCRIPT=... SNOW_LAYER=...  passed straight through to the scene
#
# Artifacts: tmp/walker_qa/<TAG>_s<seed>.{csv,log}
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="kneel"
EXTRA=()
N=6
SEEDS=""
DEPTH_FAIL=20
RUN_TICKS=10
SURFACE=312
for a in "$@"; do
  case "$a" in
    N=*)         N="${a#N=}" ;;
    SEEDS=*)     SEEDS="${a#SEEDS=}" ;;
    DEPTH_FAIL=*) DEPTH_FAIL="${a#DEPTH_FAIL=}" ;;
    RUN_TICKS=*)  RUN_TICKS="${a#RUN_TICKS=}" ;;
    SURFACE=*)    SURFACE="${a#SURFACE=}" ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"

if [ -z "$SEEDS" ]; then
  SEEDS=$(seq 1 "$N")
fi

echo "== kneel lottery: tag=$TAG seeds=[$SEEDS]  deep=${DEPTH_FAIL}px x ${RUN_TICKS} ticks  surface y=$SURFACE"
KNEEL=0
TOTAL=0
for s in $SEEDS; do
  tag="${TAG}_s${s}"
  TOTAL=$((TOTAL + 1))
  tools/physics-qa/run_throw_scene.sh "$tag" WIN_HIDDEN=1 PARTICLE_SEED="$s" \
    ${EXTRA[@]+"${EXTRA[@]}"} >/dev/null 2>&1
  if python3 -I - "$OUTDIR/$tag.csv" "$OUTDIR/$tag.log" "$tag" \
       "$SURFACE" "$DEPTH_FAIL" "$RUN_TICKS" <<'PY'
import csv, re, sys
csv_path, log_path, tag, surface, fail_px, run_ticks = (
    sys.argv[1], sys.argv[2], sys.argv[3],
    float(sys.argv[4]), float(sys.argv[5]), int(sys.argv[6]))
rows = list(csv.DictReader(open(csv_path)))
feet = [max(float(r[c]) for c in ("PLLLy", "PRLLy")) for r in rows if r.get("PLLLy")]
hips = [float(r["P3y"]) for r in rows if r.get("P3y")]
grnd = [float(r["grounded"]) for r in rows if r.get("grounded")]
log = open(log_path, errors="ignore").read()
miss = [int(m) for m in re.findall(r"joint guard miss #(\d+)", log)]
# Longest run of consecutive ticks with a foot deeper than the budget.
best = run = 0
for f in feet:
    run = run + 1 if f > surface + fail_px else 0
    best = max(best, run)
pen = max(feet) - surface
stuck = best >= run_ticks
print(f"  s{tag.rsplit('_s', 1)[-1]:>3}  foot {pen:+6.1f} px vs surface   deep run {best:3d}   "
      f"hip max {max(hips):6.1f}   grounded {sum(grnd)/len(grnd):.2f}   "
      f"guard misses {miss[-1] if miss else 0}"
      + ("   <== KNEELED" if stuck else ""))
sys.exit(1 if stuck else 0)
PY
  then :; else KNEEL=$((KNEEL + 1)); fi
done

echo "== kneel: $KNEEL/$TOTAL"
[ "$KNEEL" -eq 0 ] || { echo "!! $KNEEL run(s) ended stuck below the surface"; exit 1; }
echo "ok: no run knelt"
