#!/usr/bin/env bash
# run_walker_qa.sh — build + run the walker_qa QA scene headless, then draw the
# hip/feet plot from its telemetry CSV (the same legacy format as every other
# harness, so plot_p3.py reads it unchanged).
#
#   tools/physics-qa/run_walker_qa.sh [TAG] [KEY=VALUE ...]
#
#   TAG                 artifact name under tmp/walker_qa/ (default: "run")
#   KEY=VALUE           env overrides forwarded to walker_qa. Known levers:
#                       WIN_HIDDEN (default 1 — no OS window; the whole
#                       pipeline still runs), ASSET_ROOT,
#                       CHARACTER_JSON=path.json / CHARACTER_SVG=path.svg /
#                       CHARACTER_ASSET=path.[json|svg] — pin WHICH rig this
#                       run loads (resolved by game_lib's CharacterAssetPaths).
#                       Default: the repo's character/v10.character.* — the
#                       same files walker_ppo trains on, so QA and training
#                       cannot silently drift onto different rigs. Pass the
#                       exact path to reproduce a given training run.
#                       SCRIPT=path.json — a command track that drives the
#                       walker and self-exits the app when the track ends,
#                       POLICY=path.json — a trained checkpoint (obs22/act5 is
#                       wired as the jump residual),
#                       CAM_FOLLOW=xy|x|none — which axes chase the hip. `xy`
#                       (default) is the walking view and *cancels a vertical
#                       hop on screen*; use `x` to see a jump's real height.
#                       CSV_PATH is fixed by the binary.
#   RUN_SECS            hard backstop kill, seconds (default 600). A scripted
#                       run exits on its own; RUN_SECS only guards a hung
#                       keyboard run.
#
# Artifacts:
#   tmp/walker_qa/<TAG>.csv            telemetry (legacy header: scalars + P-channels)
#   tmp/walker_qa/<TAG>.terrain.csv    terrain-grid DISCOVERY events (t,char,k,x,state,y)
#   tmp/walker_qa/<TAG>.upper_body.png upper-body plot (waist/chest tilt, hands, snapshot strip)
#   tmp/walker_qa/<TAG>.body.png       whole-body snapshots over the run with the floor line
#   tmp/walker_qa/<TAG>.mocap_body.png same, 12 snapshots/s over the mocap phase only (mocap runs)
#                                      (plot_body.py; re-run it with --range/--frames to zoom)
#   tmp/walker_qa/<TAG>.hips_feet.png  plot_p3.py output (hip + feet, gait bands) +
#                                      a spatial terrain-profile panel reconstructed
#                                      from the discovery events (continuous ground)
#   tmp/walker_qa/<TAG>.log            app stdout/stderr
#   stdout summary                     grounded fraction + hip/feet settle table
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="run"
ENVARGS=()
RUN_SECS="${RUN_SECS:-600}"
for a in "$@"; do
  if [[ "$a" =~ ^RUN_SECS= ]]; then
    RUN_SECS="${a#RUN_SECS=}"
  elif [[ "$a" =~ ^[A-Za-z_][A-Za-z0-9_]*= ]]; then
    ENVARGS+=("$a")
  else
    TAG="$a"
  fi
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"
CSV=$OUTDIR/$TAG.csv
TERRAIN=$OUTDIR/$TAG.terrain.csv
PNG=$OUTDIR/$TAG.hips_feet.png

BIN=$REPO/target/release/walker_qa
echo "== build walker_qa (release)"
cargo build --release -p walker_qa 2>&1 | tail -1

echo "== run: $TAG (${ENVARGS[*]:-<defaults>}) — backstop ${RUN_SECS}s"
# walker_qa writes its telemetry to tmp/walker_qa/walk.csv and its terrain
# discovery stream to tmp/walker_qa/terrain.csv; move each to the tag.
RAW_CSV=$OUTDIR/walk.csv
RAW_TERRAIN=$OUTDIR/terrain.csv
rm -f "$RAW_CSV" "$RAW_TERRAIN"
# Pin the rig explicitly: the binary resolves it as CharacterAssetPaths
# (defaults are identical), but an explicit CHARACTER_JSON makes the resolved
# path visible in the log and guards against the fallback ever drifting from
# whatever walker_ppo trained on. Env overrides come later, so a KEY=VALUE
# argument still wins over the defaults below.
CHARACTER_JSON="$REPO/examples/collision_detection/assets/character/v10.character.json"
env WIN_HIDDEN=1 ASSET_ROOT="$REPO/examples/collision_detection/assets" \
  CHARACTER_JSON="$CHARACTER_JSON" \
  ${ENVARGS[@]+"${ENVARGS[@]}"} timeout "$RUN_SECS" "$BIN" \
  > "$OUTDIR/$TAG.log" 2>&1 || true
if [ ! -f "$RAW_CSV" ]; then
  echo "no telemetry written: $RAW_CSV (see $OUTDIR/$TAG.log)" >&2
  tail -5 "$OUTDIR/$TAG.log" >&2
  exit 1
fi
# TAG=walk names the tag file onto the raw one: mv would be "same file" and
# die non-zero under set -e. Skip the move when source and dest are the same.
[ "$RAW_CSV" -ef "$CSV" ] || mv "$RAW_CSV" "$CSV"
# Terrain discovery stream is optional (absent if the grid saw nothing this run).
if [ -f "$RAW_TERRAIN" ]; then
  [ "$RAW_TERRAIN" -ef "$TERRAIN" ] || mv "$RAW_TERRAIN" "$TERRAIN"
fi
grep -E 'character assets|attached|floor|wrote' "$OUTDIR/$TAG.log" | tail -4
# Last render/physics rate sample from the app (works with WIN_HIDDEN=1 too,
# where the window title is not visible).
grep 'perf:' "$OUTDIR/$TAG.log" | tail -1 || true

echo "== plot"
# Feed the terrain discovery events so plot_p3.py can reconstruct the
# continuous ground profile (sorted by world x) in a spatial panel. The panel
# is omitted automatically when the file is missing.
if [ -f "$TERRAIN" ]; then
  python3 tools/physics-qa/plot_p3.py "$CSV" "$PNG" --terrain "$TERRAIN"
else
  python3 tools/physics-qa/plot_p3.py "$CSV" "$PNG"
fi
# Upper body (waist, chest, hands): its own image so the hip/feet plot stays readable.
# Skipped quietly for a CSV that predates the upper-body columns.
python3 tools/physics-qa/plot_upper.py "$CSV" "${PNG%.hips_feet.png}.upper_body.png" || true
# Whole-body snapshots with the floor line: shows jumps, lifted feet and crouches as they
# happened. 18 frames over the whole run; zoom with plot_body.py --range T0 T1.
python3 tools/physics-qa/plot_body.py "$CSV" "${PNG%.hips_feet.png}.body.png" --frames 18 --cols 6 || true
# A run with a mocap phase also gets a dense strip of just that phase (12 snapshots per
# second), because a fast move such as the pitch is unreadable at 3 frames per second.
if grep -q ',mocap,' "$CSV"; then
  python3 tools/physics-qa/plot_body.py "$CSV" "${PNG%.hips_feet.png}.mocap_body.png" \
    --mode mocap --fps 12 --cols 6 || true
fi

echo "== standing summary"
python3 - "$CSV" <<'EOF'
import csv, statistics, sys
rows = list(csv.DictReader(open(sys.argv[1])))
def num(r, k): return float(r[k]) if r[k] else 0.0
if not rows:
    sys.exit("empty csv")
tail = rows[-90:]
print(f"t={num(rows[-1],'t'):.1f}s mode={rows[-1]['mode']} "
      f"grounded={sum(int(r['grounded']) for r in rows)/len(rows):.2f}")
print(f"hip y last-1s mean {statistics.mean(num(r,'P3y') for r in tail):.1f} "
      f"(physics y-down; smaller = higher)")
print(f"feet y last-1s mean {statistics.mean((num(r,'PLLLy')+num(r,'PRLLy'))/2 for r in tail):.1f}")
print(f"hip x last-1s drift: {min(num(r,'P3x') for r in tail):.1f} .. {max(num(r,'P3x') for r in tail):.1f}")
print(f"v_filt last-1s mean {statistics.mean(abs(num(r,'v_filt')) for r in tail):.1f} px/s")
EOF

echo "== artifacts: $CSV  $TERRAIN  $PNG"
