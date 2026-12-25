#!/usr/bin/env bash
# run_throw_scene.sh — the **snowball against the wall** scene in one command.
#
#   tools/physics-qa/run_throw_scene.sh [TAG] [KEY=VALUE ...] [--visible] [--rings]
#
# The pitch clip throws a ball at a 40 px wall standing on the floor; the ball bursts
# into fracture chunks and splash bits, and with the snow layer on those landings become
# real snow: a piece deposits on its first contact with a static surface, a bit deposits
# where it sticks, and together they carry the ball's own area (no double count).
#
# Defaults (all overridable by passing the KEY yourself, since your args come last):
#
#   BALL=1 BALL_BURST=1 SNOW=1     the full snowball scene
#   BALL_LAYER=player              collision layer of the thrown ball: `player` or
#                                  `enemy`. The ball carries the THROWER's layer, so
#                                  `player` never hits the player and `enemy` does;
#                                  both hit scenery. The fracture pieces are always
#                                  `Piece`, which only collides with scenery, so
#                                  chunks never shove a body. See
#                                  plans/collision-layers.md and
#                                  plans/snowball-hit-reaction.md.
#   BALL_HIT_FORCE=1.0             on a character hit only, write a CollisionOverride
#                                  with this velocity_scale (real mass both sides, no
#                                  explosion impulse). 1.0 = write nothing.
#   WALL_X=700 WALL_H=220          the wall in the throw's path
#   BALL_TARGET=700,160            steer the throw into the wall face
#   BALL_LUMP=0.22                 a lumpy ball, not a sphere (0 = the plain circle)
#   SNOW_ROUGH=0.5                 lumpy landings: each cell's rank and share are tilted
#                                  per hit (0 = the smooth nearest-first dome)
#   MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json
#   THROWS=1                       how many times the clip throws. Every throw after
#                                  the first gets a fresh ball in hand (the ball is
#                                  re-armed when the walker enters the clip again).
#                                  The command track for it is generated below; pass
#                                  SCRIPT=<path> to use a hand-written one instead.
#   THROW_STAND=1.0                opening stand before the first clip, seconds
#   THROW_HOLD=4.0                 each `mocap` cell, seconds (must cover the clip)
#   THROW_GAP=1.5                  the stand between two throws, seconds
#   MAP=flat, plus the tuned walk settings from the README
#   CAM_FOLLOW=xy TERRAIN_DEBUG=0 SNOW_DEBUG=0
#
# Examples:
#
#   tools/physics-qa/run_throw_scene.sh                     # lumpy snowball (window opens)
#   tools/physics-qa/run_throw_scene.sh --visible           # ...and grab frames too
#   tools/physics-qa/run_throw_scene.sh head WIN_HIDDEN=1   # no window
#   tools/physics-qa/run_throw_scene.sh flat BALL_LUMP=0    # the old circle ball
#   tools/physics-qa/run_throw_scene.sh smooth SNOW_ROUGH=0  # tidy domes instead of lumps
#   tools/physics-qa/run_throw_scene.sh paint SNOW=0        # burst + paint, no snow layer
#   tools/physics-qa/run_throw_scene.sh rings --rings       # also render the outline strip
#   tools/physics-qa/run_throw_scene.sh repeat THROWS=3     # replay the throw three times
#   tools/physics-qa/run_throw_scene.sh repeat --rings      # ...and inspect the first burst
#
#   tools/physics-qa/run_throw_scene.sh hit_player BALL_SPAWN=1 BALL_LAYER=enemy BALL_HIT_FORCE=3
# --visible  captures frames with ffmpeg (x11grab) into tmp/walker_qa/<TAG>_frames/
#            (the window itself is already open by default). Needs a DISPLAY;
#            CAP_FPS / CAP_FRAMES / CAP_DELAY / CAP_SIZE override the capture.
# --rings    runs tools/splash/rings.py afterwards: tmp/walker_qa/burst_strip.png draws
#            the ball's live fine-particle outline and the pieces around the hit.
#            RINGS_BURST=N picks the N-th throw's burst (default the first).
#
# Artifacts: everything run_walker_qa.sh writes (tmp/walker_qa/<TAG>.{csv,log,png}),
# plus the fixed-path ball.csv / burst_rings.csv / burst_bits.csv of the ball itself.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="throw"
EXTRA=()
VISIBLE=0
WITH_RINGS=0
THROWS=${THROWS:-1}
THROW_STAND=${THROW_STAND:-1.0}
THROW_HOLD=${THROW_HOLD:-4.0}
THROW_GAP=${THROW_GAP:-1.5}
HAVE_SCRIPT=0
for a in "$@"; do
  case "$a" in
    --visible) VISIBLE=1 ;;
    --rings) WITH_RINGS=1 ;;
    -h|--help) sed -n '2,52p' "$0"; exit 0 ;;
    SCRIPT=*) HAVE_SCRIPT=1; EXTRA+=("$a") ;;
    THROWS=*) THROWS="${a#THROWS=}" ;;
    THROW_STAND=*) THROW_STAND="${a#THROW_STAND=}" ;;
    THROW_HOLD=*) THROW_HOLD="${a#THROW_HOLD=}" ;;
    THROW_GAP=*) THROW_GAP="${a#THROW_GAP=}" ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"
# The command track lives with the mocap clips, next to tmp/mocap/mocap_script.json,
# and is passed as the same repo-relative SCRIPT= path the other scripts use.
MOCAP_DIR=tmp/mocap
mkdir -p "$MOCAP_DIR"

DEFAULTS=(
  # The tuned simple gait, same as the other QA scenes.
  "WALK_HIP_HEIGHT=88" "JOINT_GUARD=1" "KINEMATIC=0" "WALK_FORCE_KP=2000.0" "STRIDE_LENGTH=34"
  "MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json"
  "MAP=flat"
  "BALL=1" "BALL_BURST=1" "SNOW=1"
  "BALL_LAYER=player" "BALL_HIT_FORCE=1.0"
  "WALL_X=700" "WALL_H=220" "BALL_TARGET=700,160"
  "BALL_LUMP=0.22" "SNOW_ROUGH=0.5"
  "CAM_FOLLOW=xy" "TERRAIN_DEBUG=0" "SNOW_DEBUG=0" "WIN_HIDDEN=0"
)

ARGS=("${DEFAULTS[@]}" ${EXTRA[@]+"${EXTRA[@]}"})
if [ "$VISIBLE" = 1 ]; then
  ARGS+=("WIN_HIDDEN=0")
fi

# The command track: stand, then THROWS x (clip, gap). One throw reproduces the old
# hand-written tmp/mocap/mocap_script.json exactly (1.0 s stand, 4.0 s mocap, 1.5 s
# stand); more than one replays it, and the harness re-arms a fresh ball each time the
# walker enters the clip. An explicit SCRIPT=... is passed through untouched.
if [ "$HAVE_SCRIPT" = 0 ]; then
  SCRIPT_PATH=$MOCAP_DIR/throw_script.json
  python3 - "$SCRIPT_PATH" "$THROWS" "$THROW_STAND" "$THROW_HOLD" "$THROW_GAP" <<'PY'
import json, sys
path, n, stand, hold, gap = sys.argv[1], max(1, int(float(sys.argv[2]))), float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
cells = [{"stand": {"dur": stand}}]
for _ in range(n):
    cells.append({"mocap": {"dur": hold}})
    cells.append({"stand": {"dur": gap}})
with open(path, "w") as f:
    json.dump({"script": cells}, f)
    f.write("\n")
print(f"== script: {path} ({n} throw(s): {stand}s stand, {hold}s clip, {gap}s gap)")
PY
  ARGS+=("SCRIPT=$SCRIPT_PATH")
fi

echo "== throw scene: tag=$TAG lump=$(printf '%s\n' ${ARGS[@]} | sed -n 's/^BALL_LUMP=//p' | tail -1) snow=$(printf '%s\n' ${ARGS[@]} | sed -n 's/^SNOW=//p' | tail -1)"

if [ "$VISIBLE" = 1 ]; then
  FRAMES=$OUTDIR/${TAG}_frames
  rm -rf "${FRAMES:?}" && mkdir -p "$FRAMES"
  tools/physics-qa/run_walker_qa.sh "$TAG" "${ARGS[@]}" > "$OUTDIR/$TAG.runner.out" 2>&1 &
  RUNNER=$!
  # Give the window time to map before grabbing the screen.
  sleep "${CAP_DELAY:-2}"
  ffmpeg -y -loglevel error -f x11grab \
    -video_size "${CAP_SIZE:-1920x1080}" -framerate "${CAP_FPS:-20}" \
    -i "${DISPLAY:-:0}+0,0" -frames:v "${CAP_FRAMES:-140}" "$FRAMES/f_%03d.png" \
    || echo "!! frame capture failed (no DISPLAY or no ffmpeg); the run itself continues"
  wait "$RUNNER" || true
  tail -8 "$OUTDIR/$TAG.runner.out" || true
  echo "== frames: $FRAMES"
else
  tools/physics-qa/run_walker_qa.sh "$TAG" "${ARGS[@]}"
fi

if [ "$WITH_RINGS" = 1 ]; then
  python3 tools/splash/rings.py --wall "$(printf '%s\n' ${ARGS[@]} | sed -n 's/^WALL_X=//p' | tail -1)" \
    --burst "${RINGS_BURST:-1}" || true
fi

echo "== what the ball did (tmp/walker_qa/$TAG.log)"
grep -E "ball: (spawned|attached|released|re-armed)|burst: [0-9]+ px|burst: snow budget|snow: (deposited|piece deposited|splash deposited)" \
  "$OUTDIR/$TAG.log" 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g' | head -80 || true

# The ball's own roundness, straight from the fine-particle outline it flew with.
python3 - "$OUTDIR/burst_rings.csv" <<'EOF' 2>/dev/null || true
import math, sys
from collections import defaultdict

frames = defaultdict(list)
try:
    for line in open(sys.argv[1]):
        p = line.strip().split(",")
        if len(p) == 5 and p[1] == "0":
            frames[float(p[0])].append((float(p[3]), float(p[4])))
except OSError:
    sys.exit("no burst_rings.csv (run with BALL_BURST=1)")
if not frames:
    sys.exit("no ball ring recorded")

t = sorted(frames)[len(frames) // 3]
pts = frames[t]
cx = sum(x for x, _ in pts) / len(pts)
cy = sum(y for _, y in pts) / len(pts)
r = [math.hypot(x - cx, y - cy) for x, y in pts]
print(f"  ball outline at t={t:.2f}: {len(pts)} ring points, radius "
      f"{min(r):.2f}-{max(r):.2f} px (mean {sum(r)/len(r):.2f}, "
      f"roundness {min(r)/max(r):.3f}; 1.000 is a perfect circle)")
EOF
