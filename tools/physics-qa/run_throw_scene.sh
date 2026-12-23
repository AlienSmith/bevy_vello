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
#   SCRIPT=tmp/mocap/mocap_script.json   stand, play the clip, stand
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
#
#   tools/physics-qa/run_throw_scene.sh hit_player BALL_SPAWN=1 BALL_LAYER=enemy BALL_HIT_FORCE=3
# --visible  captures frames with ffmpeg (x11grab) into tmp/walker_qa/<TAG>_frames/
#            (the window itself is already open by default). Needs a DISPLAY;
#            CAP_FPS / CAP_FRAMES / CAP_DELAY / CAP_SIZE override the capture.
# --rings    runs tools/splash/rings.py afterwards: tmp/walker_qa/burst_strip.png draws
#            the ball's live fine-particle outline and the pieces around the hit.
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
for a in "$@"; do
  case "$a" in
    --visible) VISIBLE=1 ;;
    --rings) WITH_RINGS=1 ;;
    -h|--help) sed -n '2,40p' "$0"; exit 0 ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"

DEFAULTS=(
  # The tuned simple gait, same as the other QA scenes.
  "WALK_HIP_HEIGHT=88" "JOINT_GUARD=1" "KINEMATIC=0" "WALK_FORCE_KP=2000.0" "SWING_TS=0.28"
  "SCRIPT=tmp/mocap/mocap_script.json"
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
  python3 tools/splash/rings.py --wall "$(printf '%s\n' ${ARGS[@]} | sed -n 's/^WALL_X=//p' | tail -1)" || true
fi

echo "== what the ball did (tmp/walker_qa/$TAG.log)"
grep -E "ball: spawned|ball: attached|released|burst: [0-9]+ px|burst: snow budget|snow: (deposited|piece deposited|splash deposited)" \
  "$OUTDIR/$TAG.log" 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g' | head -24 || true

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
