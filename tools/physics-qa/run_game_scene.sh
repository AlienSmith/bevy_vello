#!/usr/bin/env bash
# run_game_scene.sh — the **playable snow scene** in one command.
#
#   tools/physics-qa/run_game_scene.sh [TAG] [KEY=VALUE ...] [--visible]
#
# This is the one scene where the mocap actions come from the keyboard instead of a
# script timeline. There is no SCRIPT= here on purpose: without a ScriptResource the
# walker is driven by `keyboard_intent`, so the same keys work while the game systems
# add the two actions.
#
#   A / D or left / right   walk          W or up    jump        Shift  boost
#   E                       pick up a snowball      F  throw it   mouse  aim
#
# Each pick plays the squash-and-pick clip, digs where the hand enters the snow, and —
# only if that dig took something — hands you a snowball when the clip ends. Each throw
# plays the pitch clip, whose release event lets the ball go at the cursor. The ball in
# hand IS the inventory: no snowballs, no ball, and F does nothing. During the pick-up
# animation the hand is visibly empty.
#
# Defaults (all overridable by passing the KEY yourself, since your args come last):
#
#   GAME=1 BALL=1 BALL_BURST=1 SNOW=1   the scene; GAME needs the other two
#   SNOW_LAYER=40                       deep enough to scoop, shallow enough that a
#                                       throw still has headroom to pile into
#   MAP=flat                            the flat floor (the snow layer covers it)
#   GAME_MAX_BALLS=3                    carry at most three
#   GAME_CLIP_PICK=tmp/mocap/pickup_02_06.anim2d.json
#   GAME_CLIP_THROW=tmp/mocap/pitch_124_01.anim2d.json
#   BALL_LUMP=0.22 SNOW_ROUGH=0.5       a lumpy ball leaving lumpy landings
#   CAM_FOLLOW=xy TERRAIN_DEBUG=0 SNOW_DEBUG=0 WIN_HIDDEN=0
#
# Examples:
#
#   tools/physics-qa/run_game_scene.sh                  # play it (window opens)
#   tools/physics-qa/run_game_scene.sh head WIN_HIDDEN=1 GAME_AIM=fix   # smoke test
#   tools/physics-qa/run_game_scene.sh dry SNOW_LAYER=0 # nothing to pick up
#   tools/physics-qa/run_game_scene.sh solo GAME_MAX_BALLS=1
#   tools/physics-qa/run_game_scene.sh rec RECORD=tmp/walker_qa/game_play.json
#   tools/physics-qa/run_game_scene.sh replay SCRIPT=tmp/walker_qa/game_play.json WIN_HIDDEN=1
#
# RECORD=path.json writes the keyboard session as a script in the SCRIPT format (the
# throw cell carries the aim offset); SCRIPT=path.json replays it instead of the keys
# and the app exits when the track ends. RECORD is ignored while SCRIPT is set.
# GAME_AIM=fix ignores the cursor and always throws at the fixed point ahead of the
# hand — that is what a headless run does anyway, since there is no pointer to read.
#
# A keyboard run does not self-exit: it ends when you close the window or RUN_SECS
# (default 120) elapses (a headless run needs a shorter RUN_SECS). A SCRIPT= replay
# exits on its own when the track ends.
#
# Artifacts: tmp/walker_qa/<TAG>.{csv,log} and the ball/burst CSVs of the last throw.
set -euo pipefail
cd "$(dirname "$0")/../.."
REPO=$PWD

TAG="game"
EXTRA=()
VISIBLE=0
for a in "$@"; do
  case "$a" in
    --visible) VISIBLE=1 ;;
    -h|--help) sed -n '2,44p' "$0"; exit 0 ;;
    [A-Za-z_][A-Za-z0-9_]*=*) EXTRA+=("$a") ;;
    *) TAG="$a" ;;
  esac
done

OUTDIR=$REPO/tmp/walker_qa
mkdir -p "$OUTDIR"

DEFAULTS=(
  # The tuned simple gait, same as the other QA scenes.
  "WALK_HIP_HEIGHT=100" "JOINT_GUARD=1" "KINEMATIC=0" "WALK_FORCE_KP=2000.0" "STRIDE_LENGTH=34"
  "MAP=flat"
  "GAME=1" "BALL=1" "BALL_BURST=1" "SNOW=1"
  "SNOW_LAYER=40" "GAME_MAX_BALLS=3"
  "BALL_LUMP=0.22" "SNOW_ROUGH=0.5"
  "CAM_FOLLOW=xy" "TERRAIN_DEBUG=0" "SNOW_DEBUG=0" "WIN_HIDDEN=0"
  # An interactive scene has no script to end it, so give it a backstop.
  "RUN_SECS=${RUN_SECS:-120}"
)

ARGS=("${DEFAULTS[@]}" ${EXTRA[@]+"${EXTRA[@]}"})
if [ "$VISIBLE" = 1 ]; then
  ARGS+=("WIN_HIDDEN=0")
fi

echo "== game scene: tag=$TAG snow_layer=$(printf '%s\n' ${ARGS[@]} | sed -n 's/^SNOW_LAYER=//p' | tail -1) max=$(printf '%s\n' ${ARGS[@]} | sed -n 's/^GAME_MAX_BALLS=//p' | tail -1)"
echo "   keys: A/D walk, W jump, Shift boost, E pick up, F throw, mouse aim"

tools/physics-qa/run_walker_qa.sh "$TAG" "${ARGS[@]}"

echo "== what the game did (tmp/walker_qa/$TAG.log)"
grep -E "game: |snow: hand dig|snow: deposited|snow: splash deposited|burst: snow budget|ball: released" \
  "$OUTDIR/$TAG.log" 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g' | head -40 || true
