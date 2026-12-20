#!/usr/bin/env bash
# run_raytrace_check.sh — canary for the GPU raytrace pipeline.
#
# The raytrace pipeline can silently DROP paths when a batch's tile footprint
# overruns its budget; the dropped paths come back as all-zero results
# (`t=0, point=(0,0)`), which consumers read as "hit at the ray origin". In the
# walker that means terrain probes see the ground at hip height and the gait
# launches the body early — a symptom that is easy to mistake for a controller
# bug. This check makes the failure loud and CI-able:
#
#   1. run the scripted jump-during-walk with RAYTRACE_DEBUG=1;
#   2. fail on any CPU-vs-GPU disagreement (ZERO-SLOT / position / hit-vs-miss);
#   3. fail if the comparison never ran (the whole check would be vacuous);
#   4. fail if the walker is SUSTAINEDLY airborne before the scripted jump
#      (>= 0.10 s in one stretch; gait blips are normal);
#   5. fail if no scripted jump happened at all (no flight >= 0.8 s).
#
#   tools/physics-qa/run_raytrace_check.sh
set -euo pipefail
cd "$(dirname "$0")/../.."

TAG=raytrace_check
OUT=/tmp/raytrace_check.out
# SCRIPT must be named: the runner's own default drifted to walk240 (b6426d1),
# and a no-jump track makes this check's (5) "no scripted jump" fail by
# construction while (4) judges a run that was never the scripted jump.
tools/physics-qa/run_jump_during_walk.sh "$TAG" SCRIPT=plans/jump_during_walk_script.json JUMP_APEX=200.0 RAYTRACE_DEBUG=1 WIN_HIDDEN=1 >"$OUT" 2>&1 || true

LOG=tmp/walker_qa/$TAG.log
CSV=tmp/walker_qa/$TAG.csv
fail=0

# (3) the comparison must actually have run.
# The per-tick summary is only printed when something is off, so detect that
# the comparison ran from its activation banner / one-shot scene dump instead.
if ! grep -qE "\[raytrace-(cmp|scene)\]" "$LOG"; then
  echo "FAIL: the CPU reference trace never ran (RAYTRACE_DEBUG not active?)"
  fail=1
fi

# (2) any real GPU/CPU disagreement.
PATTERN="ZERO-SLOT|ZERO-RESULT|gpu-hit/cpu-miss|gpu-miss/cpu-hit| T gpu=| POINT gpu=|PIPELINE OVERFLOW"
if grep -qE "$PATTERN" "$LOG"; then
  echo "FAIL: GPU/CPU raytrace disagreement:"
  grep -nE "$PATTERN" "$LOG" | head -12 || true
  fail=1
fi

# A non-zero mismatch count in any summary line is also fatal (the detail lines
# above are capped at 16 per tick, the summary is not).
if grep -qE "\[raytrace-cmp\].*mismatches=[1-9]" "$LOG"; then
  echo "FAIL: non-zero mismatch count:"
  grep -nE "\[raytrace-cmp\].*mismatches=[1-9]" "$LOG" | head -12 || true
  fail=1
fi

# (4) early flight = corrupted terrain probes. A SUSTAINED airborne stretch
# (>= 0.10 s) before the scripted jump is the corruption signature (the
# early-launch bug held the body up for ~1 s); single-tick blips during the
# gait's double-support transitions are normal stepping and must not trip it.
python3 - "$CSV" <<'EOF' || fail=1
import csv, sys

rows = list(csv.DictReader(open(sys.argv[1])))
worst = (0.0, 0.0)  # (run length, run start) before the scripted jump
start = None
prev_t = None
for r in rows:
    try:
        t = float(r["t"])
        grounded = int(float(r["grounded"]))
    except (KeyError, ValueError):
        continue
    if 0.5 <= t < 3.5 and grounded == 0:
        if start is None:
            start = t
        prev_t = t
    else:
        if start is not None:
            run = prev_t - start
            if run > worst[0]:
                worst = (run, start)
            start = None
if start is not None and prev_t - start > worst[0]:
    worst = (prev_t - start, start)
if worst[0] >= 0.10:
    print(f"FAIL: sustained airborne {worst[0]:.2f}s from t={worst[1]:.2f}s (before the scripted jump)")
    sys.exit(1)
print(f"early-flight gate: longest pre-jump airborne {worst[0]:.2f}s (< 0.10 s)")
EOF

# (5) the scripted jump must have happened. The check's question is "did a
# real flight occur", not "which gait mode carried it": the FSM may run the
# scripted jump as a walking-integrated hop or as `simple_jump` (the jump
# runner reports the mode split separately). A >= 0.8 s airborne stretch is a
# flight; blips are not.
python3 - "$CSV" <<'EOF' || fail=1
import csv, sys

rows = list(csv.DictReader(open(sys.argv[1])))
best = 0.0
start = None
prev_t = None
for r in rows:
    try:
        t = float(r["t"])
        grounded = int(float(r["grounded"]))
    except (KeyError, ValueError):
        continue
    if grounded == 0:
        if start is None:
            start = t
        prev_t = t
    else:
        if start is not None:
            best = max(best, prev_t - start)
            start = None
if start is not None:
    best = max(best, prev_t - start)
if best < 0.8:
    print(f"FAIL: no scripted jump flight (longest airborne {best:.2f}s < 0.8 s; degenerate run)")
    sys.exit(1)
print(f"jump gate: longest flight {best:.2f}s")
EOF

if [ "$fail" -ne 0 ]; then
  echo "raytrace check: FAILED (log: $LOG, artifacts: tmp/walker_qa/$TAG.*)"
  exit 1
fi
echo "raytrace check: OK (GPU matches CPU reference; no early flight)"
