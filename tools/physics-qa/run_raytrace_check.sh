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
#   4. fail if the walker is airborne before the scripted jump (t < 3.5 s);
#   5. fail if no scripted jump happened at all (degenerate run).
#
#   tools/physics-qa/run_raytrace_check.sh
set -euo pipefail
cd "$(dirname "$0")/../.."

TAG=raytrace_check
OUT=/tmp/raytrace_check.out
tools/physics-qa/run_jump_during_walk.sh "$TAG" JUMP_APEX=200.0 RAYTRACE_DEBUG=1 >"$OUT" 2>&1 || true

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

# (4) early flight = corrupted terrain probes.
python3 - "$CSV" <<'EOF' || fail=1
import csv, sys

rows = list(csv.DictReader(open(sys.argv[1])))
bad = None
for r in rows:
    try:
        t = float(r["t"])
        grounded = int(float(r["grounded"]))
    except (KeyError, ValueError):
        continue
    # Ignore the spawn drop; anything airborne before the scripted jump is a bug.
    if 0.5 <= t < 3.5 and grounded == 0:
        bad = t
        break
if bad is not None:
    print(f"FAIL: airborne at t={bad:.2f}s (before the scripted jump)")
    sys.exit(1)
EOF

# (5) the scripted jump must have happened.
if ! grep -qE "jump during walk: [1-9][0-9]* found" "$OUT"; then
  echo "FAIL: no scripted jump found (degenerate run; see $OUT)"
  fail=1
fi

if [ "$fail" -ne 0 ]; then
  echo "raytrace check: FAILED (log: $LOG, artifacts: tmp/walker_qa/$TAG.*)"
  exit 1
fi
echo "raytrace check: OK (GPU matches CPU reference; no early flight)"
