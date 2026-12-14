# FBM hip launch at ~4.5 s — root cause and current state

Status: investigation handoff / context compression notes.
Branch: `joint-guard-two-ray`
Last commit: `f8e18fb ik: select anterior knee by consistent chord side`
The IK fix is committed. Only `src/collision/joint_guard.rs` investigation
diagnostics and this plan file remain uncommitted.

## Reproduction

```bash
tools/physics-qa/run_walker_qa.sh fbm MAP=fbm SCRIPT=plans/walk240_script.json \
  WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 \
  JOINT_GUARD=1 KINEMATIC=0 SWING_TARGET_DRIVE=1 WALK_HIP_DRIVE=1 WALK_HIP_VEL=1 \
  WIN_HIDDEN=1
```

Artifacts: `tmp/walker_qa/fbm.csv`, `tmp/walker_qa/fbm.terrain.csv`, `tmp/walker_qa/fbm.log`.

## Symptom

At `t ≈ 4.30–4.50 s` the hip launches upward (`P3y` falls rapidly; `P3vy` reaches
about `-450 px/s`; grounded becomes 0). The feet are not penetrating at the
launch tick itself (they later follow the airborne body). Earlier confusion
about foot penetration was a consequence of the launch, not the cause.

## Root cause found (high confidence for the 4.3–4.5 s event)

The 2-bone IK knee target flips across a near-horizontal hip→foot chord.

Evidence from `tmp/walker_qa/fbm.csv` / `fbm_bad4.csv`:

- `t=4.278`: `tP41y` (right knee IK target y) = `276.6`
- `t=4.289`: `tP41y` = `178.2` — a ~98 px jump in one tick
- `t=4.300`: launch begins (`P3vx 132 -> 291`, `P3vy -17 -> 149`)

The old [`select_anterior_knee`](../../walker_math/src/ik.rs) chose between the
two mirror IK knees by comparing `knee.x * facing`. When the hip→foot chord is
horizontal, the two mirrors have (almost) the same x, so tiny target motion
flips the winner. Numerically, raw-vs-mirror x difference went from `+3.4` at
`t=4.278` to `-3.2` at `t=4.289`, selecting a knee ~98 px on the other side.
With the stiff leg angular actuators (`1e-9` / `1e-8` compliance) that target
reversal snaps the leg and kicks the body.

This is a latent IK-selection bug; the joint-guard trajectory change merely put
the swing target into the degenerate horizontal-chord configuration.

## Changes made in the working tree (uncommitted)

- `walker_math/src/ik.rs`
  - `select_anterior_knee` now selects by a consistent side of the chord in
    vello y-down: keep the knee when
    `cross(chord, knee - hip) * facing <= 0`, otherwise mirror across the
    chord. Continuous through horizontal chords; no x-axis degeneracy.
- `walker_math/src/tests.rs`
  - Updated `test_knee_anterior_selection_body_frame` to assert the chord-side
    property instead of "max x".
  - Added a horizontal-chord regression sweep asserting the selected knee does
    not jump across the chord.
- `walker_math/src/walk.rs` — comment updates for the new selection rule.
- `walker_control/src/actuate.rs` — doc comment updates for the new rule.
- `src/collision/joint_guard.rs` — investigation edits only:
  - `chosen` map changed from `HashMap` to `BTreeMap` for deterministic arm
    order (keep or revert as desired).
  - Extra `GUARD_LOG` diagnostics (`[armed]` line and `pt=` in HIT line).
  - No functional guard logic changed since commit `4e22aa1`.

No files under `../study_vello` were modified.

## Verification so far

- `cargo test -p walker_math`: **130 passed**
- `cargo test -p walker_control`: **195 passed**
- `cargo test -p bevy_vello --lib joint_guard`: **6 passed**
- FBM QA after the IK fix: 3 of 4 runs stayed stable through the walk; the
  `tP41` target snap at 4.289 is gone.

## Second launch at ~5.85 s — root cause found

The later launch (`~5.84–5.87 s`) is a **stand-settle / strut-activation snap**
followed by a guard projection:

1. `mode` switches `walking -> standing` at `t=5.5556`. The v10 rest pose is
   fixed hip-relative offsets, so on the FBM slope the left (uphill) foot target
   ends ~4 px below the local terrain (`tPLLL=(757.8,314.2)` vs surface `~310`).
   For the first ~0.3 s the settle target is followed with the swing strut
   **idle** (compliance `1e-2`), while the left foot leg-tracking lags its target
   chord by ~13 px (`|hip-target_foot|=109.1`, live chord `96.0`).
2. At `t=5.8222` the left foot collider reports contact (`fiction.feet[0].touching`
   true, `gait_l` becomes stance). [`leg_commands`](../../walker_control/src/actuate.rs)
   therefore switches the hip↔foot strut from `strut_idle=1e-2` to
   `strut_active=1e-6` with rest length `109.1`.
3. One tick later (`t=5.8333`) the stiff strut + angular targets snap the leg:
   left foot jumps `(765.5,302.7) -> (773.5,316.6)` with velocity `(+904,+464)`;
   thigh/calf stretch `55.5 -> 58.0/57.2`, and the foot ends ~6.4 px inside the
   slope.
4. On the next tick the joint guard arms from the outside/motion ray
   (`GUARD_LOG`: `src=68v1 plane=(769.9,309.9) foot=(773.5,316.6) h=-6.39`).
   `JointContactConstraint` projects the foot out with the anisotropic tensor
   (`inv_mass_normal = 0.05*inv_mass`) + pressure weld; the stiff leg transfers
   that correction to the body. Hip velocity jumps from `+129` to `-400 px/s`
   at `t=5.8445` (other seed: `+81.7 -> -261.1` at `t=5.8667`) and the
   character is airborne from ~5.88 s.

So the guard is the **immediate converter** of the penetration into a launch,
but the trigger is the stance-strut compliance switch on a contact flag while
the commanded foot target is below the slope and the live swing chord is ~13 px
short of its commanded length.

## Open next steps

1. Fix the root cause of the 5.85 s launch: keep the strut from switching to
   active stiffness while the chord is that far from its rest length (blend/
   settle), or clamp the standing/settle foot targets to the terrain surface
   instead of the flat v10 rest offset.
2. Guard experiments (for context, not root-proven):
   - `GUARD_PRESSURE=0` or `GUARD_PIN_BAND=0` prevented launches in the old runs.
   - `WALK_HIP_VEL=0` or `WALK_HIP_DRIVE=0` also prevented the old launches.
   - Forcing the guard normal horizontal prevented them too.
3. Consider removing the temporary `[armed]`/`pt` `GUARD_LOG` instrumentation
   before final commit (or keep behind `GUARD_LOG=1`).
4. The IK fix is committed as `f8e18fb`; the guard diagnostics in
   `src/collision/joint_guard.rs` remain uncommitted investigation edits.
