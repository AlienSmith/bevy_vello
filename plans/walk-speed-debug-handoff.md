# Walk speed / slow-start — RESOLVED (plan hip velocity, delivered as an impulse)

Working dir: `/home/ubuntu/bender/bevy_vello`. Area: `walker_control` simple
force-driven walk + 26-trace terrain grid.

## The two symptoms
1. slow start (barely moves first steps), 2. settled speed ≪ command
(240 px/s command → ~50 px/s).

## ROOT CAUSE (definitive)
`ControlOut::hip_vel` is the controller's **planned hip velocity** (walk.rs sets
`hip_vel: Vec2::new(v_cmd, 0.0)`). Its own doc says *"telemetry + prediction
bookkeeping"* — and that was literally true: **nothing applied it to physics.**
`walker.rs` only applied `torso_accel` (a weak XPBD impulse) and the feet were
placed cosmetically. So the plan computed the right velocity and then dropped it.

Consequence chain:
- torso impulse delivered ~1.6 px/tick ⇒ ~50–146 px/s cap, with a touchdown
  brake each step (feet planted ahead/out of reach — see below).
- the planner is velocity-only and its reach gate is frame-wrong: `FeetReach`
  measures chords from the **midpoint of the two feet** (`end.hip`), not the real
  hip, so feet drifted 74–85 px ahead (real chord 114–126 px > 105.6 reach on 87 %
  of ticks) while the gate "passed" (0 % over in its own frame).
- reach math (exact): steady-state foot lead = `½·v·T`; bound
  `½·v·T ≤ √((0.96·R)²−depth²)` ⇒ at R=110, depth=88, T=0.28 the ceiling is
  **417 px/s** — reach was never the 145 cap, and `T` is not the lever.

## THE FIX (implemented, flag-gated)
`ControlConfig::walk_hip_vel` (`WALK_HIP_VEL=1`): in `walker.rs::actuate_stage`,
deliver the planned `out.hip_vel.x` as a **mass-scaled impulse** on every body
particle — `CharacterPivotImpulseEvent` with `J = (v_plan − v_now)/inv_mass`
(the same consumed-once primitive the jump launch uses). The feet (`parts[3]`)
are skipped so the planted foot anchors and the leg rotates around it. This
replaces the torso impulse for the tick.

### Do NOT use `queue_connect_particle_velocity` for this
The first version of this fix wrote the velocity directly
(`queue_connect_particle_velocity`). That interface bypasses the positional
solve, so any competing constraint — a moving strut target (`WALK_HIP_DRIVE`), or
a stair riser — turns it into an energy pump. Signatures: `w240_hd1_hv` on flat
(max `|P3vx|` 6418, `|P3vy|` 13743, `grounded`→0 at t≈3) and `stairs_hv`
(`|P3vy|` 16517, hip apex ~6100 px) — the "chopper". The impulse path has none of
that.

## Measured (constant 240 px/s, swing 0.28, WALK_HIP_HEIGHT 88, flat)
| config | settled speed | 90 % cmd | hip above floor | max foot pen |
|---|---|---|---|---|
| `WALK_HIP_VEL=0`, pose drive only | 37.6 | — | ~86 | 3.9 |
| `WALK_HIP_DRIVE=1` (strut offset pose.hip) | 146.4 | — | ~91 | — |
| **`WALK_HIP_VEL=1` (impulse)** | **232.8** | **0.63 s** | **93.9** | **1.3 px (t≤9.5 s)** |

The impulse run's measured `P3vx` settles at 234.5 px/s against the 240 command;
the hip-x trace is a straight line from t≈0.5 s (no slow start), and the only
violence is the end-of-slab fall after x≈2400 (t≈9.5 s), which is out of the
measurement window.

## Other in-tree changes (still present, default-off / inert)
- `terrain_grid.rs`: `GRID_AHEAD 6→18` (26 traces). Net benefit small once
  placement follows the real hip; keep or revert later.
- `walk.rs`: reach-budgeted `swing_ts_eff` (`swing_ts_for`), and
  `walk_hip_drive` → offsets `pose.hip` forward (the 146 path; superseded by
  `walk_hip_vel`, but harmless with it).
- `walker.rs`: torso impulse applied to whole assembly; `walk_hip_vel` body-only
  velocity write added.
- `tools/physics-qa/run_jump_during_walk.sh`: default `SWING_TS 0.5→0.28`.
- `walker_qa/src/main.rs`: env wiring `WALK_HIP_DRIVE`, `WALK_HIP_VEL`.
- `plans/walk240_script.json` (test track), `tools/physics-qa/_sweep240.sh` (temp).

## Next steps
1. Decide the default: make `walk_hip_vel` on for `WalkingCtrl` (it is the fix),
   and/or have QA scripts set `WALK_HIP_VEL=1`.
2. Validate jump-during-walk with the impulse path (`actuate_stage` is shared;
   confirm the per-tick impulse does not disturb the launch).
3. Stairs are NOT fixed by this: the impulse is still pumped when driven into the
   risers (see `plans/stairs-climb-handoff.md`). Needs a contact-aware drive.
4. Optional cleanup: make `FeetReach` measure from the real hip (`now.hip`), and
   revisit `GRID_AHEAD`/`swing_ts_for` now that placement follows the body.
5. QA tag: use `w240_imp` for the impulse run (the old `w240_hv2` was the
   velocity write and is superseded).

## Commands
```
cargo test -p walker_control
RUN_SECS=45 tools/physics-qa/run_walker_qa.sh w240_hv \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 \
  SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  SWING_TARGET_DRIVE=0 WALK_HIP_VEL=1
```
