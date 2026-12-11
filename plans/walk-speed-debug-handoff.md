# Walk speed / slow-start — RESOLVED (hip_vel was never applied)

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
write the planned `out.hip_vel.x` onto the body particles with
`queue_connect_particle_velocity` (the same proven primitive as the boost),
keeping each particle's vertical velocity, and skip the feet (`parts[3]`) so the
planted foot still anchors and the leg rotates around it. This replaces the torso
impulse for the tick.

## Measured (constant 240 px/s, swing 0.28, WALK_HIP_HEIGHT 88)
| config | speed | reach-over | hip above floor | grounded |
|---|---|---|---|---|
| base (impulse)          | 52.8  | 87 % | 225.7→86 | 0.74 |
| `WALK_HIP_DRIVE=1` (strut offset pose.hip) | 146.4 | 1 % | 221 (91) | 0.97 |
| **`WALK_HIP_VEL=1` (velocity write)** | **239.5** | **0 % (t=1..8 s)** | **~94** | **~0.85** |

`WALK_HIP_VEL=1` time series: **225 px/s at t=0 (no slow start)**, holds
232–237, hip ~94 px above floor, 0 % reach-over for the full slab. The t≈9.6 s
"fall" is just walking off the 2400 px floor slab, not instability.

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
2. Re-validate other maps + jump-during-walk with `WALK_HIP_VEL=1` (jump uses the
   same `actuate_stage`; confirm the velocity write doesn't disturb the launch).
3. Optional cleanup: make `FeetReach` measure from the real hip (`now.hip`), and
   revisit `GRID_AHEAD`/`swing_ts_for` now that placement follows the body.

## Commands
```
cargo test -p walker_control
RUN_SECS=45 tools/physics-qa/run_walker_qa.sh w240_hv \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 \
  SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  SWING_TARGET_DRIVE=0 WALK_HIP_VEL=1
```
