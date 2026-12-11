# physics-qa — jump-during-walk telemetry pipeline

The only QA pipeline still in use is the **integrated jump-during-walk** run.
Everything else (the old per-parameter sweeps, vision judge, X11 capture, and
the dozen stand-alone analysis scripts) has been removed.

## Files

| file | role |
| --- | --- |
| `run_jump_during_walk.sh` | one-command scripted run of the integrated hop inside `WalkingCtrl`, then a jump-flight analysis |
| `run_walker_qa.sh` | build + run the headless `walker_qa` scene, move the tagged CSV, call `plot_p3.py`, print a grounded/penetration summary |
| `plot_p3.py` | hip (`P3`) and both feet (`PLLL`/`PRLL`) x/y over time, with gait-phase shading |
| `CSV_USAGE.md` | column reference, frame conventions, and Python examples (jump apex, airborne runs) |
| `physics_tuning_progress.md` | historical tuning log (kept for context; not part of the run) |
| `fixtures/` | a committed legacy-format CSV + character snapshot (read-only history) |

## Requirements

- Rust toolchain + a GPU/X11 display for the hidden `walker_qa` window
- `python3` with `numpy` and `matplotlib` (only `plot_p3.py` needs them)

## Usage

```bash
tools/physics-qa/run_jump_during_walk.sh [TAG] [KEY=VALUE ...]
```

Defaults live in `run_jump_during_walk.sh`; any `KEY=VALUE` argument is appended
after them and wins. Example:

```bash
tools/physics-qa/run_jump_during_walk.sh jumpwalk WALK_HIP_HEIGHT=84
```

Artifacts land in `tmp/walker_qa/<TAG>.{csv,hips_feet.png,log}`.

### Regenerating the constant-240 flat walk plot (`w240_imp`)

This is the before/after evidence for the walk-speed fix on flat ground: the
controller's planned hip velocity (`ControlOut::hip_vel`) is delivered to the
body as a **mass-scaled impulse** (`WALK_HIP_VEL=1` → `CharacterPivotImpulseEvent`,
`J = (v_plan − v_now)/inv_mass`) — the same consumed-once force primitive the jump
launch uses — so the walk starts immediately and tracks the command instead of
creeping. Regenerate with:

```bash
RUN_SECS=45 tools/physics-qa/run_walker_qa.sh w240_imp \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 \
  SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  SWING_TARGET_DRIVE=0 WALK_HIP_VEL=1
```

Output: `tmp/walker_qa/w240_imp.hips_feet.png` (hip + feet x/y, velocity, foot
depth, terrain profile). Over t=2–9 s (before the walker reaches the 2400 px slab
edge) expect settled `v_filt` ≈233 px/s and measured `P3vx` ≈235 px/s against the
240 command, 90 % of command by ≈0.63 s, a flat hip ≈94 px above the floor, and
foot penetration ≤~1.3 px. The hip-x trace is a straight line from t≈0.5 s — no
slow start.

**Do not** deliver `WALK_HIP_VEL` with `queue_connect_particle_velocity`. That
absolute velocity overwrite bypasses the positional solve and pumps energy against
a competing constraint (a moving strut target, or a stair riser): the "chopper"
seen in the older `w240_hv2`, `w240_hd1_hv` and `stairs_hv` runs. Those are
superseded; the impulse path above is the supported one.

For the pre-fix behaviour (feet run ahead of a stalled hip), run the same command
with a different `TAG` and `WALK_HIP_VEL=0`.

## Telemetry columns

`walker_control/src/telemetry.rs` is the single owner of the header. It exports
43 scalars plus the measured particles the observer actually carries:

```
t, cmd_vx, v_filt, v_des, gait_l, gait_r, meas_theta,
tP3{x,y,vx,ax}, tP40{x,y,vx,vy,ax,ay}, tP41{...},
tPLLL{...}, tPRLL{...}, mode, grounded,
planL{x,y}, planR{x,y}, ang_mom, omega_com
P3{x,y,vx,vy}  P40{x,y}  P41{x,y}  PRLL{x,y,vx,vy}  PLLL{x,y,vx,vy}
```

Always-zero legacy columns were removed rather than exported as zeros: the
harness playhead/classifier block, the loop-3/DCM internals, `vphase`,
`ext_pin`, the rest basis, the upper-body particles (`P0`,`P1`,`P2`,`P10`,
`P13`,`PH`,`PLLA`,`PRLA`) and the knee velocities.
