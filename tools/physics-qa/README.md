# physics-qa — jump-during-walk telemetry pipeline

The only QA pipeline still in use is the **integrated jump-during-walk** run.
Everything else (the old per-parameter sweeps, vision judge, X11 capture, and
the dozen stand-alone analysis scripts) has been removed.

## Files

| file | role |
| --- | --- |
| `run_jump_during_walk.sh` | one-command scripted run of the integrated hop inside `WalkingCtrl`, then a jump-flight analysis |
| `run_walker_qa.sh` | build + run the headless `walker_qa` scene, move the tagged CSV, call `plot_p3.py`, print a standing summary |
| `plot_p3.py` | hip (`P3`) and both feet (`PLLL`/`PRLL`) x/y over time, with gait-phase shading |
| `CSV_USAGE.md` | column reference, frame conventions, and Python examples (jump apex, airborne runs) |
| `physics_tuning_progress.md` | historical tuning log (kept for context; not part of the run) |
| `fixtures/` | a committed legacy-format CSV + character snapshot (read-only history) |

## Requirements

- Rust toolchain + a GPU/X11 display for the hidden `walker_qa` window. The
  QA scripts build and run `walker_qa` in **release** mode (`target/release`)
  so the render loop is not debug-build slow.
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

The QA window (or the headless run's log) shows `fps` (Update rate) and `sim`
(FixedUpdate Hz, target 90); the app logs a `perf:` line once a second and the
script prints the last one. With `WIN_HIDDEN=0` the same values are in the
window title. Look there first if the motion shows a pattern that might be
cadence (FPS vs physics tick rate) rather than a controller issue.

### Reproducing the flat walk (`flat_vec2`)

The controller's planned hip velocity is a 2-D vector (`ControlOut::hip_vel`)
delivered to the body as a **mass-scaled impulse** (`WALK_HIP_VEL=1` →
`CharacterPivotImpulseEvent`, `J = (v_plan − v_now)/inv_mass`) — the same
consumed-once force primitive the jump launch uses — so the walk starts
immediately and tracks the command. On flat the vector is horizontal, so this is
the plain command-speed walk. Regenerate with:

```bash
RUN_SECS=20 tools/physics-qa/run_walker_qa.sh flat_vec2 \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 \
  SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  SWING_TARGET_DRIVE=0 WALK_HIP_DRIVE=0 WALK_HIP_VEL=1
```

Output: `tmp/walker_qa/flat_vec2.hips_feet.png`. Over t=2–9 s (before the walker
reaches the 2400 px slab edge) expect settled `v_filt` ≈225–231 px/s and measured
`P3vx` ≈226–235 px/s against the 240 command, a flat hip ≈89 px above the floor,
and negligible penetration. The hip-x trace is a straight line from t≈0.5 s — no
slow start. (The big dip at the end of the plot is walking off the slab, not
instability.)

### Reproducing the stairs climb (`stairs_vec2`)

The same 2-D vector, but on a climb the target y is `hip_target_y` and the vector
is **capped DOWN** (never up) to the command speed, so the horizontal component
drops as the direction tilts up and it does not ram the riser. Regenerate with:

```bash
RUN_SECS=20 tools/physics-qa/run_walker_qa.sh flat \
  MAP=flat SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 \
  WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  SWING_TARGET_DRIVE=1 WALK_HIP_DRIVE=1 WALK_HIP_VEL=1 WIN_HIDDEN=0
```

Output: `tmp/walker_qa/stairs_vec2.hips_feet.png`. Expect a **clean partial
climb** (no chopper): hip rises 90→~290 px over ~5 treads, foot penetration
≤~2.3 px, then it stalls/oscillates near x≈600 (the known stance-edge jam — see
`plans/stairs-climb-handoff.md`).

**Do NOT** scale the vector UP to the full command speed along the climb
direction. That over-drives the riser and choppers (hip → ~9000 px, v → ±3000;
the old `spd_stairs`). The command speed is a ceiling, not a set-point.

**Do not** deliver `WALK_HIP_VEL` with `queue_connect_particle_velocity` either:
that absolute velocity overwrite bypasses the positional solve and pumps energy
against a competing constraint (the "chopper" of the older `w240_hv2`,
`w240_hd1_hv`, `stairs_hv`). The impulse path above is the supported one.

For the pre-`WALK_HIP_VEL` behaviour (feet run ahead of a stalled hip), run either
command with a different `TAG` and `WALK_HIP_VEL=0`.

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
