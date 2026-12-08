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
