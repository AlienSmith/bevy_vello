# Stairs climb — handoff (read after context compression)

Working dir: `/home/ubuntu/bender/bevy_vello`. Branch `terrain-grid`, HEAD
`a470976` (the walk-speed fix is committed there).

## Task
Make the walker **climb the STAIRS map**: a flight of **40 × 40 px steps**
(8 steps, tread 40 px, riser 40 px, leading edge `x0 = 455`, floor y = 312,
top of flight y = 312 − 7·40 = 32). The stairs docstring predicts the walker
currently **stops/braces at the first riser**; make it step up and keep going.

Previous task (slow start + speed ≪ command) is DONE — see
`plans/walk-speed-debug-handoff.md`. Root cause was that `ControlOut::hip_vel`
(the planned hip velocity) was computed but never applied; fixed with
`WALK_HIP_VEL` (writes the planned velocity onto the body). At constant 240 on
flat it now does ~232–237 px/s from t≈0, 0 % reach-over, hip ~94 px.

## USER PRINCIPLE (important, drives the next design)
"The fiction is the **input**; it is not supposed to be used directly as the
**output**." The measured/observed `Fiction` (hip & foot positions, terrain
snapshot) is what the controller reads to *decide*; the commanded output must
come from the **plan/command**, not be a copy of the measurement.

Where this still leaks today (candidates to fix while climbing):
- `walk.rs` sets `pose.hip = fiction.hip` (measured) — the old "ride reality".
  `WALK_HIP_VEL` sidesteps it on the horizontal axis by writing the *planned*
  `hip_vel` to the body, but the pose hip is still the measurement.
- The whole climb path is built from `fiction`:
  `plant_y` compares to `fiction.hip.y + depth`, `hip_target_y` reads
  `fiction.feet[i].pos.y`, the vertical servo drives toward `fiction.hip.y`
  with `fiction.v_hip.y`. That is exactly the input-as-output pattern.
- `hip_vel` emitted is `Vec2::new(v_cmd, 0.0)` — **not** `v_ref_x`, and y is
  always 0. So `WALK_HIP_VEL` executes the raw speed command, and it **bypasses
  `SWING_TARGET_DRIVE`** (the pose-driven `v_ref` only feeds the torso impulse,
  which `WALK_HIP_VEL` disables). On stairs the pose-drive is the thing that
  would slow/stop the body at a riser — likely we must emit `v_ref_x` in
  `hip_vel` (and add a planned vertical channel) so the plan actually drives.

## Committed state / knobs (all flag-gated, defaults = old behaviour)
`walker_control/src/control/config.rs`:
- `walk_hip_vel: bool` (`WALK_HIP_VEL`) — write planned `hip_vel.x` onto body
  particles (feet excluded) in `walker.rs::actuate_stage`; replaces the torso
  impulse. **The flat fix.**
- `walk_hip_drive: f32` (`WALK_HIP_DRIVE`) — offset `pose.hip` forward by
  `v_ref·dt·gain` (strut hip pull). ~146 px/s on flat; superseded by hip_vel.
- `swing_target_drive: bool` (`SWING_TARGET_DRIVE`, default false, but the
  comment says *"on the stairs the pose-target drive climbs better"* → try
  `=1` for stairs) — feeds `½(pin+aim)` midpoint velocity to the torso drive.
- Climb servo defaults: `climb_flat_eps = 2.0`, `climb_v_max = 280`,
  `climb_kp = 8.0`, `climb_accel_max = 3000` (≈3g, must exceed gravity to lift a
  step). Env: `CLIMB_*` are NOT wired in `walker_qa` today — add if sweeping.
- Gait defaults used by QA: `WALK_FORCE_KP=2000`, `WALK_HIP_HEIGHT=88`,
  `SWING_TS=0.28`, `STEP_HEIGHT=60`, `JOINT_GUARD=1`, `KINEMATIC=0`.

## How the climb path works today (`walker_control/src/control/walk.rs`)
- **`plant_y`** (≈L299): while swinging, if a traced planted column's surface y
  differs from `fiction.hip.y + depth` by `> climb_flat_eps`, the swing foot
  targets that **traced tread y** instead of the flat `hip.y + depth`.
- **Swing foot y** (≈L397): interpolates `start_y → y_p` with the smootherstep
  ease minus the `sin²` lift bell (STEP_HEIGHT). The arc clears the riser.
- **`hip_target_y`** (≈L311): when `plant_y` is live, target = `surf_low − depth`
  where `surf_low` is the **lowest** planted foot y (largest y in y-down). So the
  hip only rises once the higher foot is the support (one step behind the plant).
- **Vertical servo** (≈L451): `α_y = clamp(climb_kp·(v_y_target − fiction.v_hip.y),
  ±climb_accel_max)` with `v_y_target = (target − fiction.hip.y)/t_eff` clamped
  to `climb_v_max`. Rides the **measured** hip.
- **Horizontal drive** (≈L431): `pose_drive = swing_target_drive && swing &&
  swing_has_aim` ⇒ `v_ref = ((½(pin+aim)) − hip)/t_eff` clamped to
  `swing_target_v_max`; else `v_cmd`. Emitted `hip_vel` is `v_cmd` (see above).
- Foot targets and `posé.hip` are built from `fiction` (measured hip y, measured
  foot y). `upper_angle = 0` (upright hip joints).

## Terrain grid + probing (`walker_control/src/terrain_grid.rs`, `observe.rs`,
`walker.rs::probe_stage`, `walker_control/src/plugin.rs`)
- World-aligned columns, **`GRID_SPACING = 10.0`**, `GRID_BEHIND=6`,
  `GRID_AHEAD=18` ⇒ lookahead **180 px**; `GRID_CELLS=25`, `GRID_TRACES=26`.
- `GRID_HOLD_TICKS=45` (0.5 s); aged samples become `Unknown` and re-probe.
- Probe: one downward ray **per missing column per tick**, 1-tick latency.
  `probe_stage` → `VelloRayTraceCommand` → GPU raytrace → `observe_tick` folds
  answers via `observer.sample_terrain` (needs the GPU collision chain; headless
  QA still runs it). `PROBE_RISE_ABOVE_HIP=12`, `PROBE_DROP_FRAC=1.0`.
- `pose_score::choose` reads `grid.surface(k)` per column and `end.feet` carries
  the tread y; `FeetReach` checks chords from the **midpoint hip** (frame-wrong
  for the real hip but OK here). A 40 px-higher tread is *closer* to the hip, so
  its chord is shorter → reachable; it just must be ahead of `pin_x` and
  `half_stride ≤ max_dx`.
- `draw_terrain_grid` (main.rs) overlays columns/risers; `TERRAIN_DEBUG=0`
  disables. `terrain_telemetry` writes `tmp/walker_qa/<TAG>.terrain.csv`
  (discovery events `t,char,k,x,state,y`).

## STAIRS map (`walker_qa/src/maps/stairs.rs`, `maps/mod.rs`)
- `Stairs { x0=455, tread_w=40, rise=40, count=8 }`; `x1=775`,
  `flight_height=280` (top ~7 risers). Env: `STEP_X0`, `STEP_W`, `STEP_H`,
  `STEP_COUNT`.
- `FOOT_SURFACE_Y=312` (floor), `SLAB_HALF_THICKNESS=20`, `FLOOR_HALF_LEN=2400`.
- Packed as **one band** with sharp corners (`TopStyle::Sharp`); a height
  sampler would slant the riser, so do not switch it to sampled.
- Walker starts near x≈172; at ~232 px/s it reaches `x0=455` in ~1.2 s.

## How to run
```bash
# baseline (expect: stalls/braces at the first riser)
RUN_SECS=60 tools/physics-qa/run_walker_qa.sh stairs_base \
  MAP=stairs SCRIPT=plans/walk240_script.json \
  WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 \
  JOINT_GUARD=1 KINEMATIC=0 SWING_TARGET_DRIVE=1 WALK_HIP_VEL=0

# with the flat fix
RUN_SECS=60 tools/physics-qa/run_walker_qa.sh stairs_hv \
  MAP=stairs SCRIPT=plans/walk240_script.json \
  WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 \
  JOINT_GUARD=1 KINEMATIC=0 SWING_TARGET_DRIVE=1 WALK_HIP_VEL=1
```
- `SCRIPT=plans/walk240_script.json` = stand 0.5 → move +x 240 for 10 s → stand.
  (`stand`, not `wait`, is the valid JSON cell.) A slower command (e.g. 120)
  may climb more reliably; add a new script if so.
- Artifacts: `tmp/walker_qa/<TAG>.{csv,terrain.csv,hips_feet.png,log}`.
  Add `AIM_TRACE=1` for per-swing aim lines; `TERRAIN_DEBUG` defaults on.

## What to watch (metrics)
- Plot `tmp/walker_qa/<TAG>.hips_feet.png`: hip y should rise in ~40 px
  stair-steps; foot y (`PLLLy`/`PRLLy`) should step up 40 px and dwell on treads;
  x keeps advancing. The terrain panel shows the stair profile + body paths.
- CSV: `mode` (walking), `grounded`, `P3y` (hip climbs in ~40 px buckets),
  `P3x` progress, `v_filt`, `planL/planR` y, foot `PLLLy/PRLLy`.
- `terrain.csv`: columns should discover treads at y = 312 − 40·k.

## Likely blockers / hypotheses (ordered)
1. **Horizontal drive ignores the riser.** `WALK_HIP_VEL` writes `v_cmd` and
   bypasses `SWING_TARGET_DRIVE`, so the body is driven at full speed into the
   riser with no slow/stop. Fix candidate: emit `v_ref_x` in `hip_vel` (and let
   `pose_drive` slow near a riser), or gate `walk_hip_vel` to pause when the next
   plant is a higher tread until the foot lands.
2. **The climb vertical rides the measurement.** `hip_target_y` uses measured
   foot y and the servo uses `fiction.hip.y/v_hip.y`. Per the user principle,
   command a planned hip height/velocity up the step instead.
3. **`SWING_TARGET_DRIVE` is bypassed by `WALK_HIP_VEL`** (see knob note). On
   stairs, either turn `WALK_HIP_VEL` off and use pose-drive, or make `hip_vel`
   carry `v_ref_x`. This is the first experiment to settle.
4. **Timing**: the hip rises only when the higher foot becomes the lowest
   support, so the body lifts one step behind the plant. With `SWING_TS=0.28`
   and a 40 px rise it needs ~143 px/s vertical (`climb_v_max` 280 OK) and a
   stiffer/longer stance may be needed to actually rise before the next swing.
5. **Foot clears the riser?** `STEP_HEIGHT=60 > rise 40` — the lift bell should
   clear it; verify no riser penetration in the plot.
6. **Terrain probing latency / window**: 180 px lookahead at 10 px spacing sees
   the riser well before `x0`; confirm `terrain.csv` fills treads (not misses).
   `probe_results` folds **all** pending columns, so fast travel is covered.
7. **`FeetReach` frame** still measures from the midpoint hip; if a higher-tread
   plant is rejected unexpectedly, check `half_stride ≤ max_dx` at depth 88
   (`max_dx = 0.9·√(110²−88²) = 59.4`).

## File anchors
- Climb path: `walker_control/src/control/walk.rs` (L292–460).
- Scoring: `walker_control/src/pose_score.rs`, `scoring.rs`.
- Grid: `walker_control/src/terrain_grid.rs`; probe `walker.rs::probe_stage`,
  `observe.rs::observe_tick/probe_results`; wiring `walker_control/src/plugin.rs`.
- Terrain telemetry: `walker_control/src/terrain_telemetry.rs`.
- Map: `walker_qa/src/maps/stairs.rs`, `maps/mod.rs` (constants, `spawn_terrain`).
- Env wiring: `walker_qa/src/main.rs::apply_control_env` / `apply_lower_env`.
- Config: `walker_control/src/control/config.rs` (climb_*, walk_hip_vel, ...).
- Prior fix: `plans/walk-speed-debug-handoff.md`; plot command in
  `tools/physics-qa/README.md`.

## Gotchas
- QA script JSON cells are `stand | move | boost | jump` (no `wait`).
- Floor spans ±2400; a fast walk reaches the edge ~9.6 s (looks like a fall).
- `walk_hip_vel` writes x only (keeps each particle's y); a vertical plan drive
  does not exist yet — needed for clean climbs.
- Tests: `cargo test -p walker_control` (192 pass at `a470976`). Scratch sweep
  script `tools/physics-qa/_sweep240.sh` was removed before the commit.

## End-to-end result (2026-12-11, HEAD `a470976`)
Ran both run commands above with `RUN_SECS=45`. Artifacts in
`tmp/walker_qa/stairs_base.*`, `tmp/walker_qa/stairs_hv.*`.

### Baseline `stairs_base` (`WALK_HIP_VEL=0`, `SWING_TARGET_DRIVE=1`)
- **Never crosses the first riser.** Hip x 173 → peaks ~413 at t≈8 s then
  oscillates; avg 20.8 px/s; ends `standing` at x≈414 (riser at 455).
- Hip height flat **~85–92 px all run** → no climb. Feet swing onto the riser
  region (R foot x max 455) but the body never rises: braces/walks in place at
  the toe. Confirms the docstring prediction.
- Terrain discovery: floor 312 + treads 272/232/192 (first 3 risers, x≤600).
  Probing works; it just has no drive to climb.

### Flat-fix `stairs_hv` (`WALK_HIP_VEL=1`, `SWING_TARGET_DRIVE=1`)
**CORRECTION (user): this is NOT a climb — it is a launch ("chopper").** An
earlier read of the hip-height-per-tread numbers (94→366) looked stair-like,
but the full telemetry shows a projectile:
- `max |P3vy| = 16517 px/s`, `max |P3vx| = 3633 px/s`; hip apex ~**6100 px**
  above the floor; `grounded` flickering; the body keeps rising well past the
  top tread (x=775 hipH=366 → x=867 hipH=409 → x=1111 hipH=901 → …).
- The feet are **inside the staircase** while the hip flies over it: at
  x=535 surfH=80 but RfootH=69; x=575 surfH=120, RfootH=105; x=735 surfH=280,
  both feet ~255/263 (10–26 px below the tread). So it never stands on a tread.
- Mechanism: `WALK_HIP_VEL` is an **unconditional world-frame velocity source**.
  Every tick it re-writes a particle's velocity while the solver is pushing that
  particle out of the riser; re-injecting the velocity each tick does work
  against the contact → the risers/large vertical contact turn into a thruster.
  On flat that same write is what fixed the speed, but on stairs it pumps
  energy (the hip-height-per-x coincidence is just a ballistic arc at ~1:1).
- Terrain discovery: floor + **all 8 treads** (312, 272, 232, 192, 152, 112,
  72, 32). Full flight seen — the perception side is fine.
- Verdict: **neither variant climbs.** Baseline stalls at the toe; `hv` is an
  unstable energy pump. `WALK_HIP_VEL` in its current form cannot be the climb
  driver.

### Concrete next experiments (revised)
1. **Do not chase the post-top fall** — the body is already a projectile before
   it reaches the top. Treat `WALK_HIP_VEL` on terrain as unsafe.
2. Make the velocity write **contact-aware / bounded**: only apply it when the
   stance foot is planted and the projected move does not drive into a riser;
   clamp the per-tick velocity change. Or drop the velocity channel on climbs
   and use the pose/target drive (`SWING_TARGET_DRIVE` with `WALK_HIP_VEL=0`).
3. Get a **true stair-step hip trace**: with `WALK_HIP_VEL=0` + pose drive,
   verify the hip rises in discrete ~40 px treads with feet dwelling on treads
   (foot y ≈ 312−40·k, not penetrating), and x advancing step by step.
4. Add a **flat top landing** past `x1` so "end to end" = climb + walk on top,
   and a command that stops there.
5. Then make the vertical servo drive from the **plan** (tread targets) rather
   than measured `fiction.hip.y`.
6. Keep the climb slow: `climb_v_max=280` at 240 px/s horizontal is already
   ~1:1; a slower command (120) gives the servo time to settle each tread.

## Root cause of the "chopper" (same bug as `w240_hd1_hv`)

`tmp/walker_qa/w240_hd1_hv.hips_feet.png` has the identical signature, and it
proves the trigger is **not stairs**: two same-axis actuators at t≈3 on the
flat floor, `max |P3vx|` 6418 / `max |P3vy|` 13743, `grounded`→0, feet looping
in pitch (the "chopper").

### The mechanism: an absolute velocity overwrite driven against a positional constraint
XPBD here is a **position-projected** solver, and the velocity is *derived from
positions*, not the other way round:
1. `queue_connect_particle_velocity` stores an absolute target in
   `queued_velocity_controls`; `apply_queued_connection_velocity_controls`
   ([`collision_response.rs`](../study_vello/integrations/vello_physics/src/collision_response.rs:788))
   runs **once per frame before the substeps** and sets
   `particle.velocity = target` ([`soft_body_connection.rs`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:142)).
2. Each substep **integrates positions from that velocity**
   (`predict_positions`, [:151]) then **projects positions** with every
   constraint — external-position, contacts, distance/angular/upright,
   bilinear ([:864]).
3. `post_step` then **re-derives velocity from the position change**:
   `v = 0.999·(pos−previous_pos)/dt` (`update_particles_velocity`, [:161],
   called per substep at [:450]/[:832]).

So a forced velocity only chooses the integration direction for one predict;
the constraints immediately overwrite it with *their* implied velocity. If a
positional constraint **disagrees** with the forced velocity, you get a driven
loop: force v → predict overshoots → constraint projects back → the projection
becomes a large velocity → next frame force v again → the constraint must undo
the same work again. With stiff legs (`hip_compliance=1e-9`, `knee=1e-8`) and
`STABLIZE_STEPS_COUNT` sub-iterations the correction is large, so it diverges
fast — a driven stiff oscillator, not damping.

An **impulse** (`ExternalForce::Impulse` → `pos += J·inv_mass·dt`, consumed
once, [:812]) is mass-consistent and bounded, which is why the jump/torso paths
never do this. The velocity overwrite is the odd one out.

### Why each case blows up
- **`w240_hd1_hv` (flat):** `WALK_HIP_DRIVE` moves the strut **rest length**
  (`pose.hip = fiction.hip + v_ref·dt·gain`, a positional target) while
  `WALK_HIP_VEL` overwrites the **same hip's velocity** — two controllers on one
  x DOF. Either alone is fine (`w240_hd1`: 212/163; `w240_hv2`: 322/max-vy only
  at the end-of-slab fall).
- **`stairs_hv`:** the risers are a **vertical positional constraint**. The
  forced x-velocity is driven into the wall, the contact projects the body out,
  `update_particles_velocity` turns that into velocity, and the 1:1 stair slope
  redirects the horizontal thrust into a vertical climb/slide. Trigger is the
  contact at t≈2–3 (vy 437→555, grounded 0.72→0.23), not the map edge.
- **Why `WALK_HIP_VEL` alone on flat worked:** the stiff floor normal is
  **vertical** and the forced velocity is **horizontal** — orthogonal, no fight;
  and the stance foot is excluded from the write. Add a same-axis driver
  (`hd1`) or a vertical wall (risers) and the loop closes.

### Implication for the fix
Do not use an absolute velocity overwrite as the climb/translation drive. Use
impulses (mass-scaled, consumed) or a positional target whose implied velocity
is bounded; if a velocity channel is kept it must be contact-aware (skip/clamp
when in contact along the driven axis, never drive into a surface). Never stack
`WALK_HIP_DRIVE` and `WALK_HIP_VEL`.

## Impulse + speed-capped vector drive (2026-12-11, after `ed79fd9`)
The plan now emits a **2-D velocity vector**, delivered as an impulse (both
axes), with the strut reference lead on both axes:
- `v_ref_x` = pose-midpoint ref when `swing_target_drive`, else `v_cmd`;
- `v_ref_y` = climb ref toward `hip_target_y`;
- `plan_v = (v_ref_x, v_ref_y)` **capped DOWN** to `|v_cmd|` (never scaled up);
- `hip_vel = plan_v`; `pose.hip = fiction.hip + plan_v·dt·drive`.

Runs (`SWING_TS=0.28`, `WALK_HIP_HEIGHT=88`):
- **Flat** (`flat_vec2`, `pd=0`): stable **226–235 px/s**, hip 89 px. No
  regression.
- **Stairs** (`st_vec2`, `SWING_TARGET_DRIVE=1 WALK_HIP_DRIVE=1`): **clean
  partial climb** — hip 90→294 over ~5 treads, max foot penetration 2.3 px, no
  chopper — then it **stalls/oscillates around x≈600**: the hip keeps rising
  while x stalls and reverses by t≈11 s.
- **Forcing the magnitude UP to the full command** along the climb direction
  (`spd_stairs`) **choppers**: hip 349→8955 px, `v→±3000`. So the cap is a
  **ceiling, not a set-point**.

### New diagnosis (user): stance-edge jam
"if you don't let go of the edge of the stair and the force kept on pushing
because it thinks it still has stance feet on the stairs, it could act crazy."
Both feet stay stance/grounded on a riser edge (`grounded` stays 1.0 through the
stall), the horizontal drive keeps pushing behind the pinned foot, so the body
cannot advance; with the full-command version that same jam turns into the
chopper. The drive is **not contact/stance-aware**.

### Next fix direction
- Gate the climb drive on **stance release**: do not push horizontally while the
  stance foot is pinned on the riser edge (both feet stance); require/force the
  swing foot to lift and clear the tread before advancing the hip.
- Instrument **per-foot contact** in the CSV (the current `grounded` is the body
  CoM contact) so the jam is measurable, not inferred.
- Keep the speed cap a ceiling (never scale up to command on the climb).

## Reach clamp in the actuator (2026-12-11, uncommitted)
Confirmed by the measured hip→foot chord in the CSV:

| run | max chord | ticks with chord > 110 px |
|---|---|---|
| `spd_stairs` (chopper) | **1318 / 1302 px** | **52 %** |
| `st_vec2` (clean) | 127 / 111 | 12 % |
| `st_vec3` (clamp) | **112 / 111** | 12 % |

The chopper is a foot ~1300 px from the hip: a world-pinned stance foot welded
to the floor while the body flies. Root cause in the actuation: `solve_leg_ik`
clamps the foot to reach, but `ik_knee_target` discards that effective foot and
`leg_commands` built the strut `rest_length` from the **raw** `pose.foot` — so the
stiff strut could command a chord longer than `thigh + calf`, fighting the
external hip impulse.

Fix (in `walker_control/src/actuate.rs`): `clamp_foot(hip, foot, reach)` clamps
the commanded foot onto the reach circle **before** the strut and the IK/angle
targets are derived, so the leg can never be commanded past full extension.
Reachable poses are unchanged. Test
`an_out_of_reach_stance_foot_is_clamped_to_the_leg_reach` (193 tests pass).
`flat_vec3` unchanged (221 px/s); `st_vec3` still a clean partial climb
(pen 2.7 px), and the measured chord cap drops 127→112.

### Still open (the "both active" half)
The clamp bounds the **leg** side. The external hip impulse and the stiff strut
can still pull against each other at full extension. Next: project the plan
velocity onto the stance chord tangent — drop the component that stretches a
stance leg already at reach — so the force yields instead of fighting the leg.
The alternative is to release the stance foot (idle strut / `stance=false`) once
its chord hits reach.
