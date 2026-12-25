# Lower-body merge plan — one legs layer for `WalkingCtrl` and `LowerDriver`

Working notes for merging the two lower-body implementations:
[`WalkingCtrl`](../walker_control/src/control/walk.rs) (the walk law, which also
owns its own legs) and [`LowerDriver`](../walker_control/src/control/lower.rs:116)
(the driver the mocap lower body and the recovery already share).

Sections 1–2 are the current state, 3 is the contract both must satisfy, 4–5
the merge and its stages, 6 the open decisions, 7 the risks.

## 1. What each part does today

### 1.1 `WalkingCtrl` — the walk law *and* its own lower body

Files: [`control/walk.rs`](../walker_control/src/control/walk.rs),
[`walk/law.rs`](../walker_control/src/control/walk/law.rs),
[`walk/arc.rs`](../walker_control/src/control/walk/arc.rs),
[`walk/exit.rs`](../walker_control/src/control/walk/exit.rs).

State it carries: world pins `pin_x/pin_y[2]`, `swing_leg`, `swing_from_x`,
`swing_aim_x/y`, `swing_lift`, the pose height `pose_y` and its swing start
`pose_y_from`, the latched clock `swing_ts_eff`, the latched stride
`swing_stride` and grader mode `swing_stride_len`, `phase`
(`DoubleSupport`/`Swing`), `timer`, `steps`, `step_dir`, `entry_depth`, `since`,
`reach`, and the cliff `handoff`.

One tick (`step`):

1. **seed / re-latch** (`seed`, `latch_feet`, `reseed_direction`): both pins are
   the measured feet, each `pin_y` the traced `surface_near` where the foot
   touches (a non-touching foot keeps its measured y); the trailing foot is the
   swing leg; a commanded direction flip re-latches everything.
2. `depth = depth_now(cfg, ramp)` (entry depth → `walk_hip_height` over
   `walk_crouch_ts`); `reach_dx = √((0.96·reach)² − depth²)`.
3. **exit** ([`cliff_exit`](../walker_control/src/control/walk/exit.rs:39)): the
   lip limit the plan may not pass, and the `Handoff` to `Airborne` once the hip
   is past it. [`JumpExit`](../walker_control/src/control/walk/exit.rs:106) is
   the jump-intent latch moved out of the state machine.
4. **rule 1** ([`stride_law`](../walker_control/src/control/walk/law.rs:88)):
   stride = one measured tread (`nose_spacing`) or `walk_stride_length`, clamped
   to `2·SWING_STRIDE_SAFE·reach_dx`; `T = stride / |v_plan|`; `v_plan` capped at
   `stride / MIN_SWING_TS`.
5. **phase clock** ([`advance_phase`](../walker_control/src/control/walk/law.rs:164)):
   double support → lift-off: latch clock, stride and grader mode; project the
   lift-off advance; ask [`choose_before`](../walker_control/src/pose_score.rs:194)
   for the plant; record `swing_from_x`, `swing_aim_*`, `pose_y_from`, the
   terrain-derived `swing_lift`. Swing → when `timer >= T` latch the pin at the
   **scored plan** and flip the swing leg.
6. **rule 2** ([`height_law`](../walker_control/src/control/walk/law.rs:143)):
   `hip_target_y = max(stance pin y, landing tread y) − depth`.
7. **grade** ([`rescore_aim`](../walker_control/src/control/walk/law.rs:308)):
   every swing tick the plant is re-graded with the latched stride mode.
8. **arc** ([`emit_feet`](../walker_control/src/control/walk/arc.rs:39)): stance =
   the pin verbatim; swing = smootherstep in world x from the measured lift-off
   to the aim, a vertical ease (running ahead of the clock on a climb,
   `VERT_LEAD`), a `sin²` lift bell (`max_ground_between` + clearance), then the
   clamps: lift cap under the hip, chord floor, ground clamp.
9. **drive**: [`pose_y_step`](../walker_control/src/control/walk/law.rs:346) eases
   `pose_y` toward the target (floored by
   [`reach_floor_y`](../walker_control/src/control/walk/law.rs:378));
   `v_ref_x = dx_ground/T · ramp`; `v_ref_y = (target − hip.y)/HEIGHT_TAU`;
   `hip_ref` clamped by
   [`clamp_hip_corridor`](../walker_control/src/control/walk/law.rs:391); then
   `Impulse::plan_vel(plan_v)`.

It emits `Pose { hip, feet, stance }`, `plan = feet`, `hip_vel`, the impulse.

### 1.2 `LowerDriver` — the shared driver for sources

File: [`control/lower.rs`](../walker_control/src/control/lower.rs:116). Two
sources: [`LowerPart`](../walker_control/src/control/mocap/lower.rs:58) (a mocap
clip's lower body) and [`RecoverCtrl`](../walker_control/src/control/recover.rs:52)
(the recovery to the mutual pose).

A source builds [`LowerTargets`](../walker_control/src/control/lower.rs:87):
`hip_x`, a [`HipIntent`](../walker_control/src/control/lower.rs:62) (`Mutual` =
`ready_hip_y(low, cfg)`, `World(y)`), and one
[`LegRequest`](../walker_control/src/control/lower.rs:71) per leg: `Settle(at)`
(be stance on this world ground point), `Track(off)` (swing at `hip + off`, the
source's own trajectory), `Plant(plant)` (swing on the driver's arc to a world
plant).

Driver state: `stance[2]`, `pin[2]` (latched on contact at the measured foot),
`surface[2]`, `max_chord[2]`, `swing_from`, `swing_plant`, `swing_t`, `settle`,
`track`, `prev_hip`.

One tick ([`step`](../walker_control/src/control/lower.rs:192)):

1. **requests** — `Settle`: a stance leg holds its pin; an unlatched leg latches
   when `contact && at_plant` (within `LAND_TOL_X = 6`), pin = the measured foot,
   `surface = surface_near`, `max_chord = max(0.97·reach, chord)`. `Track`: latch
   the offset; leave stance if the other leg supports. `Plant`: leave stance (or
   latch the plant on an already-airborne leg) — vetoed unless the other leg is
   stance or neither foot touches (`can_swing`).
2. **hip** — from the stance pins only: `y = Mutual → ready_hip_y(low, cfg)` or
   `World(y)`; then the stance-leg reach feasibility (`feasible_y`: lower the hip
   until every stance chord ≤ `max_chord`); then the slews (`HIP_SLEW_V_MAX`,
   `ROOT_SLEW_V_MAX`).
3. **root drive** — `root_v = feedforward + ROOT_KP·(hip_t − hip)`, clamped by
   `ROOT_V_MAX` / `ROOT_Y_KP` / `ROOT_Y_V_MAX`.
4. **feet** — stance: the pin; `Plant`:
   [`swing_point`](../walker_control/src/control/lower.rs:387) (smoothstep
   from→plant, `max_ground_between` bump + `step_height`, an arrival hold keyed on
   the measured foot) then
   [`clamp_reach`](../walker_control/src/control/lower.rs:414); `Track`:
   `clamp_reach(hip, hip + off)`; else the `settle` point.

It emits `LowerOut { hip, feet, stance, swing_done, root_v, plan }`; the callers
turn `root_v` into `Impulse::TorsoVel` (mocap, recover).

### 1.3 The other lower-body emitters (not on the driver)

- [`StandingCtrl`](../walker_control/src/control/standing.rs:62): the mutual rest
  offsets on the local ground (`support::surface_ref` + `ready_hip_y`), eased in
  from the previous mode's pose; no pins, no impulse.
- [`SimpleJumpCtrl`](../walker_control/src/control/jump_gait.rs:50): a stance-leg
  extension + a free-leg leap, driven by `TorsoAccel` / `Launch`.
- [`AirborneCtrl`](../walker_control/src/control/airborne.rs:60): tucks both feet
  under the hip, inherits the entry pose, no stance.
- `HopCtrl`, `BoostStartCtrl` (torso channels), the mocap upper body and the
  `PickCtrl`/`PitchCtrl` arm reach (`HAND_REACH_FRACTION = 0.995`), the
  kinematic and learned controllers.

Only mocap + recovery drive their legs through `LowerDriver`; the walk is the
only other controller with world stance pins.

## 2. Where the logic repeats

| # | concern | `WalkingCtrl` | `LowerDriver` | other copies |
|---|---|---|---|---|
| R1 | stance foot on the ground | `latch_feet` / `reseed_direction`: pin = measured foot, `pin_y = surface_near` | `Settle` latch: pin = measured foot on contact, `surface = surface_near`, `at_plant` band | `StandingCtrl` (`surface_ref`), mocap (`choose_plant`) |
| R2 | reach envelope | `REACH_SAFE_FRACTION = 0.96` (`FeetReach` limit, `reach_dx`) | `REACH_FRACTION = 0.97` (`clamp_reach`, `max_chord`, `feasible_y`) | `CHORD_REACH_FRACTION = 0.97` in `mocap/lower.rs`, `support::choose_plant(max_chord)`, `HAND_REACH_FRACTION = 0.995` (arm) |
| R3 | hip height law | `height_law`: `max(pin.y, plant.y) − depth` | `HipIntent::Mutual` → `ready_hip_y(low_stance, cfg) = low − depth` (mocap adds its squat `drop`) | `StandingCtrl` (`ready_hip_y`) |
| R4 | hip reach feasibility | `reach_floor_y` + `clamp_hip_corridor` | `feasible_y` per stance leg with `max_chord` | — |
| R5 | hip rate limit | `climb_v_max` in `pose_y_step`; `HEIGHT_TAU` on `v_ref_y` | `HIP_SLEW_V_MAX`, `ROOT_SLEW_V_MAX`; `ROOT_KP` / `ROOT_V_MAX` / `ROOT_Y_KP` / `ROOT_Y_V_MAX` in `root_v` | — |
| R6 | swing arc | `emit_feet`: world-x smootherstep, vertical ease + `VERT_LEAD`, `sin²` bell from `max_ground_between` + `swing_clearance`, lift cap, chord floor, ground clamp | `swing_point`: smoothstep x/y, bump from `max_ground_between` + `step_height`, arrival hold on the measured foot; then `clamp_reach` | — |
| R7 | swing clock | derived `T = stride/abs(v_plan)`, latched at lift-off (`swing_ts_eff`) | fixed `swing_ts = swing_duration_ts`, per-leg `swing_t` → `u` | — |
| R8 | when a plant becomes a pin | on the **clock**, at the **scored plan** (`pin = swing_aim`) | on **contact**, at the **measured foot** (within `LAND_TOL_X` of the plant); recover adds a `landing` phase after `swing_done` | — |
| R9 | support invariant | the phase clock (one swing leg while the other is a pin) | explicit `can_swing` veto (other leg stance, or neither foot in contact) | — |
| R10 | root drive | `Impulse::plan_vel(plan_v)` (x: plan speed, y: height servo) | `root_v` from `ROOT_KP` on the hip target → `Impulse::TorsoVel` | — |
| R11 | plant choice | `pose_score::choose_before` (graded stride/velocity + `FeetReach`, cliff lip) | `support::choose_plant` (a terrain cell nearest the desired offset, reach-gated) in mocap and recover | — |
| R12 | in-flight foot target clamp | the arc's clamps (R6) | `clamp_reach` on both `Track` and `Plant` | `CHORD_MIN` in mocap |
| R13 | depth source | `depth_now` (ramped `walk_hip_height`) | `support::depth(cfg)` | `StandingCtrl` (`rest_offsets`), `support::ready_hip_y` |

Config knobs the two sides read: `walk_hip_height` (both, via
`support::depth`), `swing_duration_ts` (**driver only** now — the walk's clock is
derived, which is exactly why they should share this layer), `step_height`
(driver), `swing_clearance` (walk), `walk_stride_length` (walk).

## 3. The constraints both must satisfy

These are the "hip, feet and ground interact properly" rules; today each
implementation has its own version of several of them.

- **K1 — stance is a ground pin.** A foot in stance is a world anchor on a
  traced terrain surface (`surface_near`). No source moves it; to move it the
  source asks for a swing. (R1)
- **K2 — one reach envelope.** Every emitted foot and the hip stay within
  `reach_safe = 0.96·reach` of each other. One constant, one chord test: the plan
  gate (`FeetReach`), the arc clamp and the hip feasibility all read it.
  (R2, R4)
- **K3 — hip height from the lower plant.** `hip_y = depth` above the LOWER of
  the world plants (the stance pins and the planned plant), then lowered until
  both sites stay inside `reach_safe` (the reach-disc floor), then rate-limited.
  (R3, R4, R5)
- **K4 — the whole-move invariant.** Between one both-feet-down pose and the
  next, the hip and every pin stay inside `reach_safe`. The walk states it as
  `stride <= 2·reach_dx`; a clip's `Track` offset and a `Settle`/`Plant` target
  must respect the same bound. (R2, R6, R8)
- **K5 — one stance while grounded.** At most one foot in the air unless neither
  foot touches. (R9)
- **K6 — the arc clears the ground.** A swing lifts over `max_ground_between`
  plus a clearance and lands on the plant's traced tread; no foot is commanded
  through a riser or below the floor. (R6)
- **K7 — the source asks, the legs layer clamps.** A source says per leg "stance
  here / swing along this / plant there" and a hip intent; it never emits a foot
  or hip that violates K1–K6.
- **K8 — latch truth (the one policy split).** When a requested plant becomes a
  pin: on the **clock at the plan** (the walk: the clock decides *when*, the
  scorer decides *where*) or on **contact at the measured foot** (clips and
  recovery: contact is truth). Proposal: both, as two request kinds on one
  implementation — `Plan { at, t }` for the walk, `Plant(at)` / `Settle(at)` for
  the others.

## 4. Shape of the merge

A shared `control/legs.rs` (or a `control/lower/` directory) owning everything
physical:

```
source (walk law | mocap clip | recovery)
   |   per leg:  Stance(at) | Swing{ Track(off) | Plan{ at, t } | Plant(at) }
   |   hip:      hip_x + HipIntent (Mutual | World(y)) + the plan velocity
   v
legs (K1..K6)
   pins + surfaces   stance latch, immutability, surface_near
   reach             0.96*reach, chord gate, corridor clamp
   hip law           lower plant - depth, reach floor, slew limit
   swing arc         from -> to, ground bump + clearance, lift cap
   one-stance veto
   v
LowerOut { hip, feet, stance, swing_done, root_v, plan }
```

- **The walk becomes a source.** `WalkingCtrl` keeps only the law — the depth
  ramp, the stride (`stride_law`), the grade (`pose_score`), the clock, the exits
  (`cliff_exit`, `JumpExit`), the pin bookkeeping for a direction flip — and
  sends `Plan { at: aim, t: T }` for the swing leg, `Stance(pin)` for the other,
  `HipIntent::World(hip_target_y)`, and its `v_plan` drive on the plan-velocity
  channel.
- **Mocap and recovery stay sources** on the same legs layer (`Track` /
  `Settle` / `Plant`), behaviour unchanged.
- **Deleted**: one of the two arcs, one of the two hip-height paths, one of the
  two reach constants, one of the two hip clamp implementations, one of the two
  root drives, `CHORD_REACH_FRACTION`, `REACH_FRACTION`, and the walk's private
  reach helper (whatever of `walk/arc.rs`'s clamp set survives K2/K6 moves into
  the shared arc).

## 5. Stages (each green: `cargo test -p walker_control --lib` + the replays)

0. **Name the contract**: a `legs::reach` module with the single
   `reach_safe`/`reach_dx` and the corridor helpers; both the walk and the driver
   call it. A/B the 0.96 vs 0.97 fraction on the clips and the recovery (Q2).
1. **Share the hip law**: move `height_law` / `reach_floor_y` /
   `clamp_hip_corridor` behind one `hip_law(pins, plant, depth, reach_safe,
   rate)`; the driver's `HipIntent::Mutual/World` + `feasible_y` + slew become
   inputs to it. Both sides keep their own drive channel for now.
2. **One swing arc**: merge `walk/arc.rs` and `swing_point` into
   `legs::arc(step, u)` with a single lift input (terrain `max_ground_between` +
   clearance; `step_height` becomes the clearance floor or is dropped), one set
   of clamps (lift cap, chord floor, ground clamp) and one arrival rule. A/B the
   `VERT_LEAD` / `step_height` / arrival-hold differences on the riser and clip
   replays before deleting either.
3. **The walk as a source on `Legs`**: add `Plan { at, t }` (clock-latched) and
   `Stance(at)`; move `latch_feet`/`reseed_direction` into the leg state; the
   walk's `step` becomes law → request → `Legs::step` → emit.
4. **One root drive**: settle the channel (Q3) and keep the hip drive in one
   place, not both.
5. **Delete the duplicates + re-document**: `REACH_FRACTION`,
   `CHORD_REACH_FRACTION`, the dead arc/height code, `swing_duration_ts` for the
   walk (it stays as the trajectory sources' arc clock), and any QA knob that
   only fed them.

## 6. Open decisions (settle before stage 3)

1. **Latch truth (K8)**: two request kinds on one implementation (proposed), or
   one truth for everything? Plan-truth is what the last two commits fixed for
   the walk; contact-truth is what the clips and the recovery rely on.
2. **Reach fraction**: 0.96 (walk grader/arc) vs 0.97 (driver/mocap). One value
   for both — 0.96 is the stricter and is what the walk's tests and the reach
   corridor use; moving the clips to it needs a clip replay.
3. **Root drive channel**: `Impulse::PlanVel` (the walk: x always, y when the
   height servo moves) vs `Impulse::TorsoVel` (the driver: hip+waist pair; the
   mocap root is a real reconstructed velocity). Keep `TorsoVel` for trajectory
   sources and `PlanVel` for the walk, or unify?
4. **Lift**: `step_height` (driver, fixed) vs `swing_clearance` (walk, terrain +
   fade). One knob, or a clearance with an optional floor?
5. **`swing_duration_ts`**: after the merge it only clocks the driver's own
   `Plant` arc (recovery), not the walk. Keep it as the trajectory-source arc
   clock, or derive that clock from a stride/target length too?
6. **Scope**: `StandingCtrl` and `SimpleJumpCtrl` have no pins (rest pose /
   launch). Leave them out (they only share `support::ready_hip_y`), or fold
   them in later?

## 7. Risks / non-goals

- The mocap clip's authored trajectory (`Track`) must stay as authored: the
  reach clamp may only clip, never reshape it.
- The walk's recent fixes (plan-truth latch, reach corridor, stride-length law,
  commits `56b2c18` / `21bf811`) must not regress: the 292 unit tests plus the
  flat / stairs / reversal / ramp / jump replays are the gate for every stage.
- Recovery's convergence checks (`TOL_X` / `TOL_Y`, `swing_done`, `landing`)
  depend on the driver's contact semantics; a shared `Legs` must keep an explicit
  "swing finished, waiting for contact" state.
- One-stance veto: the walk's phase clock never asks an unsupported swing, so
  the shared veto is inert there — verify on the jump-landing test.
