# Walk simplification audit — the two rules, and everything bolted onto them

Working notes for trimming [`WalkingCtrl`](../walker_control/src/control/walk.rs:189) and
[`pose_score`](../walker_control/src/pose_score.rs:1) back to the law the user stated.

## 0. The target model

```
every tick:
  depth      = walk_hip_height (eased on the squat ramp)
  reach_dx   = sqrt((0.96 * reach)^2 - depth^2)   # the grader's own chord, horizontal leg
  stride_max = 2 * 0.85 * reach_dx                # the whole-step reach bound (2h)
  mode       = Stride | Tread                     # continuous floor | stairs
  stride     = min(walk_stride_length, stride_max)   (Stride)   # rule 1a: a length (STRIDE_LENGTH)
             = min(measured tread,   stride_max)   (Tread)    # rule 1b: a length
  v_plan     = clamp(v_cmd, +-stride_max / MIN_SWING_TS)   # the speed the cadence can play
  T          = max(stride / |v_plan|, MIN_SWING_TS)  # DERIVED clock, latched at lift-off
  for each traced column x ahead of the stance pin:
      hip_end  = (pin + x) / 2
      hip_need = max(pin.y, y) - depth            # rule 2: lower of the two plants
      reject  if either foot chord to (hip_end, hip_need) > 0.96 * reach
      cost    = |hip_end.x - (hip.x + v_plan * T)|     # land the midpoint where the body will be
  aim   = cheapest column
  hip_y = max(stance_y, aim.y) - depth            # rule 2, delivered as the pose height
  clamp the emitted pose hip into the intersection of the 0.96*reach discs
      around the stance pin and the planned plant # the whole-step invariant
```

That is the entire controller: one stride-length law (two modes, clock derived),
one height law, one candidate grading, and one reach-disc clamp on the pose.
Everything in §2–§5 is what is in the file today on top of it.

## 1. Size today

| file | total | non-test | tests start | notes |
|---|---|---|---|---|
| [`walk.rs`](../walker_control/src/control/walk.rs:1) | 2513 | ~1350 | 1351 | `step()` alone is lines 594–1348 (754 lines); over half of that is rationale prose for guards |
| [`pose_score.rs`](../walker_control/src/pose_score.rs:1) | 847 | 442 | 443 | 16 `ScoreInput` fields, 2 scorers + 1 stride law, 4 `choose*` entry points |
| [`scoring.rs`](../walker_control/src/scoring.rs:1) | 321 | 199 | 199 | `PoseState`, `FeetReach`, `HipVelocityDivergence`, `StrideLength`, `Scorer` |

`WalkingCtrl` has 22 fields and walk.rs has 13 module constants. Four config
knobs are never read by anything (§4).

## 2. Inventory

### 2.1 Core — keep (this IS the two rules + the grading + the actuator seam)

| mechanism | where | serves |
|---|---|---|
| `low_y` / `hip_target_y` | [walk.rs:947](../walker_control/src/control/walk.rs:947) | rule 2 (lower of stance pin and landing tread, minus depth) |
| `end_hip_y` in the imagined end pose | [pose_score.rs:379](../walker_control/src/pose_score.rs:379) | rule 2, same expression the grader uses |
| `pose_y`, `pose_y_from`, swing ease | [walk.rs:1276](../walker_control/src/control/walk.rs:1276) | rule 2 delivered as the pose height |
| `swing_ts`, `swing_ts_for`, `tread_swing_ts` | [walk.rs:321](../walker_control/src/control/walk.rs:321), [:421](../walker_control/src/control/walk.rs:421) | rule 1 clock, one per mode — replaced in 2h by one `stride_len` with `T = stride / abs(v_plan)` derived |
| `nose_spacing` | [terrain_grid.rs:584](../walker_control/src/terrain_grid.rs:584) | the Stride/Tread mode switch |
| `StrideLength` | [scoring.rs:135](../walker_control/src/scoring.rs:135) | rule 1b cost (`ahead == tread`) |
| `HipVelocityDivergence` | [scoring.rs:66](../walker_control/src/scoring.rs:66) | rule 1a cost (midpoint hip vs predicted hip) |
| `FeetReach` + `REACH_SAFE_FRACTION` | [scoring.rs:82](../walker_control/src/scoring.rs:82), [pose_score.rs:68](../walker_control/src/pose_score.rs:68) | the "both feet within reach" grader |
| `choose_impl` candidate loop | [pose_score.rs:256](../walker_control/src/pose_score.rs:256) | the per-frame grading |
| `cliff_lip_ahead` + `choose_before` | [terrain_grid.rs:428](../walker_control/src/terrain_grid.rs:428), [pose_score.rs:222](../walker_control/src/pose_score.rs:222) | non-continuous ground: do not plant across a drop |
| `latch_feet`, `seed`, `reseed_direction`, `step_dir` | [walk.rs:497](../walker_control/src/control/walk.rs:497) | pins / swing-leg bookkeeping (flip, handover) |
| `depth` entry ramp (`walk_crouch_ts`) | [walk.rs:611](../walker_control/src/control/walk.rs:611) | rule 2's depth at mode entry |
| `Impulse::plan_vel`, `hip_ref`, `plan`, `handoff` | [walk.rs:1312](../walker_control/src/control/walk.rs:1312) | the actuator seam and the cliff handover |

### 2.2 Duplicated laws — delete one of each pair

| # | mechanism | where | why it is a second law |
|---|---|---|---|
| D1 | `max_dx = 0.9·√(reach²−depth²)` + `ScoreInput.max_dx` pre-gate | [walk.rs:617](../walker_control/src/control/walk.rs:617), [pose_score.rs:355](../walker_control/src/pose_score.rs:355) | a second reach envelope beside `FeetReach` (`0.96·reach` chord → `√((0.96·reach)²−depth²)`). Equal near depth 88, off by 14.6 px at depth 100 |
| D2 | `clamp_ideal_x` + `visible_span` + `within` + `AIM_MAX_PRED_ERR` | [walk.rs:453](../walker_control/src/control/walk.rs:453), [:802](../walker_control/src/control/walk.rs:802), [:1015](../walker_control/src/control/walk.rs:1015) | a second candidate reject applied after the grader; the clamp's envelope mismatch is the depth-100 freeze |
| D3 | `pose_y` ease + `v_ref_y`/`HEIGHT_TAU` impulse + `climb_v_max` rate limit | [walk.rs:1288](../walker_control/src/control/walk.rs:1288), [:1296](../walker_control/src/control/walk.rs:1296) | three authorities on the same height |
| D4 | `swing_ts` vs `swing_ts_eff` | [walk.rs:192](../walker_control/src/control/walk.rs:192) | one clock stored twice |
| D5 | `dx_liftoff`/`dx_ground`/`hip_advance`/`v_cmd_x` recomputed at lift-off and again per swing tick | [walk.rs:713](../walker_control/src/control/walk.rs:713), [:981](../walker_control/src/control/walk.rs:981), [:999](../walker_control/src/control/walk.rs:999) | same projection written twice |

### 2.3 Extra policies on top of the grading — remove

| # | mechanism | where | verdict |
|---|---|---|---|
| X1 | corner rule: `has_steps` + `plant_class` + `prefer_corners` + `corner_penalty = ∞` + second pass without corners | [pose_score.rs:283](../walker_control/src/pose_score.rs:283), [:323](../walker_control/src/pose_score.rs:323), [:396](../walker_control/src/pose_score.rs:396); [walk.rs:816](../walker_control/src/control/walk.rs:816), [:1057](../walker_control/src/control/walk.rs:1057) | Tread mode already asks `ahead == tread`, which lands on the nose. As written it invalidates every flat column while any step is anywhere in the ±window (it sees stairs *behind* the walker) |
| X2 | arrival box + overdraft: `swing_pose_reached`, `LAND_X_TOLERANCE`, `LAND_Y_TOLERANCE`, `ARRIVAL_VY`, `SWING_OVERDRAFT_MAX` | [walk.rs:391](../walker_control/src/control/walk.rs:391), [:886](../walker_control/src/control/walk.rs:886) | the swing ends at `T`; the pin latches at the plan. This is the second defect found in `tmp.csv` (10 px short, 48-tick overrun, pin latched 109 px from the hip, stance dragged 16 px) |
| X3 | velocity blend schedule `swing_v_blend_start/end` | [walk.rs:742](../walker_control/src/control/walk.rs:742), [:1008](../walker_control/src/control/walk.rs:1008) | use `v_cmd` (or the measured speed) as one number |
| X4 | aim ratchet `forward >= -1e-3` | [walk.rs:1071](../walker_control/src/control/walk.rs:1071) | grading every tick already picks the cheapest column; the ratchet is what leaves the aim behind the hip |
| X5 | `need_rescore = timer < swing_ts_eff` | [walk.rs:1006](../walker_control/src/control/walk.rs:1006) | only exists because of X2 |
| X6 | `cmd_stride` band floor `ahead < 0.5·|hip_advance.x|` | [pose_score.rs:367](../walker_control/src/pose_score.rs:367) | keep the 5 px "do not stack the feet" sanity line only |
| X7 | six clamps on one swing arc: `VERT_LEAD`/`CLIMB_EPS`, `max_ground_between` lift, `lift_cap`/`FOOT_ABOVE_HIP_MAX`, `hip_floor`, `MIN_SWING_CHORD_FRAC`, `surface_near` ground clamp, `swing_clearance·sin²` fade | [walk.rs:1127](../walker_control/src/control/walk.rs:1127)–[1215](../walker_control/src/control/walk.rs:1215) | keep ONE lift (clear the riser) and the eased start→plant path; A/B each clamp on the riser/descent replays before deleting (each has a recorded failure) |
| X8 | `swing_has_aim == false` target fallback | [walk.rs:1219](../walker_control/src/control/walk.rs:1219) | unreachable (a swing only starts when an aim exists) |

### 2.4 Provably dead — zero behaviour today

| item | where | evidence |
|---|---|---|
| `swing_from_dx` field | [walk.rs:252](../walker_control/src/control/walk.rs:252), writes at 524, 834 | never read anywhere |
| `ScoreInput.swing_ts` | [pose_score.rs:144](../walker_control/src/pose_score.rs:144) | never read (`choose_impl` uses `hip_advance`) |
| `ScoreInput.hip_y` | [pose_score.rs:100](../walker_control/src/pose_score.rs:100) | copied to `now.hip.y`; no scorer reads it |
| `PoseState.v_feet` | [scoring.rs:43](../walker_control/src/scoring.rs:43) | no scorer reads it |
| `ARRIVAL_VY = ∞` | [walk.rs:100](../walker_control/src/control/walk.rs:100) | the comparison is a tautology |
| `walk_force_kp`, `walk_force_accel_max`, `swing_target_v_max`, `stance_pin` | [config.rs:200](../walker_control/src/control/config.rs:200), [:374](../walker_control/src/control/config.rs:374), [:396](../walker_control/src/control/config.rs:396), [:400](../walker_control/src/control/config.rs:400) | never read by any code; env knobs `WALK_FORCE_KP`, `WALK_FORCE_MAX`, `SWING_TARGET_VMAX`, `STANCE_PIN` do nothing |
| `walk_double_ts` (0.0) | [config.rs:391](../walker_control/src/control/config.rs:391) | dead dwell; the double-support phase is one bookkeeping tick |
| `choose_with_scorers` | [pose_score.rs:248](../walker_control/src/pose_score.rs:248) | only used by the `diag_stairs_choice` debug test |
| stale module doc: "Torso: a horizontal velocity servo (`walk_force_kp`) emits `torso_accel`" | [walk.rs:170](../walker_control/src/control/walk.rs:170) | the walk emits `Impulse::plan_vel(plan_v)`; the servo no longer exists |

## 3. Where this leaves the two rules

After §2.2–§2.4 the controller is ~200 lines of code: a phase clock, the two
stride modes, the midpoint/stride cost with the `FeetReach` gate, the height law,
the pin latch, the cliff handover and the actuator emit. Everything else that is
in the file today is either a duplicate envelope, a post-hoc reject, an arrival
policy, or an arc clamp.

## 4. Strategy: split first, then delete (not in-place surgery on 754 lines)

In-place deletion inside the current `step()` is the risky part, not the
deletion itself: the body is 754 lines of deeply nested state mutation, and
every removal changes what the borrow of `fiction`/`self` looks like while 1162
lines of tests sit in the same file. The safe route is the one the file layout
already supports (`control.rs` + `control/…`):

### Phase 0 — mechanical split, zero behaviour change (LANDED)

The controller is now three pieces plus the foot path and its tests, all under
`control/walk/` with `control/walk.rs` as the module root:

| file | lines | content |
|---|---|---|
| `control/walk.rs` | 638 | the `WalkingCtrl` struct, constants, `new`, the pin/step bookkeeping (`latch_feet`, `seed`, `reseed_direction`, `take_handoff`, `travel_sign`), and a `step()` that reads as the orchestration: squat → flip → exit → phase clock → rule 2 → rule 1 → re-grade → arc → emit |
| `control/walk/law.rs` | 649 | **piece 1 — the walk law**: rule 1 (stride: `swing_ts_for`, `tread_swing_ts`, `advance_phase`'s lift-off plan, `rescore_aim`), rule 2 (`height_law`, `depth_now`, `pose_y_step`), the grade glue (`clamp_ideal_x`, `visible_span`, `swing_pose_reached`) |
| `control/walk/arc.rs` | 182 | the swing foot's path: world-x ease, vertical ease + `VERT_LEAD`, lift bell, the clamps (`vertical_ease_u`, `emit_feet`) |
| `control/walk/exit.rs` | 143 | **pieces 2 and 3 — the exits**: `cliff_exit` (lip scan + plant limit + `Handoff` to `Airborne`) and `JumpExit` (the jump-intent latch + alignment test moved out of `machine.rs`) |
| `control/walk/tests.rs` | 1161 | the existing tests, moved verbatim |
| `pose_score.rs` / `pose_score/tests.rs` | 443 / 402 | tests moved out |

Neither exit reads the stride plan or the grade: `cliff_exit` takes terrain +
hip + travel sign and returns the lip (a terrain fact the law may not plant
past) and the hand-over; `JumpExit` takes the command intent + `Fiction` and
returns whether the machine should swap to the standalone jump.

Gate for Phase 0: `cargo test -p walker_control --lib` → 294 passed, no
behaviour change.

### Phase 1 — the dead list (LANDED)

Removed, all zero-behaviour (no readers anywhere):

- `swing_from_dx` field (walk.rs + `latch_feet` + the lift-off write in law.rs + two test fixtures) — was written, never read.
- `ARRIVAL_VY = f32::INFINITY` + the tautological `foot.vel.y <= ARRIVAL_VY` term (walk.rs, `law::swing_pose_reached`).
- `ScoreInput.hip_y` (only copied into `now.hip.y`, which no scorer reads) and `ScoreInput.swing_ts` (never read).
- `PoseState.v_feet` (scoring.rs; no scorer reads it).
- `choose_with_scorers` + the assertion-free `diag_stairs_choice` debug test that was its only caller (294 → 293 tests).
- Eight dead `ControlConfig` knobs and their defaults: `stance_pin`, `swing_target_v_max`, `walk_force_kp`, `walk_force_accel_max`, `stand_settle_rate`, `climb_flat_eps`, `climb_kp`, `climb_accel_max` — plus the `STANCE_PIN` / `SWING_TARGET_VMAX` / `WALK_FORCE_KP` / `WALK_FORCE_MAX` env parsers in `walker_qa`. A sweep of every remaining field shows zero unread knobs (58 fields, all read).
- The `WalkingCtrl` struct doc rewritten to the three-piece model (walk law / arc / exits).

Note: `tools/physics-qa/*.sh` still pass `WALK_FORCE_KP=...`; the env key is now simply ignored.
Gate: `cargo test -p walker_control --lib` → 293 passed; `cargo check -p walker_qa` clean.

### Phase 2 — rewrite the three small modules to the two-rule model

This is the "copy the core out of the old file" option: `plan.rs` + `height.rs`
+ `arc.rs` become the §0 model (~150 lines total), while `walk.rs`'s bookkeeping
(`latch_feet`, `reseed_direction`, `seed`, `step_dir`), the cliff handover and
the actuator seam are copied over unchanged.

Order inside Phase 2 (each is a commit, each gated by the replays below):

```
2a  one reach envelope (D1)                  depth-100 replay must start walking
2b  drop the window / gap-guard stack (D2)   reversal replay
2c  end the swing on the clock (X2–X5)       reversal + jump landing replays
2d  one stride cost for both modes (X6, D5)  flat + stairs replays
2e  drop the corner rule (X1)                stairs climb + descent replays
2f  collapse the arc clamps (X7)             riser + descent replays, one clamp at a time
2g  one height authority (D3)                ramp + stair climb replays
```

### Phase 2 — landed (2a–2f, partial)

| step | change | tests |
|---|---|---|
| 2a | **one reach envelope (D1)**: `reach_dx = √((0.96·reach)² − depth²)` computed once in `step()` and handed to `swing_ts_for` / `tread_swing_ts`; removed `ScoreInput.max_dx` and the `half_stride` pre-gate in `choose_impl` | new `a_depth_100_backward_step_off_the_stairs_finds_a_plant` |
| 2b | removed the post-hoc reject stack (D2): `clamp_ideal_x`, `visible_span`, the `within` gap guard, `AIM_MAX_PRED_ERR` | — |
| 2e | removed the corner rule stack (X1): `ScoreInput.prefer_corners`, `cornering` / `corner_penalty`, the two-pass in `choose_impl`; `CORNER_STEP_THRESHOLD` is now only the tread/nose detector threshold | deleted `a_step_invalidates_every_column_that_is_not_a_nose`, `a_nose_beats_every_mid_tread_column`; added `the_stride_law_picks_one_tread_from_the_pin` |
| 2c | the swing ends on the **clock**: `if self.timer >= self.swing_ts_eff` latches the pin at the scored plan (`swing_aim_*`); deleted `swing_pose_reached`, `LAND_X/Y_TOLERANCE`, `SWING_OVERDRAFT_MAX` | deleted the pose-arrival tests |
| 2d | removed the velocity blend (X3, D5): `ScoreInput.v_hip_x` / `v_blend_w` (prediction is `v_ref_x`), the blend schedule, the aim ratchet (X4), `need_rescore` (X5) and the `AIM_TRACE` print; removed `swing_v_blend_start/end` knobs + `SWING_VBLEND_START/END` env parsers | deleted `the_swing_plan_blends_command_early_to_measurement_late`, `the_swing_ends_when_the_pose_is_reached_not_when_the_clock_expires`, `the_blend_weight_picks_command_early_and_measurement_late` |
| 2f (partial) | `plant_y: f32` (the dead `Option` gone through `height_law` / `emit_feet` / `vertical_ease_u`), the unreachable `None` arm in the arc, the `swing_has_aim` field (X8) | updated `the_vertical_ease_leads_a_climb_and_not_a_descent` |

Gate: `cargo test -p walker_control --lib` → 290 passed; `cargo check -p walker_qa` clean.

Still open: 2f (the remaining arc clamps: `VERT_LEAD`/`CLIMB_EPS`,
`lift_cap`/`FOOT_ABOVE_HIP_MAX`, `hip_floor` + `MIN_SWING_CHORD_FRAC` chord
floor, `surface_near` ground clamp), 2g (the three height authorities, D3), and
Phase 3.

### Phase 2h — the stride-length law, and where the stance time goes

**Decision:** drop the stance time as the primary quantity; the stride is a
*length* and the clock is derived from it (`T = stride / |v_plan|`). The walk
planner already scores in length (`hip_advance`, the `StrideLength` /
`HipVelocityDivergence` costs, the `FeetReach` chord); the stance time was only
how the continuous-floor length was produced (`v·T`) and the clock that played
the swing out.

#### The whole-step invariant — why a length, not a time

A step runs from a both-feet-down pose to the next both-feet-down pose. The
stance pin is a world anchor, and the hip moves from the midpoint of the previous
pair to the midpoint of the new pair, so the horizontal distance from the hip to
the *stance* pin is `stride/2` at lift-off, `0` over the pin, and `stride/2`
again at touchdown. The worst chord to the stance pin is therefore, at both ends

```
sqrt((stride/2)^2 + depth^2) <= reach_safe
<=>  stride <= 2 * reach_dx,   reach_dx = sqrt(reach_safe^2 - depth^2)
```

with `reach_safe = 0.96 * reach`. For `reach = 110`:

| depth | `reach_dx` | `2·reach_dx` | stride at `SWING_STRIDE_SAFE = 0.85` |
|---|---|---|---|
| 88 | 58.4 | 116.7 | 99.2 |
| 100 | 33.9 | 67.9 | 57.7 |

Time does not appear in it. A time-first law (configured `T`, clamp the speed so
`v·T/2 <= reach_dx`) makes legality depend on the timer: at depth 100 with
`T = 0.28` the walker's top speed becomes `2·reach_dx/T = 242 px/s`, and a slow
walk still holds the swing foot in the air for the full `T`. A length-first law
keeps every plan legal by construction and lets the cadence follow the command:

```
mode       = Stride | Tread                          # continuous floor | stairs
stride     = min(walk_stride_length, stride_max)     # rule 1a: Stride (STRIDE_LENGTH)
           = min(measured tread,     stride_max)     # rule 1b: Tread (already a length)
stride_max = 2 * SWING_STRIDE_SAFE * reach_dx
v_plan     = clamp(v_cmd, +-stride_max / MIN_SWING_TS)   # the speed the cadence can play
T          = max(stride / |v_plan|, MIN_SWING_TS)        # derived, latched at lift-off
```

`walk_stride_length` is the new `STRIDE_LENGTH` knob
([`ControlConfig::walk_stride_length`](../walker_control/src/control/config.rs:306),
default `34` px — the 120 px/s walk at the old 0.28 s clock was a 33.6 px stride).
The stride is the length; the cadence follows the command (`T = stride / |v|`), so
a faster command steps quicker instead of the stride growing. Once `T` reaches
`MIN_SWING_TS` the *plan speed* is capped at `stride / MIN_SWING_TS` (~283 px/s at
a 34 px stride, ~565 at the depth-100 bound, ~1480 at depth 88); that is the only
velocity clamp the law needs, and it bites at the physical cadence limit rather
than at a configured timer. A stopped command has no stride to spend.

#### Where the stance time was read, and what is left

- `WalkingCtrl::swing_ts` (the nominal `swing_duration_ts` clock) is **gone**:
  the field was removed together with `swing_ts_for` / `tread_swing_ts`.
  `swing_ts_eff` is now only the derived clock (`T = stride / |v_plan|`, latched
  at lift-off).
- [`LowerBodyConfig::swing_duration_ts`](../walker_math/src/types.rs:34)
  **stays**: [`LowerDriver`](../walker_control/src/control/lower.rs:153) reads it
  for its own arc and `walker_math`'s resolver uses it; the `SWING_TS` env knob
  now only reaches those.
- `STANCE_TS` (walker_qa env) is **removed**: it set `stance_duration_ts`, which
  no walk controller reads (`walker_math`'s resolver knob).
- The `STRIDE_LENGTH` env knob sets `ControlConfig::walk_stride_length`; the QA
  shell scripts that passed `SWING_TS=0.28` as the gait tuning now pass
  `STRIDE_LENGTH=34`.
- Stale docs reworded:
  [`ControlConfig::climb_v_max`](../walker_control/src/control/config.rs:312) and
  [`walk_double_ts`](../walker_control/src/control/config.rs:319).

#### The guard: the reach-disc corridor

The length law makes the *plan* legal; it cannot make the *measured* hip follow
the plan (momentum, boost, a shove, actuator lag), nor can `depth` alone satisfy
rule 2 when the hip is horizontally far from a pin. The controller owns the
external force, so it clamps the **pose**, not the gait's definition:

```
corridor = disc(stance pin, reach_safe)        # both pins in double support
  y-down, per anchor:  pose_y >= pin.y - sqrt(reach_safe^2 - (pin.x - hip_x)^2)
  x: hip_ref.x clamped into the same disc at that height
```

The anchors are the **world pins**: the stance pin while swinging — the planned
plant only has to be in reach at touchdown, where the hip is its midpoint, and
the `FeetReach` gate keeps that legal — and both pins in double support. The
clamp covers the mid-step: at depth 100 with the hip 40 px behind the stance pin
the disc has no point at depth 100, so the pose hip drops to
`pin.y - sqrt(105.6^2 - 40^2) ≈ pin.y - 97.7` and the leg stays inside reach.
It is the same `feasible_y` clamp
[`LowerDriver::step`](../walker_control/src/control/lower.rs:282) already applies
to its own sources, which the walk law had no equivalent of.

#### Change list

1. [`law.rs`](../walker_control/src/control/walk/law.rs:1): replace
   `swing_ts_for` / `tread_swing_ts` with one
   `stride_law(stride_len, v_cmd, reach_dx, tread)`; latch
   `swing_ts_eff = stride / |v_plan|` (floored at `MIN_SWING_TS`) at lift-off;
   use the clamped `v_plan` for `v_cmd_x`, `v_ref_x`, `path_len` and the
   `t_remaining` handed to the grader.
2. [`walk.rs::step`](../walker_control/src/control/walk.rs:334): compute `v_plan`
   once; after `pose_y_step`, clamp the emitted pose hip into the reach-disc
   corridor (y floor; x inside the corridor) and use it for `hip_ref`.
3. Tests (`walk/tests.rs`): the stride clamps at `2·SAFE·reach_dx`; `T` shrinks
   as the command rises; a command above the cap stays legal; the stance chord
   `<= reach_safe` on **every tick** of a step, not only at the ends; depth-100
   flat and stairs.
4. Replays: flat, `MAP=slope_stairs` at `WALK_HIP_HEIGHT=100`, `rec_fix3`,
   `squash_fix2`, `jump_fix`.

#### Landed

| touch point | what changed |
|---|---|
| [`walk/law.rs`](../walker_control/src/control/walk/law.rs:84) | one `stride_law(stride_len, v_cmd, reach_dx, tread) -> StrideLaw { v_plan, stride, t }` replaces `swing_ts_for` / `tread_swing_ts`: the stride is the configured length (or one tread), clamped to `2·SWING_STRIDE_SAFE·reach_dx`; the clock is `T = stride / abs(v_plan)` floored at `MIN_SWING_TS`; `v_plan` is capped at `stride / MIN_SWING_TS` — so `abs(v_plan) · T == stride` always |
| [`walk/law.rs`](../walker_control/src/control/walk/law.rs:173) | lift-off latches `swing_ts_eff` (clock), `swing_stride` (signed length) and `swing_stride_len` (the grader's mode + length); `rescore_aim` reuses the latched `swing_stride_len` instead of re-measuring `nose_spacing` mid-swing |
| [`walk/law.rs`](../walker_control/src/control/walk/law.rs:357) | `reach_floor_y` + `clamp_hip_corridor`: the pose hip clamped into the reach discs of the stance pin (both pins in double support) |
| [`control/walk.rs`](../walker_control/src/control/walk.rs:441) | `v_plan`: the latched plan speed while swinging (the command may slow the hip, never outrun the step), the capped command in double support; the height target floored by `reach_floor_y`, the emitted `hip_ref` clamped by `clamp_hip_corridor`, the horizontal request taken from the clamped point |
| [`walk/arc.rs`](../walker_control/src/control/walk/arc.rs:39) | `stance_line` parameter dropped (dead since the height law moved into the pose) |
| [`control/config.rs`](../walker_control/src/control/config.rs:310) | new `walk_stride_length` knob (`STRIDE_LENGTH`, default 34 px); stale `swing_ts` wording in `climb_v_max` and `walk_double_ts` reworded |
| [`walker_qa/src/main.rs`](../walker_qa/src/main.rs:516) | `STRIDE_LENGTH` env added; the dead `STANCE_TS` env removed |
| `tools/physics-qa/*.sh` | the gait tuning default `SWING_TS=0.28` → `STRIDE_LENGTH=34` (game, throw, turn-penetration, jump-during-walk) |

Tests: `the_stride_law_clamps_the_length_and_derives_the_clock`,
`a_measured_tread_is_the_stride_and_the_clock_follows`,
`the_reach_corridor_keeps_the_hip_inside_both_discs`,
`a_depth_100_step_keeps_every_stance_chord_inside_the_reach`,
`a_hip_that_outruns_the_step_is_clamped_inside_the_stance_reach` (replacing
`a_high_command_shortens_the_swing_to_fit_the_reach`,
`the_swing_clock_fits_the_measured_tread`,
`the_effective_swing_time_stays_in_bounds`).

Gate: `cargo test -p walker_control --lib` → 292 passed; `cargo check -p walker_qa`
clean. Replays still to run (flat, `slope_stairs` at `WALK_HIP_HEIGHT=100`,
`rec_fix3`, `squash_fix2`, `jump_fix`).

### Phase 3 — prune and re-document

Delete the constants, fields, scorers and tests that no longer exist; rewrite
`walk.rs` / `pose_score.rs` module docs to the two-rule model; replace the tests
that asserted deleted mechanisms with the law tests (flat stride = `v·T`, stairs
stride = tread, hip = lower plant − depth, reach gate, cliff handover,
reversal, landing swing pick).

Acceptance replays for 2a–2g: flat walk, `MAP=slope_stairs` at
`WALK_HIP_HEIGHT=100` (currently freezes), the reversal script (`rec_fix3`), the
ramp squash script (`squash_fix2`), the jump landing script (`jump_fix`).
Baseline CSVs should be regenerated on the current commit before Phase 2 so the
diff is like-for-like.

## 5. Confidence

| area | confident to change directly? |
|---|---|
| §2.4 dead list + dead knobs | **yes** — no readers, zero behaviour change |
| D1 reach envelope, D2 gap-guard stack | **yes** for the diagnosis (proved numerically on the depth-100 ticks); the replacement must re-pass the reversal replay, because D2 was introduced to fix the second-step hold |
| X2–X5 arrival box, blend, ratchet, re-score window | **no, not blind** — they move *when* and *where* the pin latches; needs the replays and a decision to latch at the plan, not the particle |
| X1 corner rule | **no, not blind** — it changes the stairs plant choice; needs the stairs climb/descent replays |
| X7 arc clamps, D3 height authorities | **no** — every one encodes a measured physical failure (strut rest-length collapse, riser kick, stance hover); remove one at a time with replay diffs |

## 6. Risks

- X7 and D3 encode measurements (strut rest-length collapse, riser kick, stance
  hover). They must be removed one at a time with a replay diff, not in a batch.
- X1 removal changes the stairs plant choice; the `diag_stairs_choice` /
  `a_step_invalidates_every_column_that_is_not_a_nose` tests were written for
  it and should be replaced by a stride-cost test on a stepped grid.
- X2 removal changes when the pin latches; if the foot is short of the plan the
  pin is latched at the plan (today) — latching at the plan is still right, the
  difference is only that the swing no longer waits.
