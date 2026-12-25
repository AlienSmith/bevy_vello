# Walk simplification audit — the two rules, and everything bolted onto them

Working notes for trimming [`WalkingCtrl`](../walker_control/src/control/walk.rs:189) and
[`pose_score`](../walker_control/src/pose_score.rs:1) back to the law the user stated.

## 0. The target model

```
every tick:
  mode   = Stride | Tread                      # continuous floor | stairs
  stride = v_cmd * T           (Stride)         # rule 1a: swing time x hip velocity
         = tread              (Tread)          # rule 1b: one tread so both feet climb
  T      = configured          (Stride)
         = tread / v_cmd     (Tread)
  for each traced column x ahead of the stance pin:
      hip_end  = (pin + x) / 2
      hip_need = max(pin.y, y) - depth          # rule 2: lower of the two plants
      reject  if either foot chord to (hip_end, hip_need) > 0.96 * reach
      cost    = |hip_end.x - (hip.x + v_cmd * T)|     # land the midpoint where the body will be
  aim   = cheapest column
  hip_y = max(stance_y, aim.y) - depth         # rule 2, delivered as the pose height
```

That is the entire controller: one stride law (two modes), one height law, one
candidate grading. Everything in §2–§5 is what is in the file today on top of it.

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
| `swing_ts`, `swing_ts_for`, `tread_swing_ts` | [walk.rs:321](../walker_control/src/control/walk.rs:321), [:421](../walker_control/src/control/walk.rs:421) | rule 1 clock, one per mode (merge to one `T = stride / v`) |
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
