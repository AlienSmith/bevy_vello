# Handover — walk cleanup done, lower-body merge queued

Read this first when resuming. It records where the code stands, what is still
uncommitted, the laws and invariants learned on the way, and the queued work:
the lower-body merge ([`plans/lower-body-merge.md`](lower-body-merge.md)) and the
walk's remaining Phase 2f / 2g / 3
([`plans/walk-simplification-audit.md`](walk-simplification-audit.md)).

## 1. Where the code is

Committed:

- `56b2c18` — *walker_control: split the walk into law / arc / exit and trim the
  gait to the two rules* (Phase 0 split, dead list, one reach envelope, clock
  latch, corner rule / blend / ratchet / `need_rescore` removed).
- `21bf811` — *walker_control: stride-length law with a derived swing clock and a
  reach-disc hip clamp*.
- `a70f268` — *walker_control: give the walk a STRIDE_LENGTH length knob instead of
  a swing clock*: `ControlConfig::walk_stride_length` (`STRIDE_LENGTH`, default
  34 px); the `WalkingCtrl.swing_ts` field removed (the clock is only the derived
  `swing_ts_eff`); `stride_law(stride_len, v_cmd, reach_dx, tread)`; the dead
  `STANCE_TS` env removed from `walker_qa`; the QA scripts' gait tuning
  `SWING_TS=0.28` → `STRIDE_LENGTH=34` (the user's `WALK_HIP_HEIGHT=100` in
  `run_game_scene.sh` rode along); the 2h section + Landed table in
  `plans/walk-simplification-audit.md` updated with it.
- The two merge documents (`plans/lower-body-merge.md`, this file) are committed
  right after, in their own commit.

Gate at `a70f268`: `cargo test -p walker_control --lib` → 292 passed;
`cargo check -p walker_qa` clean. The stride-length change had **not** been
scene-checked by the user at commit time (they validated `21bf811` at
`WALK_HIP_HEIGHT=100` and then asked for `STRIDE_LENGTH` + the merge plan).

## 2. The walk law as it stands

- **Rule 1 — stride is a LENGTH.** Continuous ground: `stride =
  min(walk_stride_length, 2·SWING_STRIDE_SAFE·reach_dx)`. Staircase: `stride =
  min(measured tread, bound)`. `stride = 0` for a stopped command. Clock is
  derived: `T = stride / |v_plan|`, floored at `MIN_SWING_TS`; `v_plan` is capped
  at `stride / MIN_SWING_TS`, so `|v_plan|·T == stride` always holds
  ([`stride_law`](../walker_control/src/control/walk/law.rs:88)).
- **The whole-step invariant.** The stance pin sits `stride/2` from the hip at
  both ends of a step, so the worst chord is `√((stride/2)² + depth²) ≤ 0.96·reach`
  ⇔ `stride ≤ 2·reach_dx`, `reach_dx = √((0.96·reach)² − depth²)`. Reach = 110:

  | depth | `reach_dx` | `2·reach_dx` | stride at 0.85 |
  |---|---|---|---|
  | 88 | 58.4 | 116.7 | 99.2 |
  | 100 | 33.9 | 67.9 | 57.7 |

- **Rule 2 — hip height.** `hip_target_y = max(stance pin y, landing tread y) −
  depth`, floored by the reach discs of the world pins
  ([`reach_floor_y`](../walker_control/src/control/walk/law.rs:378),
  [`clamp_hip_corridor`](../walker_control/src/control/walk/law.rs:391)), eased
  by `pose_y_step` (`climb_v_max`), then a vertical velocity request
  (`v_ref_y` via `HEIGHT_TAU`). The reach-disc anchor is the **stance pin** while
  swinging and **both pins** in double support — not the planned plant (at
  lift-off the plant is up to 1.5 strides ahead; it only has to be in reach at
  touchdown, which `FeetReach` gates).
- **The grade.** `pose_score::choose_before`: candidates are traced columns ahead
  of the pin; `FeetReach` (0.96·reach chord to the imagined end pose: midpoint hip,
  height = `max(pin.y, y_p) − depth`) is the hard gate; cost is `StrideLength`
  (tread mode) or `HipVelocityDivergence` (continuous), never both; cliff lip
  block. Re-scored every swing tick (`rescore_aim`) with the latched stride mode
  (`swing_stride_len`), so the grade can't flip mode mid-swing.
- **Latch truth (walk).** The swing ends on the clock; the pin latches at the
  *scored plan* (`swing_aim_*`), not the measured foot. Direction flip re-latches
  both pins from the measured feet (`reseed_direction`).
- **What `swing_duration_ts` still drives.** Only `LowerDriver` (its own arc) and
  `walker_math`; `stance_duration_ts` is `walker_math` only; the `SWING_TS` QA env
  reaches those, not the walk. The walk's only time inputs now are
  `walk_stride_length` (length), `MIN_SWING_TS` (cadence floor), `climb_v_max`
  (hip slew) and `walk_crouch_ts` (depth ramp).

## 3. Module map (current)

- [`control/walk.rs`](../walker_control/src/control/walk.rs) — `WalkingCtrl`:
  struct, `latch_feet` / `seed` / `reseed_direction`, `step()` orchestration.
- [`walk/law.rs`](../walker_control/src/control/walk/law.rs) — `StrideLaw` /
  `stride_law` (:88), `HeightLaw` / `height_law` (:143), `depth_now` (:157),
  `advance_phase` (:164), `rescore_aim` (:308), `pose_y_step` (:346),
  `reach_floor_y` (:378), `clamp_hip_corridor` (:391).
- [`walk/arc.rs`](../walker_control/src/control/walk/arc.rs) — `vertical_ease_u`
  (:26), `emit_feet` (:39).
- [`walk/exit.rs`](../walker_control/src/control/walk/exit.rs) — `cliff_exit`
  (:39), `JumpExit` (:106).
- [`walk/tests.rs`](../walker_control/src/control/walk/tests.rs) — the walk tests.
- [`pose_score.rs`](../walker_control/src/pose_score.rs) /
  [`pose_score/tests.rs`](../walker_control/src/pose_score/tests.rs) — the grade;
  [`scoring.rs`](../walker_control/src/scoring.rs) — `PoseState`,
  `HipVelocityDivergence`, `FeetReach`, `StrideLength`, `Scorer`.
- [`control/lower.rs`](../walker_control/src/control/lower.rs) — `LowerDriver`
  (:116), `HipIntent` (:62), `LegRequest` (:71), `LowerTargets` (:87),
  `LowerOut` (:98); used by [`mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs:58)
  (`LowerPart`) and [`recover.rs`](../walker_control/src/control/recover.rs:52)
  (`RecoverCtrl`).
- [`control/support.rs`](../walker_control/src/control/support.rs) — `depth` (:45),
  `mutual_offsets` (:63), `ready_hip_y` (:76), `surface_ref` (:83),
  `choose_plant` (:95).
- [`control/config.rs`](../walker_control/src/control/config.rs) — `walk_hip_height`,
  `walk_stride_length` (:306), `walk_crouch_ts`, `walk_double_ts`,
  `swing_clearance`, `climb_v_max`.

## 4. The queued merge (see `plans/lower-body-merge.md`)

- One `legs` layer satisfying K1–K8 (stance = ground pin, one reach envelope,
  hip = lower plant − depth + reach floor + slew, whole-move invariant, one
  stance, arc clears the ground, source asks / legs clamp, latch truth per
  request) shared by `WalkingCtrl` and `LowerDriver`.
- `WalkingCtrl` becomes a source: `Plan { at, t }` for the swing leg,
  `Stance(at)` for the other, `HipIntent::World(hip_target_y)`, its `v_plan`
  drive.
- Mocap + recovery stay sources (`Track` / `Settle` / `Plant`).
- Stages 0–5 and open decisions Q1–Q6 are in the plan doc. The decisions to
  settle first: K8 (two request kinds vs one latch truth), reach fraction 0.96
  vs 0.97, root drive channel (`PlanVel` vs `TorsoVel`), the lift knob
  (`step_height` vs `swing_clearance`), `swing_duration_ts` scope, and whether
  `StandingCtrl` / `SimpleJumpCtrl` stay out.

## 5. Still open on the walk side

- **2f remaining** — the arc clamps in `walk/arc.rs`: `VERT_LEAD`/`CLIMB_EPS`,
  the lift cap (`FOOT_ABOVE_HIP_MAX`), the chord floor (`MIN_SWING_CHORD_FRAC` +
  `hip_floor`), the `surface_near` ground clamp. Each encodes a measured
  physical failure; A/B one at a time with the riser/descent replays.
- **2g** — the three height authorities (`pose_y` ease, `v_ref_y`/`HEIGHT_TAU`,
  `climb_v_max`) → one.
- **Phase 3** — prune unused constants/fields/scorers/tests, rewrite the docs to
  the two-rule model, add the law tests. `tools/physics-qa/README.md` still shows
  `WALK_FORCE_KP` and `SWING_TS=0.28` in tuning commands (both dead for the
  walk now).

## 6. Conventions that held in this session

- The user runs the game scene manually and asks for a commit once satisfied:
  `tools/physics-qa/run_game_scene.sh <TAG> MAP=slope_stairs
  SCRIPT=tmp/walker_qa/tmp.json` (defaults carry `WALK_HIP_HEIGHT=100`,
  `STRIDE_LENGTH=34`). Don't run the scene / replays unless asked.
- Commit messages are one line, detail in the plan docs (`plans/*.md`).
- Format only the files you touched: `rustfmt --edition 2021 <files>`;
  `cargo fmt -p walker_control` reformats unrelated files (`actuate.rs`,
  `emit.rs`) — revert those (`git checkout -- <file>`).
- QA env knobs that matter: `WALK_HIP_HEIGHT`, `STRIDE_LENGTH` (new), `SWING_TS`
  (driver/mocap only), `WALK_CROUCH_TS`, `WALK_DOUBLE_TS`, `WALK_STOP_SPEED`,
  `SWING_CLEARANCE`; `STANCE_TS` is gone.

## 7. Next steps on resume

1. Confirm the user has scene-checked `a70f268` at `WALK_HIP_HEIGHT=100` /
   `STRIDE_LENGTH=34` — it is committed but was not scene-checked at the time of
   writing.
2. Then either the merge (settle Q1–Q6, start stage 0: a `legs::reach` module
   with the single `reach_safe`/`reach_dx` and the corridor helpers that both the
   walk and `LowerDriver` call), or the walk's 2g / Phase 3 first — the user
   deferred the merge ("we need to do it later"), so confirm the order before
   editing.
