# Fix plan: interrupted-step replay on reversal, and hip drop threshold for step-downs

Two defects in the active gait, `WalkingCtrl` (`walker_control/src/control/walk.rs`).
Recordings: `tmp/walker_qa/rec.csv` (frozen feet on reversal) and
`tmp/walker_qa/squash.csv` (hip squash on a ramp step-down).

The shared terrain grid (`walker_control/src/terrain_grid.rs`) is **not changed**:
its fixed hip-centred window that sees both ahead and behind is correct and other
systems rely on it.

---

## Defect 1 — frozen feet when a forward step is interrupted by a backward walk (or vice versa)

### What happens today

`gait_*` telemetry is `ControlOut.pose.*_foot.stance` (`telemetry.rs:48`). After
the reversal at `i=301` the gait ran `(0,1)` for only the 36 ticks of the
in-flight right swing, then `(0,0)` (double support) for ~620 ticks. A stance
foot is emitted as the **world pin verbatim** (`walk.rs:1041`) and `plan = feet`
(`walk.rs:1044`), so while the gait stays in double support it keeps re-submitting
the same two world positions; the actuator reach-clamps them and the feet trail
the backward-moving hip.

Why it never leaves double support: the gait only lifts a foot when
`pose_score::choose` returns an aim that passes the `within` gap guard
(`walk.rs:512`, `walk.rs:642-653`). After the flip the predicted midpoint plant
`ideal_x = 2*(hip.x + v_cmd*T) - pin_x` (`walk.rs:636`, `walk.rs:566`) sits
further behind the stance pin than the leg's horizontal reach, so the reach gate
rejects the ideal column and the gap guard rejects the reachable ones. The
scorer returns `None` and the gait holds. The in-flight forward swing also keeps
heading to its old forward aim because nothing reacts to the command direction
changing.

### Fix: re-seed (re-latch the pins) on a travel-direction flip

The desired behaviour is: as soon as the commanded travel direction flips
(forward step interrupted by a backward walk, or the reverse), throw away the
old ground pins and the step in progress and recompute the next walk step for
the new direction — i.e. do what entering `Walking` already does, without the
mode round-trip.

How entering `Walking` behaves today (the model for the fix): whenever the mode
changes, `control_stage` rebuilds the controller slot
(`walker.rs:387-440`, `Controller::for_mode`), giving a fresh
`WalkingCtrl::new` (`machine.rs:64-69`) with `seeded = false` and zeroed pins.
Its first `step` calls `seed()` (`walk.rs:474`, `walk.rs:432`), which
**re-latches `pin_x/pin_y` from the measured feet / `terrain.surface_near`**,
clears the swing state, resets `phase = DoubleSupport`, `timer = 0`,
`steps = 0`, `pose_y`/`entry_depth`, and re-picks `swing_leg` from the travel
sign. So exiting and re-entering `Walking` **does erase the previous ground
pin** and re-latches from the measured feet.

A command reversal does not do this today: `decide` maps any active loco command
to `Walking` regardless of sign (`is_move` uses `vx().abs()`, `command.rs:168`;
match at `machine.rs:635+`), so `mode == prev_mode` and the same `WalkingCtrl`
keeps its stale pins. That is the bug.

1. **Track the direction the current step was planned for.**
   Add `step_dir: f32` to `WalkingCtrl`, seeded in `seed()` from
   `travel_sign(cmd, facing)` (`walk.rs:419`).
2. **On a flip, re-seed the pins and the step (a `reseed`).**
   At the top of `step` compute `s = travel_sign(cmd, facing)` (`walk.rs:491`).
   If `s != self.step_dir` while grounded, call a `reseed` that does `seed()`'s
   pin/step part:
   - re-latch `pin_x[i]` / `pin_y[i]` from the measured feet and
     `terrain.surface_near` (`walk.rs:440-448`);
   - clear the in-flight swing (`swing_has_aim = false`, re-latch `swing_from_x`
     from the measured foot, reset `timer`), revert to `DoubleSupport` — the
     interrupted forward step is discarded, not completed;
   - re-pick `swing_leg` from the new `s` (the same `behind()` rule in
     `seed()`, `walk.rs:456-458`);
   - update `step_dir = s`.
   This erases the stale ground pins (500/460 in `rec.csv`) and the fresh step
   is planned from the actual measured feet, so the old forward `ideal_x` that
   deadlocked the reach gate/gap guard is gone (checked on `rec.csv`: the
   measured feet give a reachable backward plant).
3. **Preserve the squat across the re-seed.** `seed()` also resets `since`,
   `steps = 0`, `pose_y`, `entry_depth`, and with `steps == 0` the next liftoff
   waits `crouch_t + walk_double_ts` (`walk.rs:507-511`) — a full re-seed would
   re-run the crouch ramp and delay the first backward step. Split `seed()` into
   (a) pin/step re-latch (call on reversal) and (b) entry squat/pose init (only
   on true `Walking` entry). On reversal keep `since`, `pose_y`,
   `entry_depth`/squat depth, and let the next swing start after the normal
   `walk_double_ts`.
4. **Do not re-use the stale forward latches.** After re-seed `swing_has_aim`
   is clear so the aim-forward-only guard (`walk.rs:886`) is re-evaluated with
   the new `s`.
5. **Symmetric for backward → forward.** The same `s != step_dir` check covers
   both; no special-casing.
6. **Clamp the prediction into the reachable band AND the visible window.**
   `clamp_ideal_x` clamps the predicted plant `2·pred − pin` into the leg's
   reachable band (`pin_x + s * 2 * max_dx`) and into the terrain columns the
   grid can actually see this tick (`visible_span`: the window's trace span).
   Without the second clamp, the QA second step predicted a plant ~80 px behind
   the hip while the grid only sees `GRID_BEHIND = 6` cells (60 px) behind;
   the gap guard rejected every visible column and the gait held in double
   support while the stance pin stretched to 131 px against the 110 px leg
   reach. Clamping to the visible span lets the nearest visible reachable column
   win (verified: max stance-pin chord 131 → 102 px, longest double support
   37 → 1 tick).

Note: forcing a literal mode exit/re-entry (`Walking → Standing → Walking`)
would also erase the pins, but adds the Standing settle handoff and the crouch
restart; calling `reseed` on the existing controller is the lighter, targeted
form.

### Regression test

In `walker_control/src/control/walk.rs` tests: walk forward to cruise, flip the
command to negative, and assert that within a bounded tick budget the gait leaves
double support (some `gait_* == 1`), a pin advances in the new (negative)
direction, and no foot target remains frozen at a world pin once the hip moves
more than `max_dx` from it. Replay the reversal script through the QA harness
and check `tools/physics-qa/analyze_rec.py` no longer shows `(gait_l,gait_r)`
stuck at `(0,0)` with `tPLLLx/tPRLLx` frozen.

---

## Defect 2 — hip squash while the feet are still on the ramp

### What happens today

The height law takes the LOWER of the stance pin and the swing landing aim
(`plant_y`):

```rust
let stance_line = self.pin_y[1 - self.swing_leg];
let low_y = if swing {
    stance_line.max(plant_y.unwrap_or(stance_line))
} else {
    self.pin_y[0].max(self.pin_y[1])
};
let hip_target_y = low_y - depth;
```

In `squash.csv` the ramp ends at `x = 615` and the flat beyond is `y = 312`.
The swing aim crept onto the flat (`(640, 312)`) while the stance foot was
still on the ramp (`~254`), so `low_y = 312` and the hip was driven down ~38 px
with both feet still on the ramp: the squash.

The recording also shows the placement law happily aimed a plant PAST the
cliff, and the cliff decision lived in two places with two different rules: the
machine's `cliff_lip_x(fiction, airborne_min_drop)` (machine.rs:532/727)
scanned only +x and handed over at `hip.x > lip` (no margin, wrong direction for
backward travel), while the walk's height law had no cliff awareness at all.
The two disagreed — which is the squash.

### Proposed design: the walk controller owns the cliff and hands over to Airborne

Give the cliff decision to `WalkingCtrl` (it has the terrain grid and the
travel direction) with ONE threshold and ONE rule:

1. **One threshold.** Reuse `ControlConfig::airborne_min_drop` (tuned so a
   walkable stair riser is below it and the ramp-end cliff ~58 px is above it).
   It decides both:
   - drop <= threshold: a walkable step-down — the plant may land on the lower
     tread and the hip lowers (squash) to reach it;
   - drop > threshold: a cliff/lip — no plant past it.
2. **Detect the lip in travel direction.** In `WalkingCtrl`, scan the visible
   grid ahead along `step_dir`/`travel_sign` for the last solid column before a
   drop > threshold (or a measured gap). Remove the machine's `cliff_lip_x` /
   `ledge_ahead` + `cliff_lip` latch and its `hip.x > lip` handover
   (machine.rs:532-549, 727-733) so there is exactly one implementation.
3. **Never aim/plant past the lip while still on the near side.** Constrain the
   placement (`pose_score::choose`) to columns before the lip in the travel
   direction (e.g. a limited choose, `choose_with_limit`, so `ScoreInput` is not
   disturbed). This is what actually removes the squash: the flat below the
   cliff can no longer reach `plant_y` / `low_y`, so the hip never drops toward
   it, and the last step before the cliff plants on the lip/ramp. It also keeps
   a walkable step-down (drop <= threshold) aim-able, so down-stair squash still
   works.
4. **Hand over when the hip is past the lip by a margin.** Keep stepping until
   `(hip.x - lip_x) * travel_sign >= CLIFF_HANDOFF_MARGIN` (10 px), then signal
   the handover. Proposed channel: a field on `ControlOut` (e.g.
   `handoff: Option<LocoMode>`), consumed by `control_stage` / `LocoState`;
   one-tick latency is ~7 ticks of margin at 120 px/s (the machine already runs
   `decide` before `step`).
5. **Walk-off controller does the rest.** `AirborneCtrl` already inherits the
   commanded pose, tucks both feet under the hip over `AIRBORNE_TUCK_TS`
   (airborne.rs:23-26), carries horizontal momentum, and
   `stepping_off_from_pose` already covers feet still touching the lip; it hands
   back to the walk on the first grounded tick (`seed()` re-latches the pins).
6. **No separate cliff threshold in the height law.** With (3) the aim can never
   be past a cliff, so `low_y` may keep using `plant_y` for walkable step-downs
   and cannot see a cliff drop. Optionally clamp `plant_y` by the same threshold
   as a belt.
7. **Stopping before the cliff** (the `squash.csv` release at the ramp top,
   hip < lip): with (3) no past-lip aim, no squash, no handover — the character
   simply stands on the ramp. Correct.

### Regression tests

- Walk toward a ramp ending in a lower flat deeper than the threshold: assert no
  swing aim/plant is placed past the lip, `hip_above_surface` never dips toward
  the lower flat, and a handoff signal fires once the hip is
  `CLIFF_HANDOFF_MARGIN` past the lip — forward AND backward travel.
- A walkable step-down within the threshold: assert the aim lands on the lower
  tread and the hip does lower to reach it.
- Move/adapt the machine cliff tests
  (`the_hip_crossing_a_cliff_lip_hands_over_while_the_feet_still_touch`,
  `losing_the_ground_hands_over_to_the_fall`) to the walk-level handoff.
- Replay `tmp/walker_qa/squash.csv` and confirm with
  `tools/physics-qa/analyze_rec.py` that the ramp squash is gone.

---

## Verification

- `python3 tools/physics-qa/analyze_rec.py tmp/walker_qa/rec.csv tmp/walker_qa/rec.terrain.csv`
  — after fix: gait alternates instead of `(0,0)` for 620/656 ticks; pins advance
  in the new direction; no frozen world target once the hip is beyond reach.
- `python3 tools/physics-qa/analyze_rec.py tmp/walker_qa/squash.csv tmp/walker_qa/squash.terrain.csv`
  — after fix: no squash on the ramp (`i=409..439` dip removed); landing crouch
  after the launch unchanged.
- Unit tests above lock both regressions.

---

## Defect 3 — right-foot kick/reset at the jump landing handover

Recording: `tmp/walker_qa/jump.csv` (`MAP=flat`, `jump_land_kick.json`).

- `SimpleJumpCtrl` uses the left as stance and the right as its free "leap" leg
  (`jump_gait.rs`: `dx = offset.x + fwd·jump_swing_forward·leap`), so at the
  `simple_jump → walking` handover (`i=441`, `t=4.911`) the right foot was still
  **56 px above the floor** `(664.6, 252.1)` while the left was grounded
  `(604.5, 306.0)`.
- `WalkingCtrl::seed()` latched `pin_y` from the terrain (floor 308) for **both**
  feet and picked the swing leg from the travel sign only, so it pinned the
  airborne right foot to `(665, 308)` and swung the grounded left.
- Result: right target `y` jumped **+59.7 px in one tick**, the right-knee IK
  target `tP41` jumped **64.9 px**, the foot was flung at **1515 px/s** and swung
  `664 → 712 → 653`, then reset to 665.

Fix: `WalkingCtrl::latch_feet` (used by `seed` and `reseed_direction`) is
contact-aware via `fiction.feet[i].touching`: a touching foot pins on the
terrain surface; a non-touching foot becomes the swing leg and keeps its
measured `y` so the double-support tick does not drag it to the floor. Entry
depth uses the grounded foot when there is one. No Standing detour — the mode
stays `walking`, preserving continuous motion.

Verified on `jump_fix.csv`: right target `dy` +59.7 → **+3.8 px**, knee jump
64.9 → **3.9 px**, foot velocity peak 1515 → **386 px/s**, x excursion 58 → **30 px**;
the right foot then lands on the floor normally and the gait alternates.

---

## Change summary (moved out of the commit message)

Three walk-controller fixes landed together:

1. **Command direction flip** (`rec.csv`): re-seed the gait (`step_dir` +
   `reseed_direction`) so a forward step interrupted by a backward walk (or the
   reverse) drops the old step and re-latches pins from the measured feet,
   preserving the squat; clamp the predicted plant into the reachable band and
   the grid's visible window span so the second step never holds in double
   support (max stance chord 131 → 102 px, double-support 37 → 1 tick).
2. **Cliff handover** (`squash.csv`): one threshold (`airborne_min_drop = 48 px`,
   above the 40 px stair riser and below the ~58 px ramp-end cliff),
   `terrain_grid::cliff_lip_ahead` along `travel_sign`, `pose_score::choose_before`
   refusing columns past the lip, and `WalkingCtrl` requesting `Handoff` to
   `Airborne` once the hip is 10 px past the lip. Removed the machine's duplicate
   `cliff_lip` handover; Airborne tucks both feet under the hip. No squash on the
   ramp; handoff at hip ≈622 (lip 610 + 10).
3. **Jump landing** (`jump.csv`): contact-aware `latch_feet` at the handover so
   the still-airborne leap foot swings instead of being pinned to the floor.
