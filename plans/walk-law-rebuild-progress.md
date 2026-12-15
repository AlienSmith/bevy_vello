# Walk law rebuild — progress (2026-12-14)

Session goal: fix penetration, slow start / stop-and-go, one-footed stride
collapse, and startup velocity vibration in `WalkingCtrl`. Known-good parts
kept: terrain grid, actuator, observe, FSM, impulse delivery (`WALK_HIP_VEL`).

## What changed (bevy_vello)

- **World-pinned stance (x, y)**: `pin_y` latches the traced surface at
  touchdown (measured foot y only as untraced fallback); stance target emitted
  verbatim. Old `hip.y + depth` law commanded the foot off its surface on 54 %
  of fbm stance ticks (worst 17 px).
- **Unconditional hip height**: `max(stance_pin_y, landing_aim_y) − depth`,
  every tick, flat included. Climb gate / measured-foot filter / flat-terrain
  duality removed. Height approach uses fixed `HEIGHT_TAU = 0.25 s`, not the
  swing-deadline deadbeat (which demanded ±280 px/s near touchdown and starved
  the horizontal drive via the shared vector cap — also removed).
- **Command-only scoring**: `swing_v_blend_start/end = 0/0`. Stride anchor gate
  in `pose_score`: `0.5·v_cmd·T ≤ ahead ≤ 1.5·v_cmd·T` (`ScoreInput.swing_ts`
  added). The measured-velocity prediction made stride a consequence of current
  speed → the (98, 0) one-footed limit cycle on the 120 flat track (leg0 gap
  −0.1 px, leg1 97.5 px, body 164 vs 120 command). Midpoint-at-touchdown alone
  is stride-degenerate: any (S₁,S₂) summing to 2·hip-advance satisfies it; the
  anchor is the missing second equation.
- **One horizontal authority**: `v_ref_x = v_cmd·ramp` (squat-clock ramp kills
  the step-command velocity jump). Midpoint deadbeat/front-load pose drive
  removed. Hip joint reference bounded to one tick of planned travel
  (`measured + plan_v·dt·walk_hip_drive`); an absolute planned point
  (`mid − v_cmd·T_rem`) sat 25 px from the live hip and the near-rigid servo
  (compliance 1e-9) projected it as ±700 px/s vibration.
- **Contact-gated touchdown**: latch requires `foot.touching && foot.y ≥
  aim_y − 3` (contact AND arrival; raw touching alone fired on a 7 px brush at
  t≈8.3 flat), with `swing_ts + 0.25 s` overtime backstop. Clock-only latching
  froze mid-air plants: 25 px hover → 0.2 s free-fall → 36 px hip dip (t≈3.4).
- **terrain_grid robustness**: saturating index arithmetic + non-finite hip
  guard (a solver excursion panicked `maintain`/`slot_of`/`trace_index`/
  `cell_slot`/cells with i32 overflow).
- **walker_qa**: `SUBSTEPS` env (default 4) wires
  `VelloCollisionWorld.substeps`, which derived `Default(0)` → clamped 1, so
  the whole sim silently ran one solver pass per frame.
- Tests: 195 pass. Rewrote measured-velocity + hip-relative-swing law tests;
  added stride-anchor and world-pin invariant tests. `plans/walk120_script.json`
  added (0.5 stand / 10 s move 120 / 1 stand).

## What changed (study_vello / vello_physics)

- Impulses persist for the frame and apply in **every substep**
  (`apply_external_force` no longer consumes; `reset_external_impulses` clears
  at frame end alongside `reset_joint_contacts`).
- `ConstraintWorld::step` pre-scales queued impulses by `1/substeps`
  (`scale_external_impulses`): J is a per-frame momentum command, so each
  substep delivers its share; frame total = commanded Δv exactly. Without the
  share, per-substep application delivers n·Δv → exponential pump (measured
  ×2/tick at substeps=4, hip velocity 1e37 in a second).
- Note: applying the full kick every substep without the share is wrong
  because `v = Δpos/sub_dt` reads each substep's kick as a full Δv and
  `predict_positions` carries it forward.

## Measured (full env: WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 SWING_TS=0.28
STEP_HEIGHT=60 JOINT_GUARD=1 SWING_TARGET_DRIVE=1 WALK_HIP_DRIVE=1
WALK_HIP_VEL=1, SUBSTEPS=4)

| run | map/cmd | result |
|---|---|---|
| flat_ss4f | flat 120 | mean 110 px/s, 0 sign flips, max \|P3vx\| 203 (was 728), 0 mid-air stance pins, strides 16.8/16.8 median |
| fbm_ss4 | fbm 120 | mean 117, per-sec 111–124, hip 179→1352, strides 50/44 median, no stop-and-go |

## Residuals (open items)

1. **Within-reach stance slide**: foot dragged off its pin under forward load;
   on rising fbm slope x-drag converts to penetration (13.2 px at t≈4.32–4.44,
   foot x 550→570 while surface rises 317→311; target stays correct at pin).
   Fix = controller over-reach release (early scored step) + guard-hold sweep
   (`GUARD_FRICTION`). Release design notes: can't release the only support
   foot → advance the swap only if the other foot is touching, else cap the
   drive; needs hysteresis + cascade guard; proactive transit/drive cap matters
   more than the reactive rescue.
2. **Walk→stand handover settle**: at the move-cell end the swing is still
   airborne; body settles onto one foot (~22 px dip flat t≈10.5; fbm negative
   gap −33 at t≈10.54 as the aim re-scores backward after the drive cuts).
   Fix belongs in the handoff (finish/abort swing before transfer).
3. **Stride centering**: gaps run ~17–20 px flat vs 33.6 ideal (anchor lower
   bound selected when hip lags mid ~8 px at touchdown). Tighten band or cost
   stride error directly.
4. Brief contact flicker at swap boundaries (10–21 airborne ticks/run) —
   debounce candidate if visually relevant.

## 2026-12-15 — strict `Airborne` trigger, stride band on the ground

The fbm walk was entering `Airborne` **23 times in 15 s** and every entry
rebuilt the `WalkingCtrl`, restarting the 0.18 s squat ramp — **39 % of the
walk in double support**. None were falls: each was a 0.8–3.2 px contact blip
against a map whose largest adjacent-column step is **4 px**.

The grid already separates the two cases. A traced column found empty is
`CellState::Miss` (measured ground that is not there); a never-sampled column is
only `Unknown`. So the Walking→Airborne arm now also requires `ledge_ahead`: a
`Miss` within `LEDGE_LOOKAHEAD = 60 px`, or a measured drop greater than
`ControlConfig::airborne_min_drop` (**20 px** — five times the fbm map's largest
step, half a 40 px riser).

Parking the gait across the interruption then became dead weight. With the
trigger fixed, fbm never enters `Airborne` and the stairs enter it only at the
280 px cliff, which is precisely the case where a fresh `seed()` is right. So
`Walker::parked_walk`, `Controller::take_walking`, and the
`WalkingCtrl::resume_after_interruption` re-seat (which existed only to patch a
parked `pose_y` against a hip one floor lower) are all removed.

Stride band: `ScoreInput::hip_advance` replaces `v_ref · swing_ts` as the band
anchor, so a climb is scored against the hip's **ground-projected** advance
rather than a horizontal budget the body is not travelling.

| map | airborne ticks | handoffs | DS % | above-hip |
|---|---|---|---|---|
| fbm, parked | 17 | 9 | 4 % | 0 |
| fbm, strict, **no parking** | **0** | **1** | **3.8 %** | 0 |
| stairs, parked | 75 | 6 | 8 % | 0 |
| stairs, strict, **no parking** | 62 | 3 | **4.9 %** | 0 |

Stairs DS improves 9 % → 4.9 %: a re-seed re-measures the depth on new ground
instead of carrying a stale `entry_depth` down from the ledge.

## QA artifacts

`tmp/walker_qa/flat_ss4f.*`, `tmp/walker_qa/fbm_ss4.*` (csv + hips_feet.png +
terrain.csv). Earlier diagnosis runs: flat.csv (user's 120 run showing the
(98,0) cycle), fbm_vec2 (original symptoms), flat_cmd*/fbm_cmd* (stages).
