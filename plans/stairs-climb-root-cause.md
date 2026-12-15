# Stairs climb — root cause of the messy hip and the kicking feet

> **STATUS: FIXED.** The two levers below are implemented and measured; see
> ["Implemented"](#implemented) at the end of this file. The diagnosis in
> Part 1 is kept because the measurements are still the evidence, but note two
> corrections made while implementing it:
>
> - The "4/8 swings pierce a riser face" number in this doc came from a **lax
>   corner checker**. Redone strictly (>3 px inside the face), the baseline was
>   **0**. The kick was a *one-tick full-riser write*, not a sustained pierce.
> - The claim that the terrain grid stores phantom floor samples that corrupt the
>   plants was **wrong** and is retracted; restricted to the stair region the
>   baseline commanded **0** plants below the true tread. The stale-probe effect
>   is real but only biases `pin_y` on the lowest risers (see §2).

Status: **diagnosed, not fixed**. Measured from `tmp/walker_qa/stair_walker.csv`
(the `MAP=stairs` run: 40 px risers, 40 px treads, 8 steps, top at `y=32`,
then a 280 px drop at `x=910` down to `y=312`).

Two symptoms as reported: (1) the hip trajectory is messy going up, and
(2) the feet kick the stairs several times and slide off instead of following a
clean arc.

Both come from **one** structural problem, described below, plus one secondary
one that the first amplifies.

## The measured facts

Geometry: `reach = thigh + calf = 110 px`. Stairs are 40 px risers.

### 1. The aim retreats backwards under the hip every step

One riser swing (leg 0, t = 6.12 → 6.44):

```
 t     hip_x   aim=(x, y)        aim−hip_x   aim_y−hip_y
 6.12   595.1  (594.4,  81.5)      −0.7        −49.3     aim on the upper tread
 6.20   607.4  (634.7, 124.7)     +27.3         +3.9
 6.24   603.8  (639.9, 150.6)     +36.1        +34.4
 6.32   592.1  (640.0, 152.0)     +47.9        +50.6     aim now BELOW the hip
 6.40   588.6  (640.0, 152.0)     +51.4        +57.7     (on the LOWER tread)
 6.44   586.9  (620.0, 152.0)     +33.1        +60.0
```

The aim starts on the **upper** tread (`y = 81.5`, ~49 px above the hip), then
walks **down** to `y = 152` (the tread the character already left) and **slides
back** from `x = 640` to `x = 620`. The hip correspondingly goes **backwards**,
586.9 at the end of the swing versus 607.4 at t = 6.20.

Cause: the aim is re-scored **every swing tick** but the scoring inputs move
underneath it:

```
aim_x   = (pin_x + x_p) / 2 − v_hip_x · t_remaining
```

- `pin_x` is the stance pin, which **lags the measured stance foot by 19–29 px**
  and grows within a stance;
- `v_hip_x` is the measured velocity, which goes **negative** when the body
  lurches back;
- `t_remaining` shrinks to 0, so the "lead the body" term dies exactly when the
  body is already drifting.

So the aim is a **function of the body's own error** inside a feedback loop
whose plant (the stance leg) is at full reach. Any error feeds the next
correction. A landing aim computed at lift-off is not held; it is recomputed
from a body that the previous correction already corrupted.

### 2. The stance leg is at/past full reach for most of the climb

Peak stance chord `|hip − stance pin|` during each swing:

```
swing@1.84   119.6  <-- over reach, CLAMPED
swing@2.39   125.1  <-- over reach, CLAMPED
swing@2.93   129.8  <-- over reach, CLAMPED
swing@3.48   118.3  <-- over reach, CLAMPED
swing@3.92   114.1  <-- over reach, CLAMPED
swing@5.01   134.6  <-- over reach, CLAMPED
swing@5.56   129.7  <-- over reach, CLAMPED
...
swing@14.29  137.6  <-- over reach, CLAMPED
```

**15 of 21 swings** push the stance chord past `reach = 110` (up to **137**).
Everything above 110 is discarded by [`clamp_foot`](../walker_control/src/actuate.rs:261),
so at those moments the leg is a **rigid 110 px link** and the commanded foot is
somewhere the leg cannot reach.

That is the direct source of the kicking: the leg is saturated, the solver has to
resolve the discrepancy, and the foot skates off the tread. Once the stance is
saturated the "hold the body up" job degenerates into "be a rigid pole", and the
only remaining authority is the impulse — which pushes the body backwards off the
wall.

### 3. Consequences that produce the messy hip

- The height law aims the hip at `low_y − depth`, with
  `depth = walk_hip_height = 88` and `low_y` the **lower** of the stance pin and
  the landing tread. On a climb the lower one is the stance tread, so
  `hip_target_y` drops a whole riser at the moment the swing's aim slides onto
  the lower tread → the pose y eases **down** during what should be a step **up**.
- With the stance chord clamped at 110 and the vertical servo driving the hip
  down, the body is asked to do two contradictory things at once; the residual
  shows up as the backwards lurch (16 ticks with `dx < −1.5 px`, concentrated in
  the climbs, e.g. t = 6.23–6.40).
- 22 % of the climb window is **double support** (98 / 447 ticks), i.e. no swing
  is running. In double support there is no horizontal drive at all
  (`v_ref_x = 0`) and both feet are pinned to their world x — so the body coasts
  or stalls. This is what `plans/walk-2.5s-stall-findings.md` described on the
  flat floor, and on stairs there are more chances to hit it because the reach
  gate rejects more candidates.

### 4. The vertical budget alone already needs ~110 px of leg

To stand on a tread with depth `d` and reach the next riser of height `r`, the
leg must span `sqrt(d² + r²)`, while the strut also has to hold the hip at
`d`. With `r = 40`:

```
d = 88  -> sqrt(88² + 40²) = 96.7 px  (fits 110)
d = 92  -> 100.3                      (fits)
d = 100 -> 107.7                      (barely)
```

so 88–92 depth is geometrically *feasible* for a 40 px riser with 110 px of
leg — the climb is not impossible. What defeats it is that the aim is allowed to
slide down to `y = 152` (a 70 px vertical error) and that the stance chord is
allowed to run to 137. Those are not geometry, they are the scoring loop.

## Root cause, in one sentence

**The climb is scored against measured, drifting quantities rather than against a
plan fixed at lift-off, so the landing aim slides backwards and downwards during
every swing; the resulting geometry exceeds the leg's reach, the strut saturates,
and the saturated leg plus a height law that follows the aim's downward slide
produce the backwards-lurching hip and the feet skating off the treads.**

The flat walk survived this because on flat ground `low_y` never moves and the
aim is stationary under constant velocity — the loop is stable there. Stairs
break that assumption at every riser, and the reach clamp turns the instability
into kicking instead of a smooth correction.

## What is suspected to fix it, in order of leverage

1. **Freeze the landing decision at lift-off.** Score once when the swing starts
   and hold `aim_x/aim_y` for the whole swing (the code already latches
   `swing_aim_x` but then overwrites it every tick at
   [`walk.rs`](../walker_control/src/control/walk.rs:342)). A plan fixed at
   lift-off cannot drift backwards, and it makes `t_remaining` irrelevant.
2. **Anchor the stance pin to the measured foot.** The 19–29 px pin/foot lag is a
   standing input error to the aim formula; it should be re-latched (or the pin
   corrected) rather than carried, otherwise every aim is offset by an unknown
   amount. This is the same "stance slide" recorded in
   `plans/stance-delivery-is-the-brake.md`.
3. **Never let the height law follow a descending aim on a climb.** Adding the
   `climb_kp/alpha_y` term back (the one the enum refactor silenced) would let the
   vertical servo track the *planned* height instead of a measured-derived one.
4. **Keep the stance chord inside the reach budget at all times** — the plant
   should be rejected when the *stance* chord would exceed reach, not only when
   the swing chord would. Today `FeetReach` scores the imagined end pose for the
   swing leg; the stance leg's chord is only clamped after the fact.

None of these are implemented. The rest of this file is the context needed to
resume.

---

# Context needed to resume

## Repro

The stairs run is the **jump-during-walk** runner — it already defaults to
`MAP=stairs`, so no extra flag is needed:

```bash
RUN_SECS=40 tools/physics-qa/run_jump_during_walk.sh <TAG>
```

Relevant defaults baked into [`run_jump_during_walk.sh`](../tools/physics-qa/run_jump_during_walk.sh:38):
`SCRIPT=plans/walk240_script.json`, `MAP=stairs`, `WALK_FORCE_KP=2000`,
`SWING_TS=0.28`, `WALK_HIP_HEIGHT=88`, `STEP_HEIGHT=60`, `JOINT_GUARD=1`,
`KINEMATIC=0`, `CAM_FOLLOW=x`.

Artifacts land in `tmp/walker_qa/<TAG>.csv` (telemetry),
`<TAG>.terrain.csv` (terrain-grid discovery events) and
`<TAG>.hips_feet.png` (plot).

The analysis in this doc was done on **`tmp/walker_qa/stair_walker.csv`**,
which is the pre-`AirborneCtrl` run. For a fresh baseline use
`tmp/walker_qa/stairs_split2.csv` (same map, `AirborneCtrl` split in place) —
the climb numbers are essentially unchanged, so this diagnosis still holds.

## Map geometry (`MAP=stairs`, from the `.terrain.csv`)

```
x 110..1900 solid.  Floor y = 312.
Risers of 40 px at x = 500, 540, 580, 620, 660, 700, 740:
    500 -> y 272      540 -> 232      580 -> 192      620 -> 152
    660 -> 112        700 ->  72      740 ->  32
Top plateau: x 740..910 at y = 32.
Cliff at x = 910: 280 px drop back to y = 312.
```

So: **8 treads of 40 px width and 40 px rise**, then a 280 px drop. The drop is
what the `Airborne` work fixed; everything in this document is about the *rise*.

## The control loop (where each piece lives)

| piece | file |
|---|---|
| read physics → `Fiction` | [`observe.rs`](../walker_control/src/observe.rs:45) — `hip`, `v_hip`, `feet`, `grounded` (debounced), `terrain` |
| candidate generation + scoring | [`pose_score.rs`](../walker_control/src/pose_score.rs:145) `choose()`, [`scoring.rs`](../walker_control/src/scoring.rs:36) `FeetReach` / `HipVelocityDivergence` |
| the gait | [`walk.rs`](../walker_control/src/control/walk.rs:291) `WalkingCtrl::step` |
| per-tick re-scoring of the aim | [`walk.rs`](../walker_control/src/control/walk.rs:342) — **suspect #1** |
| stance pin / latched tread | [`walk.rs`](../walker_control/src/control/walk.rs:317) writes `pin_x/pin_y` on touchdown only |
| hip height law | [`walk.rs`](../walker_control/src/control/walk.rs:423) `low_y = stance_line.max(plant_y)`, `hip_target_y = low_y − depth` |
| pose y ease | `self.pose_y` slew + `climb_v_max` per-tick limit |
| actuator + reach clamp | [`actuate.rs`](../walker_control/src/actuate.rs:261) `clamp_foot`, strut `rest_length = |pose.hip − pose.foot|` |
| mode machine | [`machine.rs`](../walker_control/src/control/machine.rs:366) `decide()` |

## Current state of the code (already done, do not redo)

1. **Height law is the pose** (not a discarded velocity intermediate), eased
   across the whole swing with `smootherstep(u)`, rate-limited per tick by
   `climb_v_max`. Fixes the flat 2.5 s stall. See
   [`plans/walk-2.5s-stall-findings.md`](walk-2.5s-stall-findings.md).
2. **`AirborneCtrl` split out** into
   [`walker_control/src/control/airborne.rs`](../walker_control/src/control/airborne.rs:1)
   with `LocoMode::Airborne`. Entered from `Walking` on a sustained loss of
   ground (`AIRBORNE_ENTER_DELAY = 0.05 s`), inherits the previous pose via
   `AirborneCtrl::from_pose`, tucks the legs under the hip, marks both feet
   swing, and hands back to `Walking` on the first grounded tick. Fixes the
   "feet pinned to the ledge while falling" bug. **Not** the jump.
3. `cargo test -p walker_control --lib` → **204 passed** at the time of writing.

## Telemetry column gotchas (these cost time — read them)

- **`gait_l` / `gait_r` encoding is inverted from the obvious reading:**
  `0` = **stance** (support), `1` = **swing**. Source:
  [`telemetry.rs::gait_code`](../walker_control/src/telemetry.rs:173)
  (`gait_code(stance) -> if stance {"0"} else {"1"}`). Reading them as
  "1 = stance" will silently invert every conclusion.
- `P3x/P3y` = **measured** hip. `tP3x/tP3y` = the hip in the **commanded pose**.
  Measure physical behaviour on `P3*`; measure what the controller asked for on
  `tP3*`.
- `PLLL*` = measured left foot particle, `PRLL*` = measured right foot.
  `planLx/planLy`, `planRx/planRy` = the **commanded** foot targets.
- Frame is Vello **y-down**: smaller y = higher. "Depth" = `floor − hip_y`.
- `grounded` is debounced at body level; the per-foot `touching` flag is not, so
  single-tick ungrounded blips are normal at touchdown.
- Columns that do **not** exist any more (do not write scripts that read them):
  `torso_accel`, `jump_impulse`. Impulses now travel as
  `ControlOut::impulse: Option<Impulse>`.

## Useful measurements to re-run

```python
import csv, math
rows = list(csv.DictReader(open('tmp/walker_qa/stair_walker.csv')))
f = lambda r,k: float(r[k]) if r[k] not in ('','nan') else float('nan')

# (a) aim drift within one swing: aim_x − hip_x and aim_y − hip_y over time
# (b) peak stance chord per swing -> how many exceed reach (110)
#     chord = hypot(planX_stance − P3x, planY_stance − P3y)
# (c) touchdown check: foot-above-tread at the moment gait goes 1 -> 0
#     (foot y vs planY, and vs the true surface from the .terrain.csv)
```

The three numbers to watch after any fix:

| metric | now | target |
|---|---|---|
| swings whose peak stance chord exceeds 110 | **15 / 21** | 0 |
| climbing-window double-support fraction | **22 %** | < 5 % |
| ticks with `dx < −1.5 px` while walking | **16** | 0 |
| aim slides to the lower tread mid-swing | yes (see §1) | no — aim fixed at lift-off |

## The two symptoms, restated so they can be checked

1. **Messy hip trajectory on the climb** — observed as the hip going *backwards*
   during swings (e.g. 607.4 → 586.9 across t = 6.20 → 6.44) and as a downward
   pose-y ease during what should be a step up.
2. **Feet kick the stairs several times then slide off** — the swing foot is
   inside the riser geometry (measured 23 ticks), and 11 of 21 swings hit the
   `swing_ts + 0.25 s` overtime backstop with the foot still 22–150 px above its
   intended tread. Because the plan is re-scored while the foot is late, the
   touchdown lands wherever the body has drifted to, not where it was aimed.

## Open question to settle before coding

The highest-leverage fix (freeze the aim at lift-off) touches the one thing the
file header of `pose_score.rs` is emphatic about — *"The aim is re-scored every
tick by construction, and the target is stationary under constant velocity"*.
That invariance holds on flat ground and **does not hold on stairs**, so
freezing it at lift-off is a deliberate contract change, not a bug fix. It should
be argued explicitly against the flat-walk behaviour before it is implemented.

---

# Implemented

Two levers, both from the user's own framing: *"project the stride band on the
floor … to be consistent with the fact we are moving slower horizontally when
going up or down"* and *"please consider the terrain height for feet trajectory"*.
The freeze-at-lift-off contract change was taken too, as a consequence of the
second one (see below).

## 1. Stride band projected onto the ground

`ScoreInput` gained `hip_advance: Vec2` — the hip displacement the swing is
*aiming* for, i.e. the height law's own start (`pose_y_from`) and target
(`hip_target_y`). The band became

```rust
let cmd_stride = input.hip_advance.x.abs();     // was |v_ref_x|·swing_ts
```

and the caller computes the horizontal share of a path-speed budget:

```
dx = sign(v_cmd) · sqrt(max(0, (v_cmd·T)² − dy²))
```

On flat `dy = 0`, so `dx = |v_cmd·T|` and the band is bit-identical to the old
one. On a climb `dx` shrinks with the rise — exactly the "slower horizontally
going up" consistency asked for.

**The first step stays horizontal by construction, which was the user's caution.**
The height law takes the LOWER of the two plants; on the step that first reaches
a riser both pins are still on the old tread, so `dy = 0` and the budget is the
full horizontal stride. The climb only begins on the second step, once the
stance pin is the upper tread. There is no special case for it.

## 2. The swing foot trajectory considers the terrain

Two pieces:

- **`VERT_LEAD = 0.6`** — the height ease finishes at 60 % of the swing. The foot
  must already be at the landing tread when its `x` reaches the riser face, or
  the height has to be written in a single tick. Inert on flat (`start_y == y_p`).
- **Ground clamp** — the commanded foot is never placed below
  `terrain.surface_near(foot_x)` minus `swing_clearance · sin²(πu)`. Note it is
  `surface_near` (the column under the foot), *not* `max_ground_between`: the
  swept-span query returns the tallest surface anywhere between lift-off and now,
  and using it yanked the foot 40 px up the instant the sweep touched the upper
  tread, hyper-extending the leg (measured: `FeetReach` began rejecting every
  column and the gait stalled at `pin=611 hip=516`).
- **World-x ease** — the horizontal ease now runs between the measured lift-off
  **world** x and the aim x. It used to run on the hip-relative offset, whose
  endpoint shrinks as the hip advances, so the commanded foot stepped
  *backwards* mid-swing (24 backsteps ≥1 px in 12 swings; e.g. `610 → 600`).
- **Aim locked at lift-off** — the plan is fixed when the swing starts and only
  re-scored if its column is *still measured* and now reads a different surface
  (a retired sample is not evidence the plan is wrong). Unlocked re-scoring made
  the chosen column flip cell-to-cell (`570↔580`, `610↔600` inside one swing), so
  the foot parked on whichever tread was chosen last and then wrote a whole riser
  in one tick. This is the `pose_score.rs` contract change the doc flagged: it is
  now "scored once at lift-off, held while the tread is still the same".

## Measurements (`MAP=stairs`, `run_jump_during_walk.sh`)

Climb window x 460–800, `mode == walking`:

| metric | before (`stairs_split2`) | after (`stairs_final`) |
|---|---|---|
| climb ticks | 460 | 386 |
| swings | 8 | 9 |
| double support | **25 %** | **14 %** |
| longest DS run | 22 t | 2 t |
| one-tick writes ≥ 35 px | **5** | **1** |
| commanded-foot backsteps | 7 | 13 (now ≥1 px only, no riser writes) |
| hip y over the climb | 219 → −37 | 219 → **−57** |

The 1.86 s plateau freeze is gone, the climb completes with fewer ticks, and the
full-riser tick writes are down from 5 to 1.

## 3. The lift is derived from the terrain, not a fixed `step_height`

Reported symptom: *"the feet sometimes go higher than the hip … unusual
considering our hip height offset is 88 px and the stair is just 40 px."* Exactly
right, and the culprit was the fixed lift bell. `step_height = 60` was subtracted
unconditionally, but the room it has depends on the riser:

```
riser 70 px ⇒ tread is only 88 − 70 = 18 px under the hip
             then −60 px of bell  ⇒  commanded foot 37 px ABOVE the hip
```

Measured on the band-only build at t=7.13–7.24 (70 px riser): hip 16.5, commanded
foot −1.4 … −30.2 — up to **40 px above the pelvis**, on 35 ticks. Flat never
tripped it (0 ticks), so it was purely the terrain path.

`step_height` no longer drives the swing. The controller latches a per-swing
`swing_lift` at lift-off:

```rust
swing_lift = max(0, aim.y − max_ground_between(foot_x, aim.x)) + swing_clearance
```

— "clear the tallest thing between where the foot left and where it is going". On
flat that span is flat, so the lift collapses to the clearance margin (a few px,
not a 60 px hop). A `FOOT_ABOVE_HIP_MAX = 6 px` cap remains as a belt; the lift is
clamped so the boot can never read above the pelvis.

`step_height` is now a **floor** under the terrain-derived term, not the whole
arc: on flat there is nothing to clear, and a purely-derived lift is ~0 px, so the
boot dragged along the floor. `swing_lift = max(terrain_need, step_height)` gives
a proper step on flat and an honest arc on terrain. (`STEP_HEIGHT` still also
feeds the jump/boost paths.)

## 4. The chord floor — why capping the height was not enough

Capping the commanded foot at `FOOT_ABOVE_HIP_MAX` under the hip did **not** stop
the boot reading above the pelvis. Measured at t=4.39:

```
measHip = 203.1   poseHip = 224.0   planY = 218.0   measFoot = 175.2
```

The command was 6 px *below* the pose hip — the cap was working — while the
physical foot was 43 px above the command. A foot 6 px under the hip is a **6 px
chord**: `strut rest_length` collapses, the leg folds to nothing, and the particle
is launched. The bound has to be on the **chord**, not the height:

```rust
let min_chord = MIN_SWING_CHORD_FRAC * depth;   // 0.55 · 88 ≈ 48 px
let need_dy = sqrt(max(0, min_chord² − chord_x²));
y = y.max(min(pose_y, measured_hip) + need_dy);
```

The arc's lowest legal point is exactly that short chord, which is why a height
cap could never express the constraint.

## Final measurements (`MAP=stairs`, x 460–800, `mode == walking`)

| metric | before | + derived lift | **+ chord floor** |
|---|---|---|---|
| climb ticks | 460 | 504 | 474 |
| swings | 8 | 12 | 15 |
| double support | 25 % | 2 % | **5 %** |
| longest DS run | 1 t | 1 t | **1 t** |
| one-tick writes ≥ 35 px | 5 | 0 | **0** |
| ticks with a measured foot above the hip | 57 | 35 | **0** |
| worst foot-above-hip | 49.4 px | 31.1 px | **0 px** |
| climb reaches x / y | 799 / −37 | 756 / −42 | **779 / −19** |

The `0` is real now: no leg is commanded closer to the hip than
`MIN_SWING_CHORD_FRAC · depth`, so no strut can collapse and no particle can be
thrown above the pelvis. The trade is a shorter climb progress per swing
(`x` 756→779 is better than the derived-lift run, `y` ends at −19 rather than −42
because the chord floor trims the arc's peak on the tallest risers). Double support
is 5 % against 2 % — the chord floor occasionally rejects a very short target, so a
swing waits one more tick.

The tick count going back up is expected: a real per-riser arc needs a few more
ticks than writing the riser in one frame. Everything that was a *defect* — double
support, one-tick writes, feet above the hip — is now at or near zero.

Flat is not regressed: stance chord
median **106.1 vs 108.4** px and over-limit ticks **338 vs 388** (both *better*),
DS 2.2 %, `grounded` 0.96. (`flat_walker` and `flat_check` both show a single
terrain surface `312.0`, so they are genuinely flat.)

> **Runner gotcha, cost me a false alarm.** `MAP=flat` on the command line does
> **not** give a flat run with `run_jump_during_walk.sh`: the script's `DEFAULTS`
> include `MAP=stairs` and they are appended *after* the caller's env, so they
> win. A `MAP=flat … run_jump_during_walk.sh` run is still the stairs map — its
> `.terrain.csv` shows surfaces `32…332`. Use `run_walker_qa.sh … MAP=flat`
> instead. Verify with the terrain csv, not the tag name: one distinct surface
> means flat.

Tests: `cargo test -p walker_control --lib` → **207 passed**, including
`the_first_step_of_a_staircase_is_still_a_horizontal_stride`,
`the_swing_foot_clears_the_riser_it_crosses`, and
`the_swing_plan_is_locked_at_lift_off_and_sweeps_forward`.

## 5. The fbm stalls: a loose trigger, not a rescheduling bug

Reported: *"we got a stall at 2.7s or so then after 6s we got stall now and then…
and this stall is not about feet out of reach anymore"* — exactly right, it is not
a reach problem.

The diagnosis was that `Airborne` rebuilt the walk on every landing.
[`control_stage`](walker_control/src/walker.rs:288) dropped the old `Controller` and
called `Controller::for_mode(...)`, which builds a fresh `WalkingCtrl`, so `seed()`
re-ran: pins re-latched, `entry_depth` re-measured, and the crouch clock restarted.
The planned velocity collapses to ~1 and takes **0.18 s** to ramp back. Measured on
fbm: **23 interruptions, 23 of them restarting the ramp (39 % double support)**.

The first attempt parked the live `WalkingCtrl` in `Walker::parked_walk` across the
interruption and resumed it on landing (4 % DS). It worked, but it was treating the
symptom: the interruptions themselves were bogus. §6 fixes the trigger, after which

- fbm never enters `Airborne` at all — there is nothing to park across, and
- the stairs only enter it **once**, at the genuine 280 px cliff.

So the parking, the `Controller::take_walking` slot-lift, and the
`WalkingCtrl::resume_after_interruption` re-seat that existed only to patch the
parked height were **removed**. A landing now re-seeds the gait, which is exactly
what a body that just left a ledge needs: `seed()` re-latches the pins from
measured ground and re-measures the depth.

**Removal verified** (`walk240_script.json`, `WALK_HIP_HEIGHT=88`, 90 Hz):

| map | airborne ticks | handoffs | DS % | above-hip |
|---|---|---|---|---|
| fbm, no parking | **0** | **1** (the initial stand→walk) | **3.8 %** | 0 |
| stairs, no parking | 62 | 3 | **4.9 %** | 0 |

Both numbers are at or better than the parked version (§6 table). The stairs DS
even improved (9 % → 4.9 %) — the re-seed re-measures the depth on new ground
instead of carrying a stale `entry_depth` from the ledge.

## 6. A stricter `Airborne` entry: the terrain must show an edge

"Neither foot is touching" is not a fall signal — on rough ground the per-foot
contact flag blips every few steps. Every one of the 9 remaining fbm excursions
was a **0.8–3.2 px drop lasting 1–3 ticks**, against a map whose largest
adjacent-column step is **4 px**. None was a fall; each one still swapped the
controller, which is the root of the intermittent stalls.

The grid already separates the two cases. A column that was traced and found
empty is [`CellState::Miss`] — *measured ground that is not there* (a pit or a
ledge) — whereas a never-sampled column is only `Unknown`. So the Walking→Airborne
arm now also requires [`ledge_ahead`](walker_control/src/control/machine.rs:294):
a `Miss` within `LEDGE_LOOKAHEAD = 60 px` ahead, or a measured drop of more than
`ControlConfig::airborne_min_drop` (default **20 px**, five times the fbm map's
largest step and far below a 40 px riser).

| map | airborne ticks | handoffs | DS % | result |
|---|---|---|---|---|
| fbm, before | 177 | 23 | 39 % | bumps treated as falls |
| fbm, parked only | 17 | 9 | 4 % | 9 remain |
| fbm, **strict rule** | **0** | **0** | **4 %** | bumps stay in the gait |
| stairs, parked only | 75 | 6 | 8 % | 3 entries past x=850 |
| stairs, **strict rule** | 70 | 3 | 9 % | **1** entry, at the cliff (x=866) |

The staircase's 40 px risers are climbed without ever entering the fall, and the
280 px cliff at `x=910` still hands over correctly. The two spurious
post-landing entries on the floor (`x=948`, `x=1060`) are gone.

`flutter` note: the fbm walk now never enters `Airborne`, so nothing is scheduled
across an interruption there. The stairs still hand over exactly three times, all
at the cliff, and each handover re-seeds the gait on the new ground (§5).

## Known remaining rough edge

`backsteps` reads 13 (vs 7) but these are small: the swing still travels 30–60 px
in the first ~8 ticks of a swing while the hip has already moved, so the
world-x sweep can appear to lag by a pixel under a re-chosen plan near touchdown.
No riser is crossed in a single tick except once. This is a smoothness nicety, not
the kicking bug.