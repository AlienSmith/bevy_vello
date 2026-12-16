# Stride-length walking — progress

Branch `fixed-stride-length-walk`, first commit. The step is now chosen as a
**length** from the stance pin rather than as a rounding of `v · T`.

## Why

On a 40 px tread with `v = 120, T = 0.28` the time law allowed a `33.6 px` step,
so every plant was a rounding of `33.6` onto the 10 px lattice — sometimes the
next nose (`+40`), sometimes mid-tread (`+20`). That is the one-stair /
two-stair alternation, and no value of `T` fixes it: `33.6` is not a multiple
of `40`.

## The model, in one paragraph

The gait is **stride-planned in both cases**; what differs is *where the stride
length comes from*, decided from the two ends of the same problem:

- **No strict foot-placement rule** (flat, ramp, FBM) — the ground accepts a foot
  anywhere, so the stride is derived from `velocity × time`. There is nothing to
  fit, so `v · T` is already the honest answer.
- **A strict foot-placement rule** (stairs) — the ground dictates where a foot may
  go, so the stride is read off the terrain (`nose_spacing`) and the velocity is
  not consulted at all.

In **both** cases the time spent reaching the target is *not* strictly
controlled. The swing ends when the foot arrives at its plant, the clock only
paces the drive (ease rate, drive velocity) and times out an unreachable plan.
The patterns stay clean because the character is *driven* toward a well-formed
pose rather than released on a schedule.

## Result

`MAP=slope_stairs`, before → after:

| metric | before | after |
|---|---|---|
| per-plant advance | `30.7 px`, mixed `+19/+30/+40` | `[40, 40, 40, 40, …]` |
| per-leg stride | 1.50 treads (two-then-one) | 2.00 treads |
| plants on a nose (±3 px) | 7 / 16 | 12 / 14 |
| shin-inside-solid ticks | 0 | 0 |
| double support | 18.6 % | 27.3 % |

Ten consecutive plants at exactly one tread each.

## New pieces

### `scoring::StrideLength`

```rust
error = (ahead − stride) / stride      // ahead = |plant.x − pin.x|
cost  = error²
```

Reads no time — ignoring `t` is the point. A plant behind the pin is `∞`. The
error is relative, so one formula serves a 40 px tread and a 67 px flat stride.

### `terrain_grid::nose_spacing`

The tread, measured as the **median gap between consecutive `Protruding`
columns** whose heights differ by more than the step threshold. One entry per
tread (a second column of the same tread is the same nose). `None` when fewer
than two distinct noses are visible.

### `pose_score::ScoreInput::stride_len`

`Some(tread)` activates the length law; `None` keeps the time law verbatim.

## Two deliberate couplings

**Replaces, not sums.** `StrideLength` *replaces* `HipVelocityDivergence` rather
than adding to it. They ask different questions — "is the plant one tread away"
vs "is the hip where `v · T` says it will be" — so summing re-injects the time
term the length law exists to remove. `FeetReach` is orthogonal and is kept.

**Bypasses the time floor.** The `0.5 · cmd_stride` lower band is skipped when
`stride_len` is set. That band is a *time* floor (`16.8 px` at the defaults) and
it was the last thing making a mid-tread `+20` plant legal on a 40 px tread.

## Two bugs found while wiring it

**The gap guard was vetoing every stride plant.** `AIM_MAX_PRED_ERR` tests
`|aim.x − (2·(hip + v·T) − pin)| ≤ 20`, which is itself time-based. With
`stride = 80` the two differ by ~23 px, so nothing survived and the gait never
lifted a foot — six tests failed with "never observed a swing tick". The window
is now widened by the stride in that case.

**The clock is an estimate, not a deadline.** `swing_pose_reached` ends the
swing when the physical foot *reaches* its plant; the clock only times out an
unreachable plan (`SWING_OVERDRAFT_MAX = 1.6×`). `LAND_X_TOLERANCE` tightened
to `0.35` cells — at a full 10 px column the swing landed early and shortened
every stride by up to 10 px.

## Continuous ground is unchanged — measured, not assumed

| terrain | length law | per-leg step | double support |
|---|---|---|---|
| flat | inert (`None`) | 66.9 / 66.7 | 6.0 % |
| ramp | inert (`None`) | 61.6 / 64.0 | 65.8 % |
| FBM | inert (`None`) | 66.6 / 66.7 | 6.0 % |

FBM was checked explicitly: **137/137 columns classify `Neutral`** and
`nose_spacing` returns `None`, despite 22 px of relief, because no 20 px window
changes by more than 10 px.

### The reverted experiment

Forcing the length law onto *all* terrain (with `dx`, then `2·dx`, as the
fallback) regressed flat to `71.4 px`/step and stair double support to `39.5 %`,
and broke six tests. Reverted. Open ground has no discrete plant to aim at, so
`v · T` is already the honest stride there and the velocity law is what keeps
the plan tracking the body.

## Test hygiene

Two tests had lost their `#[test]` attributes earlier in the work and were
silently not running; both are re-enabled:
`the_effective_swing_time_stays_in_bounds`,
`max_ground_between_returns_the_highest_surface_in_the_span`. Dead-code and
unused-import warnings cleared.

Tests: **216** `walker_control`, **28** `walker_terrain`, **11** `walker_qa`.

## Descent: the up-then-down-up walk

`MAP=slope_stairs` is now **`up, down, up`**: the slope-matched flight, its
horizontal mirror about the crest, then a second identical ascent. The geometry
is one generic source, [`MultiFlightHeightMap`](../walker_terrain/src/stairs.rs),
which takes a leg list (`&[true, false, true]`) and walks it; each leg is a
[`StairsHeightMap`] read forwards (`up`) or reflected inside its own leg
(`down`). Because every leg has the same width and the same endpoint heights, a
leg boundary is always a plain tread edge — `every_leg_join_is_continuous` locks
that in, so the gait is never handed a phantom ledge between legs.

`UpDownStairsHeightMap` is kept as the two-leg wrapper and now **delegates** to
the generic map; `the_updown_wrapper_is_the_two_leg_multiflight` asserts the two
are the same surface, height for height and point for point, so they cannot
drift.

Measured over the whole walk (`v = 120`, tread 40, rise 15, 12 steps per leg,
`SCRIPT=plans/walk_updownup_script.json`):

| leg | per-plant dy |
|---|---|
| 1 climb | `−30` every step |
| 2 descend | `+30` every step |
| 3 climb | `−30` every step |

**Zero foot-below-surface over all 84 samples**, double support 14.7 % — better
than the two-leg hill's 15.1 %, because the third climb no longer ends the run
with the body still descending.

The `up,down` pairing was the original test shape, so this section keeps its
earlier name in the code and history; the numbers above supersede the two-leg
table below.

### The two-leg hill (previous shape)

`MAP=slope_stairs` is now a **hill**: the same slope-matched flight up, then its
horizontal mirror about the crest, so one run tests both directions.
`walker_terrain::UpDownStairsHeightMap` defines the descent as a genuine
reflection, `height(2·crest − x)`, rather than building a second flight with a
negative rise — that makes the symmetry exact by construction and puts each
descending riser on the *left* edge of its tread automatically.

Measured over the whole hill (`v = 120`, tread 40, rise 15, 12 steps each way):

| | per-plant dx | per-plant dy |
|---|---|---|
| ascent | `40, 40, 40, 40, 40, 40, 40, 40, 40, 40` | `−15` every step |
| descent | `40, 40, 40, 40, 40, 40` | `+15` every step |

**Zero shin penetration**, double support 15.1 % (better than the ascent-only
27.3 %, because the descent's swings have `dy` *helping* rather than competing).
Foot plans match the terrain to within 0.3 px on the way down and 0.4 px on the
way up.

### The white gaps on a descent (open — diagnosed, two fixes tried and rejected)

In the foot plot the swing bands (blue = right, red = left) are separated by
thin **white** gaps. White means neither gait flag is set, which should only
happen mid-air. It does happen mid-air, but not for the reason it looks like:

| leg | ticks | `grounded == 0` | foot vertical speed at handover |
|---|---|---|---|
| climb 1 | 666 | 0.8 % | 21 px/s |
| **descend** | 387 | **16.0 %** | **163 px/s** |
| climb 3 | 394 | 0.5 % | 2 px/s |

There is **no flight** — `gait_l` and `gait_r` are never both `1`. The physics
loses contact *during stance* on the descent, one to five ticks at a time, and
the plot's `grounded`-derived white shows through. Going down, the swing is
handed over while the foot is still falling at a median 163 px/s, so it lands
onto the tread moving and the solver needs a few ticks to settle it.

**Two fixes tried, both rejected — do not retry blind:**

1. **Horizontal arrival gate** (`|v_x − v_body.x|` small). Inverted: a foot that
   has genuinely landed is stationary in the *world* while the body keeps moving,
   so the quantity is ≈`v_cmd` at a GOOD landing. It would hold every correct
   swing open to the safety valve; the existing
   `the_swing_ends_when_the_pose_is_reached_not_when_the_clock_expires` test
   fails on exactly that fixture.

2. **Vertical arrival gate** (`|v_y| ≤ 40`). Measured *worse*:
   `grounded == 0` went **4.8 % → 17.6 %** (descent 16.0 % → 38.7 %) and the
   plant cadence broke (`80, 80, 80 …` → `79.9, 78.5, 62.0, 129.7 …`). The foot
   rarely crosses the position box already slowed to 40 px/s — the arc is bent up
   by the lift bell then eased down, and the particle lags that — so nearly every
   swing ran to the `1.6×` safety valve, leaving the body unsupported longer.

The lever that is *left* is the settle itself: a descent lands with `|v_y| ≈ 163`
because the vertical ease now rides the clock (`VERT_LEAD` is off going down, see
the section below). Leading the descent's vertical ease *slightly* — enough to
reach the tread early and flatten the last third, but not so far that it cancels
the lift bell — would reduce the landing speed without touching the gate. That is
untested.

### The little circle at touchdown (open — diagnosed, not fixed)

The rendered foot path draws a small loop where it lands, most obvious going
down. It is real, it is in the telemetry, and it is **not** a planning error:
the plant is right and the foot gets there.

**What the loop is.** The swing ends on the pose gate, while the physical foot
is still moving forward at 190–220 px/s. The stance command is then pinned at
`plan_x` — *behind* the foot. Because the gesture is over, the foot is no longer
driven forward, but its momentum carries it anyway; the stance servo then drags
it back to the pin. One handover, printed tick by tick:

```
  t      gait_l cmd_x    foot_x   vx     plan_x
 4.622  1      659.4     654.2   256.1   659.4
 4.633  0      660.0     656.9   219.1   660.0   <- swing cut here
 4.644  0      660.0     665.8   495.9   660.0   <- +8.9 px in ONE tick
 4.667  0      660.0     667.9    45.3   660.0
 4.678  0      660.0     667.4     2.3   660.0   <- dragged back
 4.700  0      660.0     666.5    24.9   660.0
```

Forward, overshoot, back. Mean pull-back after the peak: **1.0 px (left) and
1.3 px (right)** on the hill, against **0.1–0.4 px** on flat.

**Why the descent is worse.** The overshoot itself is universal and harmless —
fbm overshoots its plan by +7.0 px and stairs by +6.0. What differs is the
*pull-back*: flat barely has one, terrain does, and the hill has the most. On a
descent the foot is still descending at handover (`dy` is ~+27 px over the
swing), so the leg's momentum has a downward component to convert as well.

**Why the swing is cut early.** The pose gate is
`|foot.x − aim.x| ≤ 3.5 && |foot.y − aim.y| ≤ 8.0` ([`LAND_X_TOLERANCE`],
[`LAND_Y_TOLERANCE`]). Only **one** plant in the whole run was ended by the
`1.6×` safety valve (t=7.84); every other swing ended **inside** those
tolerances. So the gate fires as soon as the foot is merely *close* — with the
foot still carrying full speed. It has no notion of whether the foot is still
moving.

**The fix to try (not implemented).** Make the pose gate require arrival, not
proximity: also require the foot's **speed relative to the body** to be small,
e.g. `|v_foot − v_body| < ~0.3·v_cmd`. That quantity separates the cases:

| map | median `\|v_foot − v_body\|` at handover | pull-back |
|---|---|---|
| fbm | 26.4 | 0.1–0.4 px |
| hill | 102.5 | 1.0–1.3 px |
| stairs | 33.9 (p90 335.8) | 1.6–1.8 px |

Flat is already quiet by that measure, so the gate would leave it alone and
catch the terrain handovers. Absolute foot speed is the wrong signal — flat
carries ~144 px/s at handover too, so gating on `|v_foot|` would disturb the
validated flat gait.

The blocker is the safety valve: a speed gate means a foot that *cannot* settle
would run until the `1.6×` timeout on every step instead of most steps, so the
valve's margin probably needs to grow alongside it. That is why this is left as
a documented diagnosis rather than a change: the flat gait is the baseline every
other measurement here is compared against.

### The swing arc on a descent (found after the first hill run)

The stride law got the descent's *plants* right, but the live foot lost its arc:
it dragged along or **below** its own chord. This is a shaping bug, not a
planning one, and it is invisible in the plant table above.

`VERT_LEAD = 0.6` completes the swing's vertical ease at 60 % of the swing. That
is an **upward** device: on a climb, the foot must be on the upper tread *before*
its x reaches the riser face, or the ground clamp has to lift it a whole riser in
one tick (the "kick"). On a descent the landing is *lower*, so finishing the
height early pulls the foot **down** toward the lower tread while the lift bell
pulls it **up**. The two cancel and the arc goes flat.

Measured deviation from each swing's own chord (`+` = above the chord), one
representative swing each way:

| `u` | ascent cmd | ascent live | descent cmd | descent live |
|---|---|---|---|---|
| 0.37 | +23.0 | +12.5 | **+0.1** | **−3.4** |
| 0.50 | +21.7 | +16.1 | +4.8 | −2.9 |
| 0.63 | +14.6 | +15.0 | +8.6 | −0.4 |
| 0.79 | +5.7 | +9.1 | **−1.4** | +1.1 |

The descent commanded only 8.6 px of bulge against the ascent's 23.6 px, and the
live foot sagged 3.4 px *below* a straight line — a drag, not a step.

**Fix.** The lead is now gated on the direction of travel
([`vertical_ease_u()`](../walker_control/src/control/walk.rs)): it applies only
when the landing is more than `CLIMB_EPS = 1 px` above the lift-off foot. There
is no riser face to clear on the way down.

After the fix, with **every plant unchanged** (dx `80`, dy `−30` up / `+30`
down, shin penetration `0.0`):

| | ascent cmd | ascent live | descent cmd | descent live |
|---|---|---|---|---|
| peak bulge | +23.6 (same) | +16.1 (same) | **+8.6 → +19.8** | **+1.1 → +10.2** |
| below-chord dip | none | none | **−3.4 → none** | |

The ascent is bit-identical; the descent recovers an arc of the same shape as
the climb. Flat is untouched (the gate is inert when `start_y == y_p`), and the
fbm and stairs runs were re-measured against a stashed baseline: fbm
`v = 110.1, DS 5.8 %`, stairs `DS 42.3 % → 40.3 %` (pre-existing, not caused
here).

### The one artefact: a single stride across the crest

The dx sequence contains one `8` then one `112`:

```
... 40, 40, 40, 40, 40, 40, 40, 40, 40, 40, [8], [112], 40, 40, ...
                        ascent                    crest        descent
```

`8` is the short step onto the crest tread; `112` is the step OFF it. That 112
is not a lunge — it is `8 + 64 + 40`: the foot plans at the crest, the body
travels ~64 px while both feet are in double support, and the next plant is one
tread beyond. It happens once per hill, at the single place where the profile
changes direction and there is no nose within one tread of the pin.

It is the same "no nose within a tread" case as the approach and exit of a
flight, and the same fix applies (a penalty rather than `∞` for mid-tread when
no nose is reachable).

## Open

- Every stair plant sits at `tread + 0.25` — a constant `+10 px` phase offset.
  The stride length is exact, so this is only where the cycle starts and it does
  not accumulate. Fixing it means re-anchoring the first pin onto the nose
  instead of inheriting it from `seed`. Harmless to shin clearance.
- The hip descends ~20 px over the flight (`202 → 222`) while the plants climb
  correctly (`297 → 143`). That is the height law, not the landing law.
