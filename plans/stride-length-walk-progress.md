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

## Open

- Every stair plant sits at `tread + 0.25` — a constant `+10 px` phase offset.
  The stride length is exact, so this is only where the cycle starts and it does
  not accumulate. Fixing it means re-anchoring the first pin onto the nose
  instead of inheriting it from `seed`. Harmless to shin clearance.
- The hip descends ~20 px over the flight (`202 → 222`) while the plants climb
  correctly (`297 → 143`). That is the height law, not the landing law.
