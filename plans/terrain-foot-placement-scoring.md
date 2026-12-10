# 14-pose feasibility scoring — the walk law

Status: **V1 (flat floor) implemented** in
[`walker_control/src/pose_score.rs`](../walker_control/src/pose_score.rs:1), wired
into [`WalkingCtrl::step()`](../walker_control/src/control/walk.rs:154). This
replaces the neutral-plant law. There is **one** law: it runs on every tick, on
every surface, flat ground included. No terrain gate, no fallback branch, no
`WALK_TERRAIN`.

The V1 cut implements the **reach** gate and the **velocity** prediction only, plus
the per-tick re-score. The remaining terms (`climb`, `clear`, footprint flatness,
occupancy) are specified here because the candidate/score skeleton is designed to
carry them, but they are the identity on a flat floor and are not implemented until
a map exercises them.

Supersedes the rating section of [`terrain-walk-foot-plan.md`](terrain-walk-foot-plan.md)
§8.4 and the "V2 x snapping" deferral in its §4.2. What survives from that document:
the world-aligned grid ([`walker_control/src/terrain_grid.rs`](../walker_control/src/terrain_grid.rs)),
the fixed swing clock, the one-stance-foot invariant, and the strut as the climb
mechanism (§1.2 there).

---

## 1. The rule, in one paragraph

The other foot is planted at a world x (`pin`). The swinging foot will land at some
traced column `x_p`. When it lands, **the hip must be midway between the two feet**:

```
h = (pin + x_p) / 2
```

So each candidate `x_p` implies a required hip position `h` at touchdown. The
controller already knows where the hip is going: over the remaining swing time `T`
the torso servo will drive it at some average velocity. The gap between "where the
hip will be" and "where it must be" is the **effort** of that candidate. Pick the
cheapest. Do it again next tick.

That is the whole system. Everything below is either a consequence of it, a hard
feasibility gate, or a term that keeps the cheapest candidate from being a bad one.

### 1.1 Why the midpoint rule is the right constraint

It is the stance geometry, not a heuristic: with one foot planted, a foot landing
`2·L` ahead of the pin puts the hip `L` ahead of the pin and `L` behind the new
foot, so the next stance sweeps the hip symmetrically over its support point. It
also makes the two halves identical in magnitude:

```
|x_p − h| = |h − pin| = L          (the half-stride, one scalar, no asymmetry)
```

Reach, foot speed and swing clearance are all functions of `L` and the height
difference, so the candidate set never needs a "ahead vs behind" special case.

### 1.2 Why this reproduces today's flat-ground gait

Today's law plants at `hip + ½·travelled`
([`walk.rs:254`](../walker_control/src/control/walk.rs:254)). In steady state at
speed `v`, one swing advances the hip `Δ = v·T`, so today's pin-to-pin step is
`Δ` and today's foot sits at `pin + Δ`. The midpoint rule asks for the column at
`x_p = 2·(hip + v·T/2) − pin`, and since the hip is `Δ` ahead of the pin that is
`pin + Δ` — the same plant. So the flat case is not special-cased to be equal; it
*is* equal, up to the 5 px column lattice.

---

## 2. What is scored each tick

Per tick, while `WalkPhase::Swing`, with `T = swing_ts − timer`
([`walk.rs:236`](../walker_control/src/control/walk.rs:236)):

```
pin      = pin_x[stance_leg]                  world x, fixed for the whole stance
hip      = fiction.hip.x ,  v = fiction.v_hip.x
v_cmd    = cmd.vx()                          the torso servo's target
y_pin    = grid.surface(pin)                 the stance foot's own ground
foot_now = fiction.feet[swing_leg].pos       measured, for the arc and the bump test
```

**Predicted landing hip** — what the body will do if left alone. The servo drives
`v` toward `v_cmd` with `α = kp·(v_cmd − v)`, so over the remaining `T` the
achievable displacement is

```
h_ach = hip + v·T + (v_cmd − v)·T/2
```

This is a prediction, and it is only *exact on the landing tick* (where `T = 0` and
`h_ach = hip`). That is deliberate: the aim is re-scored every frame precisely
because the prediction is not trusted, and the last frame — the one that matters —
has no prediction left in it at all.

---

## 3. Candidates

The candidate set is **the 14 traced columns** — the same positions the grid
already probes ([`TerrainGrid::probes`](../walker_control/src/terrain_grid.rs:487),
raison d'être of [`probe_stage`](../walker_control/src/walker.rs:205)). No new
geometry, no interpolation of a "ideal" x first:

```
for k in window:                       13 cells ⇒ 14 columns, spaced 5 px
    x_p = TerrainGrid::column_x(k)     world x, exact
    y_p = grid.surface(k)              None ⇒ candidate excluded (Unknown or Miss)
```

A column that is `Unknown` is excluded and the tick is logged as *waiting*; the
candidate set is never widened to "the ideal x". A column that is `Miss` is
excluded outright (nothing to stand on).

### 3.1 Sub-cell refinement (later, and only if the flat gate needs it)

5 px quantisation puts the stride on a lattice, which will show as a ±2.5 px aim
jitter. The cost is smooth in `x_p`, so the standard fix is a parabolic vertex
through `(k−1, k, k+1)` costs, clamped to `x_k ± 2.5`, with `y_p` interpolated only
when both neighbouring traces are solid and agree within `flat_eps`. Gate this
behind flat A/B evidence; do **not** build it speculatively.

---

## 4. The cost

Every term is dimensionless and every `∞` is a hard gate. Weights are named so the
sweeps can move them independently.

| term | formula | kind | why |
|---|---|---|---|
| `c_eff` | `((h_k − h_ach) / GRID_SPACING)²` | soft, weight 1 | the effort. `GRID_SPACING = 5` makes one cell of error cost `1`, so the base term is legible in telemetry |
| `c_acc` | `((2·(h_ach − h_k)/T² − a_cmd) / walk_force_accel_max)²`, capped at 1 | soft | asks whether the correction is inside the servo's saturation ([`walk_force_accel_max`](../walker_control/src/control/config.rs:235)) |
| `c_reach` | `∞` if either chord exceeds `0.96·reach` | **hard** | see §4.1 |
| `c_climb` | `∞` if `Δy = y_pin − y_p` outside `[−step_down_max, step_up_max]`; else `(Δy/step_up_max)²` | **hard** + soft | the leg cannot span more, and the strut has to lift the rest |
| `c_clear` | `∞` if the arc's worst deficit over the traversed columns exceeds `max_extra_lift`; else `(deficit/max_extra_lift)²` | **hard** + soft | see §5 |
| `c_speed` | `∞` if `1.875·|x_p − foot_now|/T > foot_speed_max`; else squared ratio | **hard** + soft | the shipped profile's peak foot speed is `1.875·L/T`; a swing that needs a 900 px/s foot is not a swing |
| `c_occ` | `∞` if the footprint is not one flat run at `y_p`, or `|x_p − pin| < foot_half_width` | **hard** | §4.3 |
| `c_dev` | `(|x_p − aim_x_prev| / GRID_SPACING)²` | soft, small weight | smoothness. Replaces the old "commit point": it makes a late target change *expensive* instead of *forbidden*, without ever freezing the score |

`score = c_eff + c_acc + c_climb + c_clear + c_speed + c_dev`, with the factors in
parentheses. `c_eff` always stands alone as the headline number in telemetry, so
"the law picked a weird foot" is separable from "the law could not reach the
obvious foot".

### 4.1 Reach — two chords, not one

`max_dx` alone ([`walk.rs:176`](../walker_control/src/control/walk.rs:176)) is the
flat-body limit and hides the vertical term. Both chords must fit:

```
step-up chord     √(L² + (hip.y − y_p)²)        swing leg at touchdown, body not yet climbed
post-climb chord  √(L² + (depth + Δy)²)          old stance leg after the body has risen
```

The first binds on `step_up_max`, the second on **step down** — dropping onto a
lower tread means the old stance leg is stretched by `depth + |Δy|` and that is
what tears the pose, not the swing. `0.96·reach` mirrors
`LIFT_REACH_SAFE_FRACTION` in
[`walker_math/src/placement.rs`](../walker_math/src/placement.rs:20) so the knee
never approaches the 2-bone IK singularity.

`L ≤ max_dx` is kept as an additional cheap early reject, not as the reach test.

### 4.2 Height: the x rule does not change, the y target does

On stairs the midpoint rule still governs **x**; `y` is a separate axis and is
**not** part of the midpoint constraint, because the hip's y is never commanded
([`ControlOut::pose.hip = fiction.hip`](../walker_control/src/control/output.rs:36),
Law 1). What changes on a step:

- the foot's target y becomes the tread's `y_p` (instead of `hip.y + depth − lift`)
  — that is the entire climbing mechanism in combination with the strut's rest
  chord ([`terrain-walk-foot-plan.md`](terrain-walk-foot-plan.md) §1.2);
- `c_climb` gates how large a step the body can be lifted over;
- `c_reach`'s post-climb chord gates the step down;
- the stance foot's y stays hip-relative (`hip.y + depth`,
  [`walk.rs:28`](../walker_control/src/control/walk.rs:28)) — it rides up as the
  hip rises, and the strut's rest length is derived from the emitted pose. No
  stance terrain term (that was §3.1 of the older plan, and it still holds).

The hip's height at landing therefore changes with the chosen tread, which is why
`h_ach` is computed from `fiction.hip` on every tick rather than from a height
latched at lift-off.

### 4.3 Occupancy and footprint

Two exclusions, both hard:

- `|x_p − pin| < foot_half_width` — don't land on top of your own planted foot.
  `foot_half_width` is the real collider half-width, measured once from the
  `PLLL`/`PRLL` collider and pinned in config; it also sets the minimum tread the
  stairs map may use.
- the interval `[x_p ± foot_half_width]` must resolve to a **single flat run** at
  `y_p` (both bounding traces solid, adjacent differences within `flat_eps`). A
  candidate on a riser, or one whose footprint straddles a tread edge, is not a
  plant — it is the documented boot-into-the-riser collision.

---

## 5. Swing trajectory and bumps

The arc already exists — the `sin²` bell at
[`walk.rs:257`](../walker_control/src/control/walk.rs:257) — and this section is
about *scoring a candidate with it*, not replacing it:

```
u(c)     = (x_c − foot_now.x) / (x_p − foot_now.x)      crossing fraction of column c
arc(c)   = foot_now.y − step_height·sin²(π·u(c))        y-down: smaller = higher
deficit  = arc(c) − (y_c − foot_clear)                  > 0 ⇒ the boot enters the bump
```

`c_clear` is the maximum deficit over every column between `foot_now` and `x_p`.
Two consequences worth stating, because they decide behaviour in practice:

- the shipped bell is at only ~15 % of its height at `u = 0.25`, so a bump one or
  two columns *ahead of the current foot* is structurally uncleanable this swing
  — the deficit is large and the candidate is `∞`, correctly. The gait must not
  pick it and must not lift into it; the feasible answer is a **shorter** candidate
  (land in front of the bump) or a **hold** (§7);
- a longer `L` traverses more columns and therefore has strictly more bump
  exposure, in addition to a higher required foot speed. So "score on swing
  distance" needs no separate term: `c_clear` and `c_speed` already both grow with
  `L`, and `c_eff` grows with the correction the body has to make.

A bump whose top is *above* the take-off surface and within the footprint region is
indistinguishable, at this resolution, from a step: `c_climb` and `c_clear` will
both fire. That is acceptable for V1; a heightfield cannot express an overhang
([`terrain_grid.rs:47`](../walker_control/src/terrain_grid.rs:47)).

---

## 6. Every frame, no commit point

There is no `commit_u`. The score is recomputed on **every** tick of the swing, and
the aim follows the current best candidate every tick. `T → 0` on the landing tick
is the only tick where the prediction is the measurement itself, and that is the
tick the plant is judged on.

On the flat floor a latch, a slew limit and a smoothness term are all unnecessary:
the chosen target is a *measured column*, so consecutive ticks differ by at most
one lattice step (5 px), and the swing arc's existing quintic ease absorbs that.
V1 therefore ships none of them. They come back only if a later term makes the aim
continuous or jumpy:

| concern | mechanism when it appears |
|---|---|
| target chatter between two adjacent flat columns | `c_dev` (smoothness weight) + `switch_margin`: the incumbent wins ties |
| a late target change large enough to spike the pose | a target slew limit (`target_slew` px/s), not a latch: the limit never rejects the score, it only bounds how fast the pose chases it |

The reason a latch would be wrong is unchanged: it silently keeps a wrong plant
for half a swing (on terrain, that is a boot in a riser).

---

## 7. No fallback, and what "no candidate" means

There is no second law. If **every** candidate is infeasible (or the needed columns
are `Unknown`), the walk does **not** place a foot:

- stay in `WalkPhase::DoubleSupport`, `pin` unchanged, `steps` unchanged. V1 does
  only this: it re-tries the score every tick and starts the swing on the first
  tick a column is feasible;
- with the terrain terms, also `v_cmd = 0` so the torso servo brakes
  ([`walk.rs:276`](../walker_control/src/control/walk.rs:276)) and publish
  `ControlOut::blocked = Some(BlockedStep { reason, rise, x })`. Neither exists in
  V1, because a flat floor always has a feasible column once the window is
  measured.

At boot this costs nothing: the first lift-off already waits `walk_crouch_ts = 0.25 s`
(`ControlConfig` default), and the window refills all 14 columns in one tick, so
the grid is complete before the first swing could fire.

The invariant to repeat in the code: **a blocked walk is a stopped walk.** The
machine owns modes and the obstacle hand-off
([`terrain-walk-foot-plan.md`](terrain-walk-foot-plan.md) §3.3); the gait only
reports.

---

## 8. Data flow

```mermaid
graph TD
  A[observer: 14 traces, hip, v_hip, depth, cmd] --> B[enumerate candidate columns]
  B --> C[for each k: h_k = pin plus x_p over 2]
  C --> D[hard gates - V1 reach - later climb, footprint, occ, clear, speed]
  D --> E{any finite}
  E -->|no| F[hold in DoubleSupport and retry next tick]
  E -->|yes| G[soft terms - V1 velocity cost - later acc, climb, clear, speed, dev]
  G --> H[argmin]
  H --> I[emit chosen column x_p as the hip-relative swing target]
  I --> J[existing sin squared lift arc and two-phase descent]
```

Everything in `B`..`H` is pure: no ECS, no rays, unit-testable against synthetic
profiles. The `Fiction` field it reads already exists
([`Fiction::terrain`](../walker_control/src/observe.rs:101)).

---

## 9. Files and knobs

| file | change |
|---|---|
| `walker_control/src/pose_score.rs` | **implemented, pure**: `ScoreInput`, `PoseScore { x, column, cost }`, `choose(&TerrainGrid, &ScoreInput) -> Option<PoseScore>`; V1 terms = reach gate + velocity prediction |
| `walker_control/src/terrain_grid.rs` | footprint queries for the terrain terms: `surface_at_column`, `flat_run_over(lo, hi, eps)`, reuse `max_ground_between` for clearance (not needed by V1) |
| `walker_control/src/control/walk.rs` | replaces `plant_dx`/`free_foot` with the scored aim; keeps the `sin²` arc; holds in `DoubleSupport` when no column is feasible |
| `walker_control/src/control/config.rs` | `step_up_max` (14), `step_down_max` (40), `flat_eps` (2), `foot_clear` (4), `max_extra_lift` (8), `foot_speed_max` (600), `foot_half_width` (measured), `target_slew` (250), `switch_margin` (weight of one cell), term weights |
| `walker_control/src/control/output.rs` | `ControlOut::blocked: Option<BlockedStep>` (default `None`) |
| `walker_control/src/telemetry.rs` | chosen `k`, `aim_x`, each cost term, best−second margin, `blocked`, hold reason |
| `walker_qa/src/main.rs` | terrain gizmo also draws the chosen plant and the arc |
| `walker_qa/src/maps/stairs.rs` | **new** map: `Stairs { x0, step_w, step_h, n }` from `spawn_slab`; `step_w ≥ 2·foot_half_width` |

---

## 10. Gates, in order

1. **Flat, no behaviour change.** `MAP=flat` at 60/120/200 px/s plus `walk_in_120`,
   `long_walk_script`, `jump_during_walk`. Accept: stride, `v_filt`, `p3y`, and
   touchdown vertical speed within noise of the current records. This is the gate
   that decides whether sub-cell refinement is needed at all.

   **V1 measured** with the canonical script
   (`tools/physics-qa/run_jump_during_walk.sh JUMP_APEX=200.0`, which is the only
   invocation that sets the horizontal drive: `WALK_FORCE_KP=200`, `SWING_TS=0.5`,
   `WALK_HIP_HEIGHT=88`):

   | | baseline (`raytrace-shared-batch-fix.md` §Verification) | V1 |
   |---|---|---|
   | scripted jump 1 | `simple_jump 4.08..5.41` | `simple_jump 4.17..5.53` |
   | scripted jump 2 | `simple_jump 8.40..9.71` | `simple_jump 8.23..9.70` |
   | mean hip speed | — | 51.8 px/s over 13.4 s |
   | foot penetration > 2 px | — | 0 % |

   The jump windows shift by at most one swing (`SWING_TS = 0.5 s`) because the
   hand-over tick is a stride-phase race, not a law difference: the ModeScript
   hands the body to `SimpleJump` on the first tick a touching foot is within ±6 px
   of the hip, and the new plant law moves that tick by a fraction of a stride. The
   plain `MAP=flat SCRIPT=walk_in_120` run (no force override, so it barely moves)
   reaches 23.3 px/s, matching the documented "no double-support dwell" figure of
   22.8 px/s.

   `cargo test -p walker_control --lib`: 177 passed, including the new
   `pose_score` suite and the rewritten `WalkingCtrl` aim tests.
2. **`MAP=platform`** (20 px rise): the body climbs; there must be **zero**
   boot-vs-riser collision events and zero `c_clear` rejections at the last tick.
3. **`MAP=ramp`**: the aim follows the slope; no stance creep.
4. **`MAP=stairs STEP_H=34`**: refusal — brakes upright, both feet planted, no boot
   inside a riser. This is the designed "stopped, not failed" outcome.
5. **`MAP=stairs STEP_W=20 STEP_H=14`**: the flight is climbed at scripted speed;
   `p3y` is a staircase; stance depth stays within a rig constant of
   `walk_hip_height` (the strut lifts, the servos do not).

---

## 11. Open questions, kept open on purpose

1. **`c_acc`'s `a_cmd`.** Using the servo's current acceleration or the saturation
   bound changes the term from "effort" to "headroom". Start with the bound (a
   feasibility flavour) and A/B it.
2. **Is `c_dev`'s weight enough to stop chatter?** If not, `switch_margin` carries
   the job; if it still flickers, the parabolic refinement (§3.1) becomes mandatory
   rather than optional.
3. **One-step lookahead.** Once a foot lands, the *next* plant is constrained by the
   new pin. A candidate that is cheap now but leaves no feasible successor is
   invisible to this score. Cheap approximate guard: `c_occ`'s footprint test plus
   a "there exists a finite candidate from the new pin" check, evaluated only for
   the current best. Full lookahead is out of V1.
4. **Footprint width on stairs.** `foot_half_width` also sets `step_w`; if the real
   collider is wide relative to 10 px treads, narrow treads become unplantable and
   the stairs map must widen. Measure before designing the flight.
5. **Stance foot y on a step.** Deliberately unchanged (§4.2). If the *rising* hip
   drags the old tread's foot up and load drops, revisit — but as a measurement,
   not as a new term.
