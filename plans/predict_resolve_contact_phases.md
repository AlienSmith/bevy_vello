# Predict → resolve contact phases (per-frame, mass-scheduled)

Status: **proposal**. No code changed yet.

## Symptom

The stance foot never slides and the fore/aft stroke feels welded. Once the guard
is armed the foot is a rigid post, and every frame starts that way again, so the
plant never gets to say how much it *wanted* to move.

## Why the current arrangement cannot fix itself

Two separate facts, both in [`FootHalfSpaceConstraint::solve()`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:110):

1. **The boost is frame-wide, applied at arm time** — [`add_joint_collision_constraint()`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:565)
   does `inv_mass /= contact_mass_max` and [`reset_joint_collision_constraints()`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:631)
   restores it at the end of [`ConstraintWorld::step()`](../study_vello/integrations/vello_physics/src/collision_response.rs:662).
   Every substep therefore sees a 100× foot. The leg solver moves the *body*
   around the anchor, so the only surviving motion channel is rotation about the
   foot — and that is the only thing carried into the next frame.
2. **The tangential budget is a constant-length weld, not a Coulomb ratio.**
   `budget = μ·(push + pressure)` = 4·3 = **12 px per substep**, compared with
   `|vt|`, a *per-substep* displacement (~1 px at 120 px/s, 8.3 ms substep).
   The budget always wins, so the erase is "the whole step, every substep",
   independent of load and independent of intent.

So there is no measurement of free slip anywhere in the frame, and no window in
which the foot is light enough to produce one.

## The idea

Split the frame into a **measurement block** and a **resolve block**:

| phase | foot mass | contact handling | purpose |
| --- | --- | --- | --- |
| arm | light | plane only, **no boost** | hand the plane to the solver without freezing the foot |
| predict (k substeps) | original | none applied | free motion: `d_n` (descent), `d_t` (free slip) |
| set | — | write desired foot state | one friction decision for the frame |
| resolve (m substeps) | heavy | normal projection only, `pressure = 0` | converge the hip onto the anchored foot |
| restore | light | — | next frame opens light |

The decision itself is the Coulomb law, now with a measured load instead of a
fictional one:

```
erase = clamp(μ · d_n, 0, |d_t|)          // friction only removes
foot.pos        = measured_pos - erase
foot.previous_pos = foot.pos - desired_vel * sub_dt
```

`previous_pos`, not `velocity`, is the state carrier: velocity is re-derived
every substep by [`update_particles_velocity()`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:272).

## Why blocks, not alternating loops

`P,R,P,R,…` loses on three counts:

- Friction is rate-independent. A loop re-measures after each resolve, when the
  hip has already moved and the foot already sits on the plane, so both `d_t`
  and `d_n` shrink. The effective coefficient becomes `μ · f(#loops)`.
- Avoiding that requires rewinding the arena, which discards the `previous_pos`
  warm start — and the second loop is then just a substep with extra cost.
- The normal problem wants the opposite treatment: with the foot anchored, each
  resolve substep re-projects and monotonically reduces the residual. Iteration
  belongs in the resolve block, where it costs nothing in consistency.

The split gives clean separation: **k controls measurement fidelity, m controls
correction convergence, and neither affects the other.** More fidelity means a
larger k with `d_n`/`d_t` averaged over the window, never more loops.

## Invariants

1. **Shared window.** `d_n` and `d_t` must be measured over the same interval,
   otherwise `μ` is not dimensionless. This is exactly what is broken today: the
   per-substep `vt` is matched against a constant `pressure`.
2. **The predict block is friction-free.** If it already erases tangent, the next
   frame measures post-friction motion and the law compounds toward a dead stop.
3. **The resolve block erases nothing.** `pressure = 0` (or skip the guard for the
   foot that was just set), otherwise the budget is paid twice — once measured,
   once fixed.
4. **The normal stays unilateral.** Resolve projects on descent and never pulls.

## Sizing

Keep **k + m equal to the current substep count**: the goal is to re-label the
existing substeps, not to add cost, and any change in the count retunes every
constraint through the `compliance/dt²` term.

- `k = 1..2` is enough for the load signal (it is smooth); touch-down noise is
  handled by averaging over the window.
- `m = the rest`. This is the hip-convergence knob.

## Canaries

- Fore/aft stroke length — the friction canary (does the foot slide instead of weld).
- The 17.7 px penetration spike at the t≈11.66 Walking→Standing transition — the
  resolve-convergence canary.
- Hop #2 forward delta (currently +48 px with the `guard_armed` gate) — must not regress.
- Walk-speed tracking — the global-regression canary if the substep count moves.

## Out of scope

The two-particle / two-wall jam has **no feasible configuration**; no mass schedule
changes feasibility. But separating the phases makes the conflict *observable*
(`|d_t| − μ·d_n` and the resolve residual), which is the input any yielding policy
needs. That decision still has to be written.

## Files that would change

- [`soft_body_connection.rs`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs) —
  boost applied/restored around the resolve block instead of at arm/frame end;
  measured `d_n`/`d_t` exposed per foot.
- [`collision_response.rs`](../study_vello/integrations/vello_physics/src/collision_response.rs:662) —
  substep loop becomes predict block + resolve block.
- [`joint_guard.rs`](src/collision/joint_guard.rs) — arm without boosting; carry the
  per-frame decision into the resolve block.
- [`walk.rs`](walker_control/src/control/walk.rs) — unchanged if `guard_armed` keeps
  its meaning ("resolved this frame").
