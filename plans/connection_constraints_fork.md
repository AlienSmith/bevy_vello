# Anisotropic inverse mass for connection constraints (forked)

Status: **design note → implementation**. Supersedes the mass-schedule half of
[`predict_resolve_contact_phases.md`](predict_resolve_contact_phases.md).

## Goal

Replace the frame-wide contact-mass boost (`inv_mass /= contact_mass_max`) with a
**direction-dependent (anisotropic) inverse mass** applied to the connection
solvers only. The foot keeps full tangential mobility (slides) while its normal
axis is made stiff, so the leg solver moves the *hipped body* instead of dragging
a light bead through the floor.

**Hard constraint:** `SoftBody` (cloth/boot softbody) behaviour must be
**bit-identical**. Only `SoftBodyConnections` changes.

## Why a fork, not an in-place edit

`DistanceConstraint` ([`constraints.rs:12`](../study_vello/integrations/vello_physics/src/constraints.rs:12))
and `AngularConstraint` ([`constraints.rs:511`](../study_vello/integrations/vello_physics/src/constraints.rs:511))
are **shared**: `SoftBody` instantiates them via
[`constraints_container.rs:53-58`](../study_vello/integrations/vello_physics/src/constraints_container.rs:53)
and through `collision_response.rs` (skeleton builders at 917/950/984). Editing
`solve()` in place would change the softbody path.

`UprightConstraint` and `BilinearConnectionConstraint` are connection-only:
`UprightConstraint` is **out of scope** (does not touch feet; keeping it isotropic
preserves its COM-neutral pure-couple guarantee). `BilinearConnectionConstraint`
already lives in its own file and is the **follow-on** (the boot-mesh weld that
must eventually see the same tensor).

So we fork the two shared constraints into a connection-owned type and leave
`constraints.rs` untouched.

## File layout

New file: `study_vello/integrations/vello_physics/src/connection_constraints.rs`

```
pub struct ConnectionDistanceConstraint {   // mirrors DistanceConstraint fields
    pub(crate) particle1: Index,
    pub(crate) particle2: Index,
    pub(crate) rest_length: f32,
    pub(crate) compliance: f32,
}
impl Constraint for ConnectionDistanceConstraint { fn solve(...) } // tensor

pub struct ConnectionAngularConstraint {    // mirrors AngularConstraint fields
    ... same field set, same constructors (angle_basis / break_disabled / set_max_angle / set_config)
}
impl Constraint for ConnectionAngularConstraint { fn solve(...) }            // tensor
impl ConnectionAngularConstraint { fn apply_velocity_projection(...) }      // tensor too
```

Re-used (imported, **not** copied): `AngularConstraintConfig`,
`DistanceConstraintConfig`, `UprightConstraintConfig` — plain data, no behaviour,
so sharing them changes nothing and avoids churn to
[`lib.rs:129-131`](../study_vello/integrations/vello_physics/src/lib.rs:129).

Add to `lib.rs`: `pub mod connection_constraints;`.

## The tensor (on `Particle`)

Additive methods; inert unless `is_grounded`. The three transient fields are
`#[serde(skip)]` so `JsonSchema` needs no `Vec2` adapter and fixtures stay
byte-compatible:

```rust
impl Particle {
    #[inline]
    pub fn effective_inv_mass(&self, grad: Vec2) -> f32 {
        let len_sq = grad.length_squared();
        if !self.is_grounded { return self.inv_mass * len_sq; }
        let g_dot_n = grad.dot(self.floor_normal);
        let n2 = g_dot_n * g_dot_n;
        let t2 = (len_sq - n2).max(0.0);
        self.w_normal * n2 + self.inv_mass * t2
    }

    #[inline]
    pub fn apply_constraint_impulse(&mut self, impulse: Vec2) {
        if !self.is_grounded { self.pos += self.inv_mass * impulse; return; }
        let n = self.floor_normal;
        let imp_n = impulse.dot(n) * n;
        let imp_t = impulse - imp_n;
        self.pos += self.w_normal * imp_n + self.inv_mass * imp_t;
    }
}
```

`Particle` gains:

```rust
#[serde(skip)] pub is_grounded: bool,
#[serde(skip)] pub floor_normal: Vec2,   // unit, frozen per frame
#[serde(skip)] pub w_normal: f32,        // normal-axis inverse mass; 0 = pinned
```

All existing `Particle { .. }` literals end in `..Default::default()`, so **zero**
constructor breakage (verified in engine + `leg_pd.rs`). bevy_vello only
whole-copies `Particle` (spawn + per-frame sync), so it needs **no edits**. Because
`reset_joint_collision_constraints` runs before the sync, the game-side copy always
sees `is_grounded == false` — the tensor is engine-internal.

## Using it in both solvers

**Distance** (gradient = unit `dir`):
```
w1 = p1.effective_inv_mass(dir);  w2 = p2.effective_inv_mass(-dir);
Δλ = -error / (w1 + w2 + α);
impulse = Δλ·dir;
p1.apply_constraint_impulse(impulse);  p2.apply_constraint_impulse(-impulse);
```

**Angular** (gradient = the three `d_c_d_p0/p1/p2` rows): same substitution into
the existing `w_sum = Σ w·j·j`, `delta_lambda`, and the clamped shift
`w·Δλ·j`. Must keep the `free_mask` (pinned particles get `w = 0`). Recompute
`w_sum` each iteration (positions move). **Also** convert
`apply_velocity_projection` to use `effective_inv_mass(d0/d1/d2)` so the position
and velocity corrections share one metric (its `d0/d2` are the same directions as
the solve's rows, differing only by the tan-half-angle factor).

## The `transmission_graph` bridge (the only real coupling)

`transmission_graph.rs` is connection-only but hard-types both shared structs at
[`build`](../study_vello/integrations/vello_physics/src/transmission_graph.rs:101)
and the private `compute_targets`/`place_one`/`place_root_child`/`rest_length`
helpers. It only ever reads five things: `distance.particle1/particle2`,
`angular.particle1/particle2/particle3`, `angular.rest_cos/rest_sin`.

Introduce two tiny traits (in `transmission_graph.rs`) and make the graph
generic, implementing the traits for **both** the original and forked types
(this also keeps the file's own unit tests compiling unchanged):

```rust
pub trait TransmissionDistance { fn ends(&self) -> (Index, Index); }
pub trait TransmissionAngular  { fn sides(&self) -> (Index, Index, Index); fn rest(&self) -> (f32, f32); }

impl TransmissionDistance for DistanceConstraint { ... }
impl TransmissionDistance for ConnectionDistanceConstraint { ... }
impl TransmissionAngular for AngularConstraint { ... }
impl TransmissionAngular for ConnectionAngularConstraint { ... }

impl TransmissionGraph {
    pub fn build<D: TransmissionDistance, A: TransmissionAngular>(
        particles: &Arena<Particle>, distance: &Arena<D>, angular: &Arena<A>, frame: [Index; 3]) -> Self
    pub fn compute_targets<D: TransmissionDistance, A: TransmissionAngular>(...) ..
}
```

## Wiring changes (all inside connection logic)

| file | change |
|---|---|
| `connection_constraints.rs` (new) | forked `ConnectionDistanceConstraint`, `ConnectionAngularConstraint` (solve + projection) |
| `collision_response.rs` `Particle` | add 3 `#[serde(skip)]` fields + 2 tensor methods |
| `soft_body_connection.rs` | arenas → `Arena<ConnectionDistance/ConnectionAngularConstraint>`; `add_*` constructors; `get/set_*_config` bodies; `ensure_transmission_graph` call site (types infer via generics) |
| `transmission_graph.rs` | add the two traits + impls; generic `build`/`compute_targets` |
| `collision_response.rs` (`ConnectionGroup` builders 418/428) | connection arena builds forked types only |
| `lib.rs` | `pub mod connection_constraints;` |

Untouched: `constraints.rs`, `constraints_container.rs`, `soft_body.rs`, and the
`SoftBody` builder paths in `collision_response.rs`.

## Setter of the tensor

The joint guard (engine side) already owns the contact. Extend
`add_joint_collision_constraint` (or a sibling) to set, for the guarded joint:

```
p.is_grounded   = true;
p.floor_normal  = normal;
p.w_normal      = f32::MAX-ish ? keep configurable; start with a small ε, not 0
```

and clear (`is_grounded = false`) in `reset_joint_collision_constraints` alongside
the existing `inv_mass` restore. Keep `FootHalfSpaceConstraint::solve()` as the
**normal owner** (kinematic push) — `w_normal = 0` is only safe because the guard
projects normals.

## Risks / canaries

- **`w_normal = 0` hides drift**: start at a small `w_normal > 0` and tune down.
- **Roundoff**: AVX2 FMA may fuse expressions in `effective_inv_mass`; tests must
  use tolerance, not bit-equality.
- **Floor normal time-variance**: freeze `floor_normal` per frame to avoid energy
  injection on curved floors.
- Canary A: fore/aft stroke length grows (foot slides), no weld.
- Canary B: penetration at the t≈11.66 transition unchanged (guard still ejects).
- Canary C: `walk20_mix07_s90` speed tracking not regressed.
- **Bilinear weld is still scalar** after this pass — the trampoline only disappears
  once it too reads the tensor (explicit follow-on).

## Out of scope (this pass)

`UprightConstraint` (isotropic, COM-neutral), `BilinearConnectionConstraint`
(follow-on), and removing the old boost (kept until the bilinear weld migrates, so
the two paths can be A/B compared).
