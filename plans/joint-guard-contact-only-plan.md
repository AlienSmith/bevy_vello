# Joint guard: contact only, stance in the controller

> **Superseded** by [`plans/feet-ccd-collision-rewrite.md`](feet-ccd-collision-rewrite.md).
> Committed as a snapshot only; the engine-fallback idea below is dropped (feet use CCD only,
> with an explicit no-collision state for early release).

Status: **plan, not implemented** · Branch `gstar` · Area: joint guard (engine + `bevy_vello`),
mocap lower-body controller. Follows the direction discussion after the terrain first pass
(`plans/mocap-terrain-play-handover.md`).

## 0. Principle

Keep the two responsibilities separate:

- **Joint guard = collision/contact.** For marked joints it replaces the soft-boot collider
  path with raycast/CCD surface contact: one-sided non-penetration plus friction only while
  the joint is actually in contact. It does not know "stance", does not weld, and does not
  pin a foot that is above the ground.
- **Controller/actuator = placement and stance.** It decides the stance anchor, hip target,
  foot target, strut rest length and compliance, and moves the foot there. Those are
  internal forces; the ground reaction still comes from the contact layer.
- **Engine = fallback.** A marked joint with no contact plane armed this frame must use the
  ordinary soft-collision path, not lose ground collision entirely.

## 1. What is wrong now (code facts)

- The guard is doing pin logic:
  - `pressure = 3.0`, `pin_band = 8.0` in [`arm_particle_guards()`](../src/collision/joint_guard.rs:536).
  - [`JointContactConstraint::solve()`](../study_vello/integrations/vello_physics/src/connection_constraints.rs:440)
    has a `weld` branch for any `height` in `[0, 8] px` above the plane; with zero
    penetration it still latches contact and erases tangent up to `μ * (push + pressure)`
    (`4 * 3 = 12 px` per substep). That is a sticky band in the air, not Coulomb friction.
  - It latches `inv_mass_normal = inv_mass * 0.05` and the leg distance/angular solves see
    that anisotropy. Defensible while pressed on the ground; as an 8 px latch it is a pin.
- Acquisition is brittle: [`emit_particle_guard_rays()`](../src/collision/joint_guard.rs:224)
  emits `prev -> cur` and `anchor -> cur` with `max_distance = len + 1.0 px`; the plane sits
  `0.5 px` above the surface and the anchor `1.0 px` above. Hold headroom is about 1 px; any
  lift/drift breaks the ray chain, and there is no contact hold.
- [`apply_collision_correction()`](../study_vello/integrations/vello_physics/src/soft_body_connection.rs:181)
  skips every `contact_guarded` particle unconditionally, with no armed check. A guard miss
  leaves the joint with no ground response. `guard_disabled` is also invisible to the engine,
  so it does not restore ordinary collision on this branch (the `e171f6bf` armed-only
  exemption is on `origin/upright-couple`, not here).
- `v10.character.json` marks both knees (`P40`, `P41`) and both feet (`PLLL`, `PRLL`); only
  the feet are printed by `GUARD_LOG`.

## 2. Work items

### A. Engine: armed-only exemption (do first)

- In `../study_vello/.../soft_body_connection.rs` `apply_collision_correction`, skip a
  `contact_guarded` joint only while it has an `armed_joint_contacts` entry for this frame
  (port the `e171f6bf` behaviour if compatible). Otherwise apply the ordinary soft-collision
  transmission.
- This makes guard misses and `guard_disabled` fall back to normal collision and restores
  the `guard_disabled` "behave as unguarded" meaning.
- Test: unarmed guarded particle receives the collision offset; armed particle is skipped;
  `reset_joint_contacts` clears the condition each frame.

### B. Bevy guard: contact only

- Remove the fictional stance terms from the armed constraint: no `pressure` weld, no
  `pin_band` mid-air friction; friction budget from the actual normal push/contact load.
  Gate the tensor latch and friction on actual contact (penetration / small contact
  tolerance), not on an 8 px band.
- Make acquisition reliable while the joint is on the ground: per-tick contact query near
  the joint (e.g. a short downward ray / proximity query against Scenery), keep the contact
  only while within the contact band, drop it when the joint leaves. Do not add a latch that
  drags a lifting foot. The one-tick detect->respond latency can stay.
- Review the marked set: default is feet only (`PLLL`, `PRLL`), removing `contact_guarded`
  from the knees (`P40`, `P41`) unless a concrete need is demonstrated.
- Tests: contact arms only in the contact band; raises/lifts above the tolerance disarm;
  friction scales with push; no mid-air weld; guarded-but-unarmed falls back (engine test).

### C. Controller: stance as targets

- Keep the first-pass pieces already in the tree: terrain support selection, stance target =
  world anchor, hip reach-feasibility clamp, hip-y slew (`mocap/lower.rs`, `terrain.rs`).
- Landing strut: seed the landing leg's strut rest length and IK target from the measured
  `|hip - foot|` chord at contact, then ramp to the clip target; gate stiff compliance on
  measured contact instead of only the clip lifted-height threshold (hop 1 preload).
- Standing handoff: preserve the exit stance (or use a real recovery step) instead of easing
  to the hardcoded right-ahead rest (hop 2).
- Hip x/root reconstruction from planted anchors remains a later step.
- The controller's stance flag is for controller diagnostics only; collision does not read it.

### D. QA / acceptance

- `cargo test -p walker_control control::mocap`; engine tests in `../study_vello`.
- Pitch scene with the hop extractor:
  `tools/physics-qa/run_throw_scene.sh pitchtest WIN_HIDDEN=1 GUARD_LOG=1`.
  - no small blip while the clip keeps a foot in stance (foot must not lose contact while
    the controller anchor is down);
  - hop 1 below the current 15.86 px;
  - hop 2 gone after the standing-handoff fix;
  - `GUARD_LOG`: armed while stance, 0 in air; `grounded` stable; no stance-foot lift beyond
    contact tolerance.
- Then a slope/stairs map to verify honest contact on non-flat terrain.

## 3. Order

1. Engine armed-only fallback + test.
2. Guard contact-only + robust acquisition + tests.
3. Marked set to feet-only (or justify keeping knees).
4. Controller landing strut seating.
5. Controller standing handoff.
6. Pitch QA, then uneven terrain.

## 4. Non-goals / keep

- No hold/latch that welds a foot in the air; no fictional `pressure`/`pin_band` stance in
  collision.
- `contact_guarded` stays the mark for "use the raycast/CCD contact path"; `JOINT_GUARD=1`
  gate stays.
- Upper-body follower and `mocap_pin=false` fallback stay untouched.

## 5. Files

- Engine: `../study_vello/integrations/vello_physics/src/soft_body_connection.rs`,
  `connection_constraints.rs`, `collision_response.rs`.
- Guard: `src/collision/joint_guard.rs`, `src/integrations/physics/mod.rs` (field docs).
- Asset: `examples/collision_detection/assets/character/v10.character.json` (marked set).
- Controller: `walker_control/src/control/mocap/{lower,terrain,tests}.rs`.
- QA: `walker_qa/src/main.rs` / `tools/physics-qa/CSV_USAGE.md` only if telemetry wording
  needs to change.
