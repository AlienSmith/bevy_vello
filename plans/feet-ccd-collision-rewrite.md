# Feet CCD rewrite: keep detection, separate collision-resolve release

Status: **plan, not implemented** · Baseline commit `66c8361` · Branch `gstar`
Supersedes the engine-fallback idea in `plans/joint-guard-contact-only-plan.md`
(committed snapshot, do not implement).

## 0. Target model

Two separate concerns, never mixed:

- **Guard = CCD detection (always on).** `contact_guarded` marks a joint (the feet `PLLL`,
  `PRLL`) as using line-trace CCD for collision detection. Every tick it emits traces,
  runs the raytrace, and resolves each result to hit geometry (collision point, outward
  normal, hit collider) or no-hit. This runs for every marked foot every tick,
  independently of any release state. A no-hit is a normal result: nothing to submit.
  Hit resolution (GPU hit -> contact point/normal) is part of detection and always runs.
- **Collision resolve submission = separate game-side decision.** When CCD detected a
  hit, the game may submit that resolved contact to the engine as a joint contact
  constraint for the solver's collision response.
  - Normal: submit the contact → engine applies the collision response.
  - Early release ("no collision at all this frame"): set a game-side release flag for
    that foot (e.g. explosion/launch must let the character fly away this frame; we do not
    wait for the solver to eject the feet out of the collider). **CCD detection still
    runs**; only the submission of the collision resolve is skipped for that tick. The
    engine has no constraint for that foot, so it takes no collision response that frame.
    Normal submission resumes next tick.
- Both states are game-side. `../study_vello` needs no change: the engine already skips
  `contact_guarded` joints in `apply_collision_correction` every frame (no collider
  fallback for feet), and `armed_joint_contacts` is reset at the end of every
  `ConstraintWorld::step`, so not submitting a constraint is enough for "no collision at
  all" that frame.
- There is no persistent contact/plane state, no `armed`/`unarmed` gate, no anchor/latch,
  no "miss" state. The resolved hit is a per-tick value handed to the submission gate;
  the engine constraint exists only for the tick it is submitted.

The stance pin is not collision. Stance and placement live in the controller/actuator
(terrain anchor, hip target, strut rest/compliance); collision only supplies the reaction
when CCD finds a hit and the game submits it.

## 1. Why rewrite (current coupling)

The current guard (`src/collision/joint_guard.rs`) mixes several things:

- CCD detection (`emit_particle_guard_rays`, `run_gpu_raytrace`, `resolve_guard_hits`);
- per-frame arming state (`guard_armed`, one-shot `resolved` list, one-emission `outside`
  anchor, miss accounting) — treating "no hit this tick" as a state failure;
- release mixed into detection: `guard_disabled` suppresses trace emission and rejects
  resolved hits, instead of only suppressing the collision-resolve submission;
- stance fiction (`pressure = 3.0`, `pin_band = 8.0` weld, friction budget from fictional
  pressure) passed into the engine;
- a static asset mark (`contact_guarded`) also set on the knees `P40`/`P41`.

Consequences: contact drops when the ray chain misses; "armed" reads like a collision
mode; a foot gets no response or a mid-air weld depending on incidental ray geometry;
`guard_disabled` is a tick late and disables the wrong layer (detection instead of
submission); there is no explicit "detection on, resolve submission off" state.

## 2. Rewrite design

### 2.1 No engine change; game-side submission gate

- Leave `../study_vello` untouched. Two existing engine facts are enough:
  - `apply_collision_correction` skips a `contact_guarded` joint every frame (feet never
    use collider collision);
  - `armed_joint_contacts` is reset at the end of every `ConstraintWorld::step`, so a
    joint the game did not submit a contact for has no collision response that frame.
- Normal state: submit/queue the joint contact constraint when CCD detected a hit.
- No-collision state: do **not** submit/queue it this tick. Detection is unaffected.
- Contact-only tuning is game-side via the existing `arm_joint_contact` arguments:
  - `pressure = 0.0` — the engine's `weld` branch requires `pressure > 0`, so this kills
    the 8 px above-plane pin and the fictional pressure budget;
  - `pin_band` small (or 0) and `margin` 0 — contact only near the surface;
  - friction budget then only comes from actual normal push/penetration.
- **Ordering fix required:** today `arm_particle_guards` runs before the walker pipeline
  (`.after(arm_particle_guards)`), while the controller writes `guard_disabled` inside
  that pipeline. Move the submission step into the walker window after control/actuate
  and before `update_constraint_world` (or produce the release flag before the arm step)
  so the release flag written in tick T suppresses the submission for tick T's solve.

### 2.2 Timing of detect -> submit

The existing one-tick detect→respond handoff stays (same as collider collisions and the
line-trace pipeline):

- Tick T, after physics: CCD detection emits traces, runs the raytrace, and resolves hits
  to contact geometry. This always runs, release flag or not.
- Tick T+1, before `update_constraint_world`: the submission gate reads that resolved
  hit, checks the release flag written earlier in tick T+1, and submits the contact
  constraint only if not released. The solver applies it for tick T+1.

So "same-tick release" means: the release flag written at tick T gates the submission
gate at tick T (before T's solve), so T's collision response is suppressed. Detection at
T still runs and its hit is available to T+1's submission gate.

### 2.3 Bevy CCD (keep the line trace; separate detection from submission)

- **Keep the line-trace plumbing**: `emit -> collect -> run_gpu_raytrace -> resolve` and
  the raycast/collider query stay. The line trace is the CCD; do not replace it. Hit
  resolution (ray result -> contact point/normal) stays right after the raytrace.
- **Detection never checks the release flag.** Remove the `guard_disabled` checks from
  trace emission and hit resolution (currently they skip rays and reject hits). Emission
  and resolution run every tick for every `contact_guarded` foot.
- Keep the per-tick handoff of resolved hits to the next tick's submission gate; that is
  not persistent state. Split the old arm step into: **submission gate**:
  - Release flag off: submit the resolved contact to the engine for the tick's response.
  - Release flag on: do not submit this tick; keep the detection result (telemetry) and
    use the next tick's CCD result when submission resumes.
- Remove the rest of the state machinery around the trace:
  - No `guard_armed` gate, no persistent hold plane, no `outside` anchor treated as
    state, no miss accounting.
- Fix the queries so a resting foot still gets a trace hit: emit a short downward probe
  near the ground alongside the motion segment (still line traces), instead of relying
  on the one-emission anchor ray to keep a contact alive. The anchor can remain as an
  origin seed if useful, but its result is just another per-tick hit/no-hit.
- Use a distinct field name for the release flag (e.g. `resolve_disabled` /
  `release_collision`) so it is not confused with `contact_guarded` (CCD mark) or
  `guard_armed`.
- Marked set: feet only (`PLLL`, `PRLL`). Remove `contact_guarded` from the knees
  `P40`/`P41` unless separately justified.

### 2.4 Controller / actuator

- Keep the committed direction (`66c8361`): terrain support anchors, hip reach-feasibility
  clamp, hip-y slew.
- Own stance hold through targets: landing strut rest seeded from the measured chord,
  compliance ramp; standing handoff preserves exit stance; hip-x/root reconstruction from
  planted feet later.
- The controller never reads guard/CCD state. It only requests the collision-resolve
  release for early launch (SimpleJump near full extension, explosion impulse). Stance is
  not a collision state.

### 2.5 Telemetry / docs

- Redefine or replace the `armed` / `disabled` / `marked` semantics in
  `tools/physics-qa/CSV_USAGE.md` and `GUARD_LOG`: report CCD detection
  (`ccd_hit` / `ccd_miss`) separately from submission (`contact_submitted` /
  `resolve_released`). (`armed` should disappear as a collision concept.)

## 3. Order

1. Separate the release flag from CCD detection: detection always runs; release only
   gates submission. Move the submission step into the walker window so the release
   flag written at tick T suppresses T's resolve submission.
2. Tests: release still emits/resolves traces; no constraint submitted that tick; foot
   gets zero collision response; resubmits next tick.
3. Line-trace state cleanup: remove armed/miss/anchor-state logic, add resting probe.
4. Contact-only parameters from the game side (`pressure = 0`, small `pin_band`); verify
   no mid-air weld.
5. Remove the knee marks (`P40`/`P41`) from the asset.
6. Controller landing strut + standing handoff (whatever remains of it).
7. Pitch QA with the hop extractor, then slope/stairs.

## 4. Acceptance

- Tests: CCD hit resolves; no hit submits nothing; release flag still runs detection but
  submits no contact and the foot gets zero collision that frame; re-enable next tick;
  nothing persisted across ticks.
- Pitch scene: stance foot stays in contact while playing mocap (small blip gone); hop 1
  has no landing-strut preload; hop 2 fixed by the standing handoff.
- Early-release test: released grounded foot + launch impulse; foot leaves the same tick
  with no contact correction, while traces still emitted.

## 5. Non-goals

- No engine changes (`../study_vello` untouched).
- No collider fallback for feet; collider collision is not a feet contact option.
- No persistent contact-plane / hold / latch state in gameplay; no stance/weld logic
  inside collision.
- Do not mix the release flag with `contact_guarded` or CCD detection.
- Pin only via controller/actuator.

## 6. Files

- Bevy guard/physics: `src/collision/joint_guard.rs`,
  `src/integrations/physics/plugin.rs` (submission ordering),
  `src/integrations/physics/mod.rs` (fields/docs).
- Controller/QA: `walker_control/src/plugin.rs` (release wiring),
  `walker_control/src/control/mocap/{lower,terrain,tests}.rs`,
  `walker_qa/src/main.rs` / `tools/physics-qa/CSV_USAGE.md` (guard state docs).
- Asset: `examples/collision_detection/assets/character/v10.character.json` (feet only).
- Engine: none (`../study_vello` untouched).
