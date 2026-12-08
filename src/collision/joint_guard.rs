//! Joint-particle collision guards: raycast-predicted contact planes armed as
//! engine-side joint contact constraints on flagged skeleton particles.
//!
//! Two systems, mirroring the collider-against-collider flow exactly
//! (detect late in tick N, respond early in tick N+1):
//!
//! - [`emit_particle_guard_rays`] (FixedUpdate, before `collect_raytrace_commands`):
//!   for every skeleton particle flagged `contact_guarded`, sweep the
//!   particle's TRUE last-frame→this-frame segment straight down through the
//!   existing GPU raytrace pipeline — positions tracked by this module, because
//!   the engine's `previous_pos` is a velocity carrier (substep-reset,
//!   damping/kinematic-rewritten), not history. The particle's own entity is
//!   the command's `source_entity`, so results attribute back per particle with
//!   no extra tagging.
//! - [`arm_particle_guards`] (FixedUpdate, before `update_constraint_world`): read
//!   the raytrace batch, resolve the hit plane (point + outward normal — CPU-side
//!   cubic projection, since the GPU result carries no normal), and arm the engine
//!   `arm_joint_contact` guard for that frame.
//!
//! The hold cycle, per foot: frame N sends the ray; if its batch reports a
//! collision, frame N+1 ARMS the plane and sends NO ray (the contact found by
//! N is only now being resolved, and re-probing it could anchor on the slab's
//! underside). Frame N+2 arms the same plane again AND sends the next ray.
//! A hit from N+2 restarts the cycle (N+3 = "N+1", ray skipped), so sustained
//! contact never gaps; a miss ends it (the hold has served both its frames),
//! and free probing resumes every frame. Lift-off releases the guard this way
//! too: no hit → hold expires in two frames, no further re-arm.
//!
//! There is no keep-alive re-confirmation and no latch lifecycle: a fresh
//! collision simply re-grants [`GUARD_FRAMES`] armed frames, and the engine
//! drops every armed constraint at the end of its own frame.
//!
//! The guard supersedes the contact-report-driven soft collision for a guarded
//! joint (engine-side skip), and a ray miss leaves no guard armed, so the old
//! contact-driven path stands in as fallback. Everything is gated behind
//! `JOINT_GUARD=1` — default off, existing behavior bit-identical.

use bevy::prelude::*;
use vello::kurbo::{Affine, BezPath, CubicBez, PathEl, Point, QuadBez};

use crate::collision::{RayTraceBatch, VelloRayTraceCommand, VELLO_COLLISION_WORLD_RATIO};
use crate::integrations::physics::{
    VelloCharacterPhysicsRoot, VelloConstraintWorld, VelloParticle,
};
use crate::VelloCollider;

/// Back-off along the ray before starting the cast, so a particle resting ON a
/// surface does not begin the ray degenerate-on-the-curve (epsilon hits at t=0).
const ORIGIN_BACKOFF: f32 = 0.5;
/// Acquisition sweep margin, px: the down-ray from `previous_pos` reaches
/// exactly the tick's vertical motion down to the current position, plus this
/// slack. NO predictive lookahead — a hit is always the prev→current crossing,
/// so every acquisition resolves with the pipeline's fixed one-frame latency,
/// the same timing contract as the keep-alive pass.
const CCD_MARGIN: f32 = 1.0;
/// A crossing this shallow (|dot(normal, motion)| / |motion|) is a graze, not a
/// stance candidate: the side choice would be noise and feet must not latch to
/// surface lips they merely brush. Reject and let the contact fallback serve.
const GRAZE_MIN_COS: f32 = 0.2;
/// The armed wall sits this many px ABOVE the traced surface (`GUARD_STANDOFF`).
/// Keeps the contact plane out of the raytrace's own tie zone: a particle resting at
/// the wall is never exactly on the curve, so hit/miss and the t≈0 boundary stay
/// unambiguous. The rig hides the float; the contact fallback absorbs real press.
const DEFAULT_STANDOFF: f32 = 0.5;
/// A stance plane must face up at least this much (`normal.y >=` this, bevy
/// space): ~0.5 ≈ 60° max slope. Rejects ceilings, walls, and underside hits —
/// including a foot ray escaping upward through its own leg geometry.
const MIN_UP_FACING: f32 = 0.5;

fn env_f32(key: &str, default: f32) -> f32 {
    std::env::var(key)
        .ok()
        .and_then(|v| v.trim().parse::<f32>().ok())
        .unwrap_or(default)
}

/// `JOINT_GUARD=1` arms the whole feature (read once, like the engine's
/// `DEFAULT_NORMAL_INV_MASS_SCALE`). Default off: no rays, no arming, no
/// behavior change.
pub fn joint_guard_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("JOINT_GUARD")
            .map(|v| v.trim() == "1")
            .unwrap_or(false)
    })
}

/// Default Coulomb friction coefficient for armed guards (unbounded) when a
/// particle leaves its `contact_friction` unset (negative). High by default:
/// the guard exists precisely to make stance contact immovable (sliding is the
/// enemy) — it caps the tangent erase per substep at
/// `friction · (push + pressure)` px. The budget is load-bearing: unbounded
/// friction slingshots the boot mesh into a trampoline. A guarded particle's
/// own `contact_friction` overrides this per foot: `0.0` = frictionless,
/// `4.0` = a reasonable stance value.
fn guard_friction() -> f32 {
    use std::sync::OnceLock;
    static FR: OnceLock<f32> = OnceLock::new();
    *FR.get_or_init(|| env_f32("GUARD_FRICTION", 4.0))
}

/// Restitution of the inward normal velocity on contact, `0..=1`. 0 by default:
/// feet are CAUGHT, not bounced — the landing kinetically dies at the plane.
/// Raise `GUARD_RESTITUTION` for a rubbery hop.
fn guard_restitution() -> f32 {
    use std::sync::OnceLock;
    static RS: OnceLock<f32> = OnceLock::new();
    *RS.get_or_init(|| env_f32("GUARD_RESTITUTION", 0.0))
}

/// Fiction stance load: gates the tangential weld while the particle floats
/// near (but above) the plane, where no projection ever fires. `GUARD_PRESSURE`.
fn guard_pressure() -> f32 {
    use std::sync::OnceLock;
    static P: OnceLock<f32> = OnceLock::new();
    *P.get_or_init(|| env_f32("GUARD_PRESSURE", 3.0))
}

/// Guard contact-plane margin, px (`GUARD_MARGIN`).
fn guard_margin() -> f32 {
    use std::sync::OnceLock;
    static M: OnceLock<f32> = OnceLock::new();
    *M.get_or_init(|| env_f32("GUARD_MARGIN", 0.0))
}

/// Wall standoff above the traced surface, px (`GUARD_STANDOFF`).
fn guard_standoff() -> f32 {
    use std::sync::OnceLock;
    static S: OnceLock<f32> = OnceLock::new();
    *S.get_or_init(|| env_f32("GUARD_STANDOFF", DEFAULT_STANDOFF))
}

/// How far above the plane the tangential weld still bites, px (`GUARD_PIN_BAND`).
/// The stance foot particle floats ~5 px above the surface (its plant target,
/// with STANCE_DEPTH=0; the boot's softbody contact bears the body), so a 1 px
/// band would leave it adrift for the whole stance — the QA traces showed the
/// residual drift happening exactly there. 8.0 welds the floating foot while
/// staying under the release threshold.
fn guard_pin_band() -> f32 {
    use std::sync::OnceLock;
    static B: OnceLock<f32> = OnceLock::new();
    *B.get_or_init(|| env_f32("GUARD_PIN_BAND", 8.0))
}

/// `GUARD_LOG=1`: periodic latch diagnostics (temporary).
fn guard_log() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("GUARD_LOG")
            .map(|v| v.trim() == "1")
            .unwrap_or(false)
    })
}

/// engine physics space (y-down) <-> bevy world space (y-up): flip y. Both sides
/// use the same `glam::Vec2` (the engine and bevy agree on the type — game code
/// already passes Vec2 across this boundary for gravity and impulses).
#[inline]
fn flip(v: Vec2) -> Vec2 {
    Vec2::new(v.x, -v.y)
}

/// Emit one CCD acquisition ray per flagged joint particle: a straight-DOWN
/// sweep of the tracked previous-frame→this-frame segment, from the recorded
/// `prev` position down to the current height plus [`CCD_MARGIN`] — never past
/// the current position (no predictive branch; the guard always resolves one
/// frame late, matching the pipeline).
///
/// A particle whose hold is still live after this tick's arm pass emits
/// NOTHING. Because arm runs first in the chain and expires its second frame
/// before this system sees it, that single rule produces the whole cycle:
/// find→arm+skip→arm+emit→find→… — the ray re-enters exactly on the hold's
/// last armed frame.
pub fn emit_particle_guard_rays(
    particles: Query<(Entity, &VelloParticle)>,
    roots: Query<&VelloCharacterPhysicsRoot>,
    mut latches: ResMut<JointGuardLatches>,
    mut commands: EventWriter<VelloRayTraceCommand>,
) {
    if !joint_guard_enabled() {
        return;
    }
    for (entity, vp) in particles.iter() {
        if !vp.particle.contact_guarded {
            continue;
        }
        let pos = flip(vp.particle.pos);
        // Runtime override (a jump releasing at full extension): behave as if
        // unguarded. Drop any held latch and keep the tracking history current
        // so the next armed frame's CCD sweep starts fresh instead of spanning
        // the disabled gap.
        if vp.guard_disabled {
            latches.latches.remove(&entity);
            latches.history.insert(
                entity,
                FrameSegment {
                    prev: pos,
                    cur: pos,
                },
            );
            continue;
        }
        // Frame 1 of 2 of a hold: the collision it found is being resolved NOW.
        // (Frame 2 already expired before this system runs, so it falls through
        // and probes.)
        if latches.latches.contains_key(&entity) {
            continue;
        }
        // Skip the character's own colliders on the ray (same-group rule):
        // guard particles live INSIDE their boot/leg colliders.
        let ignore_group = roots
            .get(vp.root_entity)
            .map(|r| (r.collision_group != 0).then_some(r.collision_group))
            .unwrap_or(None);
        // TRUE frame history, ours: the position this particle had at the last
        // emit (previous frame's post-solve state). The engine's `previous_pos`
        // is a velocity carrier — reset every substep, rewritten by damping and
        // kinematic kicks — so it cannot bound a CCD sweep. Because a hold
        // suppresses emission for one frame, this `prev` is two frames old on
        // the re-probe: the sweep then covers the skipped frame too, so no
        // crossing can hide in the gap.
        let prev = latches.history.get(&entity).map_or(pos, |h| h.cur);
        latches
            .history
            .insert(entity, FrameSegment { prev, cur: pos });
        // A motion-direction ray is grazing-rejected for a foot landing with
        // forward speed, so the sweep stays vertical (horizontal motion never
        // shortens the floor's crossing distance). A foot above the floor by
        // more than its swept fall, and a rising foot, do not arm.
        let dir = Vec2::NEG_Y;
        let max_distance = (prev.y - pos.y).max(0.0) + CCD_MARGIN; // bevy y-up: fell ⇒ prev above pos
        commands.write(VelloRayTraceCommand {
            source_entity: entity,
            origin: prev - dir * ORIGIN_BACKOFF,
            direction: dir,
            max_distance,
            ignore_collision_group: ignore_group,
        });
    }
}

/// A held stance plane: a collision the batch reported, armed for a fixed
/// number of frames with no re-confirmation. A fresh detection overwrites
/// (full re-grant); when `frames` runs out the hold simply disappears.
#[derive(Clone, Copy, Debug)]
struct LatchedPlane {
    point: Vec2,  // bevy space, standoff already applied
    normal: Vec2, // bevy space, outward (up-facing)
    /// Armed frames left, INCLUDING the one about to arm. Set to
    /// [`GUARD_FRAMES`] on detection, decremented on every arming tick.
    frames: u8,
}

/// Armed frames granted per collision finding: frame 1 = arm, no ray (the
/// contact is resolving); frame 2 = arm, ray re-enters. Continuous contact
/// re-detects every 2 frames, so arming never gaps between grants.
const GUARD_FRAMES: u8 = 2;

/// One guarded particle's true per-frame position pair (bevy space), written
/// by `emit_particle_guard_rays` and consumed by `arm_particle_guards` for the
/// same ray — the segment the sweep actually covered.
#[derive(Clone, Copy, Debug)]
pub struct FrameSegment {
    pub prev: Vec2,
    pub cur: Vec2,
}

/// Held planes keyed by the guarded particle entity, persisting across frames.
#[derive(Resource, Default)]
pub struct JointGuardLatches {
    pub latches: std::collections::HashMap<Entity, LatchedPlane>,
    /// Our OWN true position history, per guarded particle. The engine's
    /// `previous_pos` is unusable as history: it is reset every SUBSTEP
    /// (`predict_positions_frame` does `previous_pos = pos`), so it holds the
    /// start of the last substep — and the solver then rewrites it as a
    /// velocity carrier (`apply_kinematic_delta`, `damp_particle_velocity`).
    /// The CCD sweep must cover the whole PREVIOUS-FRAME position → current
    /// position, so `emit` records each frame's post-solve position itself.
    pub history: std::collections::HashMap<Entity, FrameSegment>,
}

/// Arm the engine guards: one entry per tracked flagged particle, sourced from
/// its live latch (re-armed every frame, the engine drops it at frame end) or
/// newly captured from the previous tick's raytrace batch at touchdown.
pub fn arm_particle_guards(
    batch: Res<RayTraceBatch>,
    mut latches: ResMut<JointGuardLatches>,
    mut particles: Query<&mut VelloParticle>,
    colliders: Query<&VelloCollider>,
    mut constraint_world: ResMut<VelloConstraintWorld>,
) {
    // Publish the per-frame "heavy" status: clear it FIRST so a disabled guard
    // (or a missed arm) never leaves a stale `guard_armed` behind.
    for mut vp in particles.iter_mut() {
        if vp.particle.contact_guarded {
            vp.guard_armed = false;
        }
    }
    if !joint_guard_enabled() {
        return;
    }

    // Guard history only matters while the particle exists (few entities — a
    // full retain each frame is the cheap correct sweep).
    latches.history.retain(|e, _| particles.get_mut(*e).is_ok());

    // --- refresh pass: every resolved collision (re-)grants its plane --------
    // Only emitted rays appear here, and a ray is only sent on a probing or
    // last-armed frame — so a hit always means "new contact, re-anchor". A
    // live hold re-grants to the fresh plane (full [`GUARD_FRAMES`]).
    // Self-geometry never reaches here: guard rays carry the character's
    // `ignore_collision_group`, so a surviving hit is floor or static prop.
    for entry in &batch.entries {
        let src = entry.command.source_entity;
        let rejects = guard_log(); // capture before closure-free flow
        let reject = |reason: &str, len: f32, maxd: f32| {
            if rejects {
                eprintln!(
                    "[acq] src={:?} len={:.1}/{:.1} t={:.3} origin=({:.1},{:.1}) dir=({:.2},{:.2}) -> {reason}",
                    src,
                    len,
                    maxd,
                    entry.result.t,
                    entry.command.origin.x,
                    entry.command.origin.y,
                    entry.command.direction.x,
                    entry.command.direction.y,
                );
            }
        };
        let Some(hit_entity) = entry.hit_entity else {
            reject("miss", 0.0, entry.command.max_distance);
            continue; // miss: nothing to grant
        };
        // The pipeline culls candidates by max_distance but NOT the GPU hit, so
        // an inside-the-slab ray can report its far side. Anything past the
        // commanded length is not a predictive crossing.
        let hit_len = entry.result.t as f32 / VELLO_COLLISION_WORLD_RATIO;
        if hit_len > entry.command.max_distance {
            reject("len", hit_len, entry.command.max_distance);
            continue;
        }
        let Ok(vp) = particles.get_mut(src) else {
            reject("no-particle", hit_len, entry.command.max_distance);
            continue;
        };
        if !vp.particle.contact_guarded {
            reject("unmarked", hit_len, entry.command.max_distance);
            continue;
        }
        if vp.guard_disabled {
            reject("disabled", hit_len, entry.command.max_distance);
            continue;
        }
        let Ok(collider) = colliders.get(hit_entity) else {
            reject("no-collider", hit_len, entry.command.max_distance);
            continue;
        };
        // The ray's approach direction resolves which side of the hit is outside:
        // the guard must keep the particle against the side it came from. Use the
        // SAME tracked segment the ray swept (engine `previous_pos` lies — it is
        // a velocity carrier, not history); the ray's own direction is the
        // straight-down fallback while history is still empty.
        let motion = latches
            .history
            .get(&src)
            .map(|h| h.cur - h.prev)
            .unwrap_or(entry.command.direction);
        let approach = if motion.length_squared() > 1e-6 {
            motion.normalize()
        } else {
            Vec2::NEG_Y
        };
        let Some((point_bevy, normal_bevy)) = resolve_hit_plane(collider, &entry.result, approach)
        else {
            reject("plane-reject", hit_len, entry.command.max_distance);
            continue; // grazes, down-facing, and unmappable hits stand down
        };
        if rejects {
            eprintln!(
                "[acq] src={:?} len={:.1}/{:.1} t={:.3} idx={} -> HELD({}) norm={:.3},{:.3}",
                src,
                hit_len,
                entry.command.max_distance,
                entry.result.t,
                entry.result.cubic_index,
                GUARD_FRAMES,
                normal_bevy.x,
                normal_bevy.y
            );
        }
        // Hold the wall `standoff` px above the traced surface (the contact plane
        // must not coincide with the curve the raytrace resolves against).
        latches.latches.insert(
            src,
            LatchedPlane {
                point: point_bevy + normal_bevy * guard_standoff(),
                normal: normal_bevy,
                frames: GUARD_FRAMES,
            },
        );
    }

    // --- arm pass: arm every live hold for THIS frame (the engine drops it at
    // its frame end), then consume one armed frame and expire finished holds.
    // A vanished particle expires immediately. ---
    let mut armed = 0usize;
    let mut expired: Vec<Entity> = Vec::new();
    for (&particle_entity, latch) in latches.latches.iter_mut() {
        let Ok(mut vp) = particles.get_mut(particle_entity) else {
            expired.push(particle_entity);
            continue;
        };
        // Runtime override: do not arm the engine guard; drop the latch so it
        // re-acquires fresh once the override clears.
        if vp.guard_disabled {
            expired.push(particle_entity);
            continue;
        }
        armed += 1;
        // Engine space = bevy y-flipped, ratio 1 (generate_soft_body_for_collider
        // transforms with mat4_to_affine only — no scaling on the body transform).
        let point_engine = flip(latch.point);
        let normal_engine = flip(latch.normal);
        let _ = constraint_world.arm_joint_contact(
            vp.root_entity,
            particle_entity,
            point_engine,
            normal_engine,
            guard_friction(),
            guard_restitution(),
            guard_pressure(),
            guard_margin(),
            guard_pin_band(),
        );
        // The engine holds the contact tensor + friction on this foot for THIS frame.
        vp.guard_armed = true;
        latch.frames = latch.frames.saturating_sub(1);
        if latch.frames == 0 {
            expired.push(particle_entity);
        }
    }
    for e in expired {
        latches.latches.remove(&e);
    }

    // GUARD_LOG=1 diagnostic: are holds live, and armed?
    {
        use std::sync::atomic::{AtomicU64, Ordering};
        static TICK: AtomicU64 = AtomicU64::new(0);
        let t = TICK.fetch_add(1, Ordering::Relaxed);
        if guard_log() && t % 30 == 0 {
            let mut s = String::new();
            for (&e, l) in latches.latches.iter() {
                if let Ok(vp) = particles.get_mut(e) {
                    s.push_str(&format!(
                        " [frames={} plane_y={:.1} foot_y={:.1}]",
                        l.frames, l.point.y, vp.particle.pos.y
                    ));
                }
            }
            eprintln!(
                "[guard t={}] latches={} armed={} batch={}{}",
                t,
                latches.latches.len(),
                armed,
                batch.entries.len(),
                s
            );
        }
    }
}

/// Resolve (hit point, outward normal) in bevy world space from a GPU raytrace
/// result. The GPU reports `(cubic_index, t, point)` with no normal, and no side
/// information for that either — the caller supplies the approach direction and
/// we flip the curve normal against it (keep-the-particle-out semantics).
///
/// `cubic_index` counts encoded cubics: every `LineTo`/`QuadTo`/`CurveTo` path
/// element becomes one cubic in path order (`QuadBez::raise_to_cubic` mirrors
/// `kurbo`'s de Casteljau for quads; straight cubics mirror lines).
fn resolve_hit_plane(
    collider: &VelloCollider,
    result: &vello::RayTraceResult,
    approach: Vec2,
) -> Option<(Vec2, Vec2)> {
    let reject = |why: &str| {
        if guard_log() {
            eprintln!(
                "[resolve] cubic={} t={:.3} app=({:.2},{:.2}) -> {why}",
                result.cubic_index, result.t, approach.x, approach.y
            );
        }
    };
    // vello collision space -> bevy space: /RATIO, y-flip (inverse of the
    // encode in raytrace.rs).
    let scaling = 1.0 / VELLO_COLLISION_WORLD_RATIO;
    let hit = Vec2::new(result.point_x * scaling, -result.point_y * scaling);

    // Shape-local -> bevy world WITHOUT the y-flip (mat4_to_affine flips; we
    // want the same cubic in bevy space so the perpendicular is meaningful there).
    let m = collider
        .soft_body_global_transform
        .compute_matrix()
        .to_cols_array();
    let bevy_affine = Affine::new([
        m[0] as f64,
        m[1] as f64,
        m[4] as f64,
        m[5] as f64,
        m[12] as f64,
        m[13] as f64,
    ]);
    // Colliders are pure QUAD Bézier paths (our convention). The GPU's
    // `cubic_index` is UNRELIABLE — it has returned an index beyond the shape's
    // segment count for a hit whose POINT is dead-on the surface (and the same
    // floor edge reports 0 while walking). So do NOT trust it: locate the
    // segment nearest to the (correct) hit point and take the normal there.
    let hp = Point::new(hit.x as f64, hit.y as f64);
    let mut best: Option<(f64, QuadBez, f64)> = None;
    for local_q in quads_of(&collider.shape) {
        let q = QuadBez::new(
            bevy_affine * local_q.p0,
            bevy_affine * local_q.p1,
            bevy_affine * local_q.p2,
        );
        let t = quad_nearest_t(q, hp);
        let bx = q.p0.x + (2.0 * (q.p1.x - q.p0.x) + (q.p0.x - 2.0 * q.p1.x + q.p2.x) * t) * t;
        let by = q.p0.y + (2.0 * (q.p1.y - q.p0.y) + (q.p0.y - 2.0 * q.p1.y + q.p2.y) * t) * t;
        let d = (bx - hp.x).hypot(by - hp.y);
        if best.as_ref().is_none_or(|(bd, _, _)| d < *bd) {
            best = Some((d, q, t));
        }
    }
    let Some((_d, q, t)) = best else {
        reject("no-segment");
        return None;
    };

    // Tangent at the nearest parameter.
    let u = q.p1 - q.p0;
    let w = q.p2 - q.p1;
    let tx = 2.0 * (1.0 - t) * u.x + 2.0 * t * w.x;
    let ty = 2.0 * (1.0 - t) * u.y + 2.0 * t * w.y;
    let len = (tx * tx + ty * ty).sqrt();
    if len <= 1e-12 {
        reject("degenerate");
        return None; // degenerate cusp: no meaningful tangent this tick
    }
    let mut normal = Vec2::new(-(ty / len) as f32, (tx / len) as f32);
    if normal.dot(approach) > 0.0 {
        normal = -normal; // outward = opposite the approach (keep the particle out)
    }
    if normal.dot(approach).abs() < GRAZE_MIN_COS {
        reject("grazing");
        return None; // grazing crossing: side choice is noise, don't latch
    }
    if normal.y < MIN_UP_FACING {
        reject("not-up");
        return None; // ceiling/wall/underside crossing: not a stance candidate
    }
    Some((hit, normal))
}

/// Every segment of the collider path as a quad Bézier (collider convention:
/// quads; `LineTo` → degenerate quad, `CurveTo` → subdivided quads). Used to
/// locate the hit surface by nearest-distance rather than the unreliable GPU
/// `cubic_index`.
fn quads_of(path: &BezPath) -> Vec<QuadBez> {
    let mut out = Vec::new();
    let mut current = Point::ORIGIN;
    let mut start = Point::ORIGIN;
    for el in path.elements() {
        match *el {
            PathEl::MoveTo(p) => {
                current = p;
                start = p;
            }
            PathEl::LineTo(p) => {
                out.push(QuadBez::new(current, current.lerp(p, 0.5), p));
                current = p;
            }
            PathEl::QuadTo(c, p) => {
                out.push(QuadBez::new(current, c, p));
                current = p;
            }
            PathEl::CurveTo(c1, c2, p) => {
                for (_, _, quad) in CubicBez::new(current, c1, c2, p).to_quads(0.1) {
                    out.push(quad);
                }
                current = p;
            }
            PathEl::ClosePath => current = start,
        }
    }
    out
}

/// Nearest parameter `t ∈ [0,1]` of `p` on quad `q`: solve D'(t) = 0, the
/// cubic in `t` from |B(t) − p|², by refining a uniform seed grid with Newton.
/// Direct (no curve-crate nearest-point solver); exact for the on-curve hits
/// the raytrace returns.
fn quad_nearest_t(q: QuadBez, p: Point) -> f64 {
    // B(t) = P0 + 2u t + v t², u = P1−P0, v = P0 − 2P1 + P2
    let a = q.p0 - p;
    let u = q.p1 - q.p0;
    let v = q.p0.to_vec2() - q.p1.to_vec2() * 2.0 + q.p2.to_vec2();
    // D'(t)/2 = a·u + (a·v + 2u·u)t + 3(u·v)t² + (v·v)t³
    let c0 = a.x * u.x + a.y * u.y;
    let c1 = a.x * v.x + a.y * v.y + 2.0 * (u.x * u.x + u.y * u.y);
    let c2 = 3.0 * (u.x * v.x + u.y * v.y);
    let c3 = v.x * v.x + v.y * v.y;
    let f = |t: f64| ((c3 * t + c2) * t + c1) * t + c0;
    let fp = |t: f64| (3.0 * c3 * t + 2.0 * c2) * t + c1;
    let eval = |t: f64| {
        let bx = q.p0.x + (2.0 * u.x + v.x * t) * t;
        let by = q.p0.y + (2.0 * u.y + v.y * t) * t;
        let dx = bx - p.x;
        let dy = by - p.y;
        dx * dx + dy * dy
    };
    let mut best_t = 0.0f64;
    let mut best_d = f64::MAX;
    for k in 0..20 {
        let mut t = k as f64 / 19.0;
        for _ in 0..8 {
            let d = fp(t);
            if d.abs() < 1e-12 {
                break;
            }
            let nt = t - f(t) / d;
            if !nt.is_finite() {
                break;
            }
            t = nt;
        }
        // Endpoints are candidates too (the closest point can sit at a corner).
        let t = if k == 0 || k == 19 {
            t.clamp(0.0, 1.0)
        } else {
            t
        };
        if !(0.0..=1.0).contains(&t) {
            continue;
        }
        let d = eval(t);
        if d < best_d {
            best_d = d;
            best_t = t;
        }
    }
    best_t
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A ground slab in shape-local (bevy-local) space, built like the QA floor:
    /// a closed quad of straight cubics. Edge order: top (-50,0)->(50,0),
    /// right, bottom, left — cubic 0 is the top edge.
    fn flat_ground_path() -> BezPath {
        let mut p = BezPath::new();
        let corners = [
            Point::new(-50.0, 0.0),
            Point::new(50.0, 0.0),
            Point::new(50.0, 40.0),
            Point::new(-50.0, 40.0),
        ];
        p.move_to(corners[0]);
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            // Collider convention: edges are QUAD Béziers (control = midpoint).
            p.quad_to(a.lerp(b, 0.5), b);
        }
        p.close_path();
        p
    }

    fn test_collider() -> VelloCollider {
        VelloCollider::new(
            &flat_ground_path(),
            None,
            &vello::kurbo::Rect::new(-50.0, 0.0, 50.0, 40.0),
            Vec2::ZERO,
            vello::peniko::Color::WHITE.into(),
            0.0,
            false,
            None,
            None,
            None,
            0,
            Transform::IDENTITY,
            0.0,
        )
    }

    fn result_at_bevy(hit_bevy: Vec2, cubic: u32) -> vello::RayTraceResult {
        // bevy -> vello collision space: *RATIO, y-flip (the raytrace.rs encode).
        vello::RayTraceResult {
            cubic_index: cubic,
            t: 1.0,
            point_x: hit_bevy.x * VELLO_COLLISION_WORLD_RATIO,
            point_y: -(hit_bevy.y * VELLO_COLLISION_WORLD_RATIO),
        }
    }

    #[test]
    fn resolve_hit_plane_normal_points_against_descent_on_flat_ground() {
        let collider = test_collider();
        let hit_bevy = Vec2::new(10.0, 0.0); // on the top edge (cubic 0)
        let result = result_at_bevy(hit_bevy, 0);
        let (point, normal) =
            resolve_hit_plane(&collider, &result, Vec2::NEG_Y).expect("non-grazing hit");
        assert!(
            (point - hit_bevy).length() < 1e-3,
            "hit point decoded back to bevy space: {point}"
        );
        assert!(
            normal.dot(Vec2::Y) > 0.99,
            "normal points up, against the descent: {normal}"
        );
    }

    #[test]
    fn resolve_hit_plane_stands_down_on_ascending_crossings() {
        // Same flat hit, approached from below (a foot kicking up through the
        // slab, or a ray escaping upward through its own leg geometry): the
        // flipped normal would point down — not a stance plane, must reject.
        let collider = test_collider();
        let hit_bevy = Vec2::new(10.0, 0.0);
        let result = result_at_bevy(hit_bevy, 0);
        assert!(
            resolve_hit_plane(&collider, &result, Vec2::Y).is_none(),
            "ascending crossing is a ceiling-type hit, not a stance"
        );
    }

    #[test]
    fn resolve_hit_plane_rejects_grazing() {
        let collider = test_collider();
        let result = result_at_bevy(Vec2::new(10.0, 0.0), 0);
        // Motion almost horizontal over the top edge: |dot(normal, approach)| ~ 0.1.
        let approach = Vec2::new(1.0, -0.1).normalize();
        assert!(
            resolve_hit_plane(&collider, &result, approach).is_none(),
            "grazing crossing must not latch a plane"
        );
    }

    #[test]
    fn quads_of_enumerates_lines_and_quads_in_path_order() {
        let mut p = BezPath::new();
        p.move_to(Point::new(0.0, 0.0));
        p.line_to(Point::new(10.0, 0.0)); // segment 0
        p.quad_to(Point::new(15.0, 5.0), Point::new(10.0, 10.0)); // segment 1
        let segs = quads_of(&p);
        assert_eq!(segs.len(), 2, "line + quad = 2 segments");
        assert!(
            (segs[0].p2.x - 10.0).abs() < 1e-9 && segs[0].p2.y.abs() < 1e-9,
            "line -> degenerate quad lands on the end"
        );
        assert!(
            (segs[1].p2.x - 10.0).abs() < 1e-9 && (segs[1].p2.y - 10.0).abs() < 1e-9,
            "quad endpoint matches"
        );
    }

    #[test]
    fn quad_nearest_t_is_exact_for_on_curve_point() {
        // A straight quad along x: the nearest t to a point on the segment
        // equals the fractional position.
        let q = QuadBez::new(
            Point::new(0.0, 0.0),
            Point::new(5.0, 0.0),
            Point::new(10.0, 0.0),
        );
        let t = quad_nearest_t(q, Point::new(7.0, 0.0));
        assert!((t - 0.7).abs() < 1e-3, "fractional position: {t}");
    }
}
