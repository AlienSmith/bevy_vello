//! Joint-particle collision guards: raycast-predicted contact planes armed as
//! engine-side halfspace guards on flagged skeleton particles.
//!
//! Two systems, mirroring the collider-against-collider flow exactly
//! (detect late in tick N, respond early in tick N+1):
//!
//! - [`emit_particle_guard_rays`] (FixedUpdate, before `collect_raytrace_commands`):
//!   for every skeleton particle flagged `contact_mass_max > 1.0`, cast a ray along
//!   the particle's implied motion through the existing GPU raytrace pipeline. The
//!   particle's own entity is the command's `source_entity`, so results attribute
//!   back per particle with no extra tagging.
//! - [`arm_particle_guards`] (FixedUpdate, before `update_constraint_world`): read
//!   the raytrace batch, resolve the hit plane (point + outward normal — CPU-side
//!   cubic projection, since the GPU result carries no normal), and arm the engine
//!   `add_joint_particle_collision_constraint` guard for that frame.
//!
//! A latched foot re-traces straight down every frame (`emit_particle_guard_rays`
//! branches): the hit only has to confirm the surface is still within
//! [`KEEP_ALIVE_BAND`] of the latch (same point, same standoff) — never re-derives
//! the plane, which is what degenerates at rest and inside the slab. Miss or
//! out-of-band disarms the latch for that tick and the contact path re-acquires.
//!
//! The guard supersedes the contact-report-driven foot halfspace for a guarded
//! joint (engine-side skip), and a ray miss leaves no guard armed, so the old
//! contact-driven path stands in as fallback. Everything is gated behind
//! `JOINT_GUARD=1` — default off, existing behavior bit-identical.

use bevy::prelude::*;
use vello::kurbo::{
    Affine, BezPath, CubicBez, PathEl, Point, QuadBez,
};

use crate::collision::{RayTraceBatch, VelloRayTraceCommand, VELLO_COLLISION_WORLD_RATIO};
use crate::integrations::physics::{
    VelloCharacterPhysicsRoot, VelloConstraintWorld, VelloParticle,
};
use crate::VelloCollider;

/// Back-off along the ray before starting the cast, so a particle resting ON a
/// surface does not begin the ray degenerate-on-the-curve (epsilon hits at t=0).
const ORIGIN_BACKOFF: f32 = 0.5;
/// Extra lookahead beyond one tick of implied motion, px. Covers sub-stepping
/// overshoot and the resting-ray floor (`direction = down` when motion ~ 0).
const RAY_EXTRA: f32 = 2.0;
/// Acquisition down-sweep range, px: reach the floor from the previous position
/// even after a fast descent overshoots into the slab.
const ACQUIRE_RANGE: f32 = 20.0;
/// A crossing this shallow (|dot(normal, motion)| / |motion|) is a graze, not a
/// stance candidate: the side choice would be noise and feet must not latch to
/// surface lips they merely brush. Reject and let the contact fallback serve.
const GRAZE_MIN_COS: f32 = 0.2;
/// The armed wall sits this many px ABOVE the traced surface (`GUARD_STANDOFF`).
/// Keeps the halfspace out of the raytrace's own tie zone: a particle resting at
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
/// `FOOT_HALFSPACE_*` knobs). Default off: no rays, no arming, no behavior change.
pub fn joint_guard_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("JOINT_GUARD")
            .map(|v| v.trim() == "1")
            .unwrap_or(false)
    })
}

/// Friction pin coefficient for armed guards. High by default: the guard exists
/// precisely to make stance contact immovable (sliding is the enemy); tune down
/// with `GUARD_MU` for skid feel.
fn guard_mu() -> f32 {
    use std::sync::OnceLock;
    static MU: OnceLock<f32> = OnceLock::new();
    *MU.get_or_init(|| env_f32("GUARD_MU", 4.0))
}

/// Fiction stance load in px-equivalent push-out: keeps the friction budget
/// alive while the particle rests exactly on the plane. `GUARD_PRESSURE`.
fn guard_pressure() -> f32 {
    use std::sync::OnceLock;
    static P: OnceLock<f32> = OnceLock::new();
    *P.get_or_init(|| env_f32("GUARD_PRESSURE", 3.0))
}

/// Guard halfspace margin, px (`GUARD_MARGIN`).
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

/// Emit one predictive ray per flagged joint particle:
///
/// - **latched** foot: a keep-alive probe straight down (−latch normal). It is a
///   pass/fail check, never a re-derivation — it asks "is the surface still
///   (0..1) px from where I planted it?", not "where is the surface?". The welded
///   foot floats 0.5..8 px above the surface, so the origin has clean air (the
///   foot-origin degeneracy that sank pure per-frame tracing was the *resting-on*
///   case, which no longer occurs while a latch holds).
/// - **unlatched** foot: the acquisition ray, swept from the PREVIOUS position
///   along the implied motion (proper CCD — the foot may already be inside the
///   slab this frame, so a current-position ray would miss it). Resting particles
///   (motion ~ 0) cast straight down so a foot already in contact arms.
pub fn emit_particle_guard_rays(
    particles: Query<(Entity, &VelloParticle)>,
    roots: Query<&VelloCharacterPhysicsRoot>,
    latches: Res<JointGuardLatches>,
    mut commands: EventWriter<VelloRayTraceCommand>,
) {
    if !joint_guard_enabled() {
        return;
    }
    for (entity, vp) in particles.iter() {
        if vp.particle.contact_mass_max <= 1.0 {
            continue;
        }
        // Skip the character's own colliders on the ray (same-group rule):
        // guard particles live INSIDE their boot/leg colliders.
        let ignore_group = roots
            .get(vp.root_entity)
            .map(|r| (r.collision_group != 0).then_some(r.collision_group))
            .unwrap_or(None);
        let p = &vp.particle;
        let pos = flip(p.pos);
        let prev = flip(p.previous_pos);
        let motion = pos - prev; // bevy px/tick
        let (origin, dir, max_distance) = match latches.latches.get(&entity) {
            Some(latch) => {
                // Keep-alive: chase the planted plane along −normal from the
                // CURRENT position, far enough to reach it from wherever the foot
                // is now (below the plane included — the far-face hit still gets
                // rejected by the max-distance filter).
                let height = (pos - latch.point).dot(latch.normal);
                (pos, -latch.normal, height.abs() + KEEP_ALIVE_BAND + 1.0)
            }
            None => {
                // Acquisition: sweep straight DOWN from the PREVIOUS position (CCD).
                // A motion-direction ray is grazing-rejected for a foot landing with
                // forward speed, so only one foot ever latched (the diagnostic showed
                // latches stuck at 1). A down-sweep from prev catches the floor under
                // the foot regardless of its horizontal motion, and prev — above the
                // surface — still sees the top face even if the foot overshot into the
                // slab this frame. Generous range so a descending foot arms before it
                // reaches the floor; a high swing foot (above the range) stays unarmed.
                (prev, Vec2::NEG_Y, ACQUIRE_RANGE)
            }
        };
        commands.write(VelloRayTraceCommand {
            source_entity: entity,
            origin: origin - dir * ORIGIN_BACKOFF,
            direction: dir,
            max_distance,
            ignore_collision_group: ignore_group,
        });
    }
}

/// A latched stance plane: captured from a predictive ray at touchdown, then
/// re-armed every frame until the guarded particle lifts clear — or until the
/// keep-alive probe disconfirms the surface (the floor moved / is gone).
#[derive(Clone, Copy, Debug)]
struct LatchedPlane {
    point: Vec2, // bevy space, standoff already applied
    normal: Vec2, // bevy space, outward (up-facing)
}

/// How far above its latched plane (px, along the normal) a particle must rise
/// before the stance latch releases — beyond any stance bob, below a swing
/// apex. Release hands the particle back to fresh rays + the contact path.
/// Not on the critical path: the tangential pin self-disengages by height
/// (`pin_band`), so a live latch through the swing is harmless.
const RELEASE_ABOVE: f32 = 15.0;

/// Keep-alive acceptance window, px (`0.0..1.0` per design): each frame the
/// latched foot re-traces the surface straight down and it must land within
/// this band of the latched plane. The nominal hit sits `standoff` (0.5) below
/// the plane, i.e. dead center of the window — same point, same offset. A floor
/// that sinks beyond 1 px, or a ray that misses, does NOT disarm a pressed foot
/// (see [`PRESS_KEEP_TOL`]): the guard is always active while the foot is at or
/// below its plane, so the plane solve keeps ejecting it.
const KEEP_ALIVE_BAND: f32 = 1.0;

/// A latched foot whose signed height relative to its plane is at or below this
/// (px) counts as PRESSED — in contact, possibly driven into the floor by a
/// squat/stance — and the keep-alive failure keeps the latch armed instead of
/// releasing it. Only a foot clearly above this band with a failed ray is truly
/// airborne (floor gone) and gets released.
const PRESS_KEEP_TOL: f32 = 3.0;

/// Latches keyed by the guarded particle entity, persisting across frames.
#[derive(Resource, Default)]
pub struct JointGuardLatches {
    pub latches: std::collections::HashMap<Entity, LatchedPlane>,
}

/// Keep-alive: is the fresh hit the same surface the latch was bound to?
/// Compares the surface HEIGHT along the normal only — horizontal travel over
/// the same flat floor (a latched foot mid-swing) must not look like the floor
/// moved.
fn keep_alive_hit(latch: &LatchedPlane, result: &vello::RayTraceResult, max_distance: f32) -> bool {
    // Same far-face guard as acquisition: an inside-the-slab ray resolving the
    // slab's underside must not count as confirmation.
    let hit_len = result.t as f32 / VELLO_COLLISION_WORLD_RATIO;
    if hit_len > max_distance {
        return false;
    }
    let scaling = 1.0 / VELLO_COLLISION_WORLD_RATIO;
    let hit = Vec2::new(result.point_x * scaling, -result.point_y * scaling);
    let replanted = hit + latch.normal * guard_standoff();
    let along_normal = (replanted - latch.point).dot(latch.normal);
    along_normal.abs() <= KEEP_ALIVE_BAND
}

/// Arm the engine guards: one entry per tracked flagged particle, sourced from
/// its live latch (re-armed every frame, the engine drops it at frame end) or
/// newly captured from the previous tick's raytrace batch at touchdown.
pub fn arm_particle_guards(
    batch: Res<RayTraceBatch>,
    mut latches: ResMut<JointGuardLatches>,
    particles: Query<&VelloParticle>,
    colliders: Query<&VelloCollider>,
    mut constraint_world: ResMut<VelloConstraintWorld>,
) {
    if !joint_guard_enabled() {
        return;
    }

    // --- release pass: dropped if lift-clear, vanished, or disconfirmed --------
    let mut released: Vec<Entity> = Vec::new();
    let mut reanchored: Vec<(Entity, Vec2)> = Vec::new();
    for (&particle_entity, latch) in latches.latches.iter() {
        let Ok(vp) = particles.get(particle_entity) else {
            released.push(particle_entity);
            continue;
        };
        let pos_bevy = flip(vp.particle.pos);
        let height = (pos_bevy - latch.point).dot(latch.normal);
        if height > RELEASE_ABOVE {
            released.push(particle_entity);
        }
    }
    for e in released {
        latches.latches.remove(&e);
    }

    // --- keep-alive pass: live latches confirm / disconfirm on this tick's ray -
    for entry in &batch.entries {
        let src = entry.command.source_entity;
        let Some(latch) = latches.latches.get(&src).copied() else {
            continue; // unlatched: handled by the acquisition pass below
        };
        let keep = match entry.hit_entity {
            Some(_) => keep_alive_hit(&latch, &entry.result, entry.command.max_distance),
            None => false, // floor gone: straight down, nothing there
        };
        if keep {
            // Replant on the confirmed hit: a floor that moved within the band is
            // tracked tick by tick; a static floor replants on the same point.
            let scaling = 1.0 / VELLO_COLLISION_WORLD_RATIO;
            let hit = Vec2::new(entry.result.point_x * scaling, -entry.result.point_y * scaling);
            reanchored.push((src, hit + latch.normal * guard_standoff()));
        } else {
            // Persistence check failed. This is NOT a reason to disappear: a foot
            // PRESSED at/below its plane (the squat/stance driving it toward the
            // floor) cannot see the plane from inside the slab — exactly when the
            // guard must hold so the solve ejects it back. Only a foot genuinely
            // ABOVE the plane with the surface gone gets released (the contact
            // ends; the next motion ray re-acquires). Keeping the guard armed here
            // is what makes the latch "always active" — no handoff hole.
            let pressed = particles
                .get(src)
                .map(|vp| {
                    let pos = flip(vp.particle.pos);
                    (pos - latch.point).dot(latch.normal) <= PRESS_KEEP_TOL
                })
                .unwrap_or(false);
            if !pressed {
                latches.latches.remove(&src);
            }
            // Pressed -> keep as-is (no re-anchor): the plane keeps ejecting.
        }
    }
    for (src, point) in reanchored {
        if let Some(l) = latches.latches.get_mut(&src) {
            l.point = point;
        }
    }

    // --- touchdown pass: fresh rays arm latches for unguarded particles ------
    // Self-geometry never reaches here: guard rays carry the character's
    // `ignore_collision_group`, so a surviving hit is floor or static prop.
    for entry in &batch.entries {
        let src = entry.command.source_entity;
        let rejects = guard_log(); // capture before closure-free flow
        let reject = |reason: &str, len: f32, maxd: f32| {
            if rejects {
                eprintln!(
                    "[acq] src={:?} len={:.1}/{:.1} t={:.3} -> {reason}",
                    src, len, maxd, entry.result.t
                );
            }
        };
        if latches.latches.contains_key(&src) {
            continue; // latched stance: owned by the latch (+ keep-alive), not re-derived
        }
        let Some(hit_entity) = entry.hit_entity else {
            reject("miss", 0.0, entry.command.max_distance);
            continue; // miss: no latch
        };
        // The pipeline culls candidates by max_distance but NOT the GPU hit, so
        // an inside-the-slab ray can report its far side. Anything past the
        // commanded length is not a predictive crossing.
        let hit_len = entry.result.t as f32 / VELLO_COLLISION_WORLD_RATIO;
        if hit_len > entry.command.max_distance {
            reject("len", hit_len, entry.command.max_distance);
            continue;
        }
        let Ok(vp) = particles.get(src) else {
            reject("no-particle", hit_len, entry.command.max_distance);
            continue;
        };
        if vp.particle.contact_mass_max <= 1.0 {
            reject("unmarked", hit_len, entry.command.max_distance);
            continue;
        }
        let Ok(collider) = colliders.get(hit_entity) else {
            reject("no-collider", hit_len, entry.command.max_distance);
            continue;
        };
        // The ray's approach direction resolves which side of the hit is outside:
        // the guard must keep the particle against the side it came from.
        let motion = flip(vp.particle.pos - vp.particle.previous_pos);
        let approach = if motion.length_squared() > 1e-6 {
            motion.normalize()
        } else {
            Vec2::NEG_Y
        };
        let Some((point_bevy, normal_bevy)) =
            resolve_hit_plane(collider, &entry.result, approach)
        else {
            reject("plane-reject", hit_len, entry.command.max_distance);
            continue; // grazes, down-facing, and unmappable hits stand down
        };
        if rejects {
            eprintln!(
                "[acq] src={:?} len={:.1}/{:.1} t={:.3} idx={} -> LATCHED norm={:.3},{:.3}",
                src,
                hit_len,
                entry.command.max_distance,
                entry.result.t,
                entry.result.cubic_index,
                normal_bevy.x,
                normal_bevy.y
            );
        }
        // Latch the wall `standoff` px above the traced surface (the halfspace
        // must not coincide with the curve the raytrace resolves against).
        latches.latches.insert(
            src,
            LatchedPlane {
                point: point_bevy + normal_bevy * guard_standoff(),
                normal: normal_bevy,
            },
        );
    }

    // --- arm pass: every live latch re-arms its engine guard for this frame ---
    let mut armed = 0usize;
    for (&particle_entity, latch) in latches.latches.iter() {
        armed += 1;
        let Ok(vp) = particles.get(particle_entity) else {
            continue;
        };
        // Engine space = bevy y-flipped, ratio 1 (generate_soft_body_for_collider
        // transforms with mat4_to_affine only — no scaling on the body transform).
        let point_engine = flip(latch.point);
        let normal_engine = flip(latch.normal);
        let _ = constraint_world.add_joint_particle_collision_constraint(
            vp.root_entity,
            particle_entity,
            point_engine,
            normal_engine,
            guard_mu(),
            guard_pressure(),
            guard_margin(),
            guard_pin_band(),
        );
    }

    // GUARD_LOG=1 diagnostic: are latches held through the walk, and armed?
    {
        use std::sync::atomic::{AtomicU64, Ordering};
        static TICK: AtomicU64 = AtomicU64::new(0);
        let t = TICK.fetch_add(1, Ordering::Relaxed);
        if guard_log() && t % 30 == 0 {
            let mut floor_engine = f32::MIN;
            for vp in particles.iter().filter(|v| v.particle.contact_mass_max > 1.0) {
                floor_engine = floor_engine.max(vp.particle.pos.y);
            }
            let mut s = String::new();
            for (&e, l) in latches.latches.iter() {
                if let Ok(vp) = particles.get(e) {
                    let above = floor_engine - vp.particle.pos.y; // + above floor
                    let lat_h = (flip(vp.particle.pos) - l.point).dot(l.normal);
                    s.push_str(&format!(" [above={above:.1} lat_h={lat_h:.1}]"));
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
        let t = if k == 0 || k == 19 { t.clamp(0.0, 1.0) } else { t };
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

    fn latch() -> LatchedPlane {
        // Plane at y=100.5, i.e. the surface (standoff 0.5) at y=100, bevy space.
        LatchedPlane {
            point: Vec2::new(10.0, 100.5),
            normal: Vec2::Y,
        }
    }

    fn hit_vello_at(x: f32, y: f32) -> vello::RayTraceResult {
        result_at_bevy(Vec2::new(x, y), 0)
    }

    #[test]
    fn keep_alive_confirms_the_planted_point() {
        // Same surface point as touchdown: replanted == latch -> within band.
        let r = hit_vello_at(10.0, 100.0);
        assert!(keep_alive_hit(&latch(), &r, 10.0), "retrace of the same point confirms");
    }

    #[test]
    fn keep_alive_horizontal_travel_over_flat_floor_still_confirms() {
        // The foot walked forward over the same flat floor: height along the
        // normal is unchanged, so the latch lives on (mid-swing, low swing).
        let r = hit_vello_at(40.0, 100.0);
        assert!(keep_alive_hit(&latch(), &r, 10.0), "flat floor, same height -> confirmed");
    }

    #[test]
    fn keep_alive_disconfirms_when_the_floor_moved() {
        // Floor sank 2 px: replanted __ 2 px below the latch -> out of band,
        // disarms the guard instead of re-deriving a wrong plane.
        let r = hit_vello_at(10.0, 98.0);
        assert!(!keep_alive_hit(&latch(), &r, 10.0), "floor moved -> disconfirmed");
    }

    #[test]
    fn keep_alive_rejects_far_face_and_misses() {
        // Inside-the-slab ray resolving the slab's underside: uncullable t.
        let far = vello::RayTraceResult {
            cubic_index: 0,
            t: 100.0,
            point_x: 10.0 * VELLO_COLLISION_WORLD_RATIO,
            point_y: -(100.0 * VELLO_COLLISION_WORLD_RATIO),
        };
        assert!(
            !keep_alive_hit(&latch(), &far, 10.0),
            "far-face hit must not confirm the latch"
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
        let q = QuadBez::new(Point::new(0.0, 0.0), Point::new(5.0, 0.0), Point::new(10.0, 0.0));
        let t = quad_nearest_t(q, Point::new(7.0, 0.0));
        assert!((t - 0.7).abs() < 1e-3, "fractional position: {t}");
    }
}
