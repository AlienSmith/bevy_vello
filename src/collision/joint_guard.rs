//! Joint-particle collision guards: raycast-predicted contact planes armed as
//! engine-side joint contact constraints on flagged skeleton particles.
//!
//! Two systems, mirroring the collider-against-collider flow exactly
//! (detect late in tick N, respond early in tick N+1):
//!
//! - [`emit_particle_guard_rays`] (FixedUpdate, before `collect_raytrace_commands`):
//!   for every skeleton particle flagged `contact_guarded`, trace two segments
//!   ending at the particle's current post-physics position:
//!   1. the maintained previous position → current position, and
//!   2. a one-frame outside-of-collider position → current position.
//!   The outside segment gives an entry intersection for the case where the
//!   collision and the slide happen in the same frame (both endpoints end up
//!   inside the collider); the motion segment covers ordinary motion / fast-fall
//!   crossings. Positions are tracked by this module because the engine's
//!   `previous_pos` is a velocity carrier, not history.
//! - [`arm_particle_guards`] (FixedUpdate, before `update_constraint_world`): read
//!   the raytrace batch, resolve the hit plane (point + outward normal — CPU-side
//!   cubic projection, since the GPU result carries no normal), and arm the engine
//!   `arm_joint_contact` guard for that frame. A resolved hit also creates the
//!   particle's outside anchor for the next emission: the hit point offset along
//!   the outward normal (preferring the motion-ray crossing when both rays hit).
//!
//! There is no hold cycle or latch lifecycle: every frame is independent. The
//! outside anchor is consumed by the very next emission (`emit_particle_guard_rays`
//! runs later in the same fixed tick) and is cleared there; it is not carried into
//! later frames. If the particle ends up outside the collider the next `prev` is
//! already an outside origin; if it is still inside, the next frame's outside ray
//! finds a new collision point and that hit creates a fresh anchor instead.
//!
//! The guard supersedes the contact-report-driven soft collision for a guarded
//! joint (engine-side skip). Everything is gated behind `JOINT_GUARD=1` — default
//! off, existing behavior bit-identical.

use bevy::prelude::*;
use vello::kurbo::{Affine, BezPath, CubicBez, PathEl, Point, QuadBez};

use crate::collision::{
    RayTraceBatch, RayTraceKind, VelloRayTraceCommand, VELLO_COLLISION_WORLD_RATIO,
};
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
/// The armed wall sits this many px ABOVE the traced surface (`GUARD_STANDOFF`).
/// Keeps the contact plane out of the raytrace's own tie zone: a particle resting at
/// the wall is never exactly on the curve, so hit/miss and the t≈0 boundary stay
/// unambiguous. The rig hides the float; the contact fallback absorbs real press.
const DEFAULT_STANDOFF: f32 = 0.5;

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

/// Emit two segments per guarded particle, both ending at the particle's
/// current post-physics position (bevy world space):
///
/// - [`RayTraceKind::JointGuardMotion`]: the maintained previous position →
///   current position. Covers ordinary per-frame motion and fast-fall crossings.
/// - [`RayTraceKind::JointGuardOutside`]: the one-frame outside-of-collider
///   position → current position. Used only when the collision and the slide
///   happened in the same frame, so `prev → current` has both endpoints inside;
///   the segment from the outside anchor still enters through the boundary and
///   yields a plane to resolve the particle out of it.
///
/// A small [`CCD_MARGIN`] is added to both lengths so a particle resting on the
/// guard's standoff plane still reaches the surface underneath. The previous
/// position is updated every tick. The outside anchor is set by a resolved hit
/// in [`arm_particle_guards`] earlier in the same fixed tick and is consumed
/// (cleared) by this emission, so it never survives into another frame.
pub fn emit_particle_guard_rays(
    particles: Query<(Entity, &VelloParticle)>,
    roots: Query<&VelloCharacterPhysicsRoot>,
    mut guard_state: ResMut<JointGuardState>,
    mut commands: EventWriter<VelloRayTraceCommand>,
) {
    if !joint_guard_enabled() {
        return;
    }
    guard_state.entries.retain(|e, _| particles.get(*e).is_ok());
    for (entity, vp) in particles.iter() {
        if !vp.particle.contact_guarded {
            continue;
        }
        let cur = flip(vp.particle.pos);
        let entry = guard_state.entries.entry(entity).or_default();
        let prev = entry.prev.unwrap_or(cur);
        if vp.guard_disabled {
            // Runtime override: behave as unguarded, keep position history for
            // re-enable, drop the outside anchor so acquisition starts fresh.
            entry.prev = Some(cur);
            entry.outside = None;
            continue;
        }
        // Skip the character's own colliders on the ray (same-group rule):
        // guard particles live INSIDE their boot/leg colliders.
        let ignore_group = roots
            .get(vp.root_entity)
            .map(|r| (r.collision_group != 0).then_some(r.collision_group))
            .unwrap_or(None);
        let emit_segment =
            |commands: &mut EventWriter<VelloRayTraceCommand>, origin: Vec2, kind: RayTraceKind| {
                let delta = cur - origin;
                let len = delta.length();
                if len <= 1e-6 {
                    return;
                }
                commands.write(VelloRayTraceCommand {
                    source_entity: entity,
                    origin,
                    direction: delta / len,
                    max_distance: len + CCD_MARGIN,
                    ignore_collision_group: ignore_group,
                    kind,
                });
            };
        emit_segment(&mut commands, prev, RayTraceKind::JointGuardMotion);
        // One-frame anchor: set by this tick's arm pass (from the previous
        // tick's rays) and consumed here. Clearing it prevents a stale anchor
        // from surviving after the foot leaves the surface.
        if let Some(outside) = entry.outside.take() {
            emit_segment(&mut commands, outside, RayTraceKind::JointGuardOutside);
        }
        entry.prev = Some(cur);
    }
}

/// Per-guarded-particle tracking state (bevy world space, y-up).
#[derive(Clone, Copy, Debug, Default)]
pub struct GuardState {
    /// Position at the last ray emission (post-physics).
    pub prev: Option<Vec2>,
    /// One-frame outside-of-collider anchor: the last resolved collision point
    /// offset along its outward normal. Set by [`arm_particle_guards`] and
    /// consumed (cleared) by the next [`emit_particle_guard_rays`].
    pub outside: Option<Vec2>,
}

/// Tracking state keyed by guarded particle entity, persisting across frames.
#[derive(Resource, Default)]
pub struct JointGuardState {
    pub entries: std::collections::HashMap<Entity, GuardState>,
    /// Frames on which a guarded, enabled foot crossed a surface and still armed
    /// nothing — the one state in which a foot has NO ground response, since the
    /// engine exempts a guarded joint from the soft-collision transmission only
    /// while a plane is armed for it. Every miss is now survivable (the joint falls
    /// back to ordinary collision), so this count measures whether the acquisition
    /// is doing its job, not whether the character is safe.
    pub misses: u32,
    /// Last miss: why the acquisition stood down, and the depth it saw (px below the
    /// plane for `far-from-plane`, the ray length otherwise).
    pub miss_reason: Option<(&'static str, f32)>,
}

/// Arm the engine guards from the previous tick's raytrace batch. For each
/// guarded particle, use the closest resolved hit plane among its outside-ray
/// and motion-ray results, project that plane by the standoff, arm the
/// one-frame engine contact, and record a one-frame outside anchor at that
/// collision point (preferring the motion-ray crossing when both rays hit).
/// No latches or hold frames: a hit arms this frame only; a miss arms nothing.
/// The anchor is cleared by the next emission in the same fixed tick; it is
/// never carried across frames.
pub fn arm_particle_guards(
    batch: Res<RayTraceBatch>,
    mut guard_state: ResMut<JointGuardState>,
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

    #[derive(Clone, Copy)]
    struct HitPlane {
        point: Vec2,
        normal: Vec2,
    }

    // Per guarded particle: (outside-ray hit, motion-ray hit). BTreeMap keeps
    // the arm order deterministic across runs (Entity order).
    let mut chosen: std::collections::BTreeMap<Entity, (Option<HitPlane>, Option<HitPlane>)> =
        std::collections::BTreeMap::new();
    // (particle, why it stood down, depth seen) for every motion-ray crossing that
    // produced no plane. `hit_entity` empty means the ray found nothing, so the foot
    // did not cross a surface and it is not a miss; `len` means the surface sits past
    // the motion segment for the same reason.
    let mut crossed: Vec<(Entity, &'static str, f32)> = Vec::new();

    for entry in &batch.entries {
        let kind = entry.command.kind;
        if kind == RayTraceKind::Generic {
            continue;
        }
        let src = entry.command.source_entity;
        let rejects = guard_log();
        let mut reject = |reason: &'static str, len: f32, maxd: f32| {
            if kind == RayTraceKind::JointGuardMotion
                && entry.hit_entity.is_some()
                && reason != "len"
            {
                crossed.push((src, reason, len));
            }
            if rejects {
                eprintln!(
                    "[acq] src={:?} kind={:?} len={:.1}/{:.1} t={:.3} origin=({:.1},{:.1}) dir=({:.2},{:.2}) -> {reason}",
                    src,
                    kind,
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
            continue;
        };
        let hit_len = entry.result.t as f32 / VELLO_COLLISION_WORLD_RATIO;
        if hit_len > entry.command.max_distance + 1e-3 {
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
        // The ray's approach direction resolves which side of the hit is
        // outside: the guard must keep the particle on the side it came from.
        let approach = if entry.command.direction.length_squared() > 1e-6 {
            entry.command.direction
        } else {
            Vec2::NEG_Y
        };
        let Some((point_bevy, normal_bevy)) = resolve_hit_plane(collider, &entry.result, approach)
        else {
            reject("plane-reject", hit_len, entry.command.max_distance);
            continue; // back-face and unmappable hits stand down
        };
        let slot = chosen.entry(src).or_insert((None, None));
        match kind {
            RayTraceKind::JointGuardOutside => {
                slot.0 = Some(HitPlane {
                    point: point_bevy,
                    normal: normal_bevy,
                })
            }
            RayTraceKind::JointGuardMotion => {
                slot.1 = Some(HitPlane {
                    point: point_bevy,
                    normal: normal_bevy,
                })
            }
            RayTraceKind::Generic => unreachable!(),
        }
        if rejects {
            eprintln!(
                "[acq] src={:?} kind={:?} len={:.1}/{:.1} t={:.3} idx={} -> HIT pt=({:.1},{:.1}) norm={:.3},{:.3}",
                src,
                kind,
                hit_len,
                entry.command.max_distance,
                entry.result.t,
                entry.result.cubic_index,
                point_bevy.x,
                point_bevy.y,
                normal_bevy.x,
                normal_bevy.y
            );
        }
    }

    // --- arm pass: arm every particle with a resolved hit for THIS frame ---
    let mut armed = 0usize;
    for (entity, (outside_hit, motion_hit)) in chosen {
        let Ok(mut vp) = particles.get_mut(entity) else {
            continue;
        };
        if !vp.particle.contact_guarded || vp.guard_disabled {
            continue;
        }
        let cur_bevy = flip(vp.particle.pos);
        let plane_dist = |h: &HitPlane| (cur_bevy - h.point).dot(h.normal).abs();
        let hit = match (&outside_hit, &motion_hit) {
            (Some(outside), Some(motion)) => {
                if plane_dist(outside) <= plane_dist(motion) {
                    *outside
                } else {
                    *motion
                }
            }
            (Some(hit), None) | (None, Some(hit)) => *hit,
            (None, None) => continue,
        };
        let plane_point = hit.point + hit.normal * guard_standoff();
        // Reject stale/far hits (e.g. an outside anchor left behind in mid-air):
        // the guard can only act near its plane (inside or within pin_band).
        let height = (cur_bevy - plane_point).dot(hit.normal);
        if height > guard_pin_band() + CCD_MARGIN {
            // The deepest kind of miss: the foot is already past what a plane can
            // catch, so the guard stands down by design.
            crossed.push((entity, "far-from-plane", height));
            if guard_log() {
                eprintln!(
                    "[acq] src={:?} far-from-plane height={:.1} > pin_band+margin",
                    entity, height
                );
            }
            continue;
        }
        // Anchor: the resolved collision point offset one margin along the
        // outward normal. Prefer the motion-ray crossing when both rays hit —
        // that is the particle's actual path through the surface — but make
        // sure it is also a near-plane hit before trusting it. This anchor is
        // consumed by the emission later in this same fixed tick; it never
        // survives into another frame.
        let motion_usable = motion_hit.filter(|m| {
            let pp = m.point + m.normal * guard_standoff();
            (cur_bevy - pp).dot(m.normal) <= guard_pin_band() + CCD_MARGIN
        });
        let anchor = motion_usable.unwrap_or(hit);
        if guard_log() {
            eprintln!(
                "[armed] src={:?} plane=({:.1},{:.1}) foot=({:.1},{:.1}) h={:.2} n=({:.3},{:.3})",
                entity,
                plane_point.x,
                plane_point.y,
                cur_bevy.x,
                cur_bevy.y,
                height,
                hit.normal.x,
                hit.normal.y
            );
        }
        // Engine space = bevy y-flipped, ratio 1 (generate_soft_body_for_collider
        // transforms with mat4_to_affine only — no scaling on the body transform).
        let point_engine = flip(plane_point);
        let normal_engine = flip(hit.normal);
        let _ = constraint_world.arm_joint_contact(
            vp.root_entity,
            entity,
            point_engine,
            normal_engine,
            guard_friction(),
            guard_restitution(),
            guard_pressure(),
            guard_margin(),
            guard_pin_band(),
        );
        vp.guard_armed = true;
        armed += 1;
        // One-frame outside anchor for the next emission's outside→current ray.
        // The collision point (plus the standoff) is already outside the
        // surface; back off a little more so a ray from it does not start on
        // the curve. emit_particle_guard_rays consumes (clears) it.
        guard_state.entries.entry(entity).or_default().outside =
            Some(anchor.point + anchor.normal * (guard_standoff() + ORIGIN_BACKOFF));
    }

    // --- miss accounting ---
    // A foot that crossed a surface while guarded and enabled, and armed nothing.
    // `guard_disabled` is excluded: the jump release asks for ordinary collision,
    // which is what it now gets.
    for (entity, reason, depth) in crossed {
        let Ok(vp) = particles.get(entity) else {
            continue;
        };
        if !vp.particle.contact_guarded || vp.guard_disabled {
            continue;
        }
        guard_state.misses += 1;
        guard_state.miss_reason = Some((reason, depth));
        let n = guard_state.misses;
        if n <= 3 || n % 30 == 0 {
            warn!(
                "joint guard miss #{n}: {reason} at {depth:.1} px on {entity:?} \
                 (the joint falls back to soft collision this frame)"
            );
        }
    }

    // GUARD_LOG=1 diagnostic.
    if guard_log() {
        use std::sync::atomic::{AtomicU64, Ordering};
        static TICK: AtomicU64 = AtomicU64::new(0);
        let t = TICK.fetch_add(1, Ordering::Relaxed);
        if t % 30 == 0 {
            eprintln!(
                "[guard t={}] armed={} batch={} states={}",
                t,
                armed,
                batch.entries.len(),
                guard_state.entries.len()
            );
        }
    }
}

/// Resolve (hit point, outward normal) in bevy world space from a GPU raytrace
/// result.
///
/// Collider paths are ordered CCW in the y-down collider frame (enforced by
/// `path_to_ccw_quad_path` / the terrain packer). In y-down coordinates the
/// outside is the LEFT side of the traversal: for a tangent `(tx, ty)`, the
/// outward normal is `(ty, -tx)`. No approach-direction flip is needed.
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

    // Shape-local (y-down) -> bevy world (y-up): flip local y into the bevy
    // transform's basis, then translate.
    let m = collider
        .soft_body_global_transform
        .compute_matrix()
        .to_cols_array();
    let bevy_affine = Affine::new([
        m[0] as f64,
        m[1] as f64,
        -m[4] as f64,
        -m[5] as f64,
        m[12] as f64,
        m[13] as f64,
    ]);
    let coeffs = bevy_affine.as_coeffs();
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
            best = Some((d, local_q, t));
        }
    }
    let Some((_d, local_q, t)) = best else {
        reject("no-segment");
        return None;
    };

    // Local tangent at the nearest parameter (y-down path frame).
    let u = local_q.p1 - local_q.p0;
    let w = local_q.p2 - local_q.p1;
    let tx = 2.0 * (1.0 - t) * u.x + 2.0 * t * w.x;
    let ty = 2.0 * (1.0 - t) * u.y + 2.0 * t * w.y;
    let len = (tx * tx + ty * ty).sqrt();
    if len <= 1e-12 {
        reject("degenerate");
        return None; // degenerate cusp: no meaningful tangent this tick
    }
    // Y-down CCW path: outside is left of traversal, (tx, ty) -> (ty, -tx).
    let nx_local = ty / len;
    let ny_local = -tx / len;
    // Rotate the local normal into bevy world with the path affine's linear
    // part (coeffs [a, b, c, d, e, f]).
    let nx = coeffs[0] * nx_local + coeffs[2] * ny_local;
    let ny = coeffs[1] * nx_local + coeffs[3] * ny_local;
    let nlen = (nx * nx + ny * ny).sqrt();
    if nlen <= 1e-12 {
        reject("degenerate-normal");
        return None;
    }
    let normal = Vec2::new((nx / nlen) as f32, (ny / nlen) as f32);
    let facing = normal.dot(approach);
    if facing >= 0.0 {
        reject("back-face");
        return None; // ray hit the back/underside of the collider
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
    fn resolve_hit_plane_maps_y_down_local_shapes_to_bevy_world() {
        // A y-down band centered on local y=0: top at -20, bottom at +20. The
        // bevy transform translation (0, -320) puts the top face at bevy y=-300.
        let mut p = BezPath::new();
        let corners = [
            Point::new(-50.0, -20.0),
            Point::new(50.0, -20.0),
            Point::new(50.0, 20.0),
            Point::new(-50.0, 20.0),
        ];
        p.move_to(corners[0]);
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            p.quad_to(a.lerp(b, 0.5), b);
        }
        p.close_path();
        let collider = VelloCollider::new(
            &p,
            None,
            &vello::kurbo::Rect::new(-50.0, -20.0, 50.0, 20.0),
            Vec2::ZERO,
            vello::peniko::Color::WHITE.into(),
            0.0,
            false,
            None,
            None,
            None,
            0,
            Transform::from_xyz(0.0, -320.0, 0.0),
            0.0,
        );
        let hit_bevy = Vec2::new(10.0, -300.0);
        let result = result_at_bevy(hit_bevy, 0);
        let (point, normal) =
            resolve_hit_plane(&collider, &result, Vec2::NEG_Y).expect("top-face hit");
        assert!(
            (point - hit_bevy).length() < 1e-3,
            "hit point matches the bevy-space top face: {point}"
        );
        assert!(
            normal.dot(Vec2::Y) > 0.99,
            "y-down CCW top edge maps to an up-facing bevy normal: {normal}"
        );
    }

    #[test]
    fn resolve_hit_plane_stands_down_on_ascending_crossings() {
        // Same flat hit, approached from below (a foot kicking up through the
        // slab, or a ray escaping upward through its own leg geometry): the
        // path-oriented outside normal is still up, so this is a back-face hit
        // and must reject.
        let collider = test_collider();
        let hit_bevy = Vec2::new(10.0, 0.0);
        let result = result_at_bevy(hit_bevy, 0);
        assert!(
            resolve_hit_plane(&collider, &result, Vec2::Y).is_none(),
            "ascending crossing is a ceiling-type hit, not a stance"
        );
    }

    #[test]
    fn resolve_hit_plane_accepts_shallow_gliding_crossings() {
        // A stance foot dragged almost horizontally along the top edge:
        // |dot(normal, approach)| ~ 0.1. Shallow crossing is still a floor hit
        // from the outside; only back-face hits are rejected.
        let collider = test_collider();
        let result = result_at_bevy(Vec2::new(10.0, 0.0), 0);
        let approach = Vec2::new(1.0, -0.1).normalize();
        let (point, normal) = resolve_hit_plane(&collider, &result, approach)
            .expect("shallow outside-to-surface crossing must resolve");
        assert!((point - Vec2::new(10.0, 0.0)).length() < 1e-3);
        assert!(normal.dot(Vec2::Y) > 0.99, "normal stays up: {normal}");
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
