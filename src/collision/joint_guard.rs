//! Joint-particle collision guards: raycast-predicted contact planes armed as
//! engine-side joint contact constraints on flagged skeleton particles.
//!
//! Three systems, mirroring the collider-against-collider flow exactly
//! (detect late in tick N, respond early in tick N+1):
//!
//! - [`emit_particle_guard_rays`] (FixedUpdate, before `collect_raytrace_commands`):
//!   for every skeleton particle flagged `contact_guarded`, trace two segments
//!   ending at the particle's current post-physics position:
//!   1. the maintained previous position → current position, and
//!   2. an outside-of-collider anchor position → current position (see below).
//!   The outside segment gives an entry intersection for the case where the
//!   collision and the slide happen in the same frame (both endpoints end up
//!   inside the collider); the motion segment covers ordinary motion / fast-fall
//!   crossings. Positions are tracked by this module because the engine's
//!   `previous_pos` is a velocity carrier, not history.
//! - [`resolve_guard_hits`] (FixedUpdate, right after the raytrace): resolve each hit
//!   to a world plane (point + outward normal — CPU-side cubic projection, since the
//!   GPU result carries no normal) while the traced collider still exists. The next
//!   tick's apply point may respawn a ground block, so the plane is handed over as
//!   numbers, not as an entity to look up.
//! - [`arm_particle_guards`] (FixedUpdate, before `update_constraint_world`): arm the
//!   engine `arm_joint_contact` guard for that frame from the resolved planes. A
//!   resolved hit also creates the particle's one-emission outside anchor: the hit
//!   point offset along the outward normal (preferring the motion-ray crossing when
//!   both rays hit) — where the guard corrects the particle to.
//!
//! There is no hold cycle or latch lifecycle: every frame is independent, and the
//! anchor lives one emission. The second ray's origin is that anchor if there is one
//! (the previous position is then expected to be inside, the correction being a frame
//! late), else the previous position (expected outside). Only that seed is ever moved,
//! and only if it IS inside the current colliders ([`curve::port_outside`]): a static
//! collider leaves it alone, a collider that grew over it (a snow deposit) moves it to
//! the new surface. Emission and trace share a tick and a geometry, so the origin is
//! outside what the ray is traced against by construction. [`JointGuardState::ports`]
//! counts the moves: zero on static ground, so a non-zero count on a tick where
//! nothing rebuilt is a violated invariant.
//!
//! The guard supersedes the contact-report-driven soft collision for a guarded
//! joint (engine-side skip). Everything is gated behind `JOINT_GUARD=1` — default
//! off, existing behavior bit-identical.

use bevy::prelude::*;
use vello::kurbo::{Point, QuadBez};

use crate::collision::{
    curve::{bevy_affine_of, port_outside, quad_frame, quad_nearest_t, quads_of, Curve, Port},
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

/// How deep a seed may sit inside a collider and still be ported out, px
/// (`GUARD_PORT_REACH`). Defaults to the pin band: past what the guard could catch
/// anyway, and far beyond what the host lets one tick's deposit raise the surface.
fn guard_port_reach() -> f32 {
    use std::sync::OnceLock;
    static R: OnceLock<f32> = OnceLock::new();
    *R.get_or_init(|| env_f32("GUARD_PORT_REACH", guard_pin_band()))
}

/// The colliders within `radius` of `p`, as curves for the port query. The box
/// test is the broad phase's own convention (local aabb + translation, bevy
/// y-up). A non-zero `ignore_group` is skipped exactly as the rays skip it: the
/// character's own boot and leg colliders are not ground.
fn curves_near(
    colliders: &Query<&VelloCollider>,
    p: Vec2,
    radius: f32,
    trace_layers: crate::collision::LayerMask,
) -> Vec<Curve> {
    let mut out = Vec::new();
    for c in colliders.iter() {
        if trace_layers.0 & c.layer.bit() == 0 {
            continue;
        }
        let pos = c.soft_body_global_transform.translation;
        let (x0, y0) = (c.aabb.x0 as f32 + pos.x, c.aabb.y0 as f32 + pos.y);
        let (x1, y1) = (c.aabb.x1 as f32 + pos.x, c.aabb.y1 as f32 + pos.y);
        if p.x < x0 - radius || p.x > x1 + radius || p.y < y0 - radius || p.y > y1 + radius {
            continue;
        }
        out.push(Curve::of(c));
    }
    out
}

/// Emit up to two segments per guarded particle, both ending at the particle's
/// current post-physics position (bevy world space):
///
/// - [`RayTraceKind::JointGuardMotion`]: the maintained previous position →
///   current position. Covers ordinary per-frame motion and fast-fall crossings.
/// - [`RayTraceKind::JointGuardOutside`]: a position that SHOULD be outside the
///   collider → current position. It exists for the case where the collision
///   and the slide happen in one frame, so `prev → current` has no entry
///   crossing; this segment still enters through the boundary and yields a
///   plane to resolve the particle out of it.
///
/// The outside origin is the one-emission anchor (where the last resolved hit
/// corrected the particle to) if there is one, else the previous position. With
/// an anchor the previous position is expected to be inside (the correction is a
/// frame late); without one, it is expected to be outside. Only that seed is
/// ever ported, and only if it IS inside the current colliders
/// ([`port_outside`]): a static collider leaves it untouched, a collider that
/// grew over it moves it to the new surface. The ray is traced in this same
/// tick against the same geometry, so its origin is outside what it is traced
/// against by construction.
///
/// The second segment is skipped when it would only duplicate the motion segment
/// (no anchor, and `prev` needed no port).
pub fn emit_particle_guard_rays(
    particles: Query<(Entity, &VelloParticle)>,
    roots: Query<&VelloCharacterPhysicsRoot>,
    colliders: Query<&VelloCollider>,
    mut guard_state: ResMut<JointGuardState>,
    mut commands: EventWriter<VelloRayTraceCommand>,
) {
    if !joint_guard_enabled() {
        return;
    }
    guard_state.entries.retain(|e, _| particles.get(*e).is_ok());
    let standoff = guard_standoff();
    let reach = guard_port_reach();
    let (mut ported, mut too_deep) = (0u32, 0u32);
    for (entity, vp) in particles.iter() {
        if !vp.particle.contact_guarded {
            continue;
        }
        let cur = flip(vp.particle.pos);
        let entry = guard_state.entries.entry(entity).or_default();
        let prev = entry.prev.unwrap_or(cur);
        if vp.guard_disabled {
            // Runtime override: behave as unguarded, keep position history for
            // re-enable, drop the anchor so acquisition starts fresh.
            entry.prev = Some(cur);
            entry.outside = None;
            continue;
        }
        // Guard particles live INSIDE their own boot/leg colliders, and only the
        // ground is their reference: ask the ray for Scenery only, so the
        // character's own layer is not a candidate.
        let trace_layers =
            crate::collision::LayerMask::from(crate::collision::CollisionLayer::Scenery);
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
                    trace_layers,
                    kind,
                });
            };
        emit_segment(&mut commands, prev, RayTraceKind::JointGuardMotion);

        // The anchor lives one emission: consumed here, replaced only by a new hit.
        let anchor = entry.outside.take();
        entry.prev = Some(cur);
        // (origin, worth a ray of its own)
        let mut origin: Option<(Vec2, bool)> = None;
        for (seed, is_anchor) in [(anchor, true), (Some(prev), false)] {
            let Some(seed) = seed else { continue };
            let curves = curves_near(&colliders, seed, 2.0 * reach, trace_layers);
            match port_outside(&curves, seed, standoff, reach) {
                Port::Outside => {
                    // An anchor is worth its ray; an outside `prev` only repeats
                    // the motion segment.
                    origin = Some((seed, is_anchor));
                    break;
                }
                Port::Ported(q) => {
                    ported += 1;
                    if guard_log() {
                        eprintln!(
                            "[port] {} ({:.1},{:.1}) -> ({:.1},{:.1}) on {entity:?}",
                            if is_anchor { "anchor" } else { "prev" },
                            seed.x,
                            seed.y,
                            q.x,
                            q.y
                        );
                    }
                    origin = Some((q, true));
                    break;
                }
                Port::TooDeep => {
                    too_deep += 1;
                    if guard_log() {
                        eprintln!(
                            "[port] {} ({:.1},{:.1}) too deep on {entity:?}",
                            if is_anchor { "anchor" } else { "prev" },
                            seed.x,
                            seed.y
                        );
                    }
                }
            }
        }
        if let Some((origin, true)) = origin {
            emit_segment(&mut commands, origin, RayTraceKind::JointGuardOutside);
        }
    }
    guard_state.ports += ported;
    guard_state.ports_too_deep += too_deep;
}

/// Per-guarded-particle tracking state (bevy world space, y-up).
#[derive(Clone, Copy, Debug, Default)]
pub struct GuardState {
    /// Position at the last ray emission (post-physics).
    pub prev: Option<Vec2>,
    /// The one-emission outside anchor: the last resolved hit's plane point offset
    /// along its outward normal — where the guard corrects the particle to. Set by
    /// [`arm_particle_guards`], consumed (cleared) by the next
    /// [`emit_particle_guard_rays`], never carried further.
    pub outside: Option<Vec2>,
}

/// The map-side table of which collider entity currently implements each
/// ground-block id. It lives in the engine so the guard can resolve anchors
/// without depending on the game; the host (walker_qa) fills it as it spawns
/// and rebuilds block bands. A rebuilt block KEEPS its index — that is the
/// whole point of the id space — so the map entry is overwritten, and anchors
/// written before the rebuild resolve through it to the new geometry.
#[derive(Resource, Default)]
pub struct GroundRegistry {
    block_entities: std::collections::HashMap<usize, Entity>,
    entity_blocks: std::collections::HashMap<Entity, usize>,
}

impl GroundRegistry {
    /// Point block `block` at `entity`, replacing any previous mapping.
    pub fn set(&mut self, block: usize, entity: Entity) {
        if let Some(prev) = self.block_entities.insert(block, entity) {
            self.entity_blocks.remove(&prev);
        }
        self.entity_blocks.insert(entity, block);
    }

    /// Forget a block (its collider was despawned).
    pub fn remove(&mut self, block: usize) {
        if let Some(prev) = self.block_entities.remove(&block) {
            self.entity_blocks.remove(&prev);
        }
    }

    pub fn entity_of(&self, block: usize) -> Option<Entity> {
        self.block_entities.get(&block).copied()
    }

    pub fn block_of(&self, entity: Entity) -> Option<usize> {
        self.entity_blocks.get(&entity).copied()
    }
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
    /// Seeds [`emit_particle_guard_rays`] had to move out of a collider. On static
    /// ground this stays at zero: a seed that should be outside already is. It
    /// counts only ticks where a collider grew over the seed (or a particle was left
    /// inside by an unresolved frame), so it is the guard's own invariant check.
    pub ports: u32,
    /// Seeds inside by more than the port reach; not trusted, not used.
    pub ports_too_deep: u32,
    /// Hit planes resolved right after the raytrace, while the hit collider still
    /// exists, for [`arm_particle_guards`] to consume next tick.
    resolved: Vec<ResolvedHit>,
    /// Motion-ray crossings that resolved no plane, for the miss accounting.
    crossed: Vec<(Entity, &'static str, f32)>,
}

/// A raytrace hit resolved to a world plane (bevy space): a point on the surface
/// and its outward normal. Resolved when the trace finishes, against the collider
/// that was traced, so a rebuild between the trace and the arming cannot lose it.
#[derive(Clone, Copy, Debug)]
struct ResolvedHit {
    src: Entity,
    kind: RayTraceKind,
    point: Vec2,
    normal: Vec2,
}

/// Resolve every guard ray hit of this tick's batch to a world plane, right after
/// the trace and BEFORE the next tick's apply point can rebuild the hit collider.
///
/// The arming happens at the start of the next tick, after `apply_ground_changes`
/// has respawned any block a landing touched. Looking the hit entity up THEN
/// finds it gone (`no-collider`) on exactly the ticks that matter, so the plane is
/// resolved here, from the collider that was traced, and handed over as numbers.
/// The plane can be one tick behind a surface that moves again in between; the
/// next emission's ported anchor re-resolves it against the new geometry.
pub fn resolve_guard_hits(
    batch: Res<RayTraceBatch>,
    particles: Query<&VelloParticle>,
    colliders: Query<&VelloCollider>,
    mut guard_state: ResMut<JointGuardState>,
) {
    let mut resolved: Vec<ResolvedHit> = Vec::new();
    // (particle, why it stood down, depth seen) for every motion-ray crossing that
    // produced no plane. `hit_entity` empty means the ray found nothing, so the foot
    // did not cross a surface and it is not a miss; `len` means the surface sits past
    // the motion segment for the same reason.
    let mut crossed: Vec<(Entity, &'static str, f32)> = Vec::new();
    if joint_guard_enabled() {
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
            let Ok(vp) = particles.get(src) else {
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
            let Some((point_bevy, normal_bevy, _seq, _t)) =
                resolve_hit_plane(collider, &entry.result, approach)
            else {
                reject("plane-reject", hit_len, entry.command.max_distance);
                continue; // back-face and unmappable hits stand down
            };
            resolved.push(ResolvedHit {
                src,
                kind,
                point: point_bevy,
                normal: normal_bevy,
            });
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
    }
    guard_state.resolved = resolved;
    guard_state.crossed = crossed;
}

/// Arm the engine guards from the previous tick's resolved hit planes. For each
/// guarded particle, use the closest resolved plane among its outside-ray and
/// motion-ray results, project it by the standoff, arm the one-frame engine
/// contact, and record the one-emission outside anchor at the corrected point
/// (preferring the motion-ray crossing when both rays hit). No latches or hold
/// frames: a hit arms this frame only; a miss arms nothing.
pub fn arm_particle_guards(
    mut guard_state: ResMut<JointGuardState>,
    mut particles: Query<&mut VelloParticle>,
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

    // Per guarded particle: (outside-ray hit, motion-ray hit). BTreeMap keeps
    // the arm order deterministic across runs (Entity order).
    let mut chosen: std::collections::BTreeMap<Entity, (Option<ResolvedHit>, Option<ResolvedHit>)> =
        std::collections::BTreeMap::new();
    let mut crossed = std::mem::take(&mut guard_state.crossed);
    for hit in std::mem::take(&mut guard_state.resolved) {
        let slot = chosen.entry(hit.src).or_insert((None, None));
        match hit.kind {
            RayTraceKind::JointGuardOutside => slot.0 = Some(hit),
            RayTraceKind::JointGuardMotion => slot.1 = Some(hit),
            RayTraceKind::Generic => {}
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
        let plane_dist = |h: &ResolvedHit| (cur_bevy - h.point).dot(h.normal).abs();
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
        // The one-emission outside anchor: where this guard corrects the particle to
        // (the collision point plus the standoff), backed off a little more so a ray
        // from it does not start on the curve. The next emission consumes it, ports
        // it if the surface moved, and drops it.
        let standoff = guard_standoff() + ORIGIN_BACKOFF;
        let entry = guard_state.entries.entry(entity).or_default();
        entry.outside = Some(anchor.point + anchor.normal * standoff);
        if guard_log() {
            eprintln!("[anchor] one-frame on {entity:?}");
        }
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
                "[guard t={}] armed={} states={} ports={} too-deep={}",
                t,
                armed,
                guard_state.entries.len(),
                guard_state.ports,
                guard_state.ports_too_deep
            );
        }
    }
}

/// Resolve (hit point, outward normal, quad ordinal, parameter) in bevy world
/// space from a GPU raytrace result.
///
/// The point and normal come from the shared curve module ([`crate::collision::
/// curve`]) — the SAME evaluation a stored anchor re-resolves through, so the
/// frame recorded here and the frame emitted next tick cannot disagree.
///
/// `cubic_index` counts encoded cubics, but is UNRELIABLE (it has returned an
/// index beyond the shape's segment count for a hit whose POINT is dead-on the
/// surface), so it is ignored: the segment is located by nearest point on the
/// enumerated quads, and the anchor stores THAT index.
fn resolve_hit_plane(
    collider: &VelloCollider,
    result: &vello::RayTraceResult,
    approach: Vec2,
) -> Option<(Vec2, Vec2, usize, f64)> {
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

    // Shape-local (y-down) -> bevy world (y-up): shared with anchor re-resolution.
    let bevy_affine = bevy_affine_of(collider);
    // Colliders are pure QUAD Bézier paths (our convention). Locate the segment
    // nearest to the (correct) hit point; the normal comes from that segment.
    let quads = quads_of(&collider.shape);
    let hp = Point::new(hit.x as f64, hit.y as f64);
    let mut best: Option<(f64, usize, f64)> = None;
    for (seq, local_q) in quads.iter().enumerate() {
        let q = QuadBez::new(
            bevy_affine * local_q.p0,
            bevy_affine * local_q.p1,
            bevy_affine * local_q.p2,
        );
        let t = quad_nearest_t(q, hp);
        let bx = q.p0.x + (2.0 * (q.p1.x - q.p0.x) + (q.p0.x - 2.0 * q.p1.x + q.p2.x) * t) * t;
        let by = q.p0.y + (2.0 * (q.p1.y - q.p0.y) + (q.p0.y - 2.0 * q.p1.y + q.p2.y) * t) * t;
        let d = (bx - hp.x).hypot(by - hp.y);
        if best.is_none_or(|(bd, _, _)| d < bd) {
            best = Some((d, seq, t));
        }
    }
    let Some((_d, seq, t)) = best else {
        reject("no-segment");
        return None;
    };
    let Some((_point_on_curve, normal)) = quad_frame(&bevy_affine, &quads, seq, t) else {
        reject("degenerate");
        return None; // degenerate cusp: no meaningful tangent this tick
    };
    let facing = normal.dot(approach);
    if facing >= 0.0 {
        reject("back-face");
        return None; // ray hit the back/underside of the collider
    }
    Some((hit, normal, seq, t))
}

#[cfg(test)]
mod tests {
    use super::*;
    use vello::kurbo::BezPath;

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
            crate::collision::CollisionLayer::Scenery,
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
        let (point, normal, seq, t) =
            resolve_hit_plane(&collider, &result, Vec2::NEG_Y).expect("non-grazing hit");
        assert!(
            (point - hit_bevy).length() < 1e-3,
            "hit point decoded back to bevy space: {point}"
        );
        assert!(
            normal.dot(Vec2::Y) > 0.99,
            "normal points up, against the descent: {normal}"
        );
        assert_eq!(seq, 0, "the top edge is the first quad of the loop");
        assert!((0.0..=1.0).contains(&t), "parameter in range: {t}");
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
            crate::collision::CollisionLayer::Scenery,
            Transform::from_xyz(0.0, -320.0, 0.0),
            0.0,
        );
        let hit_bevy = Vec2::new(10.0, -300.0);
        let result = result_at_bevy(hit_bevy, 0);
        let (point, normal, _seq, _t) =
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
        let (point, normal, _seq, _t) = resolve_hit_plane(&collider, &result, approach)
            .expect("shallow outside-to-surface crossing must resolve");
        assert!((point - Vec2::new(10.0, 0.0)).length() < 1e-3);
        assert!(normal.dot(Vec2::Y) > 0.99, "normal stays up: {normal}");
    }

    #[test]
    fn resolve_hit_plane_records_a_curve_frame_that_reevaluates_to_the_hit() {
        // The frame a guard would STORE for this hit must re-resolve, through
        // the shared curve module, to the same point and normal — that is what
        // makes an anchor survive a collider rebuild.
        let collider = test_collider();
        let hit_bevy = Vec2::new(10.0, 0.0);
        let result = result_at_bevy(hit_bevy, 0);
        let (point, normal, seq, t) =
            resolve_hit_plane(&collider, &result, Vec2::NEG_Y).expect("hit");
        let affine = bevy_affine_of(&collider);
        let quads = quads_of(&collider.shape);
        let (rp, rn) = quad_frame(&affine, &quads, seq, t).expect("stored frame resolves");
        assert!((rp - point).length() < 0.1, "{rp} vs {point}");
        assert!(rn.dot(normal) > 0.999, "{rn} vs {normal}");
    }

    #[test]
    fn ground_registry_maps_both_ways_and_replaces_cleanly() {
        let mut reg = GroundRegistry::default();
        let a = Entity::from_raw(7);
        let b = Entity::from_raw(8);
        reg.set(3, a);
        reg.set(4, Entity::from_raw(11));
        assert_eq!(reg.block_of(a), Some(3));
        assert_eq!(reg.entity_of(3), Some(a));
        // A rebuild: the same block id now points at a fresher entity.
        reg.set(3, b);
        assert_eq!(reg.entity_of(3), Some(b));
        assert_eq!(reg.block_of(a), None, "the stale entity is unmapped");
        assert_eq!(reg.block_of(b), Some(3));
        reg.remove(3);
        assert_eq!(reg.block_of(b), None);
        assert_eq!(
            reg.entity_of(4),
            Some(Entity::from_raw(11)),
            "others untouched"
        );
    }
}
