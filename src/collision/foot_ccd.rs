//! Foot **CCD detection** — line-trace queries and hit resolution.
//!
//! For every skeleton particle flagged `contact_guarded`, this module emits line
//! traces every fixed tick, consumes the GPU raytrace results, and resolves hits
//! to contact geometry (surface point + outward normal). Detection is independent
//! of whether the collision resolve will be submitted: the game-side release
//! flag only gates submission in [`super::joint_guard`].
//!
//! Two segments are emitted per marked particle:
//! - motion: the particle's previous post-physics position -> current position,
//!   overshot by [`CCD_MARGIN`] px so ordinary motion / fast fall catches the
//!   surface crossing;
//! - probe: a short downward segment from [`PROBE_UP`] px above the particle to
//!   [`PROBE_DOWN`] px below it, so a standing foot keeps producing a hit every
//!   tick without relying on a persistent anchor or arming state.
//!
//! Resolved hits are stored in [`FootCcdState::hits`] for the next tick's
//! submission gate. There is no `armed` state and no release check here.

use std::collections::BTreeMap;

use bevy::prelude::*;
use vello::kurbo::{Point, QuadBez};

use crate::collision::{
    curve::{bevy_affine_of, quad_frame, quad_nearest_t, quads_of},
    CollisionLayer, LayerMask, RayTraceBatch, RayTraceKind, VelloRayTraceCommand,
    VELLO_COLLISION_WORLD_RATIO,
};
use crate::integrations::physics::VelloParticle;
use crate::VelloCollider;

use super::joint_guard::joint_guard_enabled;

/// Ray overshoot past the endpoint, px. The ray reaches slightly beyond the
/// current particle position so a resting contact just below the endpoint is
/// still found.
pub(crate) const CCD_MARGIN: f32 = 1.0;

/// Resting probe: start this many px above the particle (covers a foot that has
/// penetrated up to this depth)...
const PROBE_UP: f32 = 8.0;
/// ...and trace this many px below it (a foot above the surface by more than
/// this is not in contact, so the probe misses).
const PROBE_DOWN: f32 = 1.5;

/// engine physics space (y-down) <-> bevy world space (y-up): flip y.
#[inline]
pub(super) fn flip(v: Vec2) -> Vec2 {
    Vec2::new(v.x, -v.y)
}

/// Per-marked-particle detection history.
#[derive(Clone, Copy, Debug, Default)]
pub struct FootCcdTrack {
    /// Position at the last ray emission (bevy world space, y-up).
    pub prev: Option<Vec2>,
}

/// A resolved CCD hit in bevy world space (y-up): the surface point and its
/// outward normal.
#[derive(Clone, Copy, Debug)]
pub struct ContactHit {
    /// The source particle entity that emitted the ray.
    pub src: Entity,
    /// Hit point on the collider surface.
    pub point: Vec2,
    /// Outward surface normal (points away from the collider).
    pub normal: Vec2,
}

/// Detection state shared by the CCD systems. `hits` is the per-tick handoff to
/// the collision-resolve submission gate; it is overwritten every tick.
#[derive(Resource, Default)]
pub struct FootCcdState {
    pub entries: std::collections::HashMap<Entity, FootCcdTrack>,
    /// Best resolved hit per marked particle from the last detection tick
    /// (deterministic entity order).
    pub hits: Vec<ContactHit>,
    /// Hits rejected during resolution (diagnostic).
    pub rejected: u32,
}

/// Emit the CCD line traces for every marked particle. Release state is
/// deliberately ignored: detection always runs.
pub fn emit_foot_ccd_rays(
    particles: Query<(Entity, &VelloParticle)>,
    mut commands: EventWriter<VelloRayTraceCommand>,
    mut state: ResMut<FootCcdState>,
) {
    if !joint_guard_enabled() {
        return;
    }
    state.entries.retain(|e, _| particles.get(*e).is_ok());
    let trace_layers = LayerMask::from(CollisionLayer::Scenery);
    for (entity, vp) in particles.iter() {
        if !vp.particle.contact_guarded {
            continue;
        }
        let cur = flip(vp.particle.pos);
        let entry = state.entries.entry(entity).or_default();
        let prev = entry.prev.unwrap_or(cur);
        entry.prev = Some(cur);

        emit_segment(
            &mut commands,
            entity,
            prev,
            cur,
            trace_layers,
            RayTraceKind::JointGuardMotion,
        );
        let probe_origin = cur + Vec2::new(0.0, PROBE_UP);
        let probe_end = cur - Vec2::new(0.0, PROBE_DOWN);
        emit_segment(
            &mut commands,
            entity,
            probe_origin,
            probe_end,
            trace_layers,
            RayTraceKind::JointGuardProbe,
        );
    }
}

fn emit_segment(
    commands: &mut EventWriter<VelloRayTraceCommand>,
    source_entity: Entity,
    origin: Vec2,
    target: Vec2,
    trace_layers: LayerMask,
    kind: RayTraceKind,
) {
    let delta = target - origin;
    let len = delta.length();
    if len <= 1e-6 {
        return;
    }
    commands.write(VelloRayTraceCommand {
        source_entity,
        origin,
        direction: delta / len,
        max_distance: len + CCD_MARGIN,
        trace_layers,
        kind,
    });
}

/// Resolve this tick's guard ray batch to contact hits. Consumes only the
/// detector's ray kinds; `Generic` rays (terrain probes, etc.) are untouched.
/// Never consults the release flag.
pub fn resolve_foot_ccd_hits(
    batch: Res<RayTraceBatch>,
    mut particles: Query<&mut VelloParticle>,
    colliders: Query<&VelloCollider>,
    mut state: ResMut<FootCcdState>,
) {
    for mut vp in particles.iter_mut() {
        if vp.particle.contact_guarded {
            vp.ccd_hit = false;
        }
    }

    let mut best: BTreeMap<Entity, ContactHit> = BTreeMap::new();
    let mut rejected = 0u32;
    if joint_guard_enabled() {
        for entry in &batch.entries {
            let kind = entry.command.kind;
            if kind == RayTraceKind::Generic {
                continue;
            }
            let src = entry.command.source_entity;
            let Some(hit_entity) = entry.hit_entity else {
                continue;
            };
            let hit_len = entry.result.t as f32 / VELLO_COLLISION_WORLD_RATIO;
            if hit_len > entry.command.max_distance + 1e-3 {
                rejected += 1;
                continue;
            }
            let Ok(vp) = particles.get_mut(src) else {
                rejected += 1;
                continue;
            };
            if !vp.particle.contact_guarded {
                rejected += 1;
                continue;
            }
            let cur = flip(vp.particle.pos);
            let Ok(collider) = colliders.get(hit_entity) else {
                rejected += 1;
                continue;
            };
            let approach = if entry.command.direction.length_squared() > 1e-6 {
                entry.command.direction
            } else {
                Vec2::NEG_Y
            };
            let Some((point_bevy, normal_bevy, _seq, _t)) =
                resolve_hit_plane(collider, &entry.result, approach)
            else {
                rejected += 1;
                continue;
            };
            let hit = ContactHit {
                src,
                point: point_bevy,
                normal: normal_bevy,
            };
            let plane_dist = |h: &ContactHit| (cur - h.point).dot(h.normal).abs();
            match best.get(&src) {
                Some(existing) if plane_dist(existing) <= plane_dist(&hit) => {}
                _ => {
                    best.insert(src, hit);
                }
            }
        }
    }

    state.hits = best.into_values().collect();
    state.rejected = rejected;
    for hit in &state.hits {
        if let Ok(mut vp) = particles.get_mut(hit.src) {
            vp.ccd_hit = true;
        }
    }
}

/// Resolve a GPU raytrace hit to a world plane (bevy y-up): a point on the
/// surface and its outward normal. The segment is located by nearest point on
/// the enumerated quads; the GPU `cubic_index` is ignored because it is
/// unreliable. Back-face hits (normal facing away from the ray approach) are
/// rejected.
fn resolve_hit_plane(
    collider: &VelloCollider,
    result: &vello::RayTraceResult,
    approach: Vec2,
) -> Option<(Vec2, Vec2, usize, f64)> {
    let scaling = 1.0 / VELLO_COLLISION_WORLD_RATIO;
    let hit = Vec2::new(result.point_x * scaling, -result.point_y * scaling);

    let bevy_affine = bevy_affine_of(collider);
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
        return None;
    };
    let Some((_point_on_curve, normal)) = quad_frame(&bevy_affine, &quads, seq, t) else {
        return None;
    };
    if normal.dot(approach) >= 0.0 {
        return None;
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
            CollisionLayer::Scenery,
            Transform::IDENTITY,
            0.0,
        )
    }

    fn result_at_bevy(hit_bevy: Vec2, cubic: u32) -> vello::RayTraceResult {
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
        let hit_bevy = Vec2::new(10.0, 0.0);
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
            CollisionLayer::Scenery,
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
        let collider = test_collider();
        let hit_bevy = Vec2::new(10.0, 0.0);
        let result = result_at_bevy(hit_bevy, 0);
        let approach = Vec2::new(1.0, -0.1).normalize();
        let (point, normal, _seq, _t) = resolve_hit_plane(&collider, &result, approach)
            .expect("shallow outside-to-surface crossing must resolve");
        assert!((point - Vec2::new(10.0, 0.0)).length() < 1e-3);
        assert!(normal.dot(Vec2::Y) > 0.99, "normal stays up: {normal}");
    }

    #[test]
    fn resolve_hit_plane_records_a_curve_frame_that_reevaluates_to_the_hit() {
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
}
