//! `BALL_BURST=1`: the ball splits into pieces on its first hard hit after the release.
//!
//! This is game-side logic. The engine only exposes the ball's live outline
//! ([`VelloConstraintWorld::fine_info`]: the ring of fine particles, whose control polygon
//! is the *deformed* quadratic-Bezier outline, dents included). [`walker_fracture`] cuts that
//! outline with a Voronoi fracture (exact: the pieces are true quads plus straight chords),
//! and each piece is spawned as a new free soft-body collider that starts with the velocity
//! the ball was actually moving at there, plus a splash along the surface.
//!
//! Chunks (the big pieces) are colliders. The small crumbs are colliders too for now
//! (`BURST_CRUMBS=skip` leaves them out): the plan is to make them particles.
//!
//! Pieces share the character's collision group, so they do not collide with each other
//! (nothing to jitter where the cuts touch) and only meet the terrain.

use bevy::math::DVec2;
use bevy::prelude::*;
use bevy_vello::{
    collision::{path_to_ccw_quad_path, VelloCollisionTrigger, VELLO_COLLISION_COOL_DOWN_TIME},
    integrations::{
        physics::VelloConstraintWorld,
        svg_collider::{VelloImageAsset, VelloImageAssetManager},
    },
    vello::{
        kurbo::{self, Shape},
        peniko, Quad,
    },
    VelloCollider, VelloSceneBundle,
};
use vello_physics::{generate_uvs, CollisionConstraintConfig, SoftBodyInitConfig};
use walker_fracture::{flatten, piece_velocity, plan, Params, Piece, Rng, Seg};

use crate::ball::{Ball, Phase};
use crate::env::{env_f32, env_flag};

/// Below this impact speed the hit is only a bounce (px/s).
const MIN_SPLIT_SPEED: f32 = 350.0;
/// The ball's total inverse mass (`SoftBodyInitConfig::default().total_inv_mass`); a piece gets
/// this scaled by its share of the area, so the pieces add up to the ball.
const BALL_INV_MASS: f32 = 5.0;
const MAX_PIECE_INV_MASS: f32 = 60.0;

pub fn enabled() -> bool {
    env_flag("BALL") && env_flag("BALL_BURST")
}

/// What the collision event told us about the hit, in Bevy space (y up).
#[derive(Clone, Copy)]
pub struct Hit {
    contact: Vec2,
    velocity: Vec2,
}

#[derive(Resource, Default)]
pub struct Burst {
    pending: Option<Hit>,
    done: bool,
    counter: u64,
    /// Pieces spawned, to compare their motion with what was asked of them.
    watch: Vec<Watch>,
    watch_ticks: u32,
}

struct Watch {
    entity: Entity,
    centroid: Vec2,
    velocity: Vec2,
}

/// Observer on the ball: remember the first hit hard enough to split it.
pub fn on_ball_hit(trigger: Trigger<VelloCollisionTrigger>, ball: Res<Ball>, mut burst: ResMut<Burst>) {
    let ev = trigger.event();
    if ball.phase != Phase::Released || burst.done || burst.pending.is_some() {
        return;
    }
    if ev.self_velocity.length() >= MIN_SPLIT_SPEED {
        burst.pending = Some(Hit { contact: ev.collision_point, velocity: ev.self_velocity });
    }
}

fn pt(p: DVec2) -> kurbo::Point {
    kurbo::Point::new(p.x, p.y)
}

/// A piece's outline as a path. Chords are `LineTo`: the engine's `path_to_ccw_quad_path`
/// turns a line into a quad with its midpoint nudged off the line so the bend constraint
/// does not degenerate, which a hand-made collinear quad would not get.
fn piece_path(p: &Piece) -> kurbo::BezPath {
    let mut path = kurbo::BezPath::new();
    path.move_to(pt(p.segs[0].start()));
    for s in &p.segs {
        match s {
            Seg::Arc(q) => path.quad_to(pt(q[1]), pt(q[2])),
            Seg::Chord(_, b) => path.line_to(pt(*b)),
        }
    }
    path.close_path();
    path
}

fn pbr_brush(images: &VelloImageAssetManager, assets: &Assets<VelloImageAsset>) -> Option<peniko::Brush> {
    let get = |name: &str| assets.get(&images.get_index_from_name(name)?);
    let albedo = get("ammo_albedo.png")?.image.clone().with_usage(peniko::ImageUsageType::MASKED);
    let normals = get("ammo_normal.png")?.image.clone().with_usage(peniko::ImageUsageType::NORMAL);
    Some(peniko::Brush::PBRImage(peniko::PBRImages::new(albedo, normals, 0.9, 0.2)))
}

/// On a pending hit: read the ball's live outline, plan the split, replace the ball with
/// the pieces.
pub fn burst_ball(
    mut commands: Commands,
    mut ball: ResMut<Ball>,
    mut burst: ResMut<Burst>,
    world: Res<VelloConstraintWorld>,
    images: Res<VelloImageAssetManager>,
    image_assets: Res<Assets<VelloImageAsset>>,
) {
    let Some(hit) = burst.pending.take() else { return };
    let Some(entity) = ball.entity else { return };
    let Some(ring) = world.fine_info(entity) else {
        warn!("burst: no outline for the ball");
        return;
    };
    if ring.len() < 6 || ring.len() % 2 != 0 {
        warn!("burst: unexpected outline of {} particles", ring.len());
        return;
    }
    let Some(brush) = pbr_brush(&images, &image_assets) else {
        warn!("burst: the ball's images are not loaded");
        return;
    };
    let t0 = std::time::Instant::now();
    let d = |v: Vec2| DVec2::new(v.x as f64, v.y as f64);
    let pos: Vec<DVec2> = ring.iter().map(|p| d(p.pos)).collect();
    let vel: Vec<DVec2> = ring.iter().map(|p| d(p.velocity)).collect();
    let n = ring.len();
    let shape: Vec<[DVec2; 3]> = (0..n / 2).map(|i| [pos[2 * i], pos[2 * i + 1], pos[(2 * i + 2) % n]]).collect();

    // Bevy space (y up) -> physics space (y down); snap the contact onto the outline.
    let impact_v = Vec2::new(hit.velocity.x, -hit.velocity.y);
    let speed = impact_v.length() as f64;
    let raw = DVec2::new(hit.contact.x as f64, -hit.contact.y as f64);
    let contact = flatten(&shape, 24)
        .into_iter()
        .min_by(|a, b| (*a - raw).length_squared().partial_cmp(&(*b - raw).length_squared()).unwrap())
        .unwrap_or(raw);

    burst.counter += 1;
    let mut rng = Rng::new(burst.counter);
    let Some(result) = plan(&shape, contact, speed, &Params::default(), &mut rng) else {
        warn!("burst: no split at {speed:.0} px/s");
        return;
    };
    let plan_us = t0.elapsed().as_secs_f64() * 1e6;

    let centre = pos.iter().copied().sum::<DVec2>() / n as f64;
    let out_n = (centre - contact).normalize_or_zero(); // away from the surface
    let tangent = DVec2::new(-out_n.y, out_n.x);
    let splash_speed = (impact_v.length() as f64) * env_f32("BURST_SPLASH").unwrap_or(0.35) as f64;
    let reach = (result.shape_area as f64 / std::f64::consts::PI).sqrt() * 2.0;
    let skip_crumbs = std::env::var("BURST_CRUMBS").map(|v| v.trim() == "skip").unwrap_or(false);

    let mut spawned = 0;
    let all = result.chunks.iter().map(|p| (p, true)).chain(result.crumbs.iter().map(|p| (p, false)));
    for (piece, is_chunk) in all {
        if !is_chunk && skip_crumbs {
            continue;
        }
        // What the soft body was doing there, plus a splash along the surface that fades
        // with distance from the contact.
        let mut v = piece_velocity(piece.centroid, &pos, &vel);
        let from = piece.centroid - contact;
        let dist = from.length() / reach;
        let side = from.dot(tangent);
        v += tangent * side.signum() * splash_speed * (-2.2 * dist).exp();
        let v_phys = Vec2::new(v.x as f32, v.y as f32);

        let path = path_to_ccw_quad_path(&piece_path(piece));
        let rect = path.bounding_box();
        let cfg = SoftBodyInitConfig {
            total_inv_mass: (BALL_INV_MASS * result.shape_area / piece.area.max(1e-3)).min(MAX_PIECE_INV_MASS),
            ..default()
        };
        let uvs = Some(generate_uvs(&path, &rect));
        let collider = VelloCollider::new(
            &path,
            Some(Quad::from_rect(rect)),
            &rect,
            // `initial_velocity` is in Bevy space (y up), like the pistol's bullet.
            Vec2::new(v_phys.x, -v_phys.y),
            brush.clone(),
            cfg.total_inv_mass,
            true,
            uvs,
            Some(cfg),
            Some(CollisionConstraintConfig::default()),
            1,
            Transform::default(),
            VELLO_COLLISION_COOL_DOWN_TIME,
        );
        let e = commands.spawn((VelloSceneBundle::default(), collider)).id();
        burst.watch.push(Watch {
            entity: e,
            centroid: Vec2::new(piece.centroid.x as f32, piece.centroid.y as f32),
            velocity: v_phys,
        });
        spawned += 1;
    }
    commands.entity(entity).despawn();
    ball.phase = Phase::Burst;
    burst.done = true;
    burst.watch_ticks = 0;
    info!(
        "burst: {speed:.0} px/s at ({:.0}, {:.0}): {} chunks + {} crumbs ({spawned} spawned), planned in {plan_us:.0} us",
        contact.x,
        contact.y,
        result.chunks.len(),
        result.crumbs.len()
    );
}

/// A few ticks after the burst, compare each piece's measured motion with what was asked of
/// it (position and velocity), so a wrong coordinate convention shows up in the log.
pub fn watch_pieces(mut burst: ResMut<Burst>, world: Res<VelloConstraintWorld>) {
    if burst.watch.is_empty() {
        return;
    }
    burst.watch_ticks += 1;
    if burst.watch_ticks < 4 {
        return;
    }
    let watch = std::mem::take(&mut burst.watch);
    let mut ready = 0;
    for w in &watch {
        let Some(ring) = world.fine_info(w.entity) else { continue };
        if ring.is_empty() {
            continue;
        }
        ready += 1;
        let n = ring.len() as f32;
        let c = ring.iter().map(|p| p.pos).sum::<Vec2>() / n;
        let v = ring.iter().map(|p| p.velocity).sum::<Vec2>() / n;
        info!(
            "burst piece: centre planned ({:.0}, {:.0}) measured ({:.0}, {:.0}); velocity asked ({:.0}, {:.0}) measured ({:.0}, {:.0})",
            w.centroid.x, w.centroid.y, c.x, c.y, w.velocity.x, w.velocity.y, v.x, v.y
        );
    }
    if ready == 0 && burst.watch_ticks < 30 {
        burst.watch = watch; // the bodies are not created yet: look again next tick
    }
}
