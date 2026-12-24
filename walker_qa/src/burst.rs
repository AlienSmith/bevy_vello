//! `BALL_BURST=1`: the ball splits into pieces on its first hard hit after the release.
//!
//! This is game-side logic. The engine only exposes the ball's live outline
//! ([`VelloConstraintWorld::fine_info`]: the ring of fine particles, whose control polygon
//! is the *deformed* quadratic-Bezier outline, dents included). [`walker_fracture`] cuts that
//! outline with a Voronoi fracture (exact: the pieces are true quads plus straight chords),
//! and each piece is spawned as a new free soft-body collider that starts with the velocity
//! the ball was actually moving at there, plus a splash along the surface.
//!
//! Chunks (the big pieces) are colliders. The small crumbs are splash bits (one bit per
//! quarter crumb, `BURST_CRUMBS=collide` keeps them as colliders).
//!
//! With `SNOW=1` the burst is also where a thrown ball *becomes* snow: the fracture pieces
//! and the splash bits carry the ball's own area, split by `BURST_SNOW_SPLAT` (default
//! 0.25) between the bits that meet the surface and the pieces. A piece deposits its share
//! on its **first contact with a static surface** and is removed; a bit deposits when it
//! sticks instead of painting the wall. Nothing is counted twice: the whole-ball deposit in
//! `snow::on_snow_hit` is skipped when the hit is hard enough to split.
//!
//! Pieces are spawned on the fixed `CollisionLayer::Piece`, which the collision table
//! pairs with `Scenery` **only**. So a chunk meets the terrain, the wall and the snow
//! support; it never collides with a character (the burst cannot shove the body the
//! ball just hit, or the thrower) and never with another chunk (nothing to jitter where
//! the cuts touch). That is the whole reason the layer system exists — see
//! `plans/collision-layers.md`. The ball itself carries its thrower's layer
//! (`BALL_LAYER`), and the two ownership guards below keep `Enemy`-layer balls from
//! splitting on their own arm.

use bevy::math::DVec2;
use bevy::prelude::*;
use bevy_vello::{
    collision::{
        path_to_ccw_quad_path, CollisionEventBatch, CollisionOverride, VelloCollisionTrigger,
        VELLO_COLLISION_COOL_DOWN_TIME,
    },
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
use crate::snow::{deposit_op, GroundOps, GroundSource};
use game_lib::Connectivity;

/// Below this impact speed the hit is only a bounce (px/s).
pub(crate) const MIN_SPLIT_SPEED: f32 = 350.0;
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
    /// Spawned pieces, for the outline recording.
    pieces: Vec<Entity>,
    /// Snow area each piece still owes the layer, by entity. It is removed on
    /// the piece's first surface contact, which also consumes the piece.
    piece_area: std::collections::HashMap<Entity, f32>,
    started: bool,
}

struct Watch {
    entity: Entity,
    centroid: Vec2,
    velocity: Vec2,
}

impl Burst {
    /// Forget the shot, so the next ball can burst too. Every field here is a
    /// once-per-ball latch: `done` gates `on_ball_hit`, `pieces`/`watch` name
    /// entities of the last shot. `started` is the once-per-*run* latch for the
    /// rings CSV (`record_rings`): it is left alone so a scene that throws more
    /// than once keeps one continuous `burst_rings.csv` instead of truncating the
    /// earlier shots away.
    ///
    /// `piece_area` is deliberately NOT cleared: the game reaps the ball the tick
    /// after the burst despawns it, while the pieces are still falling. Each entry
    /// is the snow a live piece still owes the layer and is removed by that piece's
    /// own first static contact (`on_piece_hit`), so it outlives the shot.
    /// Clearing it stranded every piece that landed after the reap: the observer
    /// found no area, returned, and the piece lay on the floor forever.
    pub(crate) fn reset_shot(&mut self) {
        self.pending = None;
        self.done = false;
        self.counter = 0;
        self.watch.clear();
        self.watch_ticks = 0;
        self.pieces.clear();
    }
}

/// The snowball's hit-response decision, as a pure function so it can be tested
/// without an app: given the thrower's phase, its identity, the force knob and
/// the struck part's owner, does this contact get an override?
///
/// Returns `None` when the contact is left as pure physics:
/// - `force == 1.0` (the knob is off);
/// - the ball is not `Released` (it is jointed to the hand and rides the arm, so
///   its contacts are the hand/elbow, never a target);
/// - the other entity is not a character part (`Connectivity` is what the rig
///   attaches to its parts; ground/wall/snow have none);
/// - the part belongs to the **thrower**: a ball may not shove its own arm.
///
/// An ownerless directly spawned ball (`ball_character = None`) still overrides a
/// character hit: it has no thrower to skip, and the struck side still has to be
/// a character (`Connectivity`). The pair itself has already passed the layer
/// table, so the only character it can reach is the opposing one (the `Player`
/// in the QA scene).
///
/// Otherwise the `velocity_scale` to write.
pub(crate) fn hit_response(
    phase: Phase,
    ball_character: Option<Entity>,
    struck_character: Option<Entity>,
    force: f32,
) -> Option<f32> {
    if force == 1.0 || phase != Phase::Released {
        return None;
    }
    let struck = struck_character?;
    if Some(struck) == ball_character {
        return None;
    }
    Some(force)
}

/// Observer on the snowball: a hit on **another character's part** gets a
/// [`CollisionOverride`] so the hit reads harder than pure physics.
///
/// This is the snowball's only collision-response tweak. It writes
/// `velocity_scale = BALL_HIT_FORCE` on the struck side's slot, keeps real mass
/// on both sides (`inv_mass_scale = 1.0`) and injects no explosion impulse, so
/// it scales the momentum the throw already carries instead of inventing a kick.
/// See [`hit_response`] for exactly when it applies; anything it does not cover
/// is left as pure physics.
pub fn on_hit_character(
    trigger: Trigger<VelloCollisionTrigger>,
    ball: Res<Ball>,
    conn_q: Query<&Connectivity>,
    mut batch: ResMut<CollisionEventBatch>,
) {
    let ev = trigger.event();
    let struck_character = conn_q.get(ev.entity_other).ok().map(|c| c.character);
    let Some(force) = hit_response(ball.phase, ball.character, struck_character, ball.hit_force)
    else {
        return;
    };
    let Some(entry) = batch.entries.get_mut(ev.batch_index) else {
        return;
    };
    // The struck side reads `override_b` when it is `entity_b`, else `override_a`.
    let ov = if entry.event.entity_b == ev.entity_other {
        &mut entry.override_b
    } else {
        &mut entry.override_a
    };
    *ov = CollisionOverride {
        explosion_impulse: None,
        velocity_scale: Some(force),
        inv_mass_scale: Some(1.0),
        minimum_separation_speed: None,
    };
    info!(
        "ball: hit at ({:.0}, {:.0}) {:.0} px/s -> CollisionOverride velocity_scale {:.2}",
        ev.collision_point.x,
        -ev.collision_point.y,
        ev.self_velocity.length(),
        force
    );
}

/// Observer on the ball: remember the first hit hard enough to split it.
///
/// The thrower's own body is skipped, exactly like [`hit_response`] does for the
/// hit override. Without it a `Released` ball whose contact is still the
/// follow-through arm (hand speed at release is ~1400 px/s, well over
/// [`MIN_SPLIT_SPEED`]) splits 12 ms after it leaves the hand, in empty air. The
/// collision layer cannot express this: the ball carries a *different* layer
/// from its thrower (`BALL_LAYER=enemy` vs a `Player` character), and those two
/// layers are supposed to collide.
pub fn on_ball_hit(
    trigger: Trigger<VelloCollisionTrigger>,
    ball: Res<Ball>,
    conn_q: Query<&Connectivity>,
    mut burst: ResMut<Burst>,
) {
    let ev = trigger.event();
    if ball.phase != Phase::Released || burst.done || burst.pending.is_some() {
        return;
    }
    if let (Some(own), Ok(part)) = (ball.character, conn_q.get(ev.entity_other)) {
        if part.character == own {
            return;
        }
    }
    if ev.self_velocity.length() >= MIN_SPLIT_SPEED {
        burst.pending = Some(Hit {
            contact: ev.collision_point,
            velocity: ev.self_velocity,
        });
    }
}

fn pt(p: DVec2) -> kurbo::Point {
    kurbo::Point::new(p.x, p.y)
}

/// A piece's outline as a path. Chords are `LineTo`: the engine's `path_to_ccw_quad_path`
/// turns a line into a quad with its midpoint nudged off the line so the bend constraint
/// does not degenerate, which a hand-made collinear quad would not get.
pub(crate) fn piece_path(p: &Piece) -> kurbo::BezPath {
    // The engine builds its particle ring by walking the path and stops at the first segment
    // that ends on the start point, so a zero-length segment (the cutter can leave one where
    // two cuts meet at a vertex) would cut the ring short: drop them.
    const MIN_LEN: f64 = 0.05;
    // Chords shorter than this are skipped too: the neighbours just meet (a <1.5 px shift);
    // such slivers made the engine's ring come out with 2 particles in one test.
    const MIN_CHORD: f64 = 1.5;
    let mut segs: Vec<&Seg> = p
        .segs
        .iter()
        .filter(|s| match s {
            Seg::Arc(q) => (q[2] - q[0]).length() > MIN_LEN || (q[1] - q[0]).length() > MIN_LEN,
            Seg::Chord(a, b) => (*b - *a).length() > MIN_CHORD,
        })
        .collect();
    // A closing chord is left to `close_path`: emitting it as a `LineTo` that lands on the
    // start point gave the engine a degenerate first quad (start == end) and a 2-particle
    // body that fell through the floor.
    if matches!(segs.last(), Some(Seg::Chord(..))) {
        segs.pop();
    }
    let mut path = kurbo::BezPath::new();
    path.move_to(pt(segs[0].start()));
    for s in &segs {
        match s {
            Seg::Arc(q) => path.quad_to(pt(q[1]), pt(q[2])),
            Seg::Chord(_, b) => path.line_to(pt(*b)),
        }
    }
    path.close_path();
    path
}

pub(crate) fn pbr_brush(
    images: &VelloImageAssetManager,
    assets: &Assets<VelloImageAsset>,
) -> Option<peniko::Brush> {
    let get = |name: &str| assets.get(&images.get_index_from_name(name)?);
    let albedo = get("ammo_albedo.png")?
        .image
        .clone()
        .with_usage(peniko::ImageUsageType::MASKED);
    let normals = get("ammo_normal.png")?
        .image
        .clone()
        .with_usage(peniko::ImageUsageType::NORMAL);
    Some(peniko::Brush::PBRImage(peniko::PBRImages::new(
        albedo, normals, 0.9, 0.2,
    )))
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
    snow_deposits: Option<Res<GroundOps>>,
) {
    let Some(hit) = burst.pending.take() else {
        return;
    };
    let Some(entity) = ball.entity else { return };
    let Some(ring) = world.fine_info(entity) else {
        warn!("burst: no outline for the ball");
        return;
    };
    if ring.len() < 6 || ring.len() % 2 != 0 {
        warn!("burst: unexpected outline of {} particles", ring.len());
        return;
    }
    // The ball's own brush is its ammunition texture; with SNOW on the pieces
    // are snow, so they are drawn in the layer's fill instead.
    let snow_on = crate::snow::enabled();
    let brush = if snow_on {
        peniko::Brush::Solid(crate::snow::snow_fill())
    } else {
        let Some(brush) = pbr_brush(&images, &image_assets) else {
            warn!("burst: the ball's images are not loaded");
            return;
        };
        brush
    };
    let t0 = std::time::Instant::now();
    let d = |v: Vec2| DVec2::new(v.x as f64, v.y as f64);
    let pos: Vec<DVec2> = ring.iter().map(|p| d(p.pos)).collect();
    let vel: Vec<DVec2> = ring.iter().map(|p| d(p.velocity)).collect();
    let n = ring.len();
    let shape: Vec<[DVec2; 3]> = (0..n / 2)
        .map(|i| [pos[2 * i], pos[2 * i + 1], pos[(2 * i + 2) % n]])
        .collect();

    // Bevy space (y up) -> physics space (y down); snap the contact onto the outline.
    let impact_v = Vec2::new(hit.velocity.x, -hit.velocity.y);
    let speed = impact_v.length() as f64;
    let raw = DVec2::new(hit.contact.x as f64, -hit.contact.y as f64);
    let contact = flatten(&shape, 24)
        .into_iter()
        .min_by(|a, b| {
            (*a - raw)
                .length_squared()
                .partial_cmp(&(*b - raw).length_squared())
                .unwrap()
        })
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
    // Crumbs are left out until they are particles: as colliders they come out with only a
    // couple of fine particles and fall through the floor. `BURST_CRUMBS=collide` brings them back.
    let skip_crumbs = std::env::var("BURST_CRUMBS")
        .map(|v| v.trim() != "collide")
        .unwrap_or(true);
    // Snow does not bounce off a wall: most of the momentum goes into the surface and along it.
    let keep_tangent = env_f32("BURST_KEEP_T").unwrap_or(0.4) as f64;
    let restitution = env_f32("BURST_E").unwrap_or(0.15) as f64;

    // Conserving budget: the pieces and the splash bits together carry the
    // ball's own area. The splash gets `BURST_SNOW_SPLAT` of it (the snow that
    // meets the surface); the fracture pieces carry the rest, scaled by their
    // plan area. A bit that dies in the air loses its share, as it should.
    // A ball the game picked up carries the scoop it took rather than its own
    // outline, so the landing gives back exactly what the dig removed. Without a
    // scoop (`snow_area` 0) the live fracture area stays the budget, which is what
    // the scripted scenes measure.
    let area_total = if ball.snow_area > 0.0 {
        ball.snow_area
    } else {
        result.shape_area
    }
    .max(1e-3);
    let splat_frac = env_f32("BURST_SNOW_SPLAT").unwrap_or(0.25).clamp(0.0, 0.95);
    let piece_scale = 1.0 - splat_frac;

    let mut spawned = 0;
    let all = result
        .chunks
        .iter()
        .map(|p| (p, true))
        .chain(result.crumbs.iter().map(|p| (p, false)));
    for (piece, is_chunk) in all {
        if !is_chunk && skip_crumbs {
            continue;
        }
        // What the soft body was doing there, plus a splash along the surface that fades
        // with distance from the contact.
        let mut v = piece_velocity(piece.centroid, &pos, &vel);
        let vn = v.dot(out_n);
        v = (v - out_n * vn) * keep_tangent
            + out_n * (if vn < 0.0 { -vn * restitution } else { vn });
        let from = piece.centroid - contact;
        let dist = from.length() / reach;
        let side = from.dot(tangent);
        let fall = (-2.2 * dist).exp();
        v += tangent * side.signum() * splash_speed * fall + out_n * splash_speed * 0.8 * fall;
        let v_phys = Vec2::new(v.x as f32, v.y as f32);

        let path = path_to_ccw_quad_path(&piece_path(piece));
        info!(
            "burst piece spec: {} segs ({} arcs), area {:.1}, path elements {}",
            piece.segs.len(),
            piece
                .segs
                .iter()
                .filter(|s| matches!(s, Seg::Arc(_)))
                .count(),
            piece.area,
            path.elements().len()
        );

        info!(
            "   lens {:?}",
            piece
                .segs
                .iter()
                .map(|s| ((s.end() - s.start()).length() * 10.0).round() / 10.0)
                .collect::<Vec<_>>()
        );
        let rect = path.bounding_box();
        let cfg = SoftBodyInitConfig {
            total_inv_mass: (BALL_INV_MASS * result.shape_area / piece.area.max(1e-3))
                .min(MAX_PIECE_INV_MASS),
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
            // Pieces are always `Piece`: scenery only, no character layer, and not
            // each other (so cuts do not jitter).
            bevy_vello::collision::CollisionLayer::Piece,
            Transform::default(),
            VELLO_COLLISION_COOL_DOWN_TIME,
        );
        let e = commands.spawn((VelloSceneBundle::default(), collider)).id();
        if snow_on {
            // Its first contact with a static surface will deposit this area
            // and remove the collider (see `on_piece_hit`).
            burst.piece_area.insert(e, piece.area * piece_scale);
            commands.entity(e).observe(on_piece_hit);
        }
        burst.pieces.push(e);
        burst.watch.push(Watch {
            entity: e,
            centroid: Vec2::new(piece.centroid.x as f32, piece.centroid.y as f32),
            velocity: v_phys,
        });
        spawned += 1;
    }
    // The snow that is not a collider: a smear driven into the surface (it paints a wall /
    // lays a patch on the floor), a spray that is thrown off it, and the crumbs of the cut.
    {
        use bevy_vello::integrations::particles::SpawnParams;
        let to_bevy = |p: DVec2| Vec2::new(p.x as f32, -p.y as f32);
        let mut spawns: Vec<SpawnParams> = Vec::new();
        let ball_r = (result.shape_area as f64 / std::f64::consts::PI).sqrt();
        let gauss = |rng: &mut Rng| (rng.next_f64() + rng.next_f64() + rng.next_f64() - 1.5) * 0.8;
        let n_splat = 24 + (speed / 40.0) as usize;
        for _ in 0..n_splat {
            let across = gauss(&mut rng) * ball_r * 2.0;
            let p = contact + out_n * (1.0 + 3.0 * rng.next_f64()) + tangent * across;
            let v = -out_n * speed * (0.3 + 0.6 * rng.next_f64())
                + tangent * (rng.next_f64() - 0.5) * speed * 0.2;
            spawns.push(SpawnParams {
                position: to_bevy(p),
                velocity: to_bevy(v),
                lifetime: 3.0,
            });
        }
        for _ in 0..18 {
            let p = contact + out_n * 3.0 + tangent * gauss(&mut rng) * ball_r;
            let v = out_n * speed * (0.08 + 0.35 * rng.next_f64())
                + tangent * (rng.next_f64() - 0.5) * speed * 0.7;
            spawns.push(SpawnParams {
                position: to_bevy(p),
                velocity: to_bevy(v),
                lifetime: 1.6,
            });
        }
        if skip_crumbs {
            for c in &result.crumbs {
                let mut v = piece_velocity(c.centroid, &pos, &vel);
                let vn = v.dot(out_n);
                v = (v - out_n * vn) * keep_tangent
                    + out_n * (if vn < 0.0 { -vn * restitution } else { vn });
                for _ in 0..4 {
                    let jitter = DVec2::new(rng.next_f64() - 0.5, rng.next_f64() - 0.5) * 3.0;
                    spawns.push(SpawnParams {
                        position: to_bevy(c.centroid + jitter),
                        velocity: to_bevy(v + jitter * 40.0),
                        lifetime: 1.6,
                    });
                }
            }
        }
        let wall = crate::maps::wall_from_env().map(|(x, h)| {
            (
                x,
                -(crate::maps::FOOT_SURFACE_Y - h),
                -crate::maps::FOOT_SURFACE_Y,
            )
        });
        let surfaces = crate::splash::Surfaces {
            floor_y: -crate::maps::FOOT_SURFACE_Y,
            wall,
        };
        info!("burst: {} snow bits", spawns.len());

        // One area per bit, in emission order: smear and spray share the
        // splash part of the budget; each crumb bit carries a quarter of its
        // crumb's scaled area (the crumbs are bits, not colliders).
        let mut bit_areas = vec![0.0f32; spawns.len()];
        if snow_on {
            let splat_bits = (n_splat + 18).min(bit_areas.len());
            let each = area_total * splat_frac / splat_bits.max(1) as f32;
            for area in bit_areas.iter_mut().take(splat_bits) {
                *area = each;
            }
            if skip_crumbs {
                let mut i = splat_bits;
                for c in &result.crumbs {
                    for _ in 0..4 {
                        if let Some(area) = bit_areas.get_mut(i) {
                            *area = c.area * piece_scale / 4.0;
                        }
                        i += 1;
                    }
                }
            }
        }
        let deposit_sink = if snow_on {
            snow_deposits.as_ref().map(|queue| (**queue).clone())
        } else {
            None
        };
        if snow_on {
            info!(
                "burst: snow budget {area_total:.0} px²: splash {:.0}%, pieces x{piece_scale:.2}",
                splat_frac * 100.0
            );
        }
        crate::splash::spawn_splash(
            &mut commands,
            spawns,
            bit_areas,
            surfaces,
            800,
            deposit_sink,
        );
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

/// Observer on a fracture piece: its first contact with a static surface turns
/// the snow it carries into a deposit and removes the collider. Pieces share
/// the character's collision group, so the contacts they see are the terrain,
/// the wall and the snow support (all static).
pub fn on_piece_hit(
    trigger: Trigger<VelloCollisionTrigger>,
    mut burst: ResMut<Burst>,
    mut commands: Commands,
    ops: Option<Res<GroundOps>>,
) {
    let Some(ops) = ops else {
        return;
    };
    let ev = trigger.event();
    if ev.other_inv_mass > 0.0 {
        return; // not a static surface
    }
    let Some(area) = burst.piece_area.remove(&ev.entity_self) else {
        return;
    };
    // Bevy (y up) -> physics (y down). `normal_self` is the collision normal of
    // this body, pointing away from the surface into the air.
    let contact = Vec2::new(ev.collision_point.x, -ev.collision_point.y);
    let normal = Vec2::new(ev.normal_self.x, -ev.normal_self.y)
        .try_normalize()
        .unwrap_or(Vec2::NEG_Y);
    // A request, not a placement: whether there was room, and how much of the
    // piece's share that turned out to be, is the field's answer at the apply point.
    ops.push(GroundSource::Piece, deposit_op(contact, normal, area));
    burst.pieces.retain(|e| *e != ev.entity_self);
    commands.entity(ev.entity_self).despawn();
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
        let Some(ring) = world.fine_info(w.entity) else {
            continue;
        };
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

pub const RINGS_CSV_PATH: &str = "tmp/walker_qa/burst_rings.csv";

/// Every tick while the ball is in flight and after the burst: the fine-particle outline of
/// the ball and of every piece, `t,id,k,x,y` (id 0 = the ball, 1.. = pieces in spawn order;
/// k = ring index, closed; y-down). `tools/splash/rings.py` draws it as a strip of snapshots.
pub fn record_rings(
    mut burst: ResMut<Burst>,
    ball: Res<Ball>,
    world: Res<VelloConstraintWorld>,
    walker_buf: Res<walker_control::plugin::WalkerTelemetryBuffer>,
    time: Res<Time<Fixed>>,
) {
    use std::io::Write;
    if ball.phase != Phase::Released && ball.phase != Phase::Burst {
        return;
    }
    let t = walker_buf.rows.len() as f32 * time.delta_secs();
    let mut out = String::new();
    let mut add = |id: usize, ring: &[vello_physics::soft_body::FineParticleInfo]| {
        for (k, p) in ring.iter().enumerate() {
            out.push_str(&format!("{t:.4},{id},{k},{:.2},{:.2}\n", p.pos.x, p.pos.y));
        }
    };
    if let Some(ring) = ball.entity.and_then(|e| world.fine_info(e)) {
        add(0, &ring);
    }
    for (i, e) in burst.pieces.iter().enumerate() {
        if let Some(ring) = world.fine_info(*e) {
            add(i + 1, &ring);
        }
    }
    let file = if burst.started {
        std::fs::OpenOptions::new()
            .append(true)
            .open(RINGS_CSV_PATH)
    } else {
        std::fs::File::create(RINGS_CSV_PATH)
            .and_then(|mut f| f.write_all(b"t,id,k,x,y\n").map(|_| f))
    };
    burst.started = true;
    if let Ok(mut f) = file {
        let _ = f.write_all(out.as_bytes());
    }
}

#[cfg(test)]
mod hit_response_tests {
    use super::*;

    fn e(n: u32) -> Entity {
        Entity::from_raw(n)
    }

    #[test]
    fn a_released_ball_hitting_another_character_gets_the_force() {
        assert_eq!(
            hit_response(Phase::Released, Some(e(1)), Some(e(2)), 3.0),
            Some(3.0)
        );
    }

    #[test]
    fn the_throwers_own_arm_is_never_amplified() {
        assert_eq!(
            hit_response(Phase::Released, Some(e(1)), Some(e(1)), 3.0),
            None
        );
    }

    #[test]
    fn a_held_ball_never_writes_an_override() {
        // The ball rides the hand before the throw; its contacts are the arm.
        assert_eq!(hit_response(Phase::Held, Some(e(1)), Some(e(2)), 3.0), None);
        assert_eq!(
            hit_response(Phase::Spawned, Some(e(1)), Some(e(2)), 3.0),
            None
        );
    }

    #[test]
    fn ground_and_wall_have_no_owner_and_are_untouched() {
        assert_eq!(hit_response(Phase::Released, Some(e(1)), None, 3.0), None);
    }

    #[test]
    fn a_free_ball_with_no_thrower_still_gets_the_force() {
        // `BALL_SPAWN`: a directly spawned snowball has no thrower, so the own-arm
        // skip cannot apply; a struck character still does.
        assert_eq!(
            hit_response(Phase::Released, None, Some(e(2)), 3.0),
            Some(3.0)
        );
    }

    #[test]
    fn a_free_ball_never_overrides_scenery() {
        assert_eq!(hit_response(Phase::Released, None, None, 3.0), None);
    }

    #[test]
    fn force_one_means_pure_physics() {
        assert_eq!(
            hit_response(Phase::Released, Some(e(1)), Some(e(2)), 1.0),
            None
        );
    }
}
