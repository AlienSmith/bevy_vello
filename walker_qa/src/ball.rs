//! A simple thing to throw: a circle soft-body collider held by one hand until the
//! clip's `release` event, then let go.
//!
//! `BALL=1` turns it on (`BALL_RADIUS` px, default 12; `BALL_HAND=right|left`,
//! default right, the pitch's throwing hand). It follows the pistol's recipe
//! (`game_lib::weapons`): the collider is registered as a part of the character and
//! bound to the hand particle and the elbow particle by two bilinear joints, so it is
//! carried by the skeleton (the skeleton drives it; it does not drag the arm). On the
//! release event both joints are removed by unregistering the part, and the ball
//! flies on the velocity the hand gave it.
//!
//! The ball is centred on the hand: its local x axis points elbow to hand at spawn,
//! the hand is at uv (0.5, 0.5), and the elbow sits `arm length / diameter` behind it.
//!
//! # A lumpy ball (`BALL_LUMP=<amp>`)
//! A thrown snowball is not a sphere. `BALL_LUMP` is the lump height as a fraction of
//! the radius (default `0` = off, and the circle SVG path is used unchanged). With it
//! set, the outline is generated **once at spawn** from the shared noise primitive
//! ([`walker_terrain::noise::Fbm`]): the field is sampled on the unit circle, so the
//! loop closes with no seam, and the points become a C1 quad loop through
//! [`walker_snow::fit::closed`] — the same midpoint-quad style the terrain colliders and
//! the burst pieces use. `BALL_LOBES` (default 3) is how many bumps fit around the
//! circumference and `BALL_SEED` (default 7) picks them; both are independent of the
//! terrain's `FBM_*`. The collider is then built directly (the burst's recipe) instead
//! of through `ColliderRoot`, and because the lumps make the shape asymmetric the hand
//! and elbow uv are derived from the generated bounding box rather than assumed to be
//! `(0.5, 0.5)` and `2 · radius`.
//!
//! # Aim assist (`BALL_TARGET=x,y`)
//! The flight is decided by the release velocity, and the clip gives a good coarse one.
//! With a target (physics coordinates, y down; the floor is about y 312) the ball's
//! direction is rotated, at its own speed, to the ballistic solution that reaches the
//! target, once, on the first tick the ball is free. The rotation is capped at
//! `BALL_AIM_MAX_DEG` (default 15) so it stays unobtrusive; a target needing more is
//! reached only as far as the cap allows. The change is applied as a one-off impulse
//! through the engine's collider-impulse event. The log reports the requested and the
//! achieved direction and where the ball actually crossed the target height.
//!
//! # Steering the throw itself (the default with a target)
//! Turning only the ball would leave the arm swinging one way and the ball leaving another,
//! so first the *animation* is steered: the throwing hand's clip path is rotated about the
//! shoulder (`mocap_throw_rot`, ramped in before the release and out after it), which turns
//! the hand's own release velocity. Measured on the pitch: the launch direction turns by
//! ~0.85 x the rotation, linearly, at the same speed. [`throw_steer`] inverts that for the
//! target from the pitch's natural release (constants below, measured at rotation 0);
//! `BALL_STEER_MAX_DEG` (default 30) caps the direction change asked of the arm. The
//! ball-side aim then only trims the remainder, so its cap defaults to 5 deg when the
//! steer is on. `BALL_STEER=0` leaves the arm alone and aims the ball only.
//!
//! Telemetry: `tmp/walker_qa/ball.csv` (`t,state,x,y,vx,vy`, px, px/s, physics y-down,
//! `t` on the walker CSV's clock).

use bevy::prelude::*;
use bevy_vello::collision::CollisionLayer;
use bevy_vello::{
    collision::{path_to_ccw_quad_path, VELLO_COLLISION_COOL_DOWN_TIME},
    integrations::{
        physics::{ColliderExternalImpulseEvent, VelloConstraintWorld, VelloParticle},
        svg_collider::{
            SvgColliderAsset, SvgColliderAssetManager, VelloColliderAssetMetaData, VelloImageAsset,
            VelloImageAssetManager, VelloImageAssetMetaData,
        },
    },
    vello::{
        kurbo::{self, Shape},
        peniko, Quad,
    },
    VelloCollider, VelloSceneBundle,
};
use game_lib::{
    flush_rows, CharacterPartEvent, ColliderRoot, Connectivity, LeftArmController,
    RightArmController,
};
use vello_physics::{
    generate_uvs, CollisionConstraintConfig, ConnectionConstraintInitConfig, SoftBodyInitConfig,
};
use walker_control::{
    plugin::{WalkerControlSet, WalkerTelemetryBuffer},
    walker::Walker,
};
use walker_snow::fit;
use walker_terrain::noise::Fbm;

use crate::env::{env_f32, env_flag};

const BALL_CSV_PATH: &str = "tmp/walker_qa/ball.csv";
/// The circle SVG's own radius; the transform scale maps it to `BALL_RADIUS`.
const SVG_RADIUS: f32 = 100.0;
const PART_ID: &str = "ball";
/// Samples around a `BALL_LUMP` outline. Also the quad count of its closed loop, so
/// the engine's fine ring is `2 · 16`: even and well above the 6 that
/// `burst::burst_ball` requires to fracture it.
const LUMP_SAMPLES: usize = 16;
/// `BALL_LUMP` is clamped here: past this the lobes start cutting into the ball and
/// the outline gets star-shaped, which the soft body does not like.
const LUMP_AMP_MAX: f32 = 0.35;

/// The pitch's natural release, measured at rotation 0 (`MOCAP_THROW_ROT=0`): the ball's
/// settled launch speed (px/s) and direction (deg below horizontal), the hand's position
/// at the release (physics px, y down), and how much of a hand-path rotation shows up as
/// a launch-direction change.
const NAT_SPEED: f32 = 1047.0;
const NAT_DIR_DEG: f32 = 9.2;
pub(crate) const NAT_POS: Vec2 = Vec2::new(187.0, 91.0);
const STEER_GAIN: f32 = 0.85;

fn steer_enabled() -> bool {
    env_flag("BALL") && std::env::var("BALL_TARGET").is_ok() && steer_switch_on()
}

/// `BALL_STEER=0` leaves the arm alone and aims the ball only.
pub(crate) fn steer_switch_on() -> bool {
    std::env::var("BALL_STEER").map_or(true, |v| v.trim() != "0")
}

/// The hand-path rotation (radians, positive toward the floor) that turns the pitch's
/// natural release toward `target`. Pure in `target` so the game scene can re-aim it
/// from the mouse every tick; `None` for a target behind the thrower, which is left
/// to the ball-side trim.
pub fn steer_for(gravity: f32, target: Vec2) -> Option<f32> {
    if target.x <= NAT_POS.x {
        return None;
    }
    let nat = NAT_DIR_DEG.to_radians();
    let v = Vec2::new(nat.cos(), nat.sin()) * NAT_SPEED;
    let max = env_f32("BALL_STEER_MAX_DEG").unwrap_or(30.0).to_radians();
    let (want, _) = aim_velocity(NAT_POS, v, target, gravity, max / STEER_GAIN);
    let change = want.y.atan2(want.x) - nat;
    Some((change / STEER_GAIN).clamp(-max / STEER_GAIN, max / STEER_GAIN))
}

/// The env-driven form, applied once at config build for `BALL_TARGET=...`.
pub fn throw_steer(gravity: f32) -> Option<f32> {
    if !steer_enabled() {
        return None;
    }
    let (x, y) = std::env::var("BALL_TARGET")
        .ok()?
        .split_once(',')
        .map(|(a, b)| (a.trim().parse::<f32>().ok(), b.trim().parse::<f32>().ok()))?;
    steer_for(gravity, Vec2::new(x?, y?))
}

/// A directly spawned snowball (`BALL_SPAWN=x,y` or `BALL_SPAWN=1`): a free
/// projectile that needs no hand and no clip release. Positions and targets are
/// physics coordinates (y down; the floor is about 312), velocities px/s.
///
/// - `BALL_SPAWN=x,y` spawns there; `BALL_SPAWN=1` spawns a default distance to
///   the character's right.
/// - `BALL_SPAWN_VEL=vx,vy` launches with that exact velocity.
/// - Otherwise the ball is aimed at `BALL_SPAWN_TARGET=x,y`, or at the
///   character's hip when no target is given, at `BALL_SPAWN_SPEED` (default 900).
/// - `BALL_SPAWN_DELAY=s` waits this long after the character exists (default
///   0.5 s: the walker drops from its spawn pose to the standing height in ~0.2 s,
///   and aiming during that drop misses the settled body).
///
/// A directly spawned ball has no thrower, so unless `BALL_LAYER` is set it takes
/// the `Enemy` layer (which collides with the scene's `Player` character).
#[derive(Clone, Copy, Debug)]
pub(crate) struct FreeSpawn {
    /// `None` = a default point relative to the character.
    pub(crate) pos: Option<Vec2>,
    pub(crate) vel: Option<Vec2>,
    pub(crate) target: Option<Vec2>,
    pub(crate) speed: f32,
    pub(crate) delay: f32,
}

fn parse_vec2(raw: &str) -> Option<Vec2> {
    let (x, y) = raw.trim().split_once(',')?;
    Some(Vec2::new(x.trim().parse().ok()?, y.trim().parse().ok()?))
}

fn env_vec2(key: &str) -> Option<Vec2> {
    parse_vec2(&std::env::var(key).ok()?)
}

fn free_spawn_from_env() -> Option<FreeSpawn> {
    let raw = std::env::var("BALL_SPAWN").ok()?;
    let raw = raw.trim();
    if raw.is_empty() || raw == "0" {
        return None;
    }
    Some(FreeSpawn {
        pos: parse_vec2(raw),
        vel: env_vec2("BALL_SPAWN_VEL"),
        target: env_vec2("BALL_SPAWN_TARGET"),
        speed: env_f32("BALL_SPAWN_SPEED").unwrap_or(900.0).max(1.0),
        delay: env_f32("BALL_SPAWN_DELAY").unwrap_or(0.5).max(0.0),
    })
}

pub struct BallPlugin;

impl Plugin for BallPlugin {
    fn build(&self, app: &mut App) {
        if !env_flag("BALL") {
            return;
        }
        let right = !std::env::var("BALL_HAND")
            .map(|v| v.trim() == "left")
            .unwrap_or(false);
        let target = std::env::var("BALL_TARGET").ok().and_then(|v| {
            let (x, y) = v.split_once(',')?;
            Some(Vec2::new(x.trim().parse().ok()?, y.trim().parse().ok()?))
        });
        // The ball carries its THROWER's layer (BALL_LAYER=player|enemy|...).
        // Pieces are always CollisionLayer::Piece: scenery only, never a character.
        // A directly spawned ball has no thrower: it defaults to `Enemy`, which
        // collides with the scene's `Player` character.
        let free_spawn = free_spawn_from_env();
        let collide_group = match std::env::var("BALL_LAYER").ok().as_deref() {
            Some("enemy") => CollisionLayer::Enemy,
            Some("player") => CollisionLayer::Player,
            Some(_) => CollisionLayer::Player,
            None if free_spawn.is_some() => CollisionLayer::Enemy,
            None => CollisionLayer::Player,
        };
        app.insert_resource(Ball {
            radius: env_f32("BALL_RADIUS").unwrap_or(12.0).max(2.0),
            collide_group,
            hit_force: env_f32("BALL_HIT_FORCE").unwrap_or(1.0).max(0.0),
            right,
            // A game scene starts empty-handed: the first ball appears with the
            // first pick, not at boot. A `BALL_SPAWN` scene spawns a free ball
            // directly instead of in the hand; every other scene keeps the startup ball.
            phase: if crate::game::enabled() || free_spawn.is_some() {
                Phase::Empty
            } else {
                Phase::Waiting
            },
            free_spawn,
            target,
            max_deg: env_f32("BALL_AIM_MAX_DEG")
                .unwrap_or(if steer_enabled() { 5.0 } else { 15.0 })
                .max(0.0),
            lump: env_f32("BALL_LUMP").unwrap_or(0.0).clamp(0.0, LUMP_AMP_MAX),
            lobes: env_f32("BALL_LOBES").unwrap_or(3.0).max(0.5),
            seed: env_f32("BALL_SEED").unwrap_or(7.0) as i32,
            centre_uv: Vec2::new(0.5, 0.5),
            ..default()
        })
        .add_systems(Startup, register_ball_assets)
        .add_systems(Last, flush_on_exit)
        .init_resource::<crate::burst::Burst>()
        .add_systems(
            FixedUpdate,
            rearm_for_next_clip
                .after(WalkerControlSet::Control)
                .before(WalkerControlSet::Actuate),
        )
        .add_systems(FixedUpdate, crate::burst::burst_ball.after(record_ball))
        .add_systems(
            FixedUpdate,
            crate::burst::watch_pieces.after(crate::burst::burst_ball),
        )
        .add_systems(
            FixedUpdate,
            crate::burst::record_rings
                .after(crate::burst::watch_pieces)
                .run_if(|| crate::burst::enabled()),
        )
        .add_systems(
            Update,
            (
                mark_ball_assets_loaded,
                spawn_free_ball,
                spawn_ball,
                attach_ball,
            )
                .chain(),
        )
        .add_systems(
            FixedUpdate,
            (release_ball, aim_ball, record_ball)
                .chain()
                .after(WalkerControlSet::Assemble),
        );
    }
}

#[derive(Default, PartialEq, Eq, Clone, Copy, Debug)]
pub(crate) enum Phase {
    /// A spawn is requested: `spawn_ball` will put the next ball in the hand.
    #[default]
    Waiting,
    Spawned,
    Held,
    Released,
    /// Split into pieces on a hard hit (`BALL_BURST=1`).
    Burst,
    /// Nothing in hand and none wanted: the game scene's empty-handed state
    /// (`GAME=1`, snowball count 0). Spawns stay suppressed until
    /// [`Ball::rearm_for_next_throw`].
    Empty,
}

#[derive(Resource, Default)]
pub(crate) struct Ball {
    pub(crate) radius: f32,
    /// Collision layer of the thrown snowball: its thrower's layer. A held ball
    /// shares its thrower's layer so it does not fight the hand, and a released
    /// one shares it so it cannot hit the thrower but can hit everyone else.
    pub(crate) collide_group: CollisionLayer,
    /// `velocity_scale` written into the struck side's [`CollisionOverride`] when
    /// the ball hits a character part. `1.0` = pure physics; larger scales the
    /// transferred momentum so a hit reads harder. This is the only response
    /// tweak; mass and explosion are left alone.
    pub(crate) hit_force: f32,
    pub(crate) right: bool,
    pub(crate) phase: Phase,
    pub(crate) entity: Option<Entity>,
    pub(crate) character: Option<Entity>,
    pub(crate) rows: Vec<String>,
    /// Aim target (physics coordinates, y down) and the cap on the steer.
    pub(crate) target: Option<Vec2>,
    pub(crate) max_deg: f32,
    /// Waiting for the ball to be free so the aim can be applied once.
    pub(crate) aim_pending: bool,
    /// Latest centre and finite-difference velocity (px, px/s, y down).
    pub(crate) centre: Vec2,
    pub(crate) vel: Vec2,
    pub(crate) prev_vel: Vec2,
    /// The velocity the aim asked for, to report what was achieved.
    pub(crate) wanted_vel: Option<Vec2>,
    pub(crate) aim_tick: u32,
    /// Ticks since the ball stopped being a part of the character.
    pub(crate) aim_tick_free: u32,
    pub(crate) crossed: bool,
    /// Lump height as a fraction of the radius. `0` keeps the circle SVG.
    pub(crate) lump: f32,
    /// Base bumps around the lumpy circumference.
    pub(crate) lobes: f32,
    /// The noise seed behind a lumpy outline.
    pub(crate) seed: i32,
    /// The generated outline's area in px² (`0` until spawned; the circle path
    /// leaves it at `0` and callers fall back to `π r²`).
    pub(crate) outline_area: f32,
    /// Where the hand sits in the ball's uv space. `(0.5, 0.5)` for the symmetric
    /// circle; derived from the bounding box for a lumpy outline.
    pub(crate) centre_uv: Vec2,
    /// Snow px² this ball will hand back to the layer, set by the pick that made it
    /// (`GAME=1`). `0` keeps the geometric budget: `outline_area` if the shape was
    /// generated, else `π r²`.
    pub(crate) snow_area: f32,
    /// A pending direct spawn (`BALL_SPAWN`), taken once the free ball is spawned.
    pub(crate) free_spawn: Option<FreeSpawn>,
    /// Seconds waited toward `FreeSpawn::delay`.
    pub(crate) free_spawn_wait: f32,
}

impl Ball {
    /// The area this ball owes the snow layer: what the scoop took, else its own.
    /// The area this ball owes the snow layer: what the scoop took, else its own.
    pub(crate) fn deposit_area(&self) -> f32 {
        if self.snow_area > 0.0 {
            self.snow_area
        } else if self.outline_area > 0.0 {
            self.outline_area
        } else {
            std::f32::consts::PI * self.radius * self.radius
        }
    }

    /// Put the ball out of existence and ask for a fresh one: the game scene's
    /// throw (the entity is already gone, burst or released) and the start of a
    /// pick-up animation (the hand must read as empty while it reaches down).
    ///
    /// Every per-ball latch has to come back here too, or the second throw
    /// inherits the first one's aim, telemetry and burst state.
    pub(crate) fn rearm_for_next_throw(&mut self) {
        self.entity = None;
        self.character = None;
        self.phase = Phase::Waiting;
        self.outline_area = 0.0;
        self.centre_uv = Vec2::new(0.5, 0.5);
        self.aim_pending = false;
        self.aim_tick = 0;
        self.aim_tick_free = 0;
        self.crossed = false;
        self.wanted_vel = None;
        self.centre = Vec2::ZERO;
        self.vel = Vec2::ZERO;
        self.prev_vel = Vec2::ZERO;
    }

    /// Empty-handed: no entity, and no spawn requested.
    pub(crate) fn withdraw(&mut self) {
        self.entity = None;
        self.character = None;
        self.phase = Phase::Empty;
        self.outline_area = 0.0;
        self.snow_area = 0.0;
        self.aim_pending = false;
        self.crossed = false;
        self.wanted_vel = None;
    }
}

fn register_ball_assets(
    mut colliders: ResMut<SvgColliderAssetManager>,
    mut images: ResMut<VelloImageAssetManager>,
    server: Res<AssetServer>,
) {
    colliders.push(
        server.load("colliders/ball.collider.svg"),
        VelloColliderAssetMetaData::default(),
        "ball.collider.svg",
    );
    for name in ["ammo_albedo.png", "ammo_normal.png"] {
        images.push(
            server.load(format!("image/{name}")),
            VelloImageAssetMetaData::default(),
            name,
        );
    }
}

fn mark_ball_assets_loaded(
    mut sc: EventReader<AssetEvent<SvgColliderAsset>>,
    mut im: EventReader<AssetEvent<VelloImageAsset>>,
    mut colliders: ResMut<SvgColliderAssetManager>,
    mut images: ResMut<VelloImageAssetManager>,
) {
    for e in sc.read() {
        if let AssetEvent::LoadedWithDependencies { id } = e {
            colliders.mark_as_loaded(id);
        }
    }
    for e in im.read() {
        if let AssetEvent::LoadedWithDependencies { id } = e {
            images.mark_as_loaded(id);
        }
    }
}

fn pt(p: Vec2) -> kurbo::Point {
    kurbo::Point::new(p.x as f64, p.y as f64)
}

/// The lumpy snowball outline, generated once: control points around the origin and
/// the polygon area they enclose, in px².
///
/// The noise is sampled on the unit circle, so θ = 0 and θ = 2π land on the same
/// noise coordinate and the loop closes with no seam. The radius only scales the
/// result, so a small and a large ball get the same relative lumpiness.
fn lumpy_outline(radius: f32, amp: f32, lobes: f32, seed: i32) -> (Vec<Vec2>, f32) {
    let points = Fbm::lobed(seed, lobes).lumpy_circle(radius, amp, LUMP_SAMPLES);
    let pts: Vec<Vec2> = points.iter().map(|p| Vec2::new(p[0], p[1])).collect();
    let area = fit::closed_area(&pts).abs();
    (pts, area)
}

/// The control points as a closed C1 quad path: the chain runs through the segment
/// midpoints with each vertex as a control point, the same construction the terrain
/// colliders and the burst pieces use (`walker_snow::fit::closed`).
fn outline_path(points: &[Vec2]) -> kurbo::BezPath {
    let quads = fit::closed(points);
    let mut path = kurbo::BezPath::new();
    if let Some(first) = quads.first() {
        path.move_to(pt(first[0]));
        for q in &quads {
            path.quad_to(pt(q[1]), pt(q[2]));
        }
        path.close_path();
    }
    path
}

/// Where the hand and the elbow bind a ball of local width `width`, centred at uv
/// `centre`. The elbow is `arm_len` behind the hand along u, and the bilinear uv
/// spans the bounding box, so the denominator is the width — `2 · radius` for the
/// circle, the generated bbox for a lumpy outline.
fn bind_uvs(centre: Vec2, arm_len: f32, width: f32) -> (Vec2, Vec2) {
    let w = width.max(1.0);
    (centre, Vec2::new(centre.x - arm_len / w, centre.y))
}

/// The hand and elbow particle entities of the chosen arm (`[2]` elbow, `[3]` hand).
fn arm_particles(
    right: bool,
    r: Option<&RightArmController>,
    l: Option<&LeftArmController>,
) -> Option<[Entity; 2]> {
    if right {
        r.map(|c| [c.particles[2], c.particles[3]])
    } else {
        l.map(|c| [c.particles[2], c.particles[3]])
    }
}

/// A **scripted** scene that plays the clip more than once replays the throw: a
/// `{ "mocap": { "dur": N } }` cell after a stand gap enters `LocoMode::Mocap`
/// again, and the thrower needs a fresh ball in hand for it. The first clip still
/// has the startup ball (`Held`), so only a spent one (released or burst) asks
/// for the next — `ball.character` is `Some` for a hand-thrown ball and `None`
/// for a `BALL_SPAWN` free one, which is left alone.
///
/// A ball that never burst (it missed the wall and is still flying, or rolled
/// to rest) is despawned here: it has already left the hand, so killing it at the
/// next throw leaves the hand free and only one ball live at a time. The game
/// scene owns its own re-arm (`game::game_step`), so this is skipped there.
fn rearm_for_next_clip(
    mut commands: Commands,
    mut ball: ResMut<Ball>,
    mut burst: ResMut<crate::burst::Burst>,
    walkers: Query<&Walker>,
    alive: Query<Entity>,
    mut was_mocap: Local<bool>,
) {
    if crate::game::enabled() {
        return;
    }
    let in_mocap = walkers
        .iter()
        .any(|w| w.state.mode == walker_control::control::LocoMode::Mocap);
    let entered = in_mocap && !*was_mocap;
    *was_mocap = in_mocap;
    if !entered {
        return;
    }
    if ball.character.is_none() || !matches!(ball.phase, Phase::Released | Phase::Burst) {
        return;
    }
    if let Some(entity) = ball.entity {
        if alive.get(entity).is_ok() {
            commands.entity(entity).despawn();
        }
    }
    // The next throw is a new shot: the burst's once-per-ball latches (including
    // the "already split" gate) must be clean or the second hit is ignored.
    burst.reset_shot();
    ball.snow_area = 0.0;
    ball.rearm_for_next_throw();
    info!("ball: re-armed for the next throw");
}

/// Spawn the ball on the hand once the rig and the assets are ready. Vello is y-down,
/// Bevy y-up: the spawn transform is in Bevy space.
fn spawn_ball(
    mut commands: Commands,
    mut ball: ResMut<Ball>,
    colliders: Res<SvgColliderAssetManager>,
    images: Res<VelloImageAssetManager>,
    image_assets: Res<Assets<VelloImageAsset>>,
    chars: Query<
        (
            Entity,
            Option<&RightArmController>,
            Option<&LeftArmController>,
        ),
        With<Walker>,
    >,
    particles: Query<&VelloParticle>,
) {
    if ball.phase != Phase::Waiting || !colliders.all_loaded() || !images.all_loaded() {
        return;
    }
    let Some((character, r, l)) = chars.iter().next() else {
        return;
    };
    let Some([elbow, hand]) = arm_particles(ball.right, r, l) else {
        return;
    };
    let (Ok(e), Ok(h)) = (particles.get(elbow), particles.get(hand)) else {
        return;
    };
    let (e, h) = (e.particle.pos, h.particle.pos);
    let (e, h) = (Vec2::new(e.x, -e.y), Vec2::new(h.x, -h.y));
    let dir = (h - e).normalize_or_zero();
    let angle = dir.y.atan2(dir.x);
    let cfg = SoftBodyInitConfig::default();
    let entity = if ball.lump > 0.0 {
        // The generated outline is already at world radius, so the transform carries
        // no scale and the collider is built directly — the burst's recipe. Only
        // `assemble_collider` reads `ColliderRoot`, and `attach_ball` needs just the
        // `VelloCollider`, so nothing downstream notices the difference.
        let (points, area) = lumpy_outline(ball.radius, ball.lump, ball.lobes, ball.seed);
        let path = path_to_ccw_quad_path(&outline_path(&points));
        let rect = path.bounding_box();
        let brush = if crate::snow::enabled() {
            peniko::Brush::Solid(crate::snow::snow_fill())
        } else {
            let Some(brush) = crate::burst::pbr_brush(&images, &image_assets) else {
                return; // textures not ready; retried next frame
            };
            brush
        };
        let uvs = Some(generate_uvs(&path, &rect));
        let place = Transform {
            translation: h.extend(0.0),
            rotation: Quat::from_rotation_z(angle),
            scale: Vec3::ONE,
        };
        ball.outline_area = area;
        // The lumps make the bbox asymmetric, so the local origin (the hand particle)
        // is not at uv (0.5, 0.5): derive it from the same rect `generate_uvs` used.
        ball.centre_uv = Vec2::new(
            -rect.x0 as f32 / rect.width() as f32,
            -rect.y0 as f32 / rect.height() as f32,
        );
        commands
            .spawn((
                VelloSceneBundle::default(),
                VelloCollider::new(
                    &path,
                    Some(Quad::from_rect(rect)),
                    &rect,
                    Vec2::ZERO,
                    brush,
                    cfg.total_inv_mass,
                    true,
                    uvs,
                    Some(cfg),
                    Some(CollisionConstraintConfig::default()),
                    // The thrower's layer: `Player` by default, so the ball does not
                    // collide with the player's own parts and cannot fight the hand.
                    // A scene throwing at a player sets `BALL_LAYER=enemy`.
                    ball.collide_group,
                    place,
                    VELLO_COLLISION_COOL_DOWN_TIME,
                ),
            ))
            .id()
    } else {
        // The circle path: the SVG is radius 100, so the size rides on the transform
        // scale and the collider is assembled by `ColliderRoot`'s observer.
        let scale = ball.radius / SVG_RADIUS;
        let transform = Transform {
            translation: h.extend(0.0),
            rotation: Quat::from_rotation_z(angle),
            scale: Vec3::new(scale, scale, 1.0),
        };
        commands
            .spawn((
                VelloSceneBundle::default(),
                ColliderRoot {
                    svg_asset_id: "ball.collider.svg".to_string(),
                    albedo_asset_id: "ammo_albedo.png".to_string(),
                    normal_asset_id: "ammo_normal.png".to_string(),
                    metallic: 0.9,
                    roughness: 0.2,
                    softbody_config: cfg,
                    collision_config: CollisionConstraintConfig::default(),
                    soft_body_init_transform: transform,
                    initial_velocity: Vec2::ZERO,
                    // See the lumpy branch: `BALL_LAYER`, default `player`.
                    collision_group: ball.collide_group,
                    collision_inverse_mass: cfg.total_inv_mass,
                },
            ))
            .id()
    };
    observe_ball(&mut commands, entity);
    ball.entity = Some(entity);
    ball.character = Some(character);
    ball.phase = Phase::Spawned;
    if ball.lump > 0.0 {
        info!(
            "ball: spawned lumpy (radius {:.0} px, amp {:.2}, lobes {:.1}, seed {}, area {:.0} px², {} quads) on the {} hand at ({:.0}, {:.0})",
            ball.radius,
            ball.lump,
            ball.lobes,
            ball.seed,
            ball.outline_area,
            LUMP_SAMPLES,
            if ball.right { "right" } else { "left" },
            h.x,
            -h.y
        );
    } else {
        info!(
            "ball: spawned (radius {:.0} px) on the {} hand at ({:.0}, {:.0})",
            ball.radius,
            if ball.right { "right" } else { "left" },
            h.x,
            -h.y
        );
    }
}

/// Install the observers every snowball carries: the burst trigger, the snow
/// deposit and the character-hit response. Shared by the hand-held and directly
/// spawned (`BALL_SPAWN`) paths so they behave identically on impact.
fn observe_ball(commands: &mut Commands, entity: Entity) {
    if crate::burst::enabled() {
        commands.entity(entity).observe(crate::burst::on_ball_hit);
    }
    if crate::snow::enabled() {
        commands.entity(entity).observe(crate::snow::on_snow_hit);
    }
    // A hit on a character part gets the game-feel response (`BALL_HIT_FORCE`).
    // Always installed: it is a no-op at force 1.0 and when the other side is
    // not a character part.
    commands
        .entity(entity)
        .observe(crate::burst::on_hit_character);
}

/// The low-arc launch velocity (physics px/s, y down) that sends a projectile
/// from `p` to `target` at `speed` under gravity `g`. `None` when the target is
/// out of range.
fn ballistic_launch(p: Vec2, target: Vec2, speed: f32, g: f32) -> Option<Vec2> {
    let dx = target.x - p.x;
    let dy = target.y - p.y;
    let s = if dx < 0.0 { -1.0 } else { 1.0 };
    let d = dx.abs();
    if d < 1e-3 || g <= 0.0 {
        return (target - p).try_normalize().map(|dir| dir * speed);
    }
    // dy = d*u + k(1 + u²), u = tan(angle below horizontal).
    let k = g * d * d / (2.0 * speed * speed);
    let disc = d * d - 4.0 * k * (k - dy);
    if disc < 0.0 {
        return None;
    }
    let u = (-d + disc.sqrt()) / (2.0 * k);
    let cos = 1.0 / (1.0 + u * u).sqrt();
    Some(Vec2::new(s * speed * cos, speed * u * cos))
}

/// Spawn a free snowball (`BALL_SPAWN`) instead of the hand-held one: a soft-body
/// collider at the chosen point, launched at the character (or with an explicit
/// velocity/target). The observers are the same as the thrown ball's, so a hit
/// runs the `BALL_HIT_FORCE` response and, with `BALL_BURST`/`SNOW`, the burst
/// and deposit paths. It has no thrower (`ball.character = None`), which is why
/// the response allows an ownerless ball to hit a character.
fn spawn_free_ball(
    mut commands: Commands,
    mut ball: ResMut<Ball>,
    time: Res<Time>,
    colliders: Res<SvgColliderAssetManager>,
    images: Res<VelloImageAssetManager>,
    image_assets: Res<Assets<VelloImageAsset>>,
    world: Res<VelloConstraintWorld>,
    walkers: Query<&Walker>,
) {
    let Some(spec) = ball.free_spawn else {
        return;
    };
    if !colliders.all_loaded() || !images.all_loaded() {
        return;
    }
    // The observer's `dt` is 0 on a just-attached Walker (`fiction = default()`):
    // its hip is still the origin, and aiming from there would throw the ball at
    // (0, 0) instead of at the body. Wait for the first real observation.
    let hip = walkers
        .iter()
        .find(|w| w.fiction().dt > 0.0)
        .map(|w| w.fiction().hip);
    // Auto-aim and a default spawn point both need the character.
    let needs_hip = spec.pos.is_none() || (spec.vel.is_none() && spec.target.is_none());
    if needs_hip && hip.is_none() {
        return;
    }
    ball.free_spawn_wait += time.delta_secs();
    if ball.free_spawn_wait < spec.delay {
        return;
    }
    let target = spec
        .target
        .or_else(|| spec.vel.is_none().then_some(hip).flatten());
    let Some(pos) = spec
        .pos
        .or_else(|| hip.map(|h| h + Vec2::new(360.0, -40.0)))
    else {
        return;
    };
    let vel = match spec.vel {
        Some(v) => v,
        None => {
            let Some(target) = target else { return };
            let Some(v) = ballistic_launch(pos, target, spec.speed, world.gravity().length())
            else {
                warn!(
                    "ball: BALL_SPAWN cannot reach ({:.0}, {:.0}) from ({:.0}, {:.0}) at {:.0} px/s",
                    target.x, target.y, pos.x, pos.y, spec.speed
                );
                return;
            };
            v
        }
    };
    ball.free_spawn = None;
    ball.free_spawn_wait = 0.0;
    ball.outline_area = 0.0;
    ball.centre_uv = Vec2::new(0.5, 0.5);
    ball.snow_area = 0.0;
    ball.aim_pending = false;
    ball.target = None;
    ball.crossed = false;
    let cfg = SoftBodyInitConfig::default();
    // Physics y-down -> Bevy y-up for both the spawn transform and the velocity
    // (both `VelloCollider::new` and `ColliderRoot` take Bevy-space values).
    let place = Vec3::new(pos.x, -pos.y, 0.0);
    let vel_bevy = Vec2::new(vel.x, -vel.y);
    let entity = if ball.lump > 0.0 {
        let (points, area) = lumpy_outline(ball.radius, ball.lump, ball.lobes, ball.seed);
        let path = path_to_ccw_quad_path(&outline_path(&points));
        let rect = path.bounding_box();
        let brush = if crate::snow::enabled() {
            peniko::Brush::Solid(crate::snow::snow_fill())
        } else {
            let Some(brush) = crate::burst::pbr_brush(&images, &image_assets) else {
                return; // textures not ready; retried next frame
            };
            brush
        };
        let uvs = Some(generate_uvs(&path, &rect));
        ball.outline_area = area;
        commands
            .spawn((
                VelloSceneBundle::default(),
                VelloCollider::new(
                    &path,
                    Some(Quad::from_rect(rect)),
                    &rect,
                    vel_bevy,
                    brush,
                    cfg.total_inv_mass,
                    true,
                    uvs,
                    Some(cfg),
                    Some(CollisionConstraintConfig::default()),
                    ball.collide_group,
                    Transform {
                        translation: place,
                        ..default()
                    },
                    VELLO_COLLISION_COOL_DOWN_TIME,
                ),
            ))
            .id()
    } else {
        let scale = ball.radius / SVG_RADIUS;
        commands
            .spawn((
                VelloSceneBundle::default(),
                ColliderRoot {
                    svg_asset_id: "ball.collider.svg".to_string(),
                    albedo_asset_id: "ammo_albedo.png".to_string(),
                    normal_asset_id: "ammo_normal.png".to_string(),
                    metallic: 0.9,
                    roughness: 0.2,
                    softbody_config: cfg,
                    collision_config: CollisionConstraintConfig::default(),
                    soft_body_init_transform: Transform {
                        translation: place,
                        scale: Vec3::new(scale, scale, 1.0),
                        ..default()
                    },
                    initial_velocity: vel_bevy,
                    collision_group: ball.collide_group,
                    collision_inverse_mass: cfg.total_inv_mass,
                },
            ))
            .id()
    };
    observe_ball(&mut commands, entity);
    ball.entity = Some(entity);
    ball.character = None;
    ball.phase = Phase::Released;
    ball.vel = Vec2::ZERO;
    ball.prev_vel = Vec2::ZERO;
    info!(
        "ball: spawned free at ({:.0}, {:.0}) with velocity ({:.0}, {:.0}) px/s{}",
        pos.x,
        pos.y,
        vel.x,
        vel.y,
        target.map_or_else(String::new, |t| format!(" toward ({:.0}, {:.0})", t.x, t.y))
    );
}

/// Once the collider exists, register it as a part and bind it to hand and elbow.
fn attach_ball(
    mut ball: ResMut<Ball>,
    mut events: EventWriter<CharacterPartEvent>,
    colliders: Query<&VelloCollider>,
    chars: Query<(Option<&RightArmController>, Option<&LeftArmController>)>,
    particles: Query<&VelloParticle>,
) {
    let (Phase::Spawned, Some(entity), Some(character)) = (ball.phase, ball.entity, ball.character)
    else {
        return;
    };
    let Ok(collider) = colliders.get(entity) else {
        return;
    };
    let Ok((r, l)) = chars.get(character) else {
        return;
    };
    let Some([elbow, hand]) = arm_particles(ball.right, r, l) else {
        return;
    };
    let (Ok(e), Ok(h)) = (particles.get(elbow), particles.get(hand)) else {
        return;
    };
    let arm_len = (h.particle.pos - e.particle.pos).length();
    let (hand_name, elbow_name) = if ball.right {
        ("PRLA", "P13")
    } else {
        ("PLLA", "P10")
    };
    // The hand is the centre of the ball; the elbow is `arm_len` behind it along u.
    // The circle path keeps its original literal expression so the documented
    // throw baselines stay bit-identical; the lumpy one measures its own bbox.
    let (hand_uv, elbow_uv) = if ball.lump > 0.0 {
        bind_uvs(ball.centre_uv, arm_len, collider.initial_scale.x)
    } else {
        (
            Vec2::new(0.5, 0.5),
            Vec2::new(0.5 - arm_len / (2.0 * ball.radius), 0.5),
        )
    };
    events.write(CharacterPartEvent::RegisterPart {
        character,
        entity,
        path_id: PART_ID.to_string(),
    });
    for (id, bone, uv) in [
        ("ball_hand", hand_name, hand_uv),
        ("ball_elbow", elbow_name, elbow_uv),
    ] {
        events.write(CharacterPartEvent::AddJoint {
            character,
            path_id: id.to_string(),
            config: ConnectionConstraintInitConfig::Bilinear(
                bone.to_string(),
                PART_ID.to_string(),
                0.0,
                Some(uv),
            ),
        });
    }
    ball.phase = Phase::Held;
    info!("ball: attached to {hand_name} + {elbow_name} (arm {arm_len:.0} px)");
}

/// On the release event of the holding hand: unregister the part, which removes
/// both joints and leaves a free soft body.
fn release_ball(
    mut ball: ResMut<Ball>,
    walkers: Query<&Walker>,
    mut events: EventWriter<CharacterPartEvent>,
) {
    let (Phase::Held, Some(entity), Some(character)) = (ball.phase, ball.entity, ball.character)
    else {
        return;
    };
    let limb = if ball.right { 1u8 } else { 0u8 };
    let Ok(w) = walkers.get(character) else {
        return;
    };
    let hit = w
        .fired
        .iter()
        .find(|f| f.kind == walker_mocap::EventKind::Release && f.limb == Some(limb));
    if let Some(f) = hit {
        events.write(CharacterPartEvent::UnregisterPart {
            character,
            part: entity,
        });
        ball.phase = Phase::Released;
        ball.aim_pending = ball.target.is_some();
        info!(
            "ball: released at clip t {:.2} s, hand speed {:.0} px/s",
            f.clip_t,
            f.hand_speed()
        );
    }
}

/// Rotate `v` (at its own speed) to the ballistic direction that reaches `target`
/// from `p`, limited to `max_rad` from the current direction. Positions in physics
/// coordinates (y down), `g` the downward acceleration. Returns the new velocity and
/// whether the target was reachable at this speed (when it is not, the direction of
/// maximum range is aimed at, still within the cap).
fn aim_velocity(p: Vec2, v: Vec2, target: Vec2, g: f32, max_rad: f32) -> (Vec2, bool) {
    let speed = v.length();
    if speed < 1.0 || g <= 0.0 {
        return (v, false);
    }
    let sx = if (target.x - p.x).abs() > 1e-3 {
        (target.x - p.x).signum()
    } else {
        v.x.signum()
    };
    let (dx, dy) = ((target.x - p.x).abs().max(1.0), target.y - p.y);
    // Angle below horizontal, towards the target side.
    let current = v.y.atan2(v.x * sx);
    // dy = dx*u + k (1 + u^2), u = tan(angle), k = g dx^2 / (2 speed^2).
    let k = g * dx * dx / (2.0 * speed * speed);
    let disc = dx * dx - 4.0 * k * (k - dy);
    let (wanted, reachable) = if disc < 0.0 {
        ((-dx / (2.0 * k)).atan(), false)
    } else {
        let r = disc.sqrt();
        let (a, b) = (
            ((-dx + r) / (2.0 * k)).atan(),
            ((-dx - r) / (2.0 * k)).atan(),
        );
        (
            if (a - current).abs() <= (b - current).abs() {
                a
            } else {
                b
            },
            true,
        )
    };
    let angle = current + (wanted - current).clamp(-max_rad, max_rad);
    (Vec2::new(angle.cos() * sx, angle.sin()) * speed, reachable)
}

/// The x at which a ball launched from `p` with `v` reaches height `y` on the way down.
fn landing_x(p: Vec2, v: Vec2, y: f32, g: f32) -> Option<f32> {
    let (a, c) = (g * 0.5, p.y - y);
    let disc = v.y * v.y - 4.0 * a * c;
    (disc >= 0.0).then(|| p.x + v.x * ((-v.y + disc.sqrt()) / (2.0 * a)))
}

/// Apply the aim once, on the first tick the ball is no longer a part of the
/// character (the unregister was processed), as a velocity change `dv` delivered
/// as an impulse `dv / inv_mass` on each frame particle.
fn aim_ball(
    mut ball: ResMut<Ball>,
    attached: Query<(), With<Connectivity>>,
    colliders: Query<&VelloCollider>,
    world: Res<VelloConstraintWorld>,
    time: Res<Time<Fixed>>,
    mut impulses: EventWriter<ColliderExternalImpulseEvent>,
) {
    let (Some(entity), Some(target)) = (ball.entity, ball.target) else {
        return;
    };
    // Free of the character AND in pure ballistic flight: for a couple of ticks after
    // the release the joints are still carrying (and accelerating) the ball, and a
    // velocity measured then is not the one it flies away with.
    let dt = time.delta_secs();
    let accel = (ball.vel - ball.prev_vel) / dt;
    let ballistic = ball.aim_tick_free >= 1
        && (accel - world.gravity()).length() < 0.1 * world.gravity().length();
    if !attached.contains(entity) {
        ball.aim_tick_free += 1;
    }
    if ball.aim_pending && !attached.contains(entity) && ballistic {
        let Ok(c) = colliders.get(entity) else { return };
        let g = world.gravity().length();
        let (want, reachable) =
            aim_velocity(ball.centre, ball.vel, target, g, ball.max_deg.to_radians());
        let dv = want - ball.vel;
        let mut impulse = [Vec2::ZERO; 4];
        for (i, p) in c.frame_particles.iter().enumerate().take(4) {
            if p.inv_mass > 0.0 {
                impulse[i] = dv / p.inv_mass;
            }
        }
        impulses.write(ColliderExternalImpulseEvent { entity, impulse });
        let deg = |v: Vec2| v.y.atan2(v.x.abs()).to_degrees();
        info!(
            "ball: aim at ({:.0}, {:.0}): {} speed {:.0} px/s, direction {:.1} -> {:.1} deg below horizontal (cap {:.0}), predicted landing x {}",
            target.x,
            target.y,
            if reachable { "reachable at" } else { "OUT OF RANGE at" },
            ball.vel.length(),
            deg(ball.vel),
            deg(want),
            ball.max_deg,
            landing_x(ball.centre, want, target.y, g).map_or("none".into(), |x| format!("{x:.0}")),
        );
        ball.wanted_vel = Some(want);
        ball.aim_pending = false;
        ball.aim_tick = 0;
    } else if ball.wanted_vel.is_some() {
        ball.aim_tick += 1;
        if ball.aim_tick == 4 {
            let want = ball.wanted_vel.unwrap();
            info!(
                "ball: 4 ticks after the aim: wanted v ({:.0}, {:.0}), measured ({:.0}, {:.0})",
                want.x, want.y, ball.vel.x, ball.vel.y
            );
        }
    }
}

/// One row per walker tick once the ball exists: centre from the frame corners,
/// velocity by differencing the centre.
fn record_ball(
    mut ball: ResMut<Ball>,
    colliders: Query<&VelloCollider>,
    walker_buf: Res<WalkerTelemetryBuffer>,
    time: Res<Time<Fixed>>,
    mut prev: Local<Option<(Entity, Vec2)>>,
    mut last_flushed: Local<usize>,
) {
    let Some(entity) = ball.entity else { return };
    let Ok(c) = colliders.get(entity) else { return };
    let n = c.frame_particles.len() as f32;
    let centre = c.frame_particles.iter().map(|p| p.pos).sum::<Vec2>() / n;
    let dt = time.delta_secs();
    // Keyed by entity: a respawned ball must not inherit the dead one's centre,
    // or the first tick reports a teleport as a velocity.
    let v = prev
        .filter(|(e, _)| *e == entity)
        .map(|(_, p)| (centre - p) / dt)
        .unwrap_or(Vec2::ZERO);
    *prev = Some((entity, centre));
    ball.centre = centre;
    ball.prev_vel = ball.vel;
    ball.vel = v;
    if let (Some(target), Phase::Released, false) = (ball.target, ball.phase, ball.crossed) {
        if v.y > 0.0 && centre.y >= target.y {
            ball.crossed = true;
            info!(
                "ball: reached the target height {:.0} at x {:.0} (target x {:.0}, miss {:+.0} px)",
                target.y,
                centre.x,
                target.x,
                centre.x - target.x
            );
        }
    }
    let t = walker_buf.rows.len() as f32 * dt;
    let state = match ball.phase {
        Phase::Held => "held",
        Phase::Released => "flying",
        Phase::Burst => "burst",
        _ => "spawned",
    };
    ball.rows.push(format!(
        "{t:.4},{state},{:.2},{:.2},{:.1},{:.1}",
        centre.x, centre.y, v.x, v.y
    ));
    if ball.rows.len() >= *last_flushed + 90 {
        flush_rows(BALL_CSV_PATH, "t,state,x,y,vx,vy", &ball.rows);
        *last_flushed = ball.rows.len();
    }
}

/// The last rows, written when the scripted run ends the app.
fn flush_on_exit(mut exit: EventReader<AppExit>, ball: Res<Ball>) {
    if exit.read().next().is_some() && !ball.rows.is_empty() {
        flush_rows(BALL_CSV_PATH, "t,state,x,y,vx,vy", &ball.rows);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const G: f32 = 980.0;
    const P: Vec2 = Vec2::new(187.0, 91.0);
    const V: Vec2 = Vec2::new(1034.0, 179.0);

    fn deg_below(v: Vec2) -> f32 {
        v.y.atan2(v.x.abs()).to_degrees()
    }

    #[test]
    fn the_lumpy_outline_is_seeded_and_stable() {
        let a = lumpy_outline(12.0, 0.22, 3.0, 7);
        let b = lumpy_outline(12.0, 0.22, 3.0, 7);
        assert_eq!(a.0, b.0, "same seed must give the same ball");
        assert_eq!(a.1, b.1);
        let c = lumpy_outline(12.0, 0.22, 3.0, 8);
        assert_ne!(a.0, c.0, "a different seed must differ");
    }

    #[test]
    fn the_lump_stays_within_its_amplitude() {
        let (pts, area) = lumpy_outline(12.0, 0.3, 3.0, 7);
        assert_eq!(pts.len(), LUMP_SAMPLES);
        for p in &pts {
            let r = p.length();
            assert!(
                r > 12.0 * (1.0 - 0.3) - 1e-3 && r < 12.0 * (1.0 + 0.3) + 1e-3,
                "radius {r} outside the band"
            );
        }
        assert!(area > 0.0, "{area}");
    }

    #[test]
    fn the_lumpy_loop_closes_and_feeds_an_even_ring() {
        use bevy_vello::vello::kurbo::PathEl;
        let (pts, _) = lumpy_outline(12.0, 0.22, 3.0, 7);
        let path = path_to_ccw_quad_path(&outline_path(&pts));
        let mut start = None;
        let mut end = None;
        let mut quads = 0;
        for el in path.elements() {
            match el {
                PathEl::MoveTo(p) => start = Some(*p),
                PathEl::QuadTo(_, q) => {
                    quads += 1;
                    end = Some(*q);
                }
                other => panic!("the engine wants a quad-only loop, got {other:?}"),
            }
        }
        assert_eq!(quads, LUMP_SAMPLES);
        assert_eq!(start, end, "the outline must close");
        // `burst_ball` bails unless the fine ring has an even length of at least 6;
        // the engine puts two particles on every quad segment.
        assert!(quads * 2 >= 6 && (quads * 2).is_multiple_of(2));
    }

    #[test]
    fn the_lumpy_area_tracks_the_circle() {
        let ideal = std::f32::consts::PI * 12.0 * 12.0;
        let (_, flat) = lumpy_outline(12.0, 0.0, 3.0, 7);
        assert!(
            ((flat - ideal) / ideal).abs() < 0.03,
            "flat outline {flat} vs circle {ideal}"
        );
        let (_, lumpy) = lumpy_outline(12.0, 0.22, 3.0, 7);
        assert!(
            ((lumpy - ideal) / ideal).abs() < 0.1,
            "lumpy outline {lumpy} vs circle {ideal}"
        );
    }

    #[test]
    fn the_bind_uv_matches_the_circle_formula() {
        // The circle branch of `attach_ball` still uses `0.5 - arm_len / (2 * radius)`
        // literally; this pins `bind_uvs` to the same numbers so the lumpy path is the
        // only thing that changes.
        let (hand, elbow) = bind_uvs(Vec2::new(0.5, 0.5), 40.0, 24.0);
        assert_eq!(hand, Vec2::new(0.5, 0.5));
        assert!((elbow.x - (0.5 - 40.0 / 24.0)).abs() < 1e-6, "{elbow}");
        assert_eq!(elbow.y, 0.5);
    }

    #[test]
    fn a_target_on_the_natural_arc_needs_no_steer() {
        // The natural landing of this throw at the floor height.
        let x = landing_x(P, V, 300.0, G).unwrap();
        let (v, ok) = aim_velocity(P, V, Vec2::new(x, 300.0), G, 1.0);
        assert!(ok);
        assert!((v - V).length() < 2.0, "{v:?}");
    }

    #[test]
    fn the_aimed_velocity_lands_on_the_target_and_keeps_its_speed() {
        for tx in [500.0, 600.0, 800.0, 900.0] {
            let (v, ok) = aim_velocity(P, V, Vec2::new(tx, 300.0), G, 1.0);
            assert!(ok);
            assert!((v.length() - V.length()).abs() < 1e-2);
            let x = landing_x(P, v, 300.0, G).unwrap();
            assert!((x - tx).abs() < 1.0, "target {tx}: landed {x}");
        }
    }

    #[test]
    fn the_steer_is_capped() {
        let cap = 15.0f32.to_radians();
        let (v, _) = aim_velocity(P, V, Vec2::new(300.0, 300.0), G, cap);
        assert!((deg_below(v) - deg_below(V) - 15.0).abs() < 0.1);
    }

    #[test]
    fn a_target_behind_the_thrower_mirrors() {
        let (v, ok) = aim_velocity(P, Vec2::new(-V.x, V.y), Vec2::new(-200.0, 300.0), G, 1.0);
        assert!(ok);
        assert!(v.x < 0.0);
        let x = landing_x(P, v, 300.0, G).unwrap();
        assert!((x + 200.0).abs() < 1.0, "landed {x}");
    }

    #[test]
    fn a_target_beyond_range_aims_for_maximum_range() {
        // ~1100 px is the most this speed reaches on level ground.
        let (v, ok) = aim_velocity(P, V, Vec2::new(5000.0, 300.0), G, 1.0);
        assert!(!ok);
        assert!(v.x > 0.0 && deg_below(v) < 0.0, "should aim upward: {v:?}");
    }

    #[test]
    fn a_ballistic_launch_reaches_the_target() {
        let p = Vec2::new(500.0, 160.0);
        let t = Vec2::new(150.0, 224.0);
        let v = ballistic_launch(p, t, 900.0, G).expect("reachable");
        assert!(v.x < 0.0, "must fly left: {v:?}");
        let flight = (t.x - p.x) / v.x;
        assert!(flight > 0.0);
        let y = p.y + v.y * flight + 0.5 * G * flight * flight;
        assert!((y - t.y).abs() < 0.5, "landed at y {y}, wanted {}", t.y);
    }

    #[test]
    fn a_ballistic_launch_reports_an_unreachable_target() {
        assert!(ballistic_launch(Vec2::new(0.0, 0.0), Vec2::new(3000.0, 0.0), 900.0, G).is_none());
    }
}
