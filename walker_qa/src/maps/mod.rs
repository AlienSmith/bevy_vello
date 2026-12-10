//! Level maps for the QA scene.
//!
//! Each map is its own struct with its own `spawn` — the [`Map`] enum only
//! selects one at startup and forwards to it. Shared static-geometry helpers
//! live here so every level builds its slabs the same way.
//!
//! All coordinates in this module are **physics** coordinates (vello y-down):
//! larger y is lower, so a platform's top surface sits at
//! `FOOT_SURFACE_Y − rise`.

mod fbm;
mod flat;
mod one_platform;
mod ramp;

pub use fbm::FbmTerrain;
pub use flat::FlatGround;
pub use one_platform::OnePlatform;
pub use ramp::Ramp;

use bevy::prelude::*;
use bevy_vello::{
    collision::{path_to_ccw_quad_path, VELLO_COLLISION_COOL_DOWN_TIME},
    prelude::*,
    vello::{
        kurbo::{Affine, BezPath, Point, Rect, Shape},
        peniko,
    },
    VelloCollider,
};

use crate::env::env_flag;

/// Floor surface line in physics space (y-down, below the origin). The v10
/// seed pose at scale 0.5 puts the foot particles near y = +310; with the
/// 30 px spawn lift the colliders clear the floor on spawn and land after a
/// short drop. Collider transforms are Bevy y-up space: a slab spawns at
/// `y = −(top_surface + half thickness)`.
pub const FOOT_SURFACE_Y: f32 = 312.0;
/// Every static slab is 40 px thick (the same floor slab every harness uses).
pub const SLAB_HALF_THICKNESS: f32 = 20.0;
/// Half-length of the level's floor (4800 px total).
pub const FLOOR_HALF_LEN: f32 = 2400.0;
/// Half-length of one floor chunk. The floor is laid as a row of flush slabs of
/// `2·FLOOR_CHUNK_HALF_LEN` px instead of a single 4800 px slab.
///
/// The raytrace pipeline allocates tiles over each encoded path's **full**
/// device-space bbox (`VELLO_COLLISION_WORLD_RATIO` = ×4: a 4800 px floor is
/// 19200 px ≈ 1200×11 = ~13 k tiles *per ray*). A probe burst (or guard rays)
/// then overruns the raytrace tile budget; the overflow paths come back as
/// **unwritten result slots** (`t=0, point=(0,0)`), which the terrain grid reads
/// as "the ground is at the probe origin" — the early-launch bug. `RAYTRACE_DEBUG=1`
/// in `run_gpu_raytrace` shows the zero slots. Chunking keeps each path's tile
/// span small; the BVH still culls a vertical probe to the one chunk under it.
///
/// 600 px chunks: a probe path is ~75×11 ≈ 830 tiles, so a full probe burst
/// stays ~20 k tiles, and the scripted walk (hip x ≈ 173..450) stays inside the
/// middle chunk without touching a seam.
pub const FLOOR_CHUNK_HALF_LEN: f32 = 300.0;

/// Which level the scene spawns.
#[derive(Debug, Clone, Copy, Resource)]
pub enum Map {
    /// One full-width floor slab (the default).
    Flat(FlatGround),
    /// A floor plus one low platform.
    Platform(OnePlatform),
    /// One large triangular ramp rising straight off the floor.
    Ramp(Ramp),
    /// A procedural FBM heightfield spawned as quad-Bezier bands.
    Fbm(FbmTerrain),
}

impl Map {
    /// `MAP=flat|platform|ramp`; the older `PLATFORMS=1` shorthand also selects
    /// the platform map, and the default is flat ground.
    pub fn from_env() -> Self {
        let name = std::env::var("MAP").unwrap_or_default();
        let name = name.trim().to_ascii_lowercase();
        match name.as_str() {
            "platforms" | "platform" | "one_platform" => Map::Platform(OnePlatform::from_env()),
            "ramp" | "tilt" | "slope" | "tilted_platform" => Map::Ramp(Ramp::from_env()),
            "fbm" | "noise" | "terrain" | "hills" => Map::Fbm(FbmTerrain::from_env()),
            "flat" | "flat_ground" => Map::Flat(FlatGround::new()),
            "" if env_flag("PLATFORMS") => Map::Platform(OnePlatform::from_env()),
            "" => Map::Flat(FlatGround::new()),
            other => {
                warn!("walker_qa: unknown MAP '{other}'; using flat ground");
                Map::Flat(FlatGround::new())
            }
        }
    }

    /// Stable name for logs / telemetry headers.
    pub fn name(&self) -> &'static str {
        match self {
            Map::Flat(map) => map.name(),
            Map::Platform(map) => map.name(),
            Map::Ramp(map) => map.name(),
            Map::Fbm(map) => map.name(),
        }
    }

    /// Place this level's static geometry.
    pub fn spawn(&self, commands: &mut Commands) {
        match self {
            Map::Flat(map) => map.spawn(commands),
            Map::Platform(map) => map.spawn(commands),
            Map::Ramp(map) => map.spawn(commands),
            Map::Fbm(map) => map.spawn(commands),
        }
    }
}

/// Spawn a static convex polygon from **physics-space** vertices.
///
/// The polygon is authored in vello's **y-down local frame** centred on its
/// physics bounding box (`y - cy`) and placed by `Transform::from_xyz(cx, -cy)`.
/// That single path drives both physics and pixels:
///
/// - `mat4_to_affine` negates only the translation y, so the collider and the
///   raytrace see a local `(lx, ly)` at vello `(cx + lx, cy + ly)`, i.e. at
///   `y = y_physics` — the y-down space the rays are cast in;
/// - `visualize_colliders` (`src/integrations/physics/systems.rs`) repaints the
///   scene from that same `shape` with an identity affine, so the drawn polygon
///   is exactly the collider.
///
/// `points` must wind **counter-clockwise in that y-down frame** (positive
/// shoelace area with y pointing down), which is the winding
/// `path_to_ccw_quad_path` keeps — it reverses a path whose last two segments
/// give a negative cross product.
///
/// The `aabb` stays in the Bevy y-up frame (`cy - y`): the broad phase adds the
/// entity translation to it to build a Bevy-world box.
fn spawn_polygon(commands: &mut Commands, points: &[(f32, f32)]) {
    let min_x = points.iter().map(|p| p.0).fold(f32::INFINITY, f32::min);
    let max_x = points.iter().map(|p| p.0).fold(f32::NEG_INFINITY, f32::max);
    let min_y = points.iter().map(|p| p.1).fold(f32::INFINITY, f32::min);
    let max_y = points.iter().map(|p| p.1).fold(f32::NEG_INFINITY, f32::max);
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);

    // Local y-down (vello) path: physics, raytrace and the repainted scene all
    // use this one frame.
    let mut path = BezPath::new();
    for (i, (x, y)) in points.iter().enumerate() {
        let local = Point::new((x - cx) as f64, (y - cy) as f64);
        if i == 0 {
            path.move_to(local);
        } else {
            path.line_to(local);
        }
    }
    path.close_path();
    let shape = path_to_ccw_quad_path(&path);
    let rect = Rect::new(
        (min_x - cx) as f64,
        (cy - max_y) as f64,
        (max_x - cx) as f64,
        (cy - min_y) as f64,
    );
    let transform = Transform::from_xyz(cx, -cy, 0.0);

    // Fill the same path that becomes the collider, so the picture and the
    // physics shape cannot drift apart. `visualize_colliders` repaints it from
    // `shape` every physics tick anyway; this fill only covers frame 0.
    let mut scene = VelloScene::default();
    scene.fill(
        peniko::Fill::NonZero,
        Affine::IDENTITY,
        peniko::Color::rgb(0.6, 0.6, 0.6),
        None,
        &path,
    );
    commands.spawn((
        VelloSceneBundle {
            scene,
            transform,
            ..default()
        },
        VelloCollider::new(
            &shape,
            None,
            &rect,
            Vec2::ZERO,
            peniko::Brush::Solid(peniko::Color::rgb(1.0, 0.0, 0.0)),
            0.0,
            false,
            None,
            None,
            None,
            0,
            transform,
            VELLO_COLLISION_COOL_DOWN_TIME,
        ),
    ));
    info!("polygon: bbox x {min_x:.0}..{max_x:.0}, y {min_y:.0}..{max_y:.0}");
}

/// Spawn one static slab: `2·half_w` wide, `2·half_t` thick, its top surface at
/// `top_surface_y` (physics y-down).
///
/// The collider is a rect in its LOCAL frame placed by the transform (Bevy
/// y-up). The scene fill uses the identical local rect, so
/// `visualize_colliders` paints it (the engine repaints the scene of entities
/// that carry both a scene and a collider) and frame 0 shows it too.
fn spawn_slab(
    commands: &mut Commands,
    center_x: f32,
    half_w: f32,
    top_surface_y: f32,
    half_t: f32,
) {
    let half_t = half_t as f64;
    let center_y = -(top_surface_y + half_t as f32); // Bevy y-up
    let rect = Rect::new(-(half_w as f64), -half_t, half_w as f64, half_t);
    let shape = path_to_ccw_quad_path(&rect.to_path(0.1));
    let transform = Transform::from_xyz(center_x, center_y, 0.0);

    let mut scene = VelloScene::default();
    scene.fill(
        peniko::Fill::NonZero,
        Affine::IDENTITY,
        peniko::Color::rgb(0.6, 0.6, 0.6),
        None,
        &rect,
    );
    commands.spawn((
        VelloSceneBundle {
            scene,
            transform,
            ..default()
        },
        VelloCollider::new(
            &shape,
            None,
            &rect,
            Vec2::ZERO,
            peniko::Brush::Solid(peniko::Color::rgb(1.0, 0.0, 0.0)),
            0.0,
            false,
            None,
            None,
            None,
            0,
            transform,
            VELLO_COLLISION_COOL_DOWN_TIME,
        ),
    ));
    info!("slab: x={center_x:.0}±{half_w:.0}, top y={top_surface_y:.0}");
}

/// Spawn the level floor covering `±half_len` as a row of flush
/// [`FLOOR_CHUNK_HALF_LEN`] slabs (see that constant for why the floor is not a
/// single slab). Every chunk shares the same top surface, so the walkable
/// surface is unchanged; only the raytrace per-path tile bbox shrinks.
pub fn spawn_floor(commands: &mut Commands, half_len: f32, top_surface_y: f32, half_t: f32) {
    let chunk_w = 2.0 * FLOOR_CHUNK_HALF_LEN;
    let mut left = -half_len;
    while left < half_len - 1e-3 {
        // The final chunk is clipped so the row ends exactly at +half_len.
        let right = (left + chunk_w).min(half_len);
        spawn_slab(
            commands,
            0.5 * (left + right),
            0.5 * (right - left),
            top_surface_y,
            half_t,
        );
        left = right;
    }
}
