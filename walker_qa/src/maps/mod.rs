//! Level maps for the QA scene.
//!
//! Each map is its own struct with its own `spawn` — the [`Map`] enum only
//! selects one at startup and forwards to it. Shared static-geometry helpers
//! live here so every level builds its slabs the same way.
//!
//! All coordinates in this module are **physics** coordinates (vello y-down):
//! larger y is lower, so a platform's top surface sits at
//! `FOOT_SURFACE_Y − rise`.

mod flat;
mod one_platform;

pub use flat::FlatGround;
pub use one_platform::OnePlatform;

use bevy::prelude::*;
use bevy_vello::{
    collision::{path_to_ccw_quad_path, VELLO_COLLISION_COOL_DOWN_TIME},
    prelude::*,
    vello::{
        kurbo::{Affine, Rect, Shape},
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
/// Half-length of the full-width floor slab (4800 px total).
pub const FLOOR_HALF_LEN: f32 = 2400.0;

/// Which level the scene spawns.
#[derive(Debug, Clone, Copy, Resource)]
pub enum Map {
    /// One full-width floor slab (the default).
    Flat(FlatGround),
    /// A floor plus one low platform.
    Platform(OnePlatform),
}

impl Map {
    /// `MAP=flat|platform`; the older `PLATFORMS=1` shorthand also selects the
    /// platform map, and the default is flat ground.
    pub fn from_env() -> Self {
        let name = std::env::var("MAP").unwrap_or_default();
        let name = name.trim().to_ascii_lowercase();
        match name.as_str() {
            "platforms" | "platform" | "one_platform" => Map::Platform(OnePlatform::from_env()),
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
        }
    }

    /// Place this level's static geometry.
    pub fn spawn(&self, commands: &mut Commands) {
        match self {
            Map::Flat(map) => map.spawn(commands),
            Map::Platform(map) => map.spawn(commands),
        }
    }
}

/// Spawn one static slab: `2·half_w` wide, 40 px thick, its top surface at
/// `top_surface_y` (physics y-down).
///
/// The collider is a rect in its LOCAL frame placed by the transform (Bevy
/// y-up). The scene fill uses the identical local rect, so
/// `visualize_colliders` paints it (the engine repaints the scene of entities
/// that carry both a scene and a collider) and frame 0 shows it too.
fn spawn_slab(commands: &mut Commands, center_x: f32, half_w: f32, top_surface_y: f32) {
    let half_t = SLAB_HALF_THICKNESS as f64;
    let center_y = -(top_surface_y + SLAB_HALF_THICKNESS); // Bevy y-up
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
