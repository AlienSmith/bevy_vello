//! `SNOW=1`: draw the `walker_snow` layer in the QA scene and fill it from ball
//! hits.
//!
//! This is plan step 3 (visual layer). The layer is built over the static map:
//! the flat floor or the FBM height field, plus `WALL_X` when set. Two test
//! mounds show the layer on startup; a thrown ball deposits its area at the
//! first hard hit after the release.
//!
//! Coordinates: `walker_snow` is physics y-down; Bevy is y-up. The scene entity
//! has an identity local transform at `z = 105`, so the layer draws above the
//! character (z = 100) and the terrain (z = 0): a foot sunk into snow is covered
//! by the visible shape. Terrain-over-snow is not needed for the seam here; the
//! snow lobe overlaps the ground and is drawn over it instead.
//!
//! The whole visual is rebuilt on a deposit. That is fine at this scale (~0.2 ms
//! for the 2400 px FBM map); chunked dirty-region rebuilds are a later step.

use bevy::prelude::*;
use bevy_vello::{
    collision::VelloCollisionTrigger,
    vello::{kurbo, peniko},
    VelloScene, VelloSceneBundle,
};

use walker_snow::{Bounds, Snow, Terrain, DEFAULT_CELL};

use crate::ball::{Ball, Phase};
use crate::maps::{FbmTerrain, FOOT_SURFACE_Y};
use walker_terrain::HeightMapSource;

/// Layer bounds in physics coordinates (y-down). Covers the QA play area and the
/// default wall height.
const SNOW_BOUNDS: Bounds = Bounds {
    min: Vec2::new(-1200.0, 40.0),
    max: Vec2::new(1200.0, 380.0),
};
/// Outline sampling for the base surface, px.
const OUTLINE_STEP: f32 = 2.0;
/// Draw above the character root (z = 100) and terrain (z = 0).
const SNOW_Z: f32 = 105.0;
/// Two startup mounds so the layer is visible without throwing.
const TEST_AREA: f32 = 900.0;
/// Ignore gentle touches (Bevy px/s).
const MIN_HIT_SPEED: f32 = 120.0;

fn snow_fill() -> peniko::Color {
    peniko::Color::rgba(0.82, 0.90, 1.0, 0.95)
}

fn snow_stroke() -> peniko::Color {
    peniko::Color::rgba(0.24, 0.44, 0.72, 0.9)
}

pub fn enabled() -> bool {
    crate::env::env_flag("SNOW")
}

#[derive(Resource)]
pub struct SnowLayer {
    snow: Snow,
    dirty: bool,
    /// One deposit per ball entity; a ball that bounces again does not keep
    /// piling snow.
    last_ball: Option<Entity>,
}

#[derive(Component)]
struct SnowView;

pub struct SnowPlugin;

impl Plugin for SnowPlugin {
    fn build(&self, app: &mut App) {
        if !enabled() {
            return;
        }
        app.add_systems(Update, rebuild_view);
    }
}

/// Startup: build the layer over the selected map and spawn the visual entity.
pub fn setup_snow(mut commands: Commands, map: Res<crate::maps::Map>) {
    if !enabled() {
        return;
    }

    let mut terrain;
    let mut tests = Vec::new();
    match &*map {
        crate::maps::Map::Flat(_) => {
            terrain =
                Terrain::heightfield(SNOW_BOUNDS, DEFAULT_CELL, OUTLINE_STEP, |_| FOOT_SURFACE_Y);
            tests.push(Vec2::new(-300.0, FOOT_SURFACE_Y));
            tests.push(Vec2::new(300.0, FOOT_SURFACE_Y));
        }
        crate::maps::Map::Fbm(FbmTerrain { height, .. }) => {
            let height = *height;
            terrain = Terrain::heightfield(SNOW_BOUNDS, DEFAULT_CELL, OUTLINE_STEP, |x| {
                height.height(x)
            });
            for x in [-300.0, 300.0] {
                tests.push(Vec2::new(x, height.height(x)));
            }
        }
        other => {
            warn!(
                "snow: map '{}' is not supported yet (flat and fbm only); SNOW=1 ignored",
                other.name()
            );
            return;
        }
    }

    if let Some((x, h)) = crate::maps::wall_from_env() {
        let wall = Bounds::new(
            Vec2::new(x, FOOT_SURFACE_Y - h),
            Vec2::new(x + 40.0, FOOT_SURFACE_Y),
        );
        terrain.add_rect(wall, OUTLINE_STEP);
    }

    let mut snow = Snow::new(terrain);
    for contact in tests {
        snow.deposit(contact, Vec2::NEG_Y, TEST_AREA);
    }
    snow.cap();

    let visible = snow.total_area();
    let chunks = snow.support_chunks().len();
    commands.insert_resource(SnowLayer {
        snow,
        dirty: true,
        last_ball: None,
    });
    commands.spawn((
        VelloSceneBundle {
            scene: VelloScene::default(),
            transform: Transform::from_xyz(0.0, 0.0, SNOW_Z),
            ..default()
        },
        SnowView,
    ));
    info!(
        "snow: layer over '{}' ({} x {} px, {:.0} px² visible, {} support chunks)",
        map.name(),
        SNOW_BOUNDS.width(),
        SNOW_BOUNDS.height(),
        visible,
        chunks
    );
}

/// Ball observer: deposit the ball's area on the first hard hit after release.
pub fn on_snow_hit(
    trigger: Trigger<VelloCollisionTrigger>,
    ball: Res<Ball>,
    layer: Option<ResMut<SnowLayer>>,
) {
    let Some(mut layer) = layer else {
        return;
    };
    if ball.phase != Phase::Released {
        return;
    }
    let ev = trigger.event();
    if ball.vel.length() < MIN_HIT_SPEED {
        return;
    }
    if layer.last_ball == ball.entity {
        return;
    }
    // Bevy y-up -> physics y-down.
    let contact = Vec2::new(ev.collision_point.x, -ev.collision_point.y);
    // The outward surface normal points from the contact into the air, i.e.
    // from the contact toward the ball's centre. Using the collision velocity
    // is wrong: the snapshot can already be the post-bounce velocity.
    let normal = (ball.centre - contact)
        .try_normalize()
        .unwrap_or(Vec2::NEG_Y);
    let area = std::f32::consts::PI * ball.radius * ball.radius;
    let dirty = layer.snow.deposit(contact, normal, area);
    layer.snow.cap();
    layer.last_ball = ball.entity;
    if dirty.is_some() {
        layer.dirty = true;
        info!(
            "snow: deposited {:.0} px² at ({:.0}, {:.0}), normal ({:.2}, {:.2})",
            area, contact.x, contact.y, normal.x, normal.y
        );
    }
}

fn rebuild_view(
    mut layer: Option<ResMut<SnowLayer>>,
    mut view: Query<&mut VelloScene, With<SnowView>>,
) {
    let Some(layer) = layer.as_mut() else {
        return;
    };
    if !layer.dirty {
        return;
    }
    layer.dirty = false;
    let built = build_scene(&layer.snow);
    for mut target in &mut view {
        *target = built.clone();
    }
}

fn pt(p: Vec2) -> kurbo::Point {
    kurbo::Point::new(p.x as f64, p.y as f64)
}

fn build_scene(snow: &Snow) -> VelloScene {
    let mut scene = VelloScene::default();

    // Bulk contour: smooth quad loops, even-odd so dug holes subtract.
    let mut bulk = kurbo::BezPath::new();
    for lp in snow.contour_quads() {
        if lp.is_empty() {
            continue;
        }
        bulk.move_to(pt(lp[0][0]));
        for q in &lp {
            bulk.quad_to(pt(q[1]), pt(q[2]));
        }
        bulk.close_path();
    }
    if !bulk.elements().is_empty() {
        scene.fill(
            peniko::Fill::EvenOdd,
            kurbo::Affine::IDENTITY,
            snow_fill(),
            None,
            &bulk,
        );
        scene.stroke(
            &kurbo::Stroke::new(1.0),
            kurbo::Affine::IDENTITY,
            snow_stroke(),
            None,
            &bulk,
        );
    }

    // Sub-half cells: convex PLIC polygons, unioned with a non-zero fill.
    let mut partial = kurbo::BezPath::new();
    for poly in snow.partial_cells() {
        if poly.len() < 3 {
            continue;
        }
        partial.move_to(pt(poly[0]));
        for p in &poly[1..] {
            partial.line_to(pt(*p));
        }
        partial.close_path();
    }
    if !partial.elements().is_empty() {
        scene.fill(
            peniko::Fill::NonZero,
            kurbo::Affine::IDENTITY,
            snow_fill(),
            None,
            &partial,
        );
    }

    scene
}
