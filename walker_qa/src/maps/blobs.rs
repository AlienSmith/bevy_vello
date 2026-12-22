//! **Height map → collider blobs** spawn tool.
//!
//! One place that turns a [`HeightMapSource`] (the height map provider trait —
//! flat, piecewise, FBM noise or a single triangular ramp) into spawned
//! colliders, so every map that has a ground surface goes through the same
//! packing and the same frame conventions.
//!
//! # Frame
//!
//! The packer stores each blob's `top` polyline in **world** y-down coordinates;
//! [`TerrainBlob::geometry`] turns that into a closed band in vello's **y-down
//! local frame**, wound counter-clockwise as drawn. That path is used twice:
//!
//! - as the collider / raytrace shape (via [`path_to_ccw_quad_path`]), which
//!   `mat4_to_affine` places by negating only the translation `y`, and
//! - as the fill of the same entity's scene, which is what the player sees: the
//!   entity carries [`ColliderDebugHidden`], so the collider debug pass neither
//!   clears nor repaints the scene.
//!
//! So the picture and the physics band cannot disagree, and a step is never
//! mirrored. Do not author a blob path by hand in a y-up frame.
//!
//! # Why blobs at all
//!
//! The collider pipeline allocates raytrace tiles over each path's full bbox, so
//! one long path overruns the tile budget (see the `walker_terrain` docs). The
//! packer cuts the profile into short horizontal spans instead.

use bevy::prelude::*;
use bevy_vello::{
    collision::{path_to_ccw_quad_path, ColliderDebugHidden, VELLO_COLLISION_COOL_DOWN_TIME},
    prelude::*,
    vello::{kurbo::Affine, peniko},
    VelloCollider,
};
use walker_terrain::{pack, HeightMapSource, PackPolicy, TerrainBlob, TopStyle};

/// Fill colour for the blob band. This is the terrain the player sees: the
/// entity carries [`ColliderDebugHidden`], so no debug fill paints over it.
fn body_color() -> peniko::Color {
    peniko::Color::rgb(0.55, 0.6, 0.55)
}

// ---------------------------------------------------------------------------
// The provider trait every generated level implements
// ---------------------------------------------------------------------------

/// A level whose ground is **generated from a height map**.
///
/// This is the map-level contract on top of [`HeightMapSource`]: a provider
/// hands back the surface to sample plus the [`PackPolicy`] that decides how it
/// is cut into collider blobs. Implemented by the noise map ([`FbmTerrain`]) and
/// by the authored ramp ([`Ramp`]), so both levels are "a provider plus
/// [`spawn_terrain`]" and neither can drift from the packing rules.
///
/// [`FbmTerrain`]: super::FbmTerrain
/// [`Ramp`]: super::Ramp
pub trait TerrainProvider {
    /// The height map this level is built from.
    type Source: HeightMapSource;

    /// The surface to sample, in world y-down coordinates.
    fn height_map(&self) -> Self::Source;

    /// How that surface becomes collider blobs.
    fn policy(&self) -> PackPolicy;
}

/// Pack `provider`'s height map and spawn one collider per blob.
///
/// Thin wrapper over [`spawn_height_map`] so a map only has to name its
/// provider, never its own packing or frame handling.
pub fn spawn_terrain<P: TerrainProvider>(commands: &mut Commands, provider: &P) -> usize {
    let source = provider.height_map();
    spawn_height_map(commands, &source, &provider.policy())
}

/// Pack `source` under `policy` and spawn one collider per blob.
///
/// Returns how many blobs were spawned (0 when the pack audits fail — the
/// failures are logged, one line each, and nothing is spawned so a broken
/// profile cannot silently become a broken level).
pub fn spawn_height_map(
    commands: &mut Commands,
    source: &dyn HeightMapSource,
    policy: &PackPolicy,
) -> usize {
    let blobs = match pack(source, policy) {
        Ok(blobs) => blobs,
        Err(errs) => {
            for e in errs {
                error!("height map pack failed: {e}");
            }
            return 0;
        }
    };
    // One bottom line for the whole terrain: per-blob bottoms make each tile's
    // skirt a different depth, so the undersides step instead of lining up.
    let bottom_y = blobs.bottom_y();
    info!(
        "height map {}: {} blob(s), step {:.2}, half_t {:.1}, bottom y {bottom_y:.1}",
        blobs.source,
        blobs.blobs.len(),
        blobs.step,
        blobs.half_t
    );
    for blob in &blobs.blobs {
        spawn_blob(commands, blob, bottom_y, policy.top_style);
    }
    blobs.blobs.len()
}

/// Spawn one blob as a scene + collider entity.
///
/// The band path is y-down CCW, so both the collider and the painted scene show
/// the same surface the packer measured. `bottom_y` is the terrain-wide flat
/// bottom line — every blob shares it, otherwise the tile undersides step.
/// `top_style` picks smooth quads (sampled curves) or straight lines (authored
/// steps), so stairs keep square corners.
fn spawn_blob(commands: &mut Commands, blob: &TerrainBlob, bottom_y: f32, top_style: TopStyle) {
    let geo = blob.geometry(bottom_y, top_style);
    let shape = path_to_ccw_quad_path(&geo.path);
    let transform = Transform::from_xyz(geo.translation.0, geo.translation.1, 0.0);

    let mut scene = VelloScene::default();
    scene.fill(
        peniko::Fill::NonZero,
        Affine::IDENTITY,
        body_color(),
        None,
        &geo.path,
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
            &geo.bbox,
            Vec2::ZERO,
            peniko::Brush::Solid(peniko::Color::rgb(1.0, 0.0, 0.0)),
            0.0,
            false,
            None,
            None,
            None,
            bevy_vello::collision::CollisionLayer::Scenery,
            transform,
            VELLO_COLLISION_COOL_DOWN_TIME,
        ),
        // The blob's own scene is the terrain visual; keep the collider debug
        // pass out of it.
        ColliderDebugHidden,
    ));
    debug!(
        "blob x {:.0}..{:.0}: {} top samples at y {:.0}..{:.0}, bottom {bottom_y:.0}",
        blob.x0,
        blob.x1,
        blob.top.len(),
        blob.top.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min),
        blob.top
            .iter()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max),
    );
}
