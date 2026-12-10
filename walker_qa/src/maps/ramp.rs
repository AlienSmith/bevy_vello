//! A tilted walking surface: one large triangular ramp standing on the floor.
//!
//! The ramp is **generated**, not hand-authored: [`RampHeightMap`] (a
//! `walker_terrain::HeightMapSource`) describes the triangle profile and the
//! shared [`spawn_height_map`] tool packs it into a y-down CCW collider band —
//! the same pipeline the FBM terrain map uses. That keeps the picture and the
//! collider one artifact: the blob path is both the raytrace shape and the
//! painted scene, so they can never disagree or come out mirrored.
//!
//! Geometry (physics / vello y-down): the toe sits on the floor at `x0`, the
//! hypotenuse rises to `rise` px above the floor at `x1`, and the band's far
//! wall drops to the floor there. The character walks up and off the end.
//! Layout overridable with `RAMP_X0`, `RAMP_X1`, `RAMP_RISE` (the default span
//! follows the one-platform layout, so `PLAT_X` / `PLAT_HALF_W` still move it).

use bevy::prelude::*;
use walker_terrain::{PackPolicy, RampHeightMap};

use super::one_platform::OnePlatform;
use super::{
    spawn_floor, spawn_terrain, TerrainProvider, FLOOR_HALF_LEN, FOOT_SURFACE_Y,
    SLAB_HALF_THICKNESS,
};
use crate::env::env_f32;

/// Default apex height above the floor line, px.
pub const RAMP_RISE: f32 = 60.0;
/// Path-segment cap for the ramp's single blob (a straight profile needs a few).
const RAMP_MAX_QUADS: usize = 64;

/// A single triangular ramp on the floor.
#[derive(Debug, Clone, Copy)]
pub struct Ramp {
    /// Toe of the slope: where the hypotenuse meets the floor (left end of the
    /// base), world x.
    pub x0: f32,
    /// Far end of the base; the vertical wall and the apex edge sit here.
    pub x1: f32,
    /// Apex height above the floor line, px.
    pub rise: f32,
}

impl Default for Ramp {
    fn default() -> Self {
        let (lo, hi) = OnePlatform::default().platform.span();
        Self {
            x0: lo,
            x1: hi,
            rise: RAMP_RISE,
        }
    }
}

impl Ramp {
    pub fn from_env() -> Self {
        let (lo, hi) = OnePlatform::from_env().platform.span();
        Self {
            x0: env_f32("RAMP_X0").unwrap_or(lo),
            x1: env_f32("RAMP_X1").unwrap_or(hi),
            rise: env_f32("RAMP_RISE").unwrap_or(RAMP_RISE),
        }
    }

    pub fn name(&self) -> &'static str {
        "ramp"
    }

    pub fn spawn(&self, commands: &mut Commands) {
        spawn_floor(
            commands,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );

        let source = self.height_map();
        let deg = source.slope().atan().to_degrees();
        info!(
            "ramp: base x {:.0}..{:.0}, floor y {:.0} -> apex y {:.0} ({deg:.1} deg)",
            self.x0,
            self.x1,
            FOOT_SURFACE_Y,
            source.apex_y()
        );
        if spawn_terrain(commands, self) == 0 {
            error!("ramp: the height map produced no blobs (see the pack errors above)");
        }
    }
}

impl TerrainProvider for Ramp {
    type Source = RampHeightMap;

    /// The ramp's surface: a straight triangle edge on the floor.
    fn height_map(&self) -> RampHeightMap {
        RampHeightMap::new(self.x0, self.x1, FOOT_SURFACE_Y, self.rise)
    }

    /// One band, no slope clamp, one floor slab thick.
    ///
    /// `max_slope` is infinite on purpose — a slope clamp would flatten the
    /// authored triangle into a staircase; slope gates belong to the gait, not
    /// to a hand-authored ramp. `blob_w` covers the whole span so the ramp is a
    /// single collider instead of a chain of steps.
    fn policy(&self) -> PackPolicy {
        PackPolicy {
            step: 0.0,
            blob_w: (self.x1 - self.x0).abs() + 1.0,
            seam_overlap: 0,
            half_t: SLAB_HALF_THICKNESS,
            max_slope: f32::INFINITY,
            max_quads: RAMP_MAX_QUADS,
            // Straight, not rounded: the hypotenuse is a straight line.
            top_style: walker_terrain::TopStyle::Sharp,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bevy_vello::prelude::vello::kurbo::{flatten, PathEl};
    use walker_terrain::HeightMapSource;

    #[test]
    fn the_ramp_packs_into_one_collider_band() {
        let ramp = Ramp::default();
        let source = ramp.height_map();
        let policy = ramp.policy();
        let blobs = walker_terrain::pack(&source, &policy).expect("the ramp packs");
        assert_eq!(blobs.blobs.len(), 1, "the ramp must be one band");
        let blob = &blobs.blobs[0];
        assert_eq!(blob.x0, ramp.x0);
        assert_eq!(blob.x1, ramp.x1);
        // The top is the hypotenuse: every sample sits on the line.
        for p in &blob.top {
            assert!((p[1] - source.height(p[0])).abs() < 1e-4);
        }
    }

    /// Regression for the frame: the generated band, placed the way the
    /// collider/raytrace affine places it (translation y negated, path y-down),
    /// must reproduce the intended physics vertices — toe on the floor, apex
    /// `rise` above it at the far end, band bottom one slab thickness lower.
    #[test]
    fn the_band_lands_on_the_physics_ramp() {
        let ramp = Ramp::default();
        let source = ramp.height_map();
        let blobs = walker_terrain::pack(&source, &ramp.policy()).expect("the ramp packs");
        let geo = blobs.blobs[0].geometry(blobs.bottom_y(), ramp.policy().top_style);

        let mut pts: Vec<(f64, f64)> = Vec::new();
        flatten(&geo.path, 0.01, |el| {
            if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                pts.push((
                    geo.translation.0 as f64 + p.x,
                    -(geo.translation.1 as f64) + p.y,
                ));
            }
        });

        let near =
            |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6;
        let toe = (ramp.x0 as f64, FOOT_SURFACE_Y as f64);
        let apex = (ramp.x1 as f64, source.apex_y() as f64);
        assert!(
            pts.iter().any(|&p| near(p, toe)),
            "toe {toe:?} missing from {pts:?}"
        );
        assert!(
            pts.iter().any(|&p| near(p, apex)),
            "apex {apex:?} missing from {pts:?}"
        );

        let max_y = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
        let want_bottom = (FOOT_SURFACE_Y + SLAB_HALF_THICKNESS) as f64;
        assert!(
            (max_y - want_bottom).abs() < 1e-6,
            "band bottom {max_y} != {want_bottom}"
        );
    }
}
