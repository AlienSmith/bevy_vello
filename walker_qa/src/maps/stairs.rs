//! **STAIRS map** — a flight of ~40×40 px steps for climb work.
//!
//! Generated, like the ramp and the FBM terrain: [`StairsHeightMap`] describes
//! the staircase and [`spawn_terrain`] packs it into a y-down CCW collider band
//! (one band here, so the flight is one collider). Nothing is hand-placed.
//!
//! Why stairs at all: the flat gait plans each foot on a *cell* of the 5 px
//! terrain grid (`walker_control::terrain_grid`), and a 40 px riser is exactly
//! the feature that grid sees but the flat gait cannot yet step over. Expect the
//! walker to stop and brace at the first riser until the terrain foot placement
//! scoring lands (`plans/terrain-foot-placement-scoring.md`).
//!
//! | env key | meaning | default |
//! |---|---|---|
//! | `STEP_X0` | leading edge of the first step | 455 |
//! | `STEP_W` | tread depth, px | 40 |
//! | `STEP_H` | riser height, px | 40 |
//! | `STEP_COUNT` | number of steps | 8 |

use bevy::prelude::*;
use walker_terrain::{PackPolicy, StairsHeightMap};

use super::{
    spawn_floor, spawn_terrain, TerrainProvider, FLOOR_HALF_LEN, FOOT_SURFACE_Y,
    SLAB_HALF_THICKNESS,
};
use crate::env::env_f32;

/// Default tread depth, px.
pub const STEP_TREAD: f32 = 40.0;
/// Default riser height, px.
pub const STEP_RISE: f32 = 40.0;
/// Default step count.
pub const STEP_COUNT: u32 = 8;
/// Default leading edge (matches the one-platform slab's left edge).
pub const STEP_X0: f32 = 455.0;
/// Path-segment cap for the flight's blob (two samples per tread + closing).
const STAIRS_MAX_QUADS: usize = 256;

/// A flight of steps on the floor.
#[derive(Debug, Clone, Copy)]
pub struct Stairs {
    /// Leading edge of the first step, world x.
    pub x0: f32,
    /// Tread depth / run, px.
    pub tread_w: f32,
    /// Riser height, px.
    pub rise: f32,
    /// Number of steps.
    pub count: u32,
}

impl Default for Stairs {
    fn default() -> Self {
        Self {
            x0: STEP_X0,
            tread_w: STEP_TREAD,
            rise: STEP_RISE,
            count: STEP_COUNT,
        }
    }
}

impl Stairs {
    /// Layout from env; every key falls back to the defaults above.
    pub fn from_env() -> Self {
        let mut s = Self::default();
        if let Some(v) = env_f32("STEP_X0") {
            s.x0 = v;
        }
        if let Some(v) = env_f32("STEP_W") {
            s.tread_w = v.max(1.0);
        }
        if let Some(v) = env_f32("STEP_H") {
            s.rise = v.max(0.1);
        }
        if let Some(v) = env_f32("STEP_COUNT") {
            s.count = (v as u32).max(1);
        }
        s
    }

    pub fn name(&self) -> &'static str {
        "stairs"
    }

    /// Far edge of the top step (where the flight's wall drops to the floor).
    pub fn x1(&self) -> f32 {
        self.x0 + self.tread_w * self.count as f32
    }

    /// Height of the flight above the floor, px.
    pub fn flight_height(&self) -> f32 {
        self.rise * self.count.saturating_sub(1) as f32
    }

    pub fn spawn(&self, commands: &mut Commands) {
        spawn_floor(
            commands,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );

        let source = self.height_map();
        info!(
            "stairs: x {:.0}..{:.0}, {} steps of {:.0}x{:.0} px ({:.0} px flight), floor y {:.0} -> top y {:.0}",
            self.x0,
            self.x1(),
            self.count,
            self.tread_w,
            self.rise,
            self.flight_height(),
            FOOT_SURFACE_Y,
            source.top_y()
        );
        if spawn_terrain(commands, self) == 0 {
            error!("stairs: the height map produced no blobs (see the pack errors above)");
        }
    }
}

impl TerrainProvider for Stairs {
    type Source = StairsHeightMap;

    /// The staircase profile, toe on the floor at `x0`.
    fn height_map(&self) -> StairsHeightMap {
        StairsHeightMap::new(self.x0, FOOT_SURFACE_Y, self.tread_w, self.rise, self.count)
    }

    /// One band over the whole flight, taken from the source's authored profile.
    ///
    /// The risers are never sampled or clamped: [`StairsHeightMap::profile`]
    /// hands the packer the exact polyline, vertical edges included, so each
    /// step is a true `tread_w × rise` square. A height function sampled on a
    /// grid would slant the riser and shorten the tread.
    fn policy(&self) -> PackPolicy {
        PackPolicy {
            step: 0.0,
            blob_w: (self.x1() - self.x0).abs() + 1.0,
            seam_overlap: 0,
            half_t: SLAB_HALF_THICKNESS,
            max_slope: f32::INFINITY,
            max_quads: STAIRS_MAX_QUADS,
            // Square corners: a rounded riser is not a stair, and a foot plan
            // scored against a tread must see the tread's height.
            top_style: walker_terrain::TopStyle::Sharp,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_stairs_pack_into_one_band_with_flat_treads() {
        let stairs = Stairs::default();
        let source = stairs.height_map();
        let blobs = walker_terrain::pack(&source, &stairs.policy()).expect("the stairs pack");
        assert_eq!(blobs.blobs.len(), 1, "the flight must be one band");
        let blob = &blobs.blobs[0];
        assert_eq!(blob.x0, stairs.x0);
        assert_eq!(blob.x1, stairs.x1());

        let flat = blob
            .top
            .windows(2)
            .filter(|w| (w[1][1] - w[0][1]).abs() < 1e-3)
            .count();
        let risers = blob
            .top
            .windows(2)
            .filter(|w| (w[1][1] - w[0][1]).abs() >= stairs.rise - 1e-3)
            .count();
        assert!(
            flat >= stairs.count as usize,
            "every tread needs a flat run, got {flat}"
        );
        assert_eq!(
            risers,
            stairs.count as usize - 1,
            "one riser between consecutive treads"
        );

        // The band still ends on the one shared bottom line.
        let lowest = blob
            .top
            .iter()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((blobs.bottom_y() - (lowest + blobs.half_t)).abs() < 1e-3);
    }

    /// Frame regression: placed the way the collider/raytrace affine places it,
    /// the band is a real staircase in physics coordinates — `tread_w` flat runs
    /// joined by `rise`-tall **vertical** risers, not a slant.
    #[test]
    fn the_band_lands_as_square_steps() {
        use bevy_vello::prelude::vello::kurbo::{flatten, PathEl};

        let stairs = Stairs::default();
        let blobs = walker_terrain::pack(&stairs.height_map(), &stairs.policy()).expect("packs");
        let geo = blobs.blobs[0].geometry(blobs.bottom_y(), stairs.policy().top_style);

        let mut pts: Vec<(f64, f64)> = Vec::new();
        flatten(&geo.path, 0.01, |el| {
            if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                pts.push((
                    geo.translation.0 as f64 + p.x,
                    -(geo.translation.1 as f64) + p.y,
                ));
            }
        });

        // Every tread corner is at its physics coordinate.
        for k in 0..stairs.count {
            let y = (FOOT_SURFACE_Y - stairs.rise * k as f32) as f64;
            let x0 = (stairs.x0 + stairs.tread_w * k as f32) as f64;
            let x1 = x0 + stairs.tread_w as f64;
            for x in [x0, x1] {
                assert!(
                    pts.iter()
                        .any(|&(px, py)| (px - x).abs() < 1e-6 && (py - y).abs() < 1e-6),
                    "step {k} corner ({x}, {y}) missing"
                );
            }
        }

        // Each riser is a vertical segment exactly `rise` tall. (The band's two
        // end walls are vertical too, but they are much taller.)
        let risers = pts
            .windows(2)
            .filter(|w| (w[1].0 - w[0].0).abs() < 1e-6)
            .filter(|w| ((w[1].1 - w[0].1).abs() - stairs.rise as f64).abs() < 1e-6)
            .count();
        assert_eq!(risers, stairs.count as usize - 1);
    }
}
