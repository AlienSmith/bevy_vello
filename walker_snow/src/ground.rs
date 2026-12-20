//! Ground blocks: the walkable world as **one collider family with stable ids**.
//!
//! The QA ground used to be two overlapping families — terrain slabs and snow
//! support bands cut by *arc length* — and a landing moved every cut position in
//! the map, so no collider identity survived a rebuild. Blocks fix that. The cut
//! is at fixed world columns (`origin + i · block_cols · cell`), the terrain
//! underneath never changes, and [`crate::fit::open`] returns exactly
//! `points.len() - 1` quads without merging anything, so for the life of the map:
//!
//! - the block set (indices and x ranges) is fixed,
//! - each block's sample count and quad count are fixed,
//!
//! which makes `(block, quad)` a stable curve id a guard anchor can point into
//! across rebuilds. Only the points move.
//!
//! Two departures from [`crate::support`], deliberate:
//!
//! - **no `usable()` filter** — bare ground is still ground. A block with no
//!   snow is exactly the terrain surface, and every block always exists, so the
//!   map has one collider family rather than two with a seam between them;
//! - **only floor-like samples are displaced** — a riser stays at its terrain
//!   position. A step face is part of the ground shape, not something to be
//!   lifted sideways by the snow above it.
//!
//! Adjacent blocks **share their boundary sample** exactly like support chunks,
//! so consecutive curves meet point-for-point (a gap between closed bands is
//! bridgeable by contact but not by a ray). Because a block is cut by x and
//! [`crate::terrain::surface_samples`] emits one open left-to-right polyline,
//! every block holds exactly one run.
//!
//! Coordinates are physics **y-down**.

use glam::Vec2;

use crate::fit;
use crate::grid::Bounds;
use crate::terrain::OutlineSample;
use crate::Quad;

/// One fixed column of the ground outline, rebuilt in place whenever the snow
/// inside its x range changes.
#[derive(Clone, Debug, Default)]
pub struct GroundBlock {
    /// Dense block ordinal over the open outlines, starting at 0. The same
    /// `(index, min_x, max_x)` come back from [`blocks`] and [`blocks_in`] for
    /// as long as the terrain does not change — this is the stable id.
    pub index: usize,
    pub min_x: f32,
    pub max_x: f32,
    /// World points along the compressed surface; non-floor samples sit at the
    /// terrain.
    pub points: Vec<Vec2>,
    /// The same points fitted to quadratics: exactly `points.len() - 1` quads.
    pub quads: Vec<Quad>,
    pub bounds: Bounds,
    /// Largest compressed displacement over the floor samples, px (`0` is bare).
    pub max_depth: f32,
}

/// A left-to-right height-field outline: x never decreases. That is what
/// [`crate::terrain::surface_samples`] emits, and it is what makes a fixed
/// column cut yield exactly one run per block. Closed loops (a
/// [`crate::Terrain::add_rect`] wall) have no single-valued top and keep their
/// own colliders, so they get no blocks.
pub fn is_open_profile(samples: &[OutlineSample]) -> bool {
    samples.len() >= 2 && samples.windows(2).all(|w| w[1].p.x >= w[0].p.x - 1e-3)
}

/// Every block of the field.
pub fn blocks(snow: &crate::Snow, block_cols: usize) -> Vec<GroundBlock> {
    blocks_in(snow, snow.bounds(), block_cols)
}

/// Only the blocks whose x span intersects `rect`.
///
/// A block's index is its position in the whole-map sequence, so the subset is
/// stable: asking for a different rect never renumbers anything, and this is the
/// list a host respawns colliders for. `rect` is matched on x only — the walkable
/// surface is a function of x, and a changed cell can reach the march of any
/// sample whose ray sees it.
pub fn blocks_in(snow: &crate::Snow, rect: Bounds, block_cols: usize) -> Vec<GroundBlock> {
    let block_cols = block_cols.max(1);
    let block_w = block_cols as f32 * snow.cell();
    let origin_x = snow.terrain().bounds().min.x;
    let mut out = Vec::new();
    let mut index = 0usize;
    for samples in snow.terrain().outlines() {
        if !is_open_profile(samples) {
            continue;
        }
        let cuts = column_cuts(samples, origin_x, block_w);
        for w in cuts.windows(2) {
            let (lo, hi) = (w[0], w[1]);
            // Indexes count every block, emitted or not, so ids never move.
            let intersects = samples[hi].p.x >= rect.min.x && samples[lo].p.x <= rect.max.x;
            if intersects {
                out.push(build(index, snow, &samples[lo..=hi]));
            }
            index += 1;
        }
    }
    out
}

/// Sample indices to cut at: `0`, then the first sample at or past each column
/// boundary `origin + k·block_w`, ending on the last sample. The boundary sample
/// is *shared* with the following block (each span is inclusive at both ends),
/// so adjacent curves meet exactly.
fn column_cuts(samples: &[OutlineSample], origin_x: f32, block_w: f32) -> Vec<usize> {
    let n = samples.len();
    let mut cuts = vec![0usize];
    let mut i = 0usize;
    let mut k = 1usize;
    while i + 1 < n {
        let cut_x = origin_x + k as f32 * block_w;
        while i + 1 < n && samples[i].p.x < cut_x - 1e-4 {
            i += 1;
        }
        if samples[i].p.x < cut_x - 1e-4 {
            break; // no sample reaches this cut: the remaining columns are empty
        }
        k += 1;
        // A cut that lands between the same two samples (block narrower than the
        // sample step) would make an empty block; merge it into the previous one.
        if i > *cuts.last().unwrap() {
            cuts.push(i);
        }
    }
    if *cuts.last().unwrap() < n - 1 {
        cuts.push(n - 1);
    }
    cuts
}

fn build(index: usize, snow: &crate::Snow, samples: &[OutlineSample]) -> GroundBlock {
    let mut points = Vec::with_capacity(samples.len());
    let mut min = Vec2::splat(f32::INFINITY);
    let mut max = Vec2::splat(f32::NEG_INFINITY);
    let mut max_depth = 0.0f32;
    for s in samples {
        // Only the floor lifts; a riser is terrain shape, not snow.
        let p = if s.floor_like {
            let d = snow.march(s.p, s.n).compressed;
            max_depth = max_depth.max(d);
            s.p + s.n * d
        } else {
            s.p
        };
        min = min.min(p);
        max = max.max(p);
        points.push(p);
    }
    GroundBlock {
        index,
        min_x: min.x,
        max_x: max.x,
        bounds: Bounds::new(min, max),
        max_depth,
        quads: fit::open(&points),
        points,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain::Terrain;
    use crate::{Cell, GroundOp, Snow};

    /// A 200 x 200 px flat patch at y=300, 10 px cells, 2 px outline samples.
    fn flat() -> Snow {
        let terrain = Terrain::heightfield(
            Bounds::new(Vec2::new(-100.0, 200.0), Vec2::new(100.0, 400.0)),
            10.0,
            2.0,
            |_| 300.0,
        );
        Snow::new(terrain)
    }

    /// A height field with one sharp step at x = 0 (riser samples are not
    /// floor-like).
    fn stepped() -> Snow {
        let terrain = Terrain::heightfield(
            Bounds::new(Vec2::new(-100.0, 200.0), Vec2::new(100.0, 400.0)),
            10.0,
            2.0,
            |x| if x >= 0.0 { 280.0 } else { 300.0 },
        );
        Snow::new(terrain)
    }

    #[test]
    fn blocks_are_fixed_columns_that_meet_exactly() {
        let snow = flat();
        // 20 cells * 10 px = 200 px per block at block_cols 10 -> 1 block; use 2 cols.
        let blks = blocks(&snow, 2); // 20 px wide -> 10 blocks
        assert_eq!(blks.len(), 10);
        for (want, b) in blks.iter().enumerate() {
            assert_eq!(b.index, want);
            assert_eq!(b.quads.len(), b.points.len() - 1, "quad count is len-1");
        }
        for w in blks.windows(2) {
            let a = w[0].points.last().unwrap();
            let b = *w[1].points.first().unwrap();
            assert!((*a - b).length() < 1e-6, "boundary sample is shared");
            assert!((w[0].max_x - w[1].min_x).abs() < 1e-3);
        }
    }

    #[test]
    fn bare_ground_is_the_terrain_surface() {
        let snow = flat();
        for b in blocks(&snow, 2) {
            assert_eq!(b.max_depth, 0.0);
            for p in &b.points {
                assert!((p.y - 300.0).abs() < 1e-3, "{p:?}");
            }
        }
    }

    #[test]
    fn block_ids_and_quad_counts_survive_every_ground_change() {
        let mut snow = flat();
        let ids = |snow: &Snow| -> Vec<(usize, usize)> {
            blocks(snow, 2)
                .into_iter()
                .map(|b| (b.index, b.quads.len()))
                .collect()
        };
        let before = ids(&snow);

        // Deposit: a landing, then settle (the batch's own cap pass covers it).
        let _ = snow.apply_ops(&[GroundOp::Deposit {
            pos: Vec2::new(-40.0, 300.0),
            normal: Vec2::NEG_Y,
            area: 900.0,
            salt: 7,
        }]);
        let after_deposit = ids(&snow);
        assert_eq!(before, after_deposit, "a landing moves points, not ids");
        // At least one block actually lifted.
        assert!(blocks(&snow, 2).iter().any(|b| b.max_depth > 0.0));

        // Press: compact the landed column (converts soft to hard in place).
        let _ = snow.apply_ops(&[GroundOp::Compact {
            contact: Vec2::new(-40.0, 300.0),
            normal: Vec2::NEG_Y,
            width: 20.0,
            dt: 0.1,
        }]);
        assert_eq!(before, ids(&snow), "a press cannot move the id space");

        // Dig: take the mound away again.
        let _ = snow.apply_ops(&[GroundOp::Dig {
            center: Vec2::new(-40.0, 295.0),
            radius: 30.0,
            volume: f32::INFINITY,
        }]);
        assert_eq!(before, ids(&snow), "a dig cannot move the id space either");
    }

    #[test]
    fn blocks_in_selects_by_x_without_renumbering() {
        let mut snow = flat();
        let all = blocks(&snow, 2);
        // One block-wide window around x = -40 ..= -20.
        let rect = Bounds::new(Vec2::new(-40.0, 200.0), Vec2::new(-20.0, 400.0));
        let sub = blocks_in(&snow, rect, 2);
        assert!(!sub.is_empty());
        assert!(sub.len() < all.len(), "the rect is narrower than the map");
        let full = blocks_in(&snow, snow.bounds(), 2);
        assert_eq!(all.len(), full.len());
        for b in &sub {
            // Subset membership: same index, same geometry as the full pass.
            let m = all.iter().find(|a| a.index == b.index).unwrap();
            assert!((m.min_x - b.min_x).abs() < 1e-6 && (m.max_x - b.max_x).abs() < 1e-6);
            assert!(b.max_x >= rect.min.x && b.min_x <= rect.max.x, "intersects");
        }
        // Snow must not renumber either.
        snow.set_cell(6, 9, Cell::new(0.8, 0.0)); // x in [-40,-30), y in [290,300)
        let sub2 = blocks_in(&snow, rect, 2);
        assert_eq!(
            sub.iter().map(|b| b.index).collect::<Vec<_>>(),
            sub2.iter().map(|b| b.index).collect::<Vec<_>>()
        );
        // And the deposit must have lifted at least one selected block.
        assert!(sub2.iter().any(|b| b.max_depth > 0.0));
    }

    #[test]
    fn a_riser_stays_at_its_terrain_position_under_snow() {
        let mut snow = stepped();
        let before = blocks(&snow, 2);
        // Load the lower tread next to the step.
        let _ = snow.apply_ops(&[GroundOp::Deposit {
            pos: Vec2::new(-10.0, 300.0),
            normal: Vec2::NEG_Y,
            area: 900.0,
            salt: 3,
        }]);
        let after = blocks(&snow, 2);
        assert_eq!(before.len(), after.len());

        let samples = &snow.terrain().outlines()[0];
        assert!(
            samples.iter().any(|s| !s.floor_like),
            "the step has a non-floor sample"
        );
        // On the flat treads the floor normals are vertical, so a block's points
        // stand one-to-one with the terrain samples of its x span. Every
        // non-floor-like sample stayed exactly on the terrain; the lifted depth
        // is all in floor samples.
        for b in &after {
            let lo = samples.partition_point(|s| s.p.x < b.min_x - 1e-4);
            let hi = samples.partition_point(|s| s.p.x <= b.max_x + 1e-4);
            let run = &samples[lo..hi];
            assert_eq!(run.len(), b.points.len());
            for (p, s) in b.points.iter().zip(run) {
                if !s.floor_like {
                    assert!((*p - s.p).length() < 1e-4, "riser moved: {p:?} vs {:?}", s.p);
                }
            }
        }
        assert!(after.iter().any(|b| b.max_depth > 0.0), "the tread lifted");
    }
}
