//! A staircase as a height map source.
//!
//! [`StairsHeightMap`] is the climb test case: `count` square-ish steps of
//! `tread_w` run and `rise` height, ascending along +x, on a flat ground line.
//! The packer turns it into a band whose top is the staircase itself, so the
//! scene, the collider and the gait's 5 px terrain grid all read the same edges.
//!
//! # Authored profile, not a sampled function
//!
//! [`height`](HeightMapSource::height) is a genuine function — one `y` per `x` —
//! so sampling it can only ever produce a **slanted** riser: the 40 px jump
//! lands between two samples and is drawn as a 40-over-step diagonal.
//!
//! Stairs are authored, so they use [`HeightMapSource::profile`] instead: the
//! exact polyline, with each tread's two ends at the same height and the next
//! tread starting at the same `x` as the previous far end. That shared `x` is
//! the **vertical riser**, and it is what makes a step read as 40 × 40 rather
//! than 20 px of tread plus a 63° slant. `height()` stays for anything that only
//! needs a value at an `x` (probes, tests).
//!
//! Heights are **y-down** like every other source (smaller = higher ground).

use crate::HeightMapSource;

/// Default tread depth, px.
pub const DEFAULT_TREAD_W: f32 = 40.0;
/// Default riser height, px.
pub const DEFAULT_RISE: f32 = 40.0;
/// Default number of steps.
pub const DEFAULT_COUNT: u32 = 8;

// ---------------------------------------------------------------------------
// Slope-matched geometry: a staircase derived from a ramp the walk already climbs
// ---------------------------------------------------------------------------

/// The slope (rise / tread) of a staircase that a walk gait can climb with the
/// same per-swing budget it spends on a ramp.
///
/// # Why a slope instead of an authored rise
///
/// The ramp walk plants once per swing. On the QA ramp (`rise 60` over `run
/// 160`, slope **0.375**) the measured plants for the two legs interleave:
///
/// ```text
/// L: 240 → 310 → 380 → 440 → 510 → 560 → 610
/// R: 270 → 330 → 410 → 470 → 530 → 590
/// ```
///
/// so **one leg's own stride is ~62 px** but **consecutive plants are ~31 px
/// apart**, and each swing rises `dy ≈ 10 px` against a `v·T = 33.6 px` path
/// budget at `v = 120, T = 0.28`. The horizontal share
/// `dx = √((v·T)² − dy²)` therefore stays large (≈ 32 px), so the swing always
/// advances.
///
/// A *45°* staircase (40/40) asks the one swing that crosses a riser to carry
/// `dy = 40`, which is **larger than the whole 33.6 px budget** — `dx` collapses
/// to 0 and the swing rises in place. That is the measured `hipd = (−3, −27)`
/// alternation, and it is a *budget* failure, not a reach failure (the leg's
/// chord at that geometry is only 56–77 px against a 110 px reach).
///
/// So the honest first staircase is one whose **slope matches the ramp** and
/// whose **tread matches the per-PLANT advance**, both of which the ramp run has
/// already proven. That isolates the *discretization* from the *budget*: if such
/// a staircase still fails, the failure is the plant law, not the geometry.
///
/// **The tread must be the per-plant advance, not the per-leg stride.** The gait
/// steps ~2 plants per stride, so a nose every *stride* gives a cadence of ~1.6
/// plants per nose; no two-legged alternation can put a foot on every nose there,
/// and one leg is forced to skip a tread and take two at once. That was measured
/// with a 60 px tread (`L: 1,1,3,3,5,5,7,7` vs `R: 0,1,2,…,7`).
pub const RAMP_MATCHED_SLOPE: f32 = 60.0 / 160.0; // 0.375, the QA ramp's rise/run

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlopeMatchedStairs {
    /// World x of the first riser (the toe), where the flight begins.
    pub x0: f32,
    /// Ground line the toe sits on (y-down).
    pub base_y: f32,
    /// One tread's run, px — the walk's measured **per-plant** spacing.
    pub tread_w: f32,
    /// The ramp slope the staircase is quantising (`rise / tread`).
    pub slope: f32,
    /// Number of steps.
    pub count: u32,
}

impl SlopeMatchedStairs {
    /// Derive a flight from a ramp's slope and the walk's measured per-plant
    /// advance.
    ///
    /// `advance` is the spacing between **consecutive plants** the ramp run
    /// measured (a tread), `slope` is the ramp's `rise / run`. One arithmetic step
    /// (`rise = advance · slope`) ties the two, so a tread is exactly as tall as
    /// the ramp would be over the same run.
    ///
    /// It must be the per-plant advance, NOT one leg's stride: the gait lands
    /// about two plants per stride, so a nose per *stride* leaves the cadence at
    /// ~1.6 plants per nose and one leg has to skip a tread.
    pub fn new(x0: f32, base_y: f32, advance: f32, slope: f32, count: u32) -> Self {
        Self {
            x0,
            base_y,
            tread_w: advance.max(1.0),
            slope,
            count: count.max(1),
        }
    }

    /// Riser height implied by the tread and the slope, px.
    pub fn rise(&self) -> f32 {
        self.tread_w * self.slope
    }

    /// The exact staircase this derivation produces.
    pub fn stairs(&self) -> StairsHeightMap {
        StairsHeightMap::new(self.x0, self.base_y, self.tread_w, self.rise(), self.count)
    }
}

/// A flight of steps rising along +x.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct StairsHeightMap {
    /// Leading edge of the first step (the toe), world x.
    pub x0: f32,
    /// Ground line the toe sits on (y-down).
    pub base_y: f32,
    /// Tread depth — the run of one step, px.
    pub tread_w: f32,
    /// Riser height of one step, px.
    pub rise: f32,
    /// Number of steps.
    pub count: u32,
}

impl StairsHeightMap {
    /// A flight with the given geometry.
    pub fn new(x0: f32, base_y: f32, tread_w: f32, rise: f32, count: u32) -> Self {
        Self {
            x0,
            base_y,
            tread_w,
            rise,
            count,
        }
    }

    /// Far edge of the top step, world x (the vertical drop after it).
    pub fn x1(&self) -> f32 {
        self.x0 + self.tread_w * self.count as f32
    }

    /// Surface y of the top tread (y-down; the highest point).
    pub fn top_y(&self) -> f32 {
        self.base_y - self.rise * self.count.saturating_sub(1) as f32
    }

    /// Step index under `x`, clamped to the flight.
    fn step_at(&self, x: f32) -> f32 {
        if self.tread_w.abs() <= f32::EPSILON {
            return 0.0;
        }
        let i = ((x - self.x0) / self.tread_w).floor();
        i.clamp(0.0, self.count.saturating_sub(1) as f32)
    }
}

impl Default for StairsHeightMap {
    fn default() -> Self {
        Self::new(0.0, 312.0, DEFAULT_TREAD_W, DEFAULT_RISE, DEFAULT_COUNT)
    }
}

impl HeightMapSource for StairsHeightMap {
    fn domain(&self) -> (f32, f32) {
        (self.x0, self.x1())
    }

    fn height(&self, x: f32) -> f32 {
        self.base_y - self.rise * self.step_at(x)
    }

    fn sample_step(&self) -> f32 {
        (self.tread_w.abs() * 0.5).max(1.0)
    }

    /// The exact staircase: flat treads joined by **vertical** risers.
    ///
    /// Each tread contributes its two ends at the same height; the following
    /// tread begins at the same `x` as the previous far end, so that pair shares
    /// an `x` — the riser. Two points per step, `2·count` in total.
    fn profile(&self) -> Option<Vec<[f32; 2]>> {
        if self.count == 0 || self.tread_w.abs() <= f32::EPSILON {
            return None;
        }
        let mut points = Vec::with_capacity(2 * self.count as usize);
        for k in 0..self.count {
            let x = self.x0 + self.tread_w * k as f32;
            let y = self.base_y - self.rise * k as f32;
            points.push([x, y]);
            points.push([x + self.tread_w, y]);
        }
        Some(points)
    }

    fn describe(&self) -> String {
        format!(
            "stairs(x={:.1}..{:.1},tread={:.1},rise={:.1},n={})",
            self.x0,
            self.x1(),
            self.tread_w,
            self.rise,
            self.count
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{pack, PackPolicy};

    fn stairs() -> StairsHeightMap {
        StairsHeightMap::new(455.0, 312.0, 40.0, 40.0, 8)
    }

    /// The derived staircase has the ramp's slope: `rise / tread == slope`.
    #[test]
    fn the_slope_matched_stairs_has_the_ramp_slope() {
        // The QA ramp: rise 60 over run 160 ⇒ slope 0.375, measured per-plant
        // advance ~31 px (40 on the grid).
        let sm = SlopeMatchedStairs::new(460.0, 312.0, 40.0, RAMP_MATCHED_SLOPE, 12);
        assert_eq!(sm.tread_w, 40.0);
        assert!((sm.rise() - 15.0).abs() < 1e-5, "rise {}", sm.rise());
        assert!((sm.rise() / sm.tread_w - RAMP_MATCHED_SLOPE).abs() < 1e-6);

        let s = sm.stairs();
        assert_eq!(s.tread_w, 40.0);
        assert!((s.rise - 15.0).abs() < 1e-5);
        assert_eq!(s.count, 12);
        // The quantised line tracks the ramp: over one tread the height drops by
        // exactly `tread · slope`, which is the ramp's drop over the same run.
        let ramp_drop = 40.0 * RAMP_MATCHED_SLOPE;
        assert!((s.height(460.0) - s.height(500.0) - ramp_drop).abs() < 1e-5);
    }

    /// A tread and slope that are not the ramp's still obey `rise = tread·slope`.
    #[test]
    fn the_derivation_is_stride_times_slope() {
        let sm = SlopeMatchedStairs::new(0.0, 312.0, 40.0, 0.5, 4);
        assert_eq!(sm.rise(), 20.0);
        let s = sm.stairs();
        assert_eq!(s.rise, 20.0);
        // 4 steps of 40 × 20: top tread is 3 risers up.
        assert_eq!(s.top_y(), 312.0 - 3.0 * 20.0);
    }

    #[test]
    fn the_profile_is_a_staircase() {
        let s = stairs();
        assert_eq!(s.domain(), (455.0, 775.0));
        // The 8th tread is one riser below `base_y` ... seven risers up.
        assert_eq!(s.top_y(), 312.0 - 7.0 * 40.0);
        // Each tread is flat, and the next tread is one riser higher.
        assert_eq!(s.height(455.0), 312.0);
        assert_eq!(s.height(494.9), 312.0);
        assert_eq!(s.height(495.0), 272.0);
        assert_eq!(s.height(534.9), 272.0);
        assert_eq!(s.height(535.0), 232.0);
        // Clamped outside the flight.
        assert_eq!(s.height(0.0), 312.0);
        assert_eq!(s.height(10_000.0), s.top_y());
        assert_eq!(
            s.describe(),
            "stairs(x=455.0..775.0,tread=40.0,rise=40.0,n=8)"
        );
    }

    fn sharp_policy() -> PackPolicy {
        PackPolicy {
            step: 0.0,
            blob_w: 2_000.0,
            seam_overlap: 0,
            half_t: 20.0,
            // Steps are the point: never clamp them into a ramp.
            max_slope: f32::INFINITY,
            max_quads: 256,
            top_style: crate::TopStyle::Sharp,
        }
    }

    /// The packed top *is* the staircase: 40 px flat treads joined by 40 px
    /// **vertical** risers (`dx == 0`), so each step is a 40 × 40 square.
    #[test]
    fn the_packed_top_is_the_exact_staircase() {
        let s = stairs();
        let policy = sharp_policy();
        let blobs = pack(&s, &policy).expect("the staircase packs");
        assert_eq!(blobs.blobs.len(), 1);
        let top = &blobs.blobs[0].top;

        // Two points per step, used verbatim.
        assert_eq!(top.len(), 2 * s.count as usize);
        assert_eq!(top, &s.profile().expect("stairs have a profile"));

        let mut treads = 0;
        let mut risers = 0;
        for w in top.windows(2) {
            let dx = w[1][0] - w[0][0];
            let dy = w[1][1] - w[0][1];
            if dx == 0.0 {
                assert!(
                    (dy + s.rise).abs() < 1e-4,
                    "riser {dy} is not one {:.0} px step high",
                    s.rise
                );
                risers += 1;
            } else {
                assert!((dy).abs() < 1e-4, "tread is not flat: dy {dy}");
                assert!((dx - s.tread_w).abs() < 1e-4, "tread run {dx}");
                treads += 1;
            }
        }
        assert_eq!(treads, s.count as usize);
        assert_eq!(risers, s.count as usize - 1);
    }

    /// Why `profile()` exists: sampling `height()` — even at half a tread —
    /// cannot make a vertical edge, so the riser comes out slanted and the
    /// tread shorter than `tread_w`.
    #[test]
    fn sampling_the_height_function_slants_the_riser() {
        use crate::HeightMapSource;

        /// Same surface, but no authored profile: the packer has to sample.
        struct Sampled(StairsHeightMap);
        impl HeightMapSource for Sampled {
            fn domain(&self) -> (f32, f32) {
                self.0.domain()
            }
            fn height(&self, x: f32) -> f32 {
                self.0.height(x)
            }
            fn sample_step(&self) -> f32 {
                self.0.sample_step()
            }
            fn describe(&self) -> String {
                self.0.describe()
            }
        }

        let s = stairs();
        let blobs = pack(&Sampled(s), &sharp_policy()).expect("packs");
        let top = &blobs.blobs[0].top;
        let slanted = top
            .windows(2)
            .filter(|w| {
                let dx = w[1][0] - w[0][0];
                let dy = w[1][1] - w[0][1];
                dx > 1e-4 && dy.abs() > 1e-4
            })
            .count();
        assert_eq!(slanted, s.count as usize - 1, "one slant per riser");
        // And no riser is vertical.
        assert!(
            !top.windows(2).any(|w| (w[1][0] - w[0][0]).abs() < 1e-6),
            "sampled stair can never be vertical"
        );
    }

    /// `TopStyle::Sharp` must give a true polyline: a quad-rounded riser would
    /// put the surface at a height the tread does not have.
    #[test]
    fn sharp_style_keeps_square_corners() {
        use crate::TopStyle;
        use kurbo::PathEl;

        let s = stairs();
        let policy = PackPolicy {
            step: 0.0,
            blob_w: 2_000.0,
            seam_overlap: 0,
            half_t: 20.0,
            max_slope: f32::INFINITY,
            max_quads: 256,
            top_style: TopStyle::Sharp,
        };
        let blobs = pack(&s, &policy).expect("packs");
        let geo = blobs.blobs[0].geometry(blobs.bottom_y(), TopStyle::Sharp);

        assert!(
            !geo.path
                .elements()
                .iter()
                .any(|e| matches!(e, PathEl::QuadTo(..))),
            "sharp style must not emit any quad"
        );

        // Every sample is an exact vertex of the path.
        let mut pts: Vec<(f64, f64)> = Vec::new();
        kurbo::flatten(&geo.path, 0.01, |el| {
            if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                pts.push((p.x, p.y));
            }
        });
        for p in &blobs.blobs[0].top {
            let lx = (p[0] as f64) - geo.translation.0 as f64;
            let ly = (p[1] as f64) + geo.translation.1 as f64;
            assert!(
                pts.iter()
                    .any(|&(x, y)| (x - lx).abs() < 1e-6 && (y - ly).abs() < 1e-6),
                "sample {p:?} is not a path vertex"
            );
        }
    }
}
