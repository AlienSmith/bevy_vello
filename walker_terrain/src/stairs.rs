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

/// A flight **up and then back down** — a ramp-shaped hill made of steps, i.e.
/// the up-flight horizontally mirrored about its top tread.
///
/// # Why this exists
///
/// Climbing and descending are not the same problem. Ascending, the foot must be
/// lifted over a riser; descending, the foot is stepping *off* an edge into open
/// air, and the hazard is the opposite one — the swing can overshoot the lower
/// tread and the shin can catch the lip behind it. A one-way flight can only ever
/// test the first case, so this source adds the mirror image and lets the gait
/// walk over the crest and down.
///
/// # Geometry
///
/// ```text
///         crest
///          ___
///        _|   |_
///      _|       |_
///    _|           |_
/// ```
///
/// The ascent is [`StairsHeightMap`] unchanged. The descent repeats the same
/// tread/rise but with the step index running *down*, and its riser sits on the
/// **left** edge of each tread instead of the right — the horizontal mirror. Both
/// halves are `tread_w` wide and `count` steps long, so the whole hill spans
/// `2 · tread_w · count` and its top tread is a single tread wide (the two halves
/// share the crest column only in height, not in x).
///
/// This is the two-leg case of [`MultiFlightHeightMap`], kept as a named type
/// because most callers want exactly up-then-down. Use the multi-flight map
/// directly for anything longer (up-down-up, a staircase terrace, …).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UpDownStairsHeightMap {
    /// World x of the first riser (the toe of the ascent).
    pub x0: f32,
    /// Ground line the toe sits on (y-down).
    pub base_y: f32,
    /// Tread depth — the run of one step, px.
    pub tread_w: f32,
    /// Riser height of one step, px.
    pub rise: f32,
    /// Number of steps in EACH half.
    pub count: u32,
}

impl UpDownStairsHeightMap {
    pub fn new(x0: f32, base_y: f32, tread_w: f32, rise: f32, count: u32) -> Self {
        Self {
            x0,
            base_y,
            tread_w,
            rise,
            count: count.max(1),
        }
    }

    /// Width of one half, px.
    pub fn half_run(&self) -> f32 {
        self.tread_w * self.count as f32
    }

    /// World x of the crest (the far edge of the ascent = near edge of the
    /// descent).
    pub fn crest_x(&self) -> f32 {
        self.x0 + self.half_run()
    }

    /// Far edge of the descent.
    pub fn x1(&self) -> f32 {
        self.x0 + 2.0 * self.half_run()
    }

    /// Surface y of the crest tread (y-down; the highest point).
    ///
    /// The ascent's last tread and the descent's first tread are both at this
    /// height, so the crest is one flat tread `tread_w` wide rather than a point.
    pub fn top_y(&self) -> f32 {
        self.base_y - self.rise * self.count.saturating_sub(1) as f32
    }

    /// Ascending half, exactly the one-way flight.
    pub fn up(&self) -> StairsHeightMap {
        StairsHeightMap::new(self.x0, self.base_y, self.tread_w, self.rise, self.count)
    }

    /// Mirror `x` about the crest: the descent is `height(2·crest − x)`.
    ///
    /// Defining the descent as a genuine reflection — rather than building a
    /// second one-way flight with a negative rise — makes the hill exactly
    /// symmetric by construction, and puts each descending riser on the **left**
    /// edge of its tread automatically.
    fn mirror_x(&self, x: f32) -> f32 {
        2.0 * self.crest_x() - x
    }

    /// The same geometry as a multi-flight source: one `up` leg, one `down` leg.
    pub fn legs(&self) -> MultiFlightHeightMap {
        MultiFlightHeightMap::new(
            self.x0,
            self.base_y,
            self.tread_w,
            self.rise,
            self.count,
            &[true, false],
        )
    }
}

impl HeightMapSource for UpDownStairsHeightMap {
    fn domain(&self) -> (f32, f32) {
        (self.x0, self.x1())
    }

    fn height(&self, x: f32) -> f32 {
        if x <= self.crest_x() {
            self.up().height(x)
        } else {
            self.up().height(self.mirror_x(x))
        }
    }

    fn sample_step(&self) -> f32 {
        (self.tread_w.abs() * 0.5).max(1.0)
    }

    /// The exact hill: the ascent's stair profile, then its reflection.
    ///
    /// The geometry lives in [`MultiFlightHeightMap`]; this delegates so the two
    /// cannot drift apart.
    fn profile(&self) -> Option<Vec<[f32; 2]>> {
        self.legs().profile()
    }

    fn describe(&self) -> String {
        format!(
            "updown(x={:.1}..{:.1},crest={:.1},tread={:.1},rise={:.1},n={})",
            self.x0,
            self.x1(),
            self.crest_x(),
            self.tread_w,
            self.rise,
            self.count
        )
    }
}

/// A staircase walked through several **legs** of the same tread and rise —
/// `up, down, up, …` — as one height map.
///
/// Each leg is `tread_w · count` wide and is a [`StairsHeightMap`] seen either
/// forwards (`up`) or mirrored (`down`). Because every leg has the same width and
/// the same endpoint heights, a leg boundary is always a plain tread edge on the
/// ground: the profile never jumps, so the packer sees a continuous surface and
/// the gait sees no ledge where there is none.
///
/// ```text
///  up    down   up
///    ___      _
///  _|   |_   | |_
/// |       |_ |   |_
/// ```
///
/// The `up, down` case is exposed as [`UpDownStairsHeightMap`].
#[derive(Debug, Clone, PartialEq)]
pub struct MultiFlightHeightMap {
    /// World x of the first riser (the toe).
    pub x0: f32,
    /// Ground line the toe sits on (y-down).
    pub base_y: f32,
    /// Tread depth — the run of one step, px.
    pub tread_w: f32,
    /// Riser height of one step, px.
    pub rise: f32,
    /// Number of steps in EACH leg.
    pub count: u32,
    /// One entry per leg: `true` climbs, `false` descends.
    pub legs: Vec<bool>,
}

impl MultiFlightHeightMap {
    pub fn new(x0: f32, base_y: f32, tread_w: f32, rise: f32, count: u32, legs: &[bool]) -> Self {
        Self {
            x0,
            base_y,
            tread_w,
            rise,
            count: count.max(1),
            // An empty leg list is not a hill; one ascending leg is.
            legs: if legs.is_empty() {
                vec![true]
            } else {
                legs.to_vec()
            },
        }
    }

    /// Width of one leg, px.
    pub fn leg_run(&self) -> f32 {
        self.tread_w * self.count as f32
    }

    /// Far edge of the whole walk, px.
    pub fn x1(&self) -> f32 {
        self.x0 + self.leg_run() * self.legs.len() as f32
    }

    /// Number of legs.
    pub fn leg_count(&self) -> usize {
        self.legs.len()
    }

    /// Vertical span of one leg, px — the same for `up` and `down`.
    ///
    /// An `up` leg climbs `span` from its start; a `down` leg drops `span`. So
    /// `up,down` returns to the toe height and `up,down,up` ends `span` higher.
    pub fn span(&self) -> f32 {
        self.count.saturating_sub(1) as f32 * self.rise
    }

    /// Surface y at the START of `leg` (`local == 0`).
    ///
    /// Walks the legs from the toe: an `up` leg gains `span`, a `down` leg loses
    /// it. y-down, so "higher" is a smaller y.
    pub fn leg_start_y(&self, leg: usize) -> f32 {
        let mut y = self.base_y;
        for k in 0..leg {
            y += if self.legs[k] {
                -self.span()
            } else {
                self.span()
            };
        }
        y
    }

    /// The base line to hand [`StairsHeightMap`] for `leg` — the LOW end of that
    /// leg's flight, which is where `StairsHeightMap` measures from.
    fn base_y_for_leg(&self, leg: usize) -> f32 {
        if self.legs[leg] {
            self.leg_start_y(leg)
        } else {
            self.leg_start_y(leg) + self.span()
        }
    }

    /// Height of the surface at `x` via the leg it falls in.
    fn leg_y_at(&self, x: f32) -> f32 {
        let run = self.leg_run();
        let raw = ((x - self.x0) / run).floor();
        let idx = (raw.max(0.0) as usize).min(self.legs.len() - 1);
        let leg_x0 = self.x0 + run * idx as f32;
        let local = x - leg_x0;
        let flight = StairsHeightMap::new(
            leg_x0,
            self.base_y_for_leg(idx),
            self.tread_w,
            self.rise,
            self.count,
        );
        if self.legs[idx] {
            flight.height(leg_x0 + local)
        } else {
            // The descent is the ascent mirrored inside this leg.
            flight.height(leg_x0 + (run - local))
        }
    }
}

impl HeightMapSource for MultiFlightHeightMap {
    fn domain(&self) -> (f32, f32) {
        (self.x0, self.x1())
    }

    fn height(&self, x: f32) -> f32 {
        self.leg_y_at(x)
    }

    fn sample_step(&self) -> f32 {
        (self.tread_w.abs() * 0.5).max(1.0)
    }

    /// One increasing-x point list for the whole walk.
    fn profile(&self) -> Option<Vec<[f32; 2]>> {
        if self.count == 0 || self.tread_w.abs() <= f32::EPSILON {
            return None;
        }
        let run = self.leg_run();
        let mut points: Vec<[f32; 2]> =
            Vec::with_capacity(4 * self.count as usize * self.legs.len());
        for (idx, &up) in self.legs.iter().enumerate() {
            let leg_x0 = self.x0 + run * idx as f32;
            let base = self.base_y_for_leg(idx);
            let flight = StairsHeightMap::new(leg_x0, base, self.tread_w, self.rise, self.count);
            let pts = flight.profile()?;
            // The descent is the ascent reflected inside its own leg.
            let mut leg_pts: Vec<[f32; 2]> = if up {
                pts
            } else {
                pts.iter()
                    .rev()
                    .map(|p| [leg_x0 + (run - (p[0] - leg_x0)), p[1]])
                    .collect()
            };
            // Drop a leading point that duplicates the previous leg's last one,
            // which happens whenever two adjacent legs meet at the same height.
            if let (Some(last), Some(first)) = (points.last(), leg_pts.first()) {
                if (last[0] - first[0]).abs() < 1e-6 && (last[1] - first[1]).abs() < 1e-6 {
                    leg_pts.remove(0);
                }
            }
            points.extend(leg_pts);
        }
        Some(points)
    }

    fn describe(&self) -> String {
        let dirs: String = self
            .legs
            .iter()
            .map(|&u| if u { 'u' } else { 'd' })
            .collect();
        format!(
            "multiflight(x={:.1}..{:.1},tread={:.1},rise={:.1},n={},legs={})",
            self.x0,
            self.x1(),
            self.tread_w,
            self.rise,
            self.count,
            dirs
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

    /// The hill goes up and then back down, and the descent is the ascent
    /// mirrored about the crest.
    #[test]
    fn the_updown_hill_rises_then_falls_symmetrically() {
        let h = UpDownStairsHeightMap::new(460.0, 312.0, 40.0, 15.0, 12);
        assert_eq!(h.half_run(), 480.0);
        assert_eq!(h.crest_x(), 940.0);
        assert_eq!(h.x1(), 1420.0);
        assert_eq!(h.top_y(), 312.0 - 15.0 * 11.0);

        // Toe on the floor, crest at the top, far end back on the floor.
        assert_eq!(h.height(460.0), 312.0);
        assert_eq!(h.height(939.9), 312.0 - 15.0 * 11.0);
        assert_eq!(h.height(1419.9), 312.0);

        // Every tread on the way UP is one rise higher than the last.
        for k in 0..12 {
            let x = 460.0 + 40.0 * k as f32 + 1.0;
            assert!(
                (h.height(x) - (312.0 - 15.0 * k as f32)).abs() < 1e-4,
                "ascent tread {k} at x={x}: {}",
                h.height(x)
            );
        }
        // ...and every tread on the way DOWN is one rise LOWER than the last.
        // Descending tread `j` spans `[crest + (j-1)·t, crest + j·t]` and sits
        // `j-1` rises below the crest, because the crest tread itself is the
        // ascent's last tread (j = 1 is level with it).
        for j in 1..=12 {
            let x = 940.0 + 40.0 * (j - 1) as f32 + 1.0;
            let want = 312.0 - 15.0 * (11 - (j - 1)) as f32;
            assert!(
                (h.height(x) - want).abs() < 1e-4,
                "descent tread {j} at x={x}: {} want {want}",
                h.height(x)
            );
        }

        // Symmetry: the hill is its own mirror about `crest_x`.
        for k in 0..40 {
            let dx = 4.0 * k as f32 + 0.5;
            let a = h.height(h.crest_x() - dx);
            let b = h.height(h.crest_x() + dx);
            assert!((a - b).abs() < 1e-4, "not symmetric at +-{dx}: {a} vs {b}");
        }
    }

    /// The descent's risers fall on the LEFT edge of each tread (the mirror),
    /// and the whole hill packs into one band with square steps.
    #[test]
    fn the_updown_hill_packs_into_one_mirrored_band() {
        let h = UpDownStairsHeightMap::new(460.0, 312.0, 40.0, 15.0, 12);
        let policy = PackPolicy {
            step: 0.0,
            blob_w: (h.x1() - h.x0).abs() + 1.0,
            seam_overlap: 0,
            half_t: 12.0,
            max_slope: f32::INFINITY,
            max_quads: 256,
            top_style: crate::TopStyle::Sharp,
        };
        let blobs = pack(&h, &policy).expect("the hill packs");
        assert_eq!(blobs.blobs.len(), 1);
        let blob = &blobs.blobs[0];
        assert_eq!(blob.x0, h.x0);
        assert_eq!(blob.x1, h.x1());

        // 11 risers rising + 11 falling = 22 vertical segments.
        let risers = blob
            .top
            .windows(2)
            .filter(|w| (w[1][0] - w[0][0]).abs() < 1e-6 && (w[1][1] - w[0][1]).abs() > 1e-3)
            .count();
        assert_eq!(risers, 2 * (h.count as usize - 1), "risers: {risers}");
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

    /// The two-leg wrapper and the generic multi-flight map must be the SAME
    /// surface, height for height and point for point. Without this they can
    /// drift, and `MAP=slope_stairs` would quietly stop testing what the
    /// generic code does.
    #[test]
    fn the_updown_wrapper_is_the_two_leg_multiflight() {
        let up = UpDownStairsHeightMap::new(460.0, 312.0, 40.0, 15.0, 12);
        let multi = MultiFlightHeightMap::new(460.0, 312.0, 40.0, 15.0, 12, &[true, false]);
        assert_eq!(up.legs(), multi);
        assert_eq!(up.x1(), multi.x1());
        let mut x = up.x0;
        while x <= up.x1() {
            assert!(
                (up.height(x) - multi.height(x)).abs() < 1e-4,
                "heights differ at x={x}: {} vs {}",
                up.height(x),
                multi.height(x)
            );
            x += 1.0;
        }
        assert_eq!(up.profile(), multi.profile());
    }

    /// `up, down, up` returns to the toe height after the descent and then
    /// climbs a third flight. This is the shape `MAP=slope_stairs` walks now.
    #[test]
    fn the_three_leg_walk_goes_up_down_up() {
        let h = MultiFlightHeightMap::new(460.0, 312.0, 40.0, 15.0, 12, &[true, false, true]);
        let run = h.leg_run();
        let span = h.span();
        assert_eq!(run, 480.0);
        assert!((span - 165.0).abs() < 1e-4); // 11 risers of 15
        assert_eq!(h.leg_count(), 3);
        assert_eq!(h.x1(), 460.0 + 3.0 * 480.0);

        // Leg starts: floor, crest, floor.
        assert_eq!(h.leg_start_y(0), 312.0);
        assert!((h.leg_start_y(1) - (312.0 - span)).abs() < 1e-4);
        assert_eq!(h.leg_start_y(2), 312.0);

        // The third ascent ends one span above the floor again.
        let end = h.height(h.x1() - 1e-3);
        assert!((end - (312.0 - span)).abs() < 1e-4, "far end {end}");

        // Each leg moves the way its flag says it does.
        let at = |leg: usize, frac: f32| h.height(460.0 + run * (leg as f32 + frac));
        assert!(at(0, 0.9) < at(0, 0.1), "leg 0 must climb");
        assert!(at(1, 0.9) > at(1, 0.1), "leg 1 must descend");
        assert!(at(2, 0.9) < at(2, 0.1), "leg 2 must climb");
        // ...and the two climbs reach the same crest height.
        assert!((at(0, 0.99) - at(2, 0.99)).abs() < 1e-4);
    }

    /// The joins between legs are plain tread edges — the surface never jumps,
    /// so the gait is never handed a phantom ledge at a leg boundary.
    #[test]
    fn every_leg_join_is_continuous() {
        let h = MultiFlightHeightMap::new(460.0, 312.0, 40.0, 15.0, 12, &[true, false, true]);
        let run = h.leg_run();
        for leg in 1..h.leg_count() {
            let x = h.x0 + run * leg as f32;
            let before = h.height(x - 1e-2);
            let after = h.height(x + 1e-2);
            assert!(
                (before - after).abs() < 1e-2,
                "leg {leg} join at x={x} jumps {before} -> {after}"
            );
        }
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
