//! **SLOPE-STAIRS map** — a staircase whose **slope matches the ramp** the gait
//! already climbs, and whose **tread matches where the ramp's feet actually
//! land**.
//!
//! # Why this map exists
//!
//! The 45° [`Stairs`](super::Stairs) map (40 px tread / 40 px rise) is climbed
//! badly: one swing reaches forward and the next rises in place, and the shin
//! rakes through the riser faces. The ramp (`rise 60` over `run 160`, slope
//! **0.375**) is climbed cleanly.
//!
//! Two differences between the maps are confounded on the 45° stairs:
//!
//! 1. **discontinuity** — treads joined by vertical risers instead of a smooth
//!    line, and
//! 2. **budget** — a 40 px riser asks the riser-crossing swing to carry
//!    `dy = 40`, which is larger than the whole `v·T = 33.6 px` path budget at
//!    `v = 120, T = 0.28`; `dx = √((v·T)² − dy²)` collapses to 0.
//!
//! This map removes (2) so (1) can be studied alone. It is the ramp's own slope
//! **quantised into discrete treads** at the spacing the ramp's plants used.
//!
//! # The tread is the per-PLANT advance, not the per-leg stride
//!
//! Measured on `MAP=ramp` (`m_ramp.csv`), the plants come out
//!
//! ```text
//! L: 240 → 310 → 380 → 440 → 510 → 560 → 610
//! R: 270 → 330 → 410 → 470 → 530 → 590
//! ```
//!
//! so **one leg's own stride is ~62 px** but **consecutive plants are only
//! ~31 px apart** — the two legs alternate inside the same stride. A staircase
//! must put a nose at every *plant*, not every stride, otherwise the cadence
//! (≈ 2 plants per stride) cannot give both legs a nose on each swing. That is
//! what an earlier 60 px tread got wrong: it put one nose per *stride*, the
//! cadence settled at 1.6 plants per tread, and one leg was forced to take two
//! treads at a time.
//!
//! `40` is the measured ~31 px per-plant advance rounded to a multiple of the
//! terrain grid's 10 px spacing (noses must land on traced columns).
//!
//! # The threshold follows the tread
//!
//! A column classifies `Protruding` only when a neighbour is lower by more than
//! [`CORNER_STEP_THRESHOLD`](walker_control). With `rise = tread · slope` the
//! riser must stay **above** that threshold for the nose to be visible, and the
//! ramp's own drift over one window (`0.375 · 20 = 7.5 px`) must stay **below**
//! it so the ramp remains inert. `tread 40 · slope 0.375 = 15 px` sits between
//! those two bounds; a 60 px tread forced a 22.5 px riser and hence a 20 px
//! threshold, which is what made the map un-climbable.
//!
//! The derivation lives in [`walker_terrain::SlopeMatchedStairs`] so the geometry
//! and the packing tests share one definition.
//!
//! | env key | meaning | default |
//! |---|---|---|
//! | `SLOPE_X0` | leading edge of the first step | 460 |
//! | `SLOPE_TREAD` | tread run, px (the measured per-plant advance) | 40 |
//! | `SLOPE_RISE` | slope of the ramp being quantised | 0.375 |
//! | `SLOPE_COUNT` | number of steps | 12 |
//!
//! `SLOPE_RISE` is the **slope** (`rise / run`), not a px height, because the
//! whole point is that the rise is derived from the slope. The px rise is
//! `SLOPE_TREAD · SLOPE_RISE` (`40 · 0.375 = 15 px`).

use bevy::prelude::*;
use walker_terrain::{PackPolicy, SlopeMatchedStairs};

use super::{
    spawn_floor, spawn_terrain, TerrainProvider, FLOOR_HALF_LEN, FOOT_SURFACE_Y,
    SLAB_HALF_THICKNESS,
};
use crate::env::env_f32;

/// Default tread run — the ramp run's measured **per-plant** advance, px.
///
/// This is ~31 px measured, rounded up to 40 so both the toe and every nose land
/// on a terrain-grid column (`k · 10`). See the module docs: it must be the
/// spacing between *consecutive plants*, not one leg's stride.
pub const SLOPE_TREAD: f32 = 40.0;
/// Default slope — the QA ramp's `rise / run` (`60 / 160`).
pub const SLOPE_RISE: f32 = walker_terrain::RAMP_MATCHED_SLOPE;
/// Default step count — enough steps to cross the measured ramp span.
pub const SLOPE_COUNT: u32 = 12;
/// Default leading edge, world x.
///
/// **Must be a multiple of the terrain grid's 10 px spacing, and so must the
/// tread.** The gait can only plant on traced columns (`k·10`), so a toe at 455
/// would put every riser nose on a half-cell and the corner rule could never
/// choose one. `460 + 40k` keeps every nose exactly on a grid column.
pub const SLOPE_X0: f32 = 460.0;
/// Path-segment cap for the flight's blob (two samples per tread + closing).
const SLOPE_MAX_QUADS: usize = 256;

/// A slope-matched flight of steps on the floor, repeated over several legs:
/// `up, down, up` by default.
#[derive(Debug, Clone)]
pub struct SlopeStairs {
    /// Leading edge of the first step, world x.
    pub x0: f32,
    /// Tread run, px.
    pub tread_w: f32,
    /// Slope of the ramp this staircase quantises (`rise / tread`).
    pub slope: f32,
    /// Number of steps **per leg**.
    pub count: u32,
    /// One entry per leg: `true` climbs, `false` descends.
    pub legs: Vec<bool>,
}

impl Default for SlopeStairs {
    fn default() -> Self {
        Self {
            x0: SLOPE_X0,
            tread_w: SLOPE_TREAD,
            slope: SLOPE_RISE,
            count: SLOPE_COUNT,
            // Up, back down, and up again.
            legs: vec![true, false, true],
        }
    }
}

impl SlopeStairs {
    /// Layout from env; every key falls back to the defaults above.
    pub fn from_env() -> Self {
        let mut s = Self::default();
        if let Some(v) = env_f32("SLOPE_X0") {
            s.x0 = v;
        }
        if let Some(v) = env_f32("SLOPE_TREAD") {
            s.tread_w = v.max(1.0);
        }
        if let Some(v) = env_f32("SLOPE_RISE") {
            s.slope = v.max(0.01);
        }
        if let Some(v) = env_f32("SLOPE_COUNT") {
            s.count = (v as u32).max(1);
        }
        s
    }

    pub fn name(&self) -> &'static str {
        "slope_stairs"
    }

    /// Riser height implied by the tread and the slope, px.
    pub fn rise(&self) -> f32 {
        self.tread_w * self.slope
    }

    /// Far edge of the top step (where the flight's wall drops to the floor).
    pub fn x1(&self) -> f32 {
        self.x0 + self.tread_w * self.count as f32
    }

    /// Height of the flight above the floor, px.
    pub fn flight_height(&self) -> f32 {
        self.rise() * self.count.saturating_sub(1) as f32
    }

    pub fn spawn(&self, commands: &mut Commands) {
        // With snow on, the ground blocks (`crate::snow`) are built from this
        // map's full height function (floor AND flight) and are the ONLY ground
        // colliders: no slab row, no blob flight — one family, no seams. Must
        // stay in sync with `setup_snow`'s supported set.
        if crate::snow::enabled() {
            return;
        }
        spawn_floor(
            commands,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );

        let source = self.height_map();
        info!(
            "slope_stairs: x {:.0}..{:.0}, {} legs x {} steps of {:.0}x{:.1} px ({:.1} px flight), slope {:.3} ({:.1} deg), floor y {:.0}, crest y {:.0}",
            self.x0,
            source.x1(),
            source.leg_count(),
            self.count,
            self.tread_w,
            self.rise(),
            self.flight_height(),
            self.slope,
            self.slope.atan().to_degrees(),
            FOOT_SURFACE_Y,
            FOOT_SURFACE_Y - self.flight_height()
        );
        if spawn_terrain(commands, self) == 0 {
            error!("slope_stairs: the height map produced no blobs (see the pack errors above)");
        }
    }
}

impl TerrainProvider for SlopeStairs {
    type Source = walker_terrain::MultiFlightHeightMap;

    /// The flight **up, back down, and up again**: the derived staircase, its
    /// horizontal mirror about the crest, then a second ascent.
    ///
    /// Walking down is a different problem from walking up — the foot steps off
    /// an edge into open air instead of being lifted over a riser, so the hazard
    /// is overshoot rather than collision. A third leg adds the transition back:
    /// the gait has to leave a descent and immediately climb again, which is
    /// where a stale descent state (a lead ease, a latched aim, a hip height
    /// carried over) would show up.
    fn height_map(&self) -> Self::Source {
        let s = SlopeMatchedStairs::new(
            self.x0,
            FOOT_SURFACE_Y,
            self.tread_w,
            self.slope,
            self.count,
        );
        walker_terrain::MultiFlightHeightMap::new(
            self.x0,
            FOOT_SURFACE_Y,
            s.tread_w,
            s.rise(),
            self.count,
            &self.legs,
        )
    }

    /// One band over the whole flight, taken from the source's authored profile.
    ///
    /// Square corners like the 45° stairs: a rounded riser is not a step, and a
    /// foot plan scored against a tread must see the tread's own height.
    fn policy(&self) -> PackPolicy {
        PackPolicy {
            step: 0.0,
            blob_w: (self.x1() - self.x0).abs() + 1.0,
            seam_overlap: 0,
            half_t: SLAB_HALF_THICKNESS,
            max_slope: f32::INFINITY,
            max_quads: SLOPE_MAX_QUADS,
            top_style: walker_terrain::TopStyle::Sharp,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use walker_terrain::HeightMapSource;

    #[test]
    fn the_default_flight_matches_the_ramp_slope() {
        let s = SlopeStairs::default();
        // tread 40 · slope 0.375 = 15 px rise: the per-plant advance the ramp
        // measured, quantised onto the grid.
        assert!((s.rise() - 15.0).abs() < 1e-4, "rise {}", s.rise());
        assert!((s.rise() / s.tread_w - SLOPE_RISE).abs() < 1e-6);
        assert_eq!(s.x1(), 460.0 + 12.0 * 40.0);
        // Every riser nose must land on a terrain-grid column.
        const G: f32 = 10.0;
        for k in 0..s.count {
            let nose = s.x0 + s.tread_w * k as f32;
            assert!(
                (nose / G - (nose / G).round()).abs() < 1e-3,
                "nose {nose} is not on a {G} px grid column"
            );
        }
        // 11 risers up from the toe to the top tread.
        assert!((s.flight_height() - 11.0 * 15.0).abs() < 1e-4);

        let src = s.height_map();
        // Toe at 460, first riser at 500.
        assert_eq!(src.height(460.0), FOOT_SURFACE_Y);
        assert_eq!(src.height(499.0), FOOT_SURFACE_Y);
        assert!((src.height(500.0) - (FOOT_SURFACE_Y - 15.0)).abs() < 1e-4);
        // The crest of the FIRST leg is the flight's top tread.
        assert!(
            (src.height(s.x0 + s.tread_w * s.count as f32 - 1.0) - (FOOT_SURFACE_Y - 11.0 * 15.0))
                .abs()
                < 1e-4
        );
    }

    /// The tread must be the per-PLANT advance, not one leg's stride.
    ///
    /// The ramp measured consecutive plants ~31 px apart while each leg's own
    /// stride was ~62 px. Building the tread from the stride puts one nose per
    /// 1.6 plants, which no two-legged cadence can match — that was the bug this
    /// test locks out.
    #[test]
    fn the_tread_is_the_measured_per_plant_advance() {
        let s = SlopeStairs::default();
        // Measured on MAP=ramp: plants alternate L/R at ~31 px steps.
        const MEASURED_PER_PLANT: f32 = 31.0;
        const MEASURED_PER_LEG_STRIDE: f32 = 62.0;
        assert!(
            (s.tread_w - MEASURED_PER_PLANT).abs() < 12.0,
            "tread {} should track the ~{MEASURED_PER_PLANT} px per-plant advance",
            s.tread_w
        );
        assert!(
            (s.tread_w - MEASURED_PER_LEG_STRIDE).abs() > 12.0,
            "tread {} must NOT be the {MEASURED_PER_LEG_STRIDE} px per-leg stride",
            s.tread_w
        );
    }

    /// The riser must be visible to the corner rule while the ramp's own drift
    /// stays invisible to it — the window that makes the rule fire on stairs and
    /// stay inert on the ramp.
    #[test]
    fn the_riser_is_above_the_corner_threshold_and_the_ramp_is_below() {
        let s = SlopeStairs::default();
        const THRESHOLD: f32 = 10.0; // walker_control::pose_score::CORNER_STEP_THRESHOLD
        assert!(
            s.rise() > THRESHOLD,
            "riser {} px is below the {THRESHOLD} px corner threshold: no nose would be visible",
            s.rise()
        );
        // The ramp's drift across one PLANT_WINDOW (2 columns of 10 px).
        let ramp_drift = SLOPE_RISE * 20.0;
        assert!(
            ramp_drift < THRESHOLD,
            "the ramp drifts {ramp_drift} px over a window: it would trip the corner rule"
        );
    }

    /// The map is an up-down-up walk, so it packs into one band per leg and
    /// carries `(legs) · (count − 1)` risers.
    #[test]
    fn the_flight_packs_into_square_steps_up_down_up() {
        let s = SlopeStairs::default();
        let src = s.height_map();
        let blobs = walker_terrain::pack(&src, &s.policy()).expect("the flight packs");
        assert_eq!(
            blobs.blobs.len(),
            s.legs.len(),
            "one band per leg (up, down, up)"
        );
        assert_eq!(blobs.blobs[0].x0, s.x0);
        assert_eq!(
            blobs.blobs.last().map(|b| b.x1),
            Some(src.x1()),
            "the walk must reach its far edge"
        );

        // Every riser in every leg: `count - 1` per leg.
        let risers: usize = blobs
            .blobs
            .iter()
            .map(|b| {
                b.top
                    .windows(2)
                    .filter(|w| {
                        (w[1][0] - w[0][0]).abs() < 1e-6 && (w[1][1] - w[0][1]).abs() > 1e-3
                    })
                    .count()
            })
            .sum();
        assert_eq!(
            risers,
            s.legs.len() * (s.count as usize - 1),
            "one vertical riser per step, per leg"
        );
    }

    /// The slope-matched step must be inside the swing's `v·T` path budget at
    /// the tuned walk speed — that is the whole reason this map exists. The
    /// 45° stairs (rise 40) are *not*; this test guards against someone raising
    /// `SLOPE_RISE`/`SLOPE_TREAD` back into the impossible regime.
    #[test]
    fn the_step_fits_the_default_swing_budget() {
        let s = SlopeStairs::default();
        // Tuned defaults from run_jump_during_walk.sh: v=120, T=0.28 ⇒ 33.6 px.
        let path = 120.0 * 0.28;
        let rise = s.rise();
        let arg = path * path - rise * rise;
        assert!(
            arg > 0.0,
            "rise {rise} px eats the whole {path} px budget: no horizontal advance left"
        );
        // And a real horizontal step survives (the ramp measured ~25-30 px).
        let dx = arg.sqrt();
        assert!(
            dx >= 20.0,
            "only {dx} px of horizontal advance in the riser swing"
        );
    }
}
