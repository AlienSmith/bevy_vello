//! Terrain support selection for the mocap lower body.
//!
//! The clip is hip-relative and in-place: it says where each foot should be
//! *relative to the hip*, not which world point to plant on. This module picks
//! a stance support sample from the measured terrain grid by comparing the
//! candidate hip→foot vector with the mocap hip→foot vector (distance and
//! direction in one error term), with slope and reach preferences.

use glam::Vec2;

use crate::terrain_grid::{TerrainGrid, GRID_SPACING};

/// Penalty on a cell whose two bounding traces disagree (a riser face).
const SLOPE_WEIGHT: f32 = 4.0;
/// Penalty per squared pixel a candidate chord exceeds the leg's safe reach.
/// Strong enough that a modest reach overshoot loses to a farther but legal cell.
const REACH_WEIGHT: f32 = 20.0;
/// Slack on the reachability gate: one grid cell, covering the cell-centre
/// quantization and the few px between the desired foot y and the cell surface.
const REACH_SLACK: f32 = GRID_SPACING;

/// Pick the terrain support point whose hip→foot distance/direction is closest
/// to the mocap-implied `desired` foot, preferring flat cells and reachable
/// chords.
///
/// Candidates are the centres of the measured terrain-grid cells (`x_mid`,
/// `surface`), so a riser face is a sloped cell and a flat tread is a flat one.
/// Returns `None` when the window has no cell with two solid traces (the
/// all-unknown startup state), which lets the caller keep its old fallback.
pub(super) fn choose_stance_support(
    terrain: &TerrainGrid,
    hip: Vec2,
    desired: Vec2,
    max_chord: f32,
    flat_eps: f32,
) -> Option<Vec2> {
    if !hip.is_finite() || !desired.is_finite() || !max_chord.is_finite() {
        return None;
    }
    let want = desired - hip;
    let mut best: Option<(f32, Vec2)> = None;
    for cell in terrain.cells() {
        let Some(y) = cell.surface() else {
            continue;
        };
        let p = Vec2::new(cell.x_mid(), y);
        let cand = p - hip;
        // A support the leg cannot reach is not a candidate at all. Without this
        // a sparse/partially-measured grid can return a cell far outside reach
        // as the "closest" one (measured: a 66 px pin jump on landing).
        if cand.length() > max_chord + REACH_SLACK {
            continue;
        }
        // One term covers both distance and direction: the vector difference.
        let mut score = (cand - want).length_squared();
        let slope = cell.slope().unwrap_or(0.0);
        if slope.abs() > flat_eps {
            score += SLOPE_WEIGHT * slope * slope;
        }
        let over = (cand.length() - max_chord).max(0.0);
        score += REACH_WEIGHT * over * over;
        if best.map_or(true, |(b, _)| score < b) {
            best = Some((score, p));
        }
    }
    best.map(|(_, p)| p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain_grid::{GRID_SPACING, GRID_TRACES};

    fn flat_grid(y: f32) -> TerrainGrid {
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(y));
        }
        g
    }

    #[test]
    fn a_flat_floor_picks_the_cell_nearest_the_desired_foot() {
        let g = flat_grid(-30.0);
        let p = choose_stance_support(
            &g,
            Vec2::new(0.0, -100.0),
            Vec2::new(37.0, -30.0),
            110.0,
            2.0,
        )
        .expect("flat terrain is measurable");
        assert_eq!(p, Vec2::new(35.0, -30.0));
    }

    #[test]
    fn a_riser_cell_loses_to_a_flat_cell() {
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            let y = if x >= 0.0 { -60.0 } else { -30.0 };
            g.sample(x, Some(y));
        }
        // Cell k=-1 (-10..0) has traces (-30, -60) => middle of a riser.
        // Desired (-5, -50) is closest to its centre (-5, -45), but the flat
        // cell at x=5, y=-60 must win the slope penalty.
        let p = choose_stance_support(
            &g,
            Vec2::new(0.0, -100.0),
            Vec2::new(-5.0, -50.0),
            110.0,
            2.0,
        )
        .expect("step terrain is measurable");
        assert_eq!(p, Vec2::new(5.0, -60.0));
    }

    #[test]
    fn an_out_of_reach_candidate_can_lose_to_a_reachable_one() {
        // Hip and floor on the same line keeps the geometry simple: chord = |x|.
        let g = flat_grid(-40.0);
        let p = choose_stance_support(&g, Vec2::new(0.0, -40.0), Vec2::new(50.0, -40.0), 15.0, 2.0)
            .expect("flat terrain is measurable");
        assert!(p.x.abs() <= 15.0, "picked an out-of-reach cell: {p:?}");
    }

    #[test]
    fn an_unknown_grid_returns_none() {
        let g = TerrainGrid::new(0.0);
        assert!(choose_stance_support(&g, Vec2::ZERO, Vec2::new(20.0, 10.0), 110.0, 2.0).is_none());
    }

    #[test]
    fn an_unreachable_support_is_rejected_instead_of_planted() {
        // Only one measured cell, far outside the leg's reach from the hip. A
        // sparse grid (e.g. mid-refresh) must yield None, not a far-away plant.
        let mut g = TerrainGrid::new(0.0);
        let k = (150.0 / GRID_SPACING) as i32;
        assert!(g.sample(k as f32 * GRID_SPACING, Some(-30.0)));
        assert!(g.sample((k + 1) as f32 * GRID_SPACING, Some(-30.0)));
        let p = choose_stance_support(
            &g,
            Vec2::new(0.0, -100.0),
            Vec2::new(30.0, -30.0),
            110.0,
            2.0,
        );
        assert!(p.is_none(), "a cell beyond reach must not win: {p:?}");
    }
}
