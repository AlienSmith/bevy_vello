//! **14-pose feasibility scoring** — the flat-floor cut of the walk law
//! ([`plans/terrain-foot-placement-scoring.md`](../../plans/terrain-foot-placement-scoring.md)).
//!
//! # The rule
//!
//! The stance foot is pinned at a world x (`pin`). The swing foot will land on
//! one of the **14 traced columns** of the terrain grid
//! ([`crate::terrain_grid`]) — those are the only x's the walk has measured, and
//! the only plant positions it is allowed to ask for. For each candidate `x_p`,
//! "the hip is midway between the two feet at touchdown" implies one required
//! hip position:
//!
//! ```text
//! h(x_p) = (pin + x_p) / 2
//! ```
//!
//! and the cost of that candidate is how far `h(x_p)` is from where the hip is
//! *predicted* to be when the swing time runs out:
//!
//! ```text
//! h_ach = hip.x + v_hip.x · T_remaining
//! cost  = ((h(x_p) − h_ach) / GRID_SPACING)²
//! ```
//!
//! `GRID_SPACING = 5` makes each grid cell of mismatch cost `1.0`, so the score
//! is directly legible: "this plant asks the hip to be one cell off where it is
//! heading."
//!
//! # Flat floor: reach and velocity are the whole system
//!
//! On a flat floor every column has the same `y`, so the vertical terms of the
//! full design (`climb`, `clearance`, footprint flatness) are all zero or
//! trivially satisfied. What remains is exactly what the flat gait needs:
//!
//! - **reach** — the half-stride `L = |x_p − pin| / 2` is also the landing
//!   hip→foot offset, so `L > max_dx` is out of the leg's workspace. This is a
//!   hard gate, not a penalty;
//! - **velocity** — the prediction `h_ach` above is the only thing that makes
//!   the plant lead a moving body.
//!
//! The full design adds the per-candidate `y` (`climb`, `clear` over bumped
//! columns, footprint flatness, occupancy) on top of this same skeleton. Do not
//! add those here until a map exercises them: on flat ground they are the
//! identity, and a term that never fires is a term nobody has tested.
//!
//! # What is deliberately *not* here
//!
//! - No fallback law. If no column is a feasible candidate the caller holds in
//!   double support and reports `blocked`; it does not silently revert to
//!   `hip + ½·travelled`.
//! - No sub-cell interpolation yet. The chosen x is one of the 14 measured
//!   columns; the parabolic vertex refinement
//!   ([`plans/terrain-foot-placement-scoring.md`](../../plans/terrain-foot-placement-scoring.md)
//!   §3.1) is gated on the flat A/B showing the 5 px lattice in the stride.
//! - No hysteresis. The aim is re-scored every tick by construction, and the
//!   target is stationary under constant velocity (`hip + v·T_remaining` is
//!   invariant when `v` is), so the cheap candidate does not flicker in cruise.

use crate::terrain_grid::{TerrainGrid, GRID_SPACING};

/// One candidate pose's score.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseScore {
    /// World x of the chosen traced column.
    pub x: f32,
    /// Grid index of that column, for telemetry.
    pub column: i32,
    /// Normalised cost; `0` = the hip's predicted landing position is exactly
    /// the midpoint of the two feet.
    pub cost: f32,
}

/// The per-tick inputs the flat-floor score reads.
///
/// Borrowed by value (it is 6 floats): the controller builds it from
/// [`crate::observe::Fiction`] plus its own schedule state, so this module stays
/// pure and unit-testable without ECS.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScoreInput {
    /// World x of the planted (stance) foot — the OTHER foot.
    pub pin_x: f32,
    /// Measured hip x this tick.
    pub hip_x: f32,
    /// Measured hip velocity this tick, px/s (EMA-filtered by the observer).
    pub v_hip_x: f32,
    /// Seconds left in the swing: `swing_ts − timer`, in `[0, swing_ts]`.
    /// Zero on the landing tick, which is the only tick where the prediction
    /// `hip + v·T` is the measurement itself.
    pub t_remaining: f32,
    /// Horizontal half-stride the leg can still span at the commanded depth,
    /// `≈ 0.9·√(reach² − depth²)` — the gait's existing `max_dx`.
    pub max_dx: f32,
    /// `+1` / `−1`: travel direction. Candidates must be on this side of the
    /// pin (you do not plant a foot behind your planted foot).
    pub travel_sign: f32,
}

/// Score every traced column and return the cheapest feasible one, or `None`
/// when no column is a feasible plant.
///
/// Feasibility is only:
///
/// - the column has a measured surface ([`TerrainGrid::surface`] is `Some`);
/// - it lies ahead of the pin in the travel direction;
/// - its half-stride is inside `max_dx`.
pub fn choose(grid: &TerrainGrid, input: &ScoreInput) -> Option<PoseScore> {
    let s = if input.travel_sign < 0.0 { -1.0 } else { 1.0 };
    let h_ach = input.hip_x + input.v_hip_x * input.t_remaining.max(0.0);

    let mut best: Option<PoseScore> = None;
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let k = grid.trace_index(i);
        // A column with no measurement is not a candidate: we never place a
        // foot on ground we have not traced.
        if grid.surface(k).is_none() {
            continue;
        }
        let x_p = TerrainGrid::column_x(k);

        // Ahead of the planted foot, in the direction of travel. `0` would land
        // both feet in the same place.
        let ahead = (x_p - input.pin_x) * s;
        if ahead <= 0.0 {
            continue;
        }
        // The landing hip→foot offset is exactly half the pin-to-plant span.
        let half_stride = 0.5 * ahead;
        if half_stride > input.max_dx {
            continue;
        }

        let h = 0.5 * (input.pin_x + x_p);
        let cost = ((h - h_ach) / GRID_SPACING).powi(2);
        let better = best.is_none_or(|b| cost < b.cost);
        if better {
            best = Some(PoseScore {
                x: x_p,
                column: k,
                cost,
            });
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain_grid::GRID_TRACES;

    /// A fully-measured flat floor at `y`, windowed on `hip_x`.
    fn flat_grid(hip_x: f32, y: f32) -> TerrainGrid {
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(y));
        }
        g
    }

    fn input(pin_x: f32, hip_x: f32, v: f32, t: f32) -> ScoreInput {
        ScoreInput {
            pin_x,
            hip_x,
            v_hip_x: v,
            t_remaining: t,
            max_dx: 33.9,
            travel_sign: 1.0,
        }
    }

    #[test]
    fn picks_the_column_nearest_the_midpoint_hip() {
        // Steady state: pin is half a step ahead of the hip, and the predicted
        // landing hip is one full step ahead of `hip_x`.
        let hip = 100.0;
        let v = 40.0;
        let t = 0.28;
        let pin = hip + 0.5 * v * t; // 105.6
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, v, t)).expect("flat floor is feasible");

        // h_ach = hip + v·T = 111.2 ⇒ the ideal plant is 2·h_ach − pin = 116.8.
        let ideal = 2.0 * (hip + v * t) - pin;
        assert!(
            (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
            "chosen {} vs ideal {ideal}",
            chosen.x
        );
        // And it is on the lattice: a traced column, not an interpolated x.
        assert_eq!(chosen.x, TerrainGrid::column_x(chosen.column));
        // Its midpoint hip is within half a cell of the prediction.
        let h = 0.5 * (pin + chosen.x);
        assert!((h - (hip + v * t)).abs() <= 0.5 * GRID_SPACING + 1e-4);
    }

    #[test]
    fn the_cost_is_zero_when_the_midpoint_lands_on_the_prediction() {
        // Pin behind the hip so the midpoint plant (2·hip − pin) is exactly a
        // traced column: hip 110, pin 100 ⇒ plant 120.
        let hip = 110.0;
        let pin = 100.0;
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, 0.0, 0.0)).expect("in reach");
        assert_eq!(chosen.x, 120.0);
        assert!(chosen.cost < 1e-6, "cost {}", chosen.cost);
    }

    #[test]
    fn rejects_columns_beyond_the_leg_reach() {
        // Pin far behind the hip: every column ahead of the pin is more than
        // 2·max_dx away, so nothing is a feasible plant.
        let g = flat_grid(0.0, 311.0);
        let far = ScoreInput {
            max_dx: 33.9,
            ..input(-200.0, 0.0, 0.0, 0.0)
        };
        assert!(choose(&g, &far).is_none());
    }

    #[test]
    fn never_plans_behind_the_pin() {
        let hip = 100.0;
        let pin = 120.0; // planted ahead of the hip
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, 10.0, 0.1)).expect("some column ahead");
        assert!(
            chosen.x > pin,
            "plant {} must be ahead of the pin {pin}",
            chosen.x
        );
    }

    #[test]
    fn ignores_unknown_columns() {
        // Only three columns are measured; the chosen one must be among them.
        let hip = 100.0;
        let mut g = TerrainGrid::new(hip);
        for k in [22, 23, 24] {
            g.sample(TerrainGrid::column_x(k), Some(311.0));
        }
        let chosen = choose(&g, &input(hip + 10.0, hip, 0.0, 0.0)).expect("measured columns");
        assert!([22, 23, 24].contains(&chosen.column), "{chosen:?}");
    }

    #[test]
    fn holds_when_nothing_is_measured() {
        // The all-unknown grid: no plant exists, and the caller must hold.
        let g = TerrainGrid::new(100.0);
        assert!(choose(&g, &input(110.0, 100.0, 0.0, 0.1)).is_none());
    }

    #[test]
    fn backward_travel_is_the_mirror() {
        let hip = -100.0;
        let v = -40.0;
        let t = 0.28;
        let pin = hip + 0.5 * v * t;
        let g = flat_grid(hip, 311.0);
        let chosen = choose(
            &g,
            &ScoreInput {
                travel_sign: -1.0,
                ..input(pin, hip, v, t)
            },
        )
        .expect("flat floor is feasible");
        let ideal = 2.0 * (hip + v * t) - pin;
        assert!(
            (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
            "chosen {} vs ideal {ideal}",
            chosen.x
        );
        assert!(chosen.x < pin);
    }

    #[test]
    fn a_faster_hip_aims_further_ahead() {
        // The prediction is the only velocity dependence, and it must be
        // monotone: a faster body plans a longer reach — exactly the property
        // the old "½·travelled" law could not express mid-swing.
        let hip = 0.0;
        let pin = 10.0;
        let g = flat_grid(hip, 311.0);
        let slow = choose(&g, &input(pin, hip, 20.0, 0.2)).unwrap();
        let fast = choose(&g, &input(pin, hip, 80.0, 0.2)).unwrap();
        assert!(
            fast.x >= slow.x,
            "fast {} must not aim behind slow {}",
            fast.x,
            slow.x
        );
        assert!(fast.x > slow.x, "some forward difference is expected");
    }
}
