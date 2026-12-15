//! Shared fixtures for the control submodules' `#[cfg(test)]` modules.

use glam::Vec2;

use crate::observe::{Fiction, FootState};
use crate::terrain_grid::{TerrainGrid, GRID_TRACES};

/// A fully-measured flat floor at `y`, windowed on `hip_x` — what the observer
/// hands the gait once the probe stage has filled all 14 columns.
pub(crate) fn flat_terrain(hip_x: f32, y: f32) -> TerrainGrid {
    let mut g = TerrainGrid::new(hip_x);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        g.sample(x, Some(y));
    }
    g
}

/// A flat floor that simply ENDS at `edge_x` — every column at or past the edge
/// is a traced `Miss`, which is how the grid says "ground we measured and found
/// absent". That is the ledge signal the airborne rule now requires.
pub(crate) fn cliff_terrain(hip_x: f32, y: f32, edge_x: f32) -> TerrainGrid {
    let mut g = TerrainGrid::new(hip_x);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        if x >= edge_x {
            g.sample(x, None);
        } else {
            g.sample(x, Some(y));
        }
    }
    g
}

pub(crate) fn fiction(
    hip: Vec2,
    feet: [Vec2; 2],
    touching: [bool; 2],
    lean: f32,
    v: Vec2,
) -> Fiction {
    Fiction {
        dt: 1.0 / 90.0,
        hip,
        v_hip: v,
        lean,
        lean_rate: 0.0,
        com: hip,
        v_com: v,
        ang_momentum: 0.0,
        omega_com: 0.0,
        feet: [
            FootState {
                pos: feet[0],
                vel: Vec2::ZERO,
                touching: touching[0],
            },
            FootState {
                pos: feet[1],
                vel: Vec2::ZERO,
                touching: touching[1],
            },
        ],
        grounded: touching[0] || touching[1],
        body_contact: false,
        feet_guarded: [false; 2],
        // A measured flat floor. The gait no longer has a fallback law: with
        // no traced columns it holds in double support, so a fixture that
        // expects it to walk must hand it the floor the observer would have.
        terrain: flat_terrain(hip.x, feet[0].y),
        ..Fiction::default()
    }
}

pub(crate) fn centered() -> Fiction {
    // Feet at ±STANCE_SPREAD, exactly on the x-stance: standing holds x and
    // only lifts the hip toward the stand height.
    fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-10.0, -90.0), Vec2::new(10.0, -90.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    )
}
