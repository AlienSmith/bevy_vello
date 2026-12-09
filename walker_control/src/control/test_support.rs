//! Shared fixtures for the control submodules' `#[cfg(test)]` modules.

use glam::Vec2;

use crate::observe::{Fiction, FootState};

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
        // No terrain information in fixtures: the all-unknown grid, which the
        // gait reads as "today's flat-floor behaviour".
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
