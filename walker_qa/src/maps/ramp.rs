//! One large triangular ramp standing on the floor: the character walks up the
//! hypotenuse, reaches the apex, and drops off the vertical far wall.
//!
//! The ramp is a **single** convex triangle spawned by [`spawn_polygon`]. There
//! is no separate platform slab underneath it — an extra slab poking out of the
//! slope only gives the physics solver a second, redundant surface to resolve
//! against (and a ledge to snag on), so the ramp is one collider only.
//!
//! Vertices are physics space (vello y-down): the toe sits on the floor at
//! `x0`, the base runs along the floor to `x1`, and the apex rises `rise` px
//! above the floor at `x1`. They wind counter-clockwise in that y-down frame
//! (see [`Ramp::spawn`]). Layout overridable with `RAMP_X0`, `RAMP_X1`,
//! `RAMP_RISE` (the default span follows the one-platform layout, so `PLAT_X` /
//! `PLAT_HALF_W` still move it).

use bevy::prelude::*;

use super::one_platform::OnePlatform;
use super::{spawn_floor, spawn_polygon, FLOOR_HALF_LEN, FOOT_SURFACE_Y, SLAB_HALF_THICKNESS};
use crate::env::env_f32;

/// Default apex height above the floor line, px.
pub const RAMP_RISE: f32 = 60.0;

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

        let base_y = FOOT_SURFACE_Y;
        let apex_y = base_y - self.rise;
        let deg = self.rise.atan2(self.x1 - self.x0).to_degrees();
        info!(
            "ramp: base x {:.0}..{:.0}, floor y {:.0} -> apex y {:.0} ({deg:.1} deg)",
            self.x0, self.x1, base_y, apex_y
        );

        // Winding: `spawn_polygon` authors the path in vello's y-down frame, so
        // the vertices must run counter-clockwise **as drawn on screen**, which
        // with y pointing down is a positive shoelace area:
        // far-apex -> far-bottom -> toe (down the far wall, back along the
        // floor, up the slope). `path_to_ccw_quad_path` inspects only the last
        // two segments and reverses the path when their cross product is
        // negative, so this order keeps its heuristic a no-op and the collider
        // is encoded exactly as authored.
        let points = [(self.x1, apex_y), (self.x1, base_y), (self.x0, base_y)];
        debug_assert!(
            signed_area_y_down(&points) > 0.0,
            "ramp triangle must be CCW in vello's y-down frame, got area {}",
            signed_area_y_down(&points)
        );
        spawn_polygon(commands, &points);
    }
}

/// Shoelace area of a physics-space polygon at the vertices' own resolution.
/// Physics space is vello's y-down space (translation is irrelevant to the
/// area), so a positive result means counter-clockwise as drawn on screen —
/// the winding `path_to_ccw_quad_path` keeps.
fn signed_area_y_down(points: &[(f32, f32)]) -> f32 {
    let mut sum = 0.0;
    for i in 0..points.len() {
        let (x_a, y_a) = points[i];
        let (x_b, y_b) = points[(i + 1) % points.len()];
        sum += x_a * y_b - x_b * y_a;
    }
    0.5 * sum
}
