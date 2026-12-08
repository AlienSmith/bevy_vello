//! One low platform above a flat floor: the minimal platform-game level.
//!
//! The top sits [`PLATFORM_RISE`] px above the floor line. The default centre
//! and width are sized from the scripted run in
//! `plans/jump_during_walk_script.json`:
//!
//! - jump 1 takes off with the front foot at hip x≈440 and lands the body at
//!   hip x≈480, so the front edge at 455 clears the takeoff and the whole
//!   landing stance (~42 px) lands on the top;
//! - the back edge at 615 lets the character walk across and drop back to the
//!   floor well before the second jump (takeoff hip x≈860).
//!
//! So one run is: floor → hop onto the platform → walk across → drop to the
//! floor → hop again on the floor.

use bevy::prelude::*;

use super::{spawn_slab, FLOOR_HALF_LEN, FOOT_SURFACE_Y, SLAB_HALF_THICKNESS};
use crate::env::env_f32;

/// Default platform rise above the floor line, px.
pub const PLATFORM_RISE: f32 = 20.0;
/// Default platform centre (world x).
pub const PLATFORM_CENTER_X: f32 = 535.0;
/// Default platform half width, px.
pub const PLATFORM_HALF_W: f32 = 80.0;
/// Default platform half thickness, px. A small `PLAT_HALF_T` (e.g. 2) gives a
/// sharp 4 px ledge for tunneling tests; the floor always stays 40 px thick.
pub const PLATFORM_HALF_T: f32 = SLAB_HALF_THICKNESS;

/// One platform slab.
#[derive(Debug, Clone, Copy)]
pub struct Platform {
    /// World x of the slab centre.
    pub center_x: f32,
    /// Half width, px.
    pub half_w: f32,
    /// Top surface above the floor line, px.
    pub rise: f32,
    /// Half thickness, px (`2·half_t` is the slab's y extent).
    pub half_t: f32,
}

impl Platform {
    pub fn new(center_x: f32, half_w: f32, rise: f32) -> Self {
        Self {
            center_x,
            half_w,
            rise,
            half_t: PLATFORM_HALF_T,
        }
    }

    /// Override the slab thickness (for thin-edge tests).
    pub fn with_half_t(mut self, half_t: f32) -> Self {
        self.half_t = half_t;
        self
    }

    /// Physics-space top surface (vello y-down).
    pub fn top_y(&self) -> f32 {
        FOOT_SURFACE_Y - self.rise
    }

    /// Physics-space x span `(min, max)`.
    pub fn span(&self) -> (f32, f32) {
        (self.center_x - self.half_w, self.center_x + self.half_w)
    }
}

impl Default for Platform {
    fn default() -> Self {
        Self::new(PLATFORM_CENTER_X, PLATFORM_HALF_W, PLATFORM_RISE)
    }
}

/// One-low-platform level.
#[derive(Debug, Default, Clone, Copy)]
pub struct OnePlatform {
    pub platform: Platform,
}

impl OnePlatform {
    /// Layout overridable from env: `PLAT_X`, `PLAT_HALF_W`, `PLAT_RISE`,
    /// `PLAT_HALF_T` (each optional; defaults above).
    pub fn from_env() -> Self {
        Self {
            platform: Platform::new(
                env_f32("PLAT_X").unwrap_or(PLATFORM_CENTER_X),
                env_f32("PLAT_HALF_W").unwrap_or(PLATFORM_HALF_W),
                env_f32("PLAT_RISE").unwrap_or(PLATFORM_RISE),
            )
            .with_half_t(env_f32("PLAT_HALF_T").unwrap_or(PLATFORM_HALF_T)),
        }
    }

    pub fn name(&self) -> &'static str {
        "platform"
    }

    pub fn spawn(&self, commands: &mut Commands) {
        spawn_slab(
            commands,
            0.0,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );
        let (lo, hi) = self.platform.span();
        info!(
            "platform: x {lo:.0}..{hi:.0}, top y {:.0} ({:.0} px above the floor)",
            self.platform.top_y(),
            self.platform.rise
        );
        spawn_slab(
            commands,
            self.platform.center_x,
            self.platform.half_w,
            self.platform.top_y(),
            self.platform.half_t,
        );
    }
}
