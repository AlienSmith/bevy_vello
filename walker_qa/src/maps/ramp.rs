//! A tilted walking surface: a triangular wedge sitting on top of the
//! one-platform slab.
//!
//! The platform is the same step-up slab as [`super::OnePlatform`] (top
//! [`Platform::top_y`]); the wedge rises from the platform top at `wedge_x0` to
//! `wedge_rise` px at `wedge_x1`, so its hypotenuse is the walking surface. The
//! character lands on the platform, walks up the wedge, and drops off the far
//! end. Layout overridable with the platform env keys plus `RAMP_X0`,
//! `RAMP_X1`, `RAMP_RISE`.

use bevy::prelude::*;

use super::one_platform::{OnePlatform, Platform};
use super::{
    spawn_floor, spawn_polygon, spawn_slab, FLOOR_HALF_LEN, FOOT_SURFACE_Y, SLAB_HALF_THICKNESS,
};
use crate::env::env_f32;

/// Default wedge rise above the platform top, px.
pub const WEDGE_RISE: f32 = 30.0;

/// A platform with a triangular wedge on top.
#[derive(Debug, Clone, Copy)]
pub struct Ramp {
    pub platform: Platform,
    /// Start of the wedge base (platform top), world x.
    pub wedge_x0: f32,
    /// Far end of the wedge (also the platform's right edge), world x.
    pub wedge_x1: f32,
    /// Wedge height above the platform top, px.
    pub wedge_rise: f32,
}

impl Default for Ramp {
    fn default() -> Self {
        let platform = Platform::default();
        Self {
            platform,
            wedge_x0: platform.center_x - 25.0,
            wedge_x1: platform.center_x + platform.half_w,
            wedge_rise: WEDGE_RISE,
        }
    }
}

impl Ramp {
    pub fn from_env() -> Self {
        let platform = OnePlatform::from_env().platform;
        Self {
            platform,
            wedge_x0: env_f32("RAMP_X0").unwrap_or(platform.center_x - 25.0),
            wedge_x1: env_f32("RAMP_X1").unwrap_or(platform.center_x + platform.half_w),
            wedge_rise: env_f32("RAMP_RISE").unwrap_or(WEDGE_RISE),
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
        spawn_slab(
            commands,
            self.platform.center_x,
            self.platform.half_w,
            self.platform.top_y(),
            self.platform.half_t,
        );
        let top = self.platform.top_y();
        let apex = top - self.wedge_rise;
        let deg = self
            .wedge_rise
            .atan2(self.wedge_x1 - self.wedge_x0)
            .to_degrees();
        info!(
            "ramp: x {:.0}..{:.0}, top y {:.0} -> apex y {:.0} ({deg:.1} deg)",
            self.wedge_x0, self.wedge_x1, top, apex
        );
        spawn_polygon(
            commands,
            &[
                (self.wedge_x0, top),
                (self.wedge_x1, top),
                (self.wedge_x1, apex),
            ],
        );
    }
}
