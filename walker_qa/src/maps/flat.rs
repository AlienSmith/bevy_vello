//! Flat ground: the full-width floor (laid as flush chunks). The default QA map.

use bevy::prelude::*;

use super::{spawn_floor, FLOOR_HALF_LEN, FOOT_SURFACE_Y, SLAB_HALF_THICKNESS};

/// Flat-ground level.
#[derive(Debug, Default, Clone, Copy)]
pub struct FlatGround;

impl FlatGround {
    pub const fn new() -> Self {
        Self
    }

    pub fn name(&self) -> &'static str {
        "flat"
    }

    pub fn spawn(&self, commands: &mut Commands) {
        spawn_floor(
            commands,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );
    }
}
