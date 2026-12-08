//! Flat ground: one full-width floor slab. The default QA map.

use bevy::prelude::*;

use super::{spawn_slab, FLOOR_HALF_LEN, FOOT_SURFACE_Y, SLAB_HALF_THICKNESS};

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
        spawn_slab(
            commands,
            0.0,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );
    }
}
