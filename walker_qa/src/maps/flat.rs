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
        // With snow on, the ground blocks (`crate::snow`) are the ONLY ground
        // colliders — spawning the slab row as well is the two-family overlap
        // that stranded the knee. This map must stay in sync with `setup_snow`'s
        // supported set.
        if crate::snow::enabled() {
            return;
        }
        spawn_floor(
            commands,
            FLOOR_HALF_LEN,
            FOOT_SURFACE_Y,
            SLAB_HALF_THICKNESS,
        );
    }
}
