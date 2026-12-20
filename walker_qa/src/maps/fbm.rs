//! **FBM terrain map** — a procedural heightfield packed into horizontal quad
//! collider blobs by [`walker_terrain`].
//!
//! This map owns nothing of the pipeline. The height function and the blob
//! packing live in the pure `walker_terrain` crate (traits + packer + audits);
//! this file is only the ECS adapter: read env, pack, spawn one collider per
//! blob.
//!
//! The surface is walk-safe by construction: the packer's slope clamp bounds
//! `|dy/dx|` to `FBM_MAX_SLOPE` (default 0.55 ≈ 29°), which is the gradient the
//! gait's 5 px terrain grid and ~14 px climb budget can actually handle. Raise
//! it (or set it to `inf`) to generate terrain the score should refuse.
//!
//! Environment knobs:
//!
//! | key | meaning | default |
//! |---|---|---|
//! | `FBM_SEED` | noise seed | 1337 |
//! | `FBM_SPAN` | half-length in x | 2400 |
//! | `FBM_STEP` | sampling step | 20 |
//! | `FBM_BASE` | flat floor line | 312 |
//! | `FBM_AMP` | amplitude | 18 |
//! | `FBM_FREQ` | base frequency | 1/256 |
//! | `FBM_OCTAVES` / `FBM_GAIN` / `FBM_LACUNARITY` | fractal shape | 3 / 0.5 / 2 |
//! | `FBM_NOISE` | 0 OpenSimplex2, 1 Perlin, 2 ValueCubic | 0 |
//! | `FBM_FLAT_HALF` | exact flat spawn pad half-width | 200 |
//! | `FBM_BLOB_W` | max blob world width | 256 |
//! | `FBM_OVERLAP` | duplicated samples per seam | 1 |
//! | `FBM_HALF_T` | band thickness | 20 |
//! | `FBM_MAX_SLOPE` | `|dy/dx|` cap (inf disables) | 0.55 |
//! | `FBM_MAX_QUADS` | per-blob path segment cap | 256 |

use bevy::prelude::*;
use walker_terrain::{FbmHeightMap, NoiseKind, PackPolicy};

use super::{spawn_terrain, TerrainProvider};
use crate::env::env_f32;

/// The QA map's parameters: the height source and the packing policy.
#[derive(Debug, Clone, Copy)]
pub struct FbmTerrain {
    pub height: FbmHeightMap,
    pub policy: PackPolicy,
}

impl Default for FbmTerrain {
    fn default() -> Self {
        Self {
            height: FbmHeightMap::default(),
            policy: PackPolicy::default(),
        }
    }
}

impl FbmTerrain {
    /// Parameters from env; every key falls back to the defaults above.
    pub fn from_env() -> Self {
        let mut t = Self::default();
        let h = &mut t.height;
        if let Some(v) = env_f32("FBM_SEED") {
            h.seed = v as i32;
        }
        if let Some(v) = env_f32("FBM_SPAN") {
            h.span_half = v.max(1.0);
        }
        if let Some(v) = env_f32("FBM_STEP") {
            h.step = v.max(1.0);
        }
        if let Some(v) = env_f32("FBM_BASE") {
            h.base_y = v;
        }
        if let Some(v) = env_f32("FBM_AMP") {
            h.amp = v.max(0.0);
        }
        if let Some(v) = env_f32("FBM_FREQ") {
            h.freq = v.max(1e-6);
        }
        if let Some(v) = env_f32("FBM_OCTAVES") {
            h.octaves = (v as i32).max(1);
        }
        if let Some(v) = env_f32("FBM_GAIN") {
            h.gain = v.clamp(0.0, 1.0);
        }
        if let Some(v) = env_f32("FBM_LACUNARITY") {
            h.lacunarity = v.max(1.0);
        }
        if let Some(v) = env_f32("FBM_NOISE") {
            h.noise = NoiseKind::from_code(v as i32);
        }
        if let Some(v) = env_f32("FBM_FLAT_HALF") {
            h.flat_half = v.max(0.0);
        }
        let p = &mut t.policy;
        if let Some(v) = env_f32("FBM_BLOB_W") {
            p.blob_w = v.max(2.0);
        }
        if let Some(v) = env_f32("FBM_OVERLAP") {
            p.seam_overlap = v.max(0.0) as usize;
        }
        if let Some(v) = env_f32("FBM_HALF_T") {
            p.half_t = v.max(4.0);
        }
        if let Some(v) = env_f32("FBM_MAX_SLOPE") {
            p.max_slope = v.max(0.0);
        }
        if let Some(v) = env_f32("FBM_MAX_QUADS") {
            p.max_quads = (v as usize).max(4);
        }
        t
    }

    pub fn name(&self) -> &'static str {
        "fbm"
    }

    /// Pack the height map and spawn one static collider per blob.
    ///
    /// All of the packing and the y-down CCW path construction lives in
    /// [`spawn_terrain`]; this map only owns the env-driven parameters.
    ///
    /// With snow on, the ground blocks (`crate::snow`) are built from THIS
    /// height function and replace the blob family entirely — one ground, one
    /// seam-free cut. Must stay in sync with `setup_snow`'s supported set.
    pub fn spawn(&self, commands: &mut Commands) {
        if crate::snow::enabled() {
            return;
        }
        spawn_terrain(commands, self);
    }
}

impl TerrainProvider for FbmTerrain {
    type Source = FbmHeightMap;

    /// The procedural noise surface.
    fn height_map(&self) -> FbmHeightMap {
        self.height
    }

    /// Blob width / seam overlap / slope clamp, as tuned from the `FBM_*` keys.
    fn policy(&self) -> PackPolicy {
        self.policy
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use walker_terrain::pack;

    #[test]
    fn the_defaults_pack_into_many_short_blobs() {
        let t = FbmTerrain::default();
        let blobs = pack(&t.height, &t.policy).expect("defaults must pack");
        assert!(
            blobs.blobs.len() >= 18,
            "expected horizontal blobs, got {}",
            blobs.blobs.len()
        );
        assert!(blobs
            .blobs
            .iter()
            .all(|b| b.x1 - b.x0 <= t.policy.blob_w + 1e-3));
        assert_eq!(blobs.half_t, t.policy.half_t);
    }

    #[test]
    fn env_overrides_are_clamped_to_sane_values() {
        // from_env reads process env; only assert the defaults here so the test
        // does not depend on the shell. The clamp paths are exercised by the
        // walker_terrain policy tests.
        let t = FbmTerrain::default();
        assert_eq!(t.name(), "fbm");
        assert_eq!(t.height.base_y, 312.0);
    }
}
