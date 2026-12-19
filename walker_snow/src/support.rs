//! Support outlines: the walkable top of the compressed snow.
//!
//! These are **not** contours of snow cells. They are the static terrain
//! outline, sampled once and displaced along each sample's own normal by the
//! compressed-depth integral. The grid only answers "how far"; the base outline
//! supplies "where", so the curve stays smooth at any grid resolution and no
//! cell scanning is needed to find it.
//!
//! Chunks share their boundary sample, so consecutive chunks' curves meet
//! exactly. A chunk whose depth stays below ~1.5 px is left to the base
//! terrain's own collider (the engine can skip it via [`SupportChunk::usable`]).

use glam::Vec2;

use crate::fit;
use crate::grid::Bounds;
use crate::terrain::OutlineSample;
use crate::Quad;

/// One rebuilt piece of the support curve.
#[derive(Clone, Debug, Default)]
pub struct SupportChunk {
    /// World points along the compressed surface.
    pub points: Vec<Vec2>,
    /// The same points fitted to quadratics.
    pub quads: Vec<Quad>,
    pub bounds: Bounds,
    pub max_depth: f32,
}

impl SupportChunk {
    /// Deep enough to be worth its own collider; thinner chunks coincide with
    /// the base terrain within a pixel and a half.
    pub fn usable(&self) -> bool {
        self.max_depth >= crate::SUPPORT_MIN_DEPTH
    }
}

/// Build every support chunk: contiguous floor-like runs of each outline loop,
/// cut every [`crate::SUPPORT_CHUNK_LEN`] px of arc length.
pub fn chunks(snow: &crate::Snow) -> Vec<SupportChunk> {
    let mut out = Vec::new();
    for samples in snow.terrain().outlines() {
        let mut i = 0;
        while i < samples.len() {
            if !samples[i].floor_like {
                i += 1;
                continue;
            }
            let start = i;
            while i + 1 < samples.len() && samples[i + 1].floor_like {
                i += 1;
            }
            let end = i;
            cut_run(snow, samples, start, end, &mut out);
            i = end + 1;
        }
    }
    out
}

fn cut_run(
    snow: &crate::Snow,
    samples: &[OutlineSample],
    start: usize,
    end: usize,
    out: &mut Vec<SupportChunk>,
) {
    let mut s = start;
    let mut arc = 0.0;
    for k in start + 1..=end {
        arc += (samples[k].p - samples[k - 1].p).length();
        if arc >= crate::SUPPORT_CHUNK_LEN {
            out.push(build(snow, &samples[s..=k]));
            s = k;
            arc = 0.0;
        }
    }
    if s < end {
        out.push(build(snow, &samples[s..=end]));
    }
}

fn build(snow: &crate::Snow, samples: &[OutlineSample]) -> SupportChunk {
    let mut points = Vec::with_capacity(samples.len());
    let mut min = Vec2::splat(f32::INFINITY);
    let mut max = Vec2::splat(f32::NEG_INFINITY);
    let mut max_depth: f32 = 0.0;
    for s in samples {
        let d = snow.march(s.p, s.n).compressed;
        let p = s.p + s.n * d;
        max_depth = max_depth.max(d);
        min = min.min(p);
        max = max.max(p);
        points.push(p);
    }
    SupportChunk {
        quads: fit::open(&points),
        points,
        bounds: Bounds::new(min, max),
        max_depth,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::Bounds;
    use crate::terrain::Terrain;
    use crate::Snow;
    use glam::Vec2;

    fn flat() -> Snow {
        let terrain = Terrain::heightfield(
            Bounds::new(Vec2::new(-100.0, 200.0), Vec2::new(100.0, 400.0)),
            10.0,
            2.0,
            |_| 300.0,
        );
        Snow::new(terrain)
    }

    #[test]
    fn with_no_snow_the_support_is_the_base_surface() {
        let snow = flat();
        let chunks = chunks(&snow);
        assert!(!chunks.is_empty());
        for c in &chunks {
            for p in &c.points {
                assert!((p.y - 300.0).abs() < 1e-3, "{p:?}");
            }
            assert_eq!(c.max_depth, 0.0);
            assert!(!c.usable());
        }
    }

    #[test]
    fn chunks_share_their_boundary_sample() {
        let snow = flat();
        let chunks = chunks(&snow);
        // ±100 px at 2 px samples is 101 points; 50 px chunks share ends.
        assert!(chunks.len() >= 3);
        for w in chunks.windows(2) {
            let a = w[0].points.last().unwrap();
            let b = w[1].points.first().unwrap();
            assert!((*a - *b).length() < 1e-6);
        }
    }
}
