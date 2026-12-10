//! **FBM height map** — the procedural source: FastNoiseLite fractal brownian
//! motion sampled on the CPU.
//!
//! This is deliberately not the GPU fog noise texture. A collider needs heights
//! at *arbitrary* world x at map-build time, on the CPU, deterministically for a
//! seed — a 2-D texture sampled by a shader is the wrong tool.
//!
//! # Flat spawn pad
//!
//! The amplitude fades in with `smoothstep` over `[flat_half, 2·flat_half]`, so
//! `|x| ≤ flat_half` is exactly `base_y`. The character spawns at the origin and
//! every scripted walk opens there, so the pad is what keeps the QA baseline
//! comparable with `MAP=flat`.
//!
//! # Band limitation is the *packer's* job
//!
//! The source can produce any frequency; the packer applies
//! [`PackPolicy::max_slope`](crate::PackPolicy::max_slope) to whatever it
//! samples. Keeping the two separate means an authored source (stairs, cliffs)
//! can opt out of the clamp without changing the FBM source at all.

use fastnoise_lite::{FastNoiseLite, FractalType, NoiseType};

use crate::HeightMapSource;

/// Which FastNoiseLite algorithm the fractal is built on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoiseKind {
    OpenSimplex2,
    Perlin,
    ValueCubic,
}

impl NoiseKind {
    fn noise_type(self) -> NoiseType {
        match self {
            NoiseKind::OpenSimplex2 => NoiseType::OpenSimplex2,
            NoiseKind::Perlin => NoiseType::Perlin,
            NoiseKind::ValueCubic => NoiseType::ValueCubic,
        }
    }

    /// Env-code used by the QA harness: 0 OpenSimplex2, 1 Perlin, 2 ValueCubic.
    pub fn from_code(code: i32) -> Self {
        match code {
            1 => NoiseKind::Perlin,
            2 => NoiseKind::ValueCubic,
            _ => NoiseKind::OpenSimplex2,
        }
    }
}

/// A seeded FBM height field centred on `base_y`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FbmHeightMap {
    pub seed: i32,
    /// Half the world length covered.
    pub span_half: f32,
    /// The flat line the profile is centred on (y-down).
    pub base_y: f32,
    /// Peak-to-mean amplitude, px.
    pub amp: f32,
    /// Base frequency, cycles per px (wavelength ≈ 1/freq).
    pub freq: f32,
    pub octaves: i32,
    pub gain: f32,
    pub lacunarity: f32,
    pub noise: NoiseKind,
    /// `|x| ≤ flat_half` is exactly `base_y`.
    pub flat_half: f32,
    /// Preferred sampling spacing, px.
    pub step: f32,
}

impl Default for FbmHeightMap {
    fn default() -> Self {
        Self {
            seed: 1337,
            span_half: 2400.0,
            base_y: 312.0,
            // 18 px of relief: interesting, but inside the gait's climb budget.
            amp: 18.0,
            // ~256 px wavelength: features are far wider than the 10 px
            // minimum the terrain grid's contract assumes.
            freq: 1.0 / 256.0,
            octaves: 3,
            gain: 0.5,
            lacunarity: 2.0,
            noise: NoiseKind::OpenSimplex2,
            // 200 px of exact flat floor under the spawn pose.
            flat_half: 200.0,
            step: 20.0,
        }
    }
}

impl FbmHeightMap {
    fn sampler(&self) -> FastNoiseLite {
        let mut n = FastNoiseLite::with_seed(self.seed);
        n.set_frequency(Some(self.freq));
        n.set_noise_type(Some(self.noise.noise_type()));
        n.set_fractal_type(Some(FractalType::FBm));
        n.set_fractal_octaves(Some(self.octaves.max(1)));
        n.set_fractal_lacunarity(Some(self.lacunarity.max(1.0)));
        n.set_fractal_gain(Some(self.gain.clamp(0.0, 1.0)));
        n
    }
}

impl HeightMapSource for FbmHeightMap {
    fn domain(&self) -> (f32, f32) {
        (-self.span_half, self.span_half)
    }

    fn height(&self, x: f32) -> f32 {
        let pad = if self.flat_half <= 0.0 {
            1.0
        } else if x.abs() <= self.flat_half {
            0.0
        } else {
            let t = ((x.abs() - self.flat_half) / self.flat_half).clamp(0.0, 1.0);
            t * t * (3.0 - 2.0 * t)
        };
        if pad == 0.0 || self.amp == 0.0 {
            return self.base_y;
        }
        let n = self.sampler().get_noise_2d(x, 0.0).clamp(-1.0, 1.0);
        self.base_y - self.amp * n * pad
    }

    fn sample_step(&self) -> f32 {
        self.step.max(1.0)
    }

    fn describe(&self) -> String {
        format!(
            "fbm(seed={},span={:.1},base={:.1},amp={:.3},freq={:.9},oct={},gain={:.4},lac={:.3},noise={:?},flat={:.1})",
            self.seed,
            self.span_half,
            self.base_y,
            self.amp,
            self.freq,
            self.octaves,
            self.gain,
            self.lacunarity,
            self.noise,
            self.flat_half
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_spawn_pad_is_exactly_flat() {
        let m = FbmHeightMap::default();
        assert_eq!(m.height(0.0), 312.0);
        assert_eq!(m.height(0.9 * m.flat_half), 312.0);
        assert_eq!(m.height(-m.flat_half), 312.0);
        assert!(m.height(2.0 * m.flat_half) != 312.0);
    }

    #[test]
    fn the_source_actually_varies_and_is_seeded() {
        let m = FbmHeightMap::default();
        let lo = (-2400..=2400)
            .step_by(40)
            .map(|i| m.height(i as f32))
            .fold(f32::INFINITY, f32::min);
        let hi = (-2400..=2400)
            .step_by(40)
            .map(|i| m.height(i as f32))
            .fold(f32::NEG_INFINITY, f32::max);
        assert!(hi - lo > 8.0, "relief {} px", hi - lo);

        let mut other = m;
        other.seed += 1;
        assert_ne!(m.height(700.0), other.height(700.0));
    }

    #[test]
    fn zero_amplitude_is_flat_everywhere() {
        let mut m = FbmHeightMap::default();
        m.amp = 0.0;
        assert!((0..200).all(|i| m.height(i as f32 * 20.0 - 2000.0) == 312.0));
    }

    #[test]
    fn the_descriptor_is_stable() {
        let m = FbmHeightMap::default();
        assert_eq!(m.describe(), m.describe());
        assert!(m.describe().starts_with("fbm(seed=1337,"));
    }

    #[test]
    fn the_domain_is_symmetric() {
        let m = FbmHeightMap::default();
        assert_eq!(m.domain(), (-2400.0, 2400.0));
    }
}
