//! **Seeded fractal noise** — the one procedural source in the repo.
//!
//! This was the private core of [`crate::FbmHeightMap`], where it could only ever
//! produce a terrain height. Pulling it out means any shape can ask for the same
//! deterministic field: the terrain profile, the lumpy snowball outline, and later
//! the snow deposits. Same seed, same numbers, on every machine and every run —
//! which is the property the QA harness depends on.
//!
//! CPU-side and deliberately not the GPU fog noise texture: a shape generator
//! needs values at arbitrary coordinates, outside any shader.
//!
//! # Sampling a closed loop
//!
//! [`Fbm::lumpy_circle`] evaluates the field on a *circle in noise space*
//! (`cos θ, sin θ`). Because that path is itself closed, the returned polyline
//! closes with no seam and no special-casing of the last point — the usual way to
//! get a periodic 1-D profile out of a 2-D field.

use fastnoise_lite::{FastNoiseLite, FractalType, NoiseType};

/// Which FastNoiseLite algorithm the fractal is built on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NoiseKind {
    OpenSimplex2,
    Perlin,
    ValueCubic,
}

impl NoiseKind {
    pub(crate) fn noise_type(self) -> NoiseType {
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

/// A seeded fractal brownian motion field.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fbm {
    pub seed: i32,
    /// Cycles per unit of input space (wavelength ≈ 1/freq).
    pub freq: f32,
    pub octaves: i32,
    pub gain: f32,
    pub lacunarity: f32,
    pub kind: NoiseKind,
}

impl Default for Fbm {
    fn default() -> Self {
        Self::new(1337, 1.0 / 256.0)
    }
}

impl Fbm {
    /// Two octaves (the base frequency plus one doubled at half gain), gain 0.5,
    /// lacunarity 2, OpenSimplex2. Enough structure for a hand-thrown snowball
    /// without coupling a stack of frequencies together.
    pub fn new(seed: i32, freq: f32) -> Self {
        Self {
            seed,
            freq,
            octaves: 2,
            gain: 0.5,
            lacunarity: 2.0,
            kind: NoiseKind::OpenSimplex2,
        }
    }

    /// A field for [`Self::lumpy_circle`] with `lobes` base bumps around the loop.
    pub fn lobed(seed: i32, lobes: f32) -> Self {
        Self::new(seed, lobes.max(0.1) / std::f32::consts::TAU)
    }

    /// A configured sampler. `FastNoiseLite` is not stored on the struct (it is
    /// not `Copy`/`Clone`-friendly across the API), so callers that sample many
    /// points build one once and reuse it — see [`Self::lumpy_circle`].
    pub fn sampler(&self) -> FastNoiseLite {
        let mut n = FastNoiseLite::with_seed(self.seed);
        n.set_frequency(Some(self.freq.max(1e-9)));
        n.set_noise_type(Some(self.kind.noise_type()));
        n.set_fractal_type(Some(FractalType::FBm));
        n.set_fractal_octaves(Some(self.octaves.max(1)));
        n.set_fractal_lacunarity(Some(self.lacunarity.max(1.0)));
        n.set_fractal_gain(Some(self.gain.clamp(0.0, 1.0)));
        n
    }

    /// The field at one point, clamped to `[-1, 1]`.
    pub fn sample(&self, x: f32, y: f32) -> f32 {
        self.sampler().get_noise_2d(x, y).clamp(-1.0, 1.0)
    }

    /// A closed, smooth, seeded lumpy circle: `samples` points at
    /// `radius · (1 + amp · noise)` around the origin.
    ///
    /// The field is evaluated on the **unit circle**, so the loop closes exactly
    /// (θ = 0 and θ = 2π hit the same noise coordinate) with no seam handling. How
    /// many bumps fit around it is the field's own `freq`: at `freq = lobes / 2π`
    /// one lap covers `lobes` wavelengths. `amp` is a fraction of `radius`
    /// (`0.2` = ±20%); `amp = 0` gives a regular polygon on the circle.
    ///
    /// `radius` only scales the result, so lumpiness is relative: a 12 px ball and
    /// a 40 px ball get the same number of lobes.
    pub fn lumpy_circle(&self, radius: f32, amp: f32, samples: usize) -> Vec<[f32; 2]> {
        let samples = samples.max(3);
        let mut noise = self.sampler();
        (0..samples)
            .map(|i| {
                let t = std::f32::consts::TAU * i as f32 / samples as f32;
                let (s, c) = t.sin_cos();
                let n = noise.get_noise_2d(c, s).clamp(-1.0, 1.0);
                let r = radius * (1.0 + amp * n);
                [r * c, r * s]
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_field_is_seeded_and_in_range() {
        let a = Fbm::new(1337, 0.2);
        let b = Fbm::new(1337, 0.2);
        let c = Fbm::new(1338, 0.2);
        let mut spread = 0.0;
        for i in 0..64 {
            let (x, y) = (i as f32 * 0.7, i as f32 * -0.31);
            let v = a.sample(x, y);
            assert!((-1.0..=1.0).contains(&v), "{v} out of range");
            assert_eq!(v, b.sample(x, y), "same seed must agree");
            spread += (v - c.sample(x, y)).abs();
        }
        assert!(spread > 1.0, "a different seed must differ");
    }

    #[test]
    fn zero_amplitude_is_a_regular_polygon_on_the_circle() {
        let pts = Fbm::lobed(7, 3.0).lumpy_circle(12.0, 0.0, 14);
        assert_eq!(pts.len(), 14);
        for p in &pts {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!((r - 12.0).abs() < 1e-4, "radius {r}");
        }
    }

    #[test]
    fn the_lumpy_circle_stays_in_its_band_and_closes() {
        let (radius, amp) = (12.0f32, 0.25);
        let pts = Fbm::lobed(7, 3.0).lumpy_circle(radius, amp, 14);
        for p in &pts {
            let r = (p[0] * p[0] + p[1] * p[1]).sqrt();
            assert!(
                r > radius * (1.0 - amp) - 1e-3 && r < radius * (1.0 + amp) + 1e-3,
                "radius {r} outside the band"
            );
        }
        // Closed by construction: the step from the last point back to the first
        // is the same size as any other step, so there is no seam to smooth.
        let step = |a: &[f32; 2], b: &[f32; 2]| ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt();
        let inner = (1..pts.len() - 1).map(|i| step(&pts[i], &pts[i + 1])).fold(0.0f32, f32::max);
        let closing = step(&pts[pts.len() - 1], &pts[0]);
        assert!(
            closing <= inner * 1.6,
            "closing step {closing} vs largest inner step {inner}"
        );
    }

    #[test]
    fn the_lumpy_circle_area_tracks_the_circle() {
        let radius = 12.0f32;
        let pts = Fbm::lobed(7, 3.0).lumpy_circle(radius, 0.2, 14);
        let area = |p: &[[f32; 2]]| -> f32 {
            let mut a = 0.0;
            for i in 0..p.len() {
                let q = p[(i + 1) % p.len()];
                a += p[i][0] * q[1] - q[0] * p[i][1];
            }
            (a * 0.5).abs()
        };
        let ideal = std::f32::consts::PI * radius * radius;
        let got = area(&pts);
        assert!(
            (got - ideal).abs() / ideal < 0.08,
            "lumpy area {got} vs circle {ideal}"
        );
    }
}
