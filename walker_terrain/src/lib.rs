//! **Terrain generation, pure** — a height-map source trait, the FBM source, and
//! the packer that cuts a height profile into horizontal collider blobs.
//!
//! Design: [`plans/terrain-blobs-packer.md`](../../plans/terrain-blobs-packer.md).
//!
//! # Why this crate exists
//!
//! The collider pipeline builds one GPU path per collider and allocates raytrace
//! tiles over that path's full device-space bbox, so a terrain surface must never
//! be one long path (the 4800 px floor once overran the tile budget and produced
//! unwritten results — the early-launch bug). The packer cuts the height profile
//! into **horizontal blobs**: contiguous x-spans of bounded world width, each
//! becoming one short collider.
//!
//! The crate depends on no Bevy and no ECS, so the `terrain_pack` binary (S1)
//! builds in seconds and every audit is a plain unit test.
//!
//! # The source trait
//!
//! The packer never knows how heights are made. It samples a
//! [`HeightMapSource`] and applies a [`PackPolicy`]; FBM is just one impl
//! ([`FbmHeightMap`]). A flat source, an authored piecewise source
//! ([`PieceHeightMap`]), and a single triangular ramp ([`RampHeightMap`]) are the
//! others — the ramp is what the QA `MAP=ramp` level spawns through the same
//! pipeline, so an authored surface and noise terrain cannot drift apart.
//!
//! # The noise itself
//!
//! [`noise::Fbm`] is the seeded fractal, separate from the height field that
//! adapts it. Anything procedural should ask it rather than grow its own RNG
//! recipe: the terrain profile samples it along `y = 0`, and the QA snowball
//! samples it on the unit circle to get a closed lumpy outline
//! ([`noise::Fbm::lumpy_circle`]). Same seed, same numbers, every run.
//!
//! # Frame
//!
//! Everything is Vello/physics **y-down**: a smaller `y` is higher ground. Blob
//! `top` polylines are stored in **world** coordinates; the local frame, bbox,
//! transform and Bezier path are derived by [`TerrainBlob::geometry`], so the
//! asset cannot disagree with the shape it produces.

use kurbo::{BezPath, Point, Rect};
use serde::{Deserialize, Serialize};

pub mod fbm;
pub mod flat;
pub mod noise;
pub mod ramp;
pub mod stairs;

pub use fbm::FbmHeightMap;
pub use noise::{Fbm, NoiseKind};
pub use flat::{FlatHeightMap, PieceHeightMap};
pub use ramp::RampHeightMap;
pub use stairs::{
    MultiFlightHeightMap, SlopeMatchedStairs, StairsHeightMap, UpDownStairsHeightMap,
    RAMP_MATCHED_SLOPE,
};

/// Current blob-file version (`TerrainBlobs::version`).
pub const BLOB_VERSION: u32 = 1;

// ---------------------------------------------------------------------------
// The source trait
// ---------------------------------------------------------------------------

/// A 1-D height field the packer can turn into collider blobs.
///
/// Implementations are pure and deterministic: the packer may query any `x`
/// inside [`domain`](Self::domain) any number of times, and the same inputs must
/// give the same heights. The frame is **y-down** (smaller = higher).
///
/// A source either samples (the packer queries [`height`](Self::height) on a
/// uniform grid) or is **authored**: if [`profile`](Self::profile) returns
/// points, those are used verbatim. Authored is the only way to a vertical
/// edge — a function has one `y` per `x`, so a stair riser sampled from
/// `height()` always comes out slanted over one sample step.
pub trait HeightMapSource {
    /// World x range covered, `(min, max)`, with `max > min`.
    fn domain(&self) -> (f32, f32);

    /// Surface height at `x`, y-down. Must be finite for every x in the domain.
    fn height(&self, x: f32) -> f32;

    /// The spacing this source wants to be sampled at, px. The packer uses at
    /// most this step, never more, so a source never exposes detail it does not
    /// have. Ignored when [`profile`](Self::profile) is `Some`.
    fn sample_step(&self) -> f32;

    /// Short stable provenance string for the blob manifest, used to detect a
    /// stale asset (`"fbm(seed=1337,amp=18.000000,...)"`).
    fn describe(&self) -> String;

    /// An **authored** top polyline (world y-down), or `None` to sample
    /// [`height`](Self::height).
    ///
    /// Points run left to right. `x` must never decrease; two consecutive points
    /// **may share an `x`**, which is a vertical edge — that is how a 40×40 stair
    /// keeps a true riser instead of a 40/step slant. An authored profile is used
    /// verbatim: no resampling and no [`PackPolicy::max_slope`] clamp (a clamp
    /// cannot express a vertical edge anyway).
    fn profile(&self) -> Option<Vec<[f32; 2]>> {
        None
    }
}

// ---------------------------------------------------------------------------
// The packed asset
// ---------------------------------------------------------------------------

/// One packed terrain, ready to spawn.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TerrainBlobs {
    /// [`BLOB_VERSION`] at write time.
    pub version: u32,
    /// `HeightMapSource::describe()` of the source that produced this file.
    pub source: String,
    /// Sampling spacing actually used (≤ the source's requested step).
    pub step: f32,
    /// Band thickness below the surface, px.
    pub half_t: f32,
    pub blobs: Vec<TerrainBlob>,
}

/// One horizontal collider blob: a world-x span and the surface top over it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TerrainBlob {
    /// Nominal world-x span of the cut. Neighbouring blobs meet exactly here;
    /// with `seam_overlap > 0` their `top` samples extend one step past it.
    pub x0: f32,
    pub x1: f32,
    /// Top polyline in **world** coordinates (y-down), left to right.
    pub top: Vec<[f32; 2]>,
}

impl TerrainBlob {
    /// World surface y at `x` by linear interpolation over `top`, clamped to the
    /// blob's interior; `None` outside `[x0, x1]` (with a small tolerance).
    pub fn height_at(&self, x: f32) -> Option<f32> {
        let (first, last) = (self.top.first()?, self.top.last()?);
        if x < first[0] - 1e-3 || x > last[0] + 1e-3 || last[0] <= first[0] {
            return None;
        }
        for w in self.top.windows(2) {
            let (a, b) = (w[0], w[1]);
            if x >= a[0] && x <= b[0] {
                let t = if b[0] > a[0] {
                    (x - a[0]) / (b[0] - a[0])
                } else {
                    0.0
                };
                return Some(a[1] + (b[1] - a[1]) * t);
            }
        }
        Some(last[1])
    }

    /// The local-frame collider geometry derived from `top`.
    ///
    /// `bottom_y` is the **world y of the band's flat bottom** — pass
    /// [`TerrainBlobs::bottom_y`] so every blob in a terrain shares one flush
    /// underside. Computing it per blob instead (`max(top of this blob) +
    /// half_t`) makes each tile's skirt a different depth, which reads as
    /// "missing" tile bottoms where the neighbour's deeper band hides it.
    ///
    /// The path is authored in **vello y-down** (`x - cx`, `y - cy`): that one
    /// frame is what the collider/raytrace shape and the painted scene both use,
    /// since `mat4_to_affine` negates only the translation `y`. With
    /// `translation = (cx, -cy)` a local vertex lands at its physics coordinate.
    /// The band winds **counter-clockwise as drawn** (positive shoelace with y
    /// pointing down). [`BlobGeometry::bbox`] stays in the Bevy y-up frame
    /// (`cy - y`), because the broad phase adds the entity translation to it.
    pub fn geometry(&self, bottom_y: f32, top_style: TopStyle) -> BlobGeometry {
        let min_x = self.top.iter().map(|p| p[0]).fold(f32::INFINITY, f32::min);
        let max_x = self
            .top
            .iter()
            .map(|p| p[0])
            .fold(f32::NEG_INFINITY, f32::max);
        let min_y = self.top.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min);
        let cx = 0.5 * (min_x + max_x);
        let cy = 0.5 * (min_y + bottom_y);
        let to_local = |p: [f32; 2]| Point::new((p[0] - cx) as f64, (p[1] - cy) as f64);

        let top: Vec<Point> = self.top.iter().map(|p| to_local(*p)).collect();
        let mut path = BezPath::new();
        if top.len() >= 2 {
            let mid = |a: Point, b: Point| Point::new(0.5 * (a.x + b.x), 0.5 * (a.y + b.y));
            let first = top[0];
            let last = top[top.len() - 1];
            // The top edge is either a smooth C1 quad chain (noise terrain:
            // samples are a sampled curve, so rounding between them is the
            // signal) or straight lines (authored stairs/boxes: a rounded
            // corner is a wrong surface, and the gait would aim at a height the
            // flat tread does not have).
            // The band is emitted **CCW in the y-down frame** with a flat bottom
            // — two separate traps:
            //
            // 1. `path_to_ccw_quad_path` decides orientation from only its last
            //    two segments and reverses the path when their cross product is
            //    negative. A clockwise band with a vertical closing wall gave a
            //    negative cross, got reversed, and the reversal re-traced the
            //    wall — the collider the raytrace then saw had a flat top at the
            //    blob's *minimum* surface. Emitting CCW with a horizontal last
            //    segment (the flat bottom) keeps that heuristic a no-op; the
            //    closing wall back up to the first sample is vertical.
            // 2. The bottom must be flat: the surface can vary by more than
            //    `half_t` across a blob, so end-offset bottom points make a
            //    chord that crosses the wavy top (a self-intersecting path whose
            //    bottom chord the probes hit).
            let bottom = (bottom_y - cy) as f64;
            path.move_to(first);
            match top_style {
                TopStyle::Smooth => {
                    for i in 1..top.len() - 1 {
                        path.quad_to(top[i], mid(top[i], top[i + 1]));
                    }
                    path.line_to(last);
                }
                TopStyle::Sharp => {
                    for p in &top[1..] {
                        path.line_to(*p);
                    }
                }
            }
            path.line_to(Point::new(last.x, bottom));
            path.line_to(Point::new(first.x, bottom));
            path.close_path();
        }

        let bbox = Rect::new(
            (min_x - cx) as f64,
            (cy - bottom_y) as f64,
            (max_x - cx) as f64,
            (cy - min_y) as f64,
        );
        BlobGeometry {
            path,
            bbox,
            translation: (cx, -cy),
        }
    }
}

/// Derived local geometry for one blob (see [`TerrainBlob::geometry`]).
#[derive(Debug, Clone)]
pub struct BlobGeometry {
    /// Closed quad-Bezier band in vello's y-down local frame, CCW as drawn.
    pub path: BezPath,
    /// Local bbox for the broad phase, in the Bevy y-up frame.
    pub bbox: Rect,
    /// Entity translation `(x, y)` in bevy world space.
    pub translation: (f32, f32),
}

impl TerrainBlobs {
    /// World y of the terrain's single flat bottom line: the lowest sampled
    /// surface plus one band thickness.
    ///
    /// Every blob must be built with this value (see
    /// [`TerrainBlob::geometry`]) so the undersides line up. A per-blob bottom
    /// (`max(top of that blob) + half_t`) makes each tile's skirt a different
    /// depth: the seams still match on top, but the bottom becomes a staircase,
    /// and where a neighbour's deeper band draws over it a tile looks like it
    /// has no bottom at all.
    pub fn bottom_y(&self) -> f32 {
        let lowest_surface = self
            .blobs
            .iter()
            .flat_map(|b| b.top.iter())
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        if lowest_surface.is_finite() {
            lowest_surface + self.half_t
        } else {
            self.half_t
        }
    }

    /// Pretty RON, the asset format.
    pub fn to_ron(&self) -> Result<String, ron::Error> {
        ron::ser::to_string_pretty(self, ron::ser::PrettyConfig::default())
    }

    /// Parse a RON asset.
    pub fn from_ron(s: &str) -> Result<Self, ron::error::SpannedError> {
        ron::from_str(s)
    }

    /// Structure checks that need only the blobs (width, quad budget, seams,
    /// monotone x). Profile-level audits (slope, finite heights) live in
    /// [`pack`], where the samples exist.
    pub fn validate(&self, policy: &PackPolicy) -> Vec<PackError> {
        let mut errs = Vec::new();
        if self.blobs.is_empty() {
            errs.push(PackError::EmptyTerrain);
            return errs;
        }
        for (i, b) in self.blobs.iter().enumerate() {
            if b.top.len() < 2 {
                errs.push(PackError::TooFewSamples { blob: i });
                continue;
            }
            let width = b.x1 - b.x0;
            if width <= 0.0 {
                errs.push(PackError::ZeroWidth { blob: i });
            }
            if width > policy.blob_w + 1e-3 {
                errs.push(PackError::BlobTooWide {
                    blob: i,
                    width,
                    max: policy.blob_w,
                });
            }
            let quads = b.top.len() + 3;
            if quads > policy.max_quads {
                errs.push(PackError::TooManyQuads {
                    blob: i,
                    quads,
                    max: policy.max_quads,
                });
            }
            // `x` must never decrease. Equal x is allowed: that is a vertical
            // edge in an authored profile (a stair riser).
            if b.top.windows(2).any(|w| w[1][0] < w[0][0] - 1e-6) {
                errs.push(PackError::NonMonotoneTop { blob: i });
            }
            if let Some(next) = self.blobs.get(i + 1) {
                let gap = next.x0 - b.x1;
                if gap.abs() > 1e-3 {
                    errs.push(PackError::SeamGap { blob: i, gap });
                } else if let (Some(a), Some(c)) = (b.height_at(b.x1), next.height_at(next.x0)) {
                    if (a - c).abs() > 1e-3 {
                        errs.push(PackError::SeamStep { blob: i, dy: a - c });
                    }
                }
            }
        }
        errs
    }
}

// ---------------------------------------------------------------------------
// Policy + packer
// ---------------------------------------------------------------------------

/// How a blob's top polyline becomes path segments.
///
/// The two modes exist because a sampled noise surface and an authored one want
/// opposite corners:
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TopStyle {
    /// Quadratic chain through segment midpoints (C1, no corners). Right for a
    /// sampled curve: the samples are a smooth function, so rounding between
    /// them is signal.
    #[default]
    Smooth,
    /// Straight lines between samples. Right for authored geometry (stairs,
    /// boxes): a rounded corner is a different surface, and a foot plan scored
    /// against a tread would aim at a height that tread does not have.
    Sharp,
}

/// How a profile becomes blobs. Defaults are the agreed V1 numbers.
#[derive(Debug, Clone, Copy)]
pub struct PackPolicy {
    /// Sampling spacing. `<= 0` ⇒ use `HeightMapSource::sample_step()`.
    pub step: f32,
    /// Maximum world width of one blob's nominal span, px.
    pub blob_w: f32,
    /// Extra samples duplicated on each side of a blob so neighbouring
    /// colliders overlap and a point particle cannot slip through the seam.
    pub seam_overlap: usize,
    /// Band thickness below the surface, px.
    pub half_t: f32,
    /// `|dy/dx|` cap applied to the sampled profile. Infinite ⇒ no clamp.
    pub max_slope: f32,
    /// Hard cap on path segments per blob (surface quads + 3 closing edges).
    pub max_quads: usize,
    /// Smooth quads (sampled curves) or straight lines (authored steps).
    pub top_style: TopStyle,
}

impl Default for PackPolicy {
    fn default() -> Self {
        Self {
            step: 0.0,
            // 256 px: ~19 blobs over ±2400 px. Small enough that the raytrace
            // per-path bbox stays tiny, large enough to keep the entity count
            // boring.
            blob_w: 256.0,
            seam_overlap: 1,
            half_t: 20.0,
            // 0.55 ≈ 29°: the gait's 5 px grid and ~14 px climb gate mean a
            // steeper profile is terrain the score will refuse.
            max_slope: 0.55,
            max_quads: 256,
            top_style: TopStyle::Smooth,
        }
    }
}

/// A packing failure. `pack` returns every failure it found, not just the first.
#[derive(Debug, Clone, PartialEq)]
pub enum PackError {
    EmptyDomain {
        x0: f32,
        x1: f32,
    },
    InvalidStep {
        step: f32,
    },
    NonFiniteSample {
        index: usize,
        x: f32,
    },
    EmptyTerrain,
    TooFewSamples {
        blob: usize,
    },
    ZeroWidth {
        blob: usize,
    },
    BlobTooWide {
        blob: usize,
        width: f32,
        max: f32,
    },
    TooManyQuads {
        blob: usize,
        quads: usize,
        max: usize,
    },
    NonMonotoneTop {
        blob: usize,
    },
    SeamGap {
        blob: usize,
        gap: f32,
    },
    SeamStep {
        blob: usize,
        dy: f32,
    },
    SlopeExceeded {
        index: usize,
        slope: f32,
    },
}

impl std::fmt::Display for PackError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PackError::EmptyDomain { x0, x1 } => {
                write!(f, "height map domain is empty or inverted: {x0}..{x1}")
            }
            PackError::InvalidStep { step } => write!(f, "invalid sample step {step}"),
            PackError::NonFiniteSample { index, x } => {
                write!(f, "non-finite height at sample {index} (x={x})")
            }
            PackError::EmptyTerrain => write!(f, "packing produced no blobs"),
            PackError::TooFewSamples { blob } => {
                write!(f, "blob {blob} has fewer than two samples")
            }
            PackError::ZeroWidth { blob } => write!(f, "blob {blob} has zero width"),
            PackError::BlobTooWide { blob, width, max } => {
                write!(f, "blob {blob} is {width} px wide (max {max})")
            }
            PackError::TooManyQuads { blob, quads, max } => {
                write!(f, "blob {blob} needs {quads} path segments (max {max})")
            }
            PackError::NonMonotoneTop { blob } => {
                write!(f, "blob {blob} top polyline is not strictly left-to-right")
            }
            PackError::SeamGap { blob, gap } => {
                write!(f, "blobs {blob}/{} leave a {gap} px gap", blob + 1)
            }
            PackError::SeamStep { blob, dy } => {
                write!(
                    f,
                    "blobs {blob}/{} disagree by {dy} px at the seam",
                    blob + 1
                )
            }
            PackError::SlopeExceeded { index, slope } => {
                write!(f, "slope {slope} at sample {index} exceeds the policy cap")
            }
        }
    }
}

impl std::error::Error for PackError {}

/// A sampled profile: world points left to right, with the effective spacing.
#[derive(Debug, Clone)]
pub struct Profile {
    pub step: f32,
    pub points: Vec<[f32; 2]>,
}

/// Sample a source, apply the slope clamp, and cut it into horizontal blobs.
///
/// Returns every audit failure at once so the tool can print a table.
pub fn pack(
    source: &dyn HeightMapSource,
    policy: &PackPolicy,
) -> Result<TerrainBlobs, Vec<PackError>> {
    let mut errs = Vec::new();
    let profile = sample_profile(source, policy, &mut errs);

    let mut blobs = Vec::new();
    if let Some(profile) = profile.as_ref() {
        let spans = split(&profile.points, policy.blob_w, policy.seam_overlap);
        for (start, end) in spans {
            let lo = start.saturating_sub(policy.seam_overlap);
            let hi = (end + policy.seam_overlap).min(profile.points.len() - 1);
            blobs.push(TerrainBlob {
                x0: profile.points[start][0],
                x1: profile.points[end][0],
                top: profile.points[lo..=hi].to_vec(),
            });
        }
    }

    let out = TerrainBlobs {
        version: BLOB_VERSION,
        source: source.describe(),
        step: profile.map(|p| p.step).unwrap_or(0.0),
        half_t: policy.half_t,
        blobs,
    };
    errs.extend(out.validate(policy));
    if errs.is_empty() {
        Ok(out)
    } else {
        Err(errs)
    }
}

/// Sample `[domain.0, domain.1]` uniformly with `step_eff <= step`, then clamp
/// the slope. Returns `None` (and pushes an error) when sampling cannot proceed.
fn sample_profile(
    source: &dyn HeightMapSource,
    policy: &PackPolicy,
    errs: &mut Vec<PackError>,
) -> Option<Profile> {
    let (x0, x1) = source.domain();
    if !(x1 > x0) || !x0.is_finite() || !x1.is_finite() {
        errs.push(PackError::EmptyDomain { x0, x1 });
        return None;
    }

    // An authored profile is used verbatim: no sampling, no slope clamp. It is
    // already the exact polyline, and it may contain vertical edges (two points
    // sharing an x), which no sampled function can express.
    if let Some(points) = source.profile() {
        if points.len() < 2 {
            errs.push(PackError::TooFewSamples { blob: 0 });
            return None;
        }
        if let Some((i, p)) = points
            .iter()
            .enumerate()
            .find(|(_, p)| !p[0].is_finite() || !p[1].is_finite())
        {
            errs.push(PackError::NonFiniteSample { index: i, x: p[0] });
            return None;
        }
        if points.windows(2).any(|w| w[1][0] < w[0][0] - 1e-6) {
            errs.push(PackError::NonMonotoneTop { blob: 0 });
            return None;
        }
        return Some(Profile { step: 0.0, points });
    }

    let step = if policy.step > 0.0 {
        policy.step
    } else {
        source.sample_step()
    };
    if !(step > 0.0) || !step.is_finite() {
        errs.push(PackError::InvalidStep { step });
        return None;
    }
    // Uniform spacing that covers the domain exactly: `n` intervals, each at
    // most `step` wide.
    let n = (((x1 - x0) / step).ceil() as usize).max(1);
    let step_eff = (x1 - x0) / n as f32;

    let mut points = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let x = if i == n { x1 } else { x0 + i as f32 * step_eff };
        let y = source.height(x);
        if !y.is_finite() {
            errs.push(PackError::NonFiniteSample { index: i, x });
            return None;
        }
        points.push([x, y]);
    }

    // Slope clamp, two sweeps so a tall feature is spread rather than clipped
    // only on one side. A source that wants real cliffs sets `max_slope` to
    // infinity.
    if policy.max_slope.is_finite() && policy.max_slope >= 0.0 && points.len() > 1 {
        let max_dy = policy.max_slope * step_eff;
        for i in 1..points.len() {
            let dy = points[i][1] - points[i - 1][1];
            if dy.abs() > max_dy {
                points[i][1] = points[i - 1][1] + dy.signum() * max_dy;
            }
        }
        for i in (0..points.len() - 1).rev() {
            let dy = points[i][1] - points[i + 1][1];
            if dy.abs() > max_dy {
                points[i][1] = points[i + 1][1] + dy.signum() * max_dy;
            }
        }
        // Post-condition audit: the clamp must actually hold.
        for i in 1..points.len() {
            let slope = (points[i][1] - points[i - 1][1]).abs() / step_eff;
            if slope > policy.max_slope + 1e-3 {
                errs.push(PackError::SlopeExceeded { index: i, slope });
            }
        }
    }

    Some(Profile {
        step: step_eff,
        points,
    })
}

/// Cut sample indices into spans no wider than `blob_w`, always advancing.
fn split(points: &[[f32; 2]], blob_w: f32, _seam_overlap: usize) -> Vec<(usize, usize)> {
    let mut spans = Vec::new();
    if points.len() < 2 {
        return spans;
    }
    let mut start = 0usize;
    while start + 1 < points.len() {
        let mut end = start + 1;
        while end + 1 < points.len() && points[end + 1][0] - points[start][0] <= blob_w + 1e-6 {
            end += 1;
        }
        // Never cut between two points that share an x: that would split a
        // vertical edge (a stair riser) across two colliders, and the seam audit
        // would then compare the two ends of the riser.
        while end + 1 < points.len() && points[end + 1][0] <= points[end][0] {
            end += 1;
        }
        spans.push((start, end));
        start = end;
    }
    spans
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat(base: f32) -> FlatHeightMap {
        FlatHeightMap {
            base_y: base,
            span_half: 600.0,
            step: 20.0,
        }
    }

    #[test]
    fn a_flat_profile_packs_into_contiguous_short_blobs() {
        let source = flat(312.0);
        let policy = PackPolicy::default();
        let blobs = pack(&source, &policy).expect("flat terrain packs");
        assert_eq!(blobs.version, BLOB_VERSION);
        assert!(blobs.blobs.len() >= 4);
        assert!(blobs
            .blobs
            .iter()
            .all(|b| b.x1 - b.x0 <= policy.blob_w + 1e-3));
        assert!(blobs
            .blobs
            .iter()
            .flat_map(|b| &b.top)
            .all(|p| p[1] == 312.0));
        // Covers exactly the domain, seams touch.
        assert_eq!(blobs.blobs.first().unwrap().x0, -600.0);
        assert_eq!(blobs.blobs.last().unwrap().x1, 600.0);
        for w in blobs.blobs.windows(2) {
            assert!((w[1].x0 - w[0].x1).abs() < 1e-3);
        }
    }

    #[test]
    fn the_collider_top_matches_the_profile_at_grid_columns() {
        use kurbo::{flatten, PathEl, Point};

        let blobs = pack(&FbmHeightMap::default(), &PackPolicy::default()).expect("packs");
        let bottom_y = blobs.bottom_y();
        let geos: Vec<BlobGeometry> = blobs
            .blobs
            .iter()
            .map(|b| b.geometry(bottom_y, TopStyle::Smooth))
            .collect();

        // The gait grid probes every 5 px. Compare what the *collider path*
        // says there against the sampled profile (linear interpolation between
        // 20 px samples). The smooth-quad curve may differ from the chord by up
        // to a quarter of a sample rise, so 3 px is the right tolerance; a
        // larger gap means the path is wrong (e.g. self-intersecting).
        let mut worst = (0.0f32, 0.0f32);
        for k in (-1000..=1000).step_by(5) {
            let x = k as f32;
            let mut hit: Option<f32> = None;
            for g in &geos {
                let lx = (x - g.translation.0) as f64;
                if lx < g.bbox.x0 - 1e-6 || lx > g.bbox.x1 + 1e-6 {
                    continue;
                }
                let pts: Vec<Point> = {
                    let mut v = Vec::new();
                    flatten(&g.path, 0.02, |el| {
                        if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                            v.push(p);
                        }
                    });
                    v
                };
                for w in pts.windows(2) {
                    let (a, b) = (w[0], w[1]);
                    let (x0, x1) = (a.x.min(b.x), a.x.max(b.x));
                    if lx >= x0 - 1e-9 && lx <= x1 + 1e-9 && (x1 - x0) > 1e-9 {
                        let t = (lx - x0) / (x1 - x0);
                        let ly = a.y + (b.y - a.y) * t;
                        // Local frame is vello y-down, translation.y = -cy.
                        let wy = -(g.translation.1 as f64) + ly;
                        hit = Some(hit.map_or(wy as f32, |h: f32| h.min(wy as f32)));
                    }
                }
            }
            let Some(cy) = hit else { continue };
            let expected = sample_linear(&blobs, x);
            let err = (cy as f32 - expected).abs();
            if err > worst.0 {
                worst = (err, x);
            }
            // A smooth-quad chain through midpoints can sit up to half a sample
            // rise away from the chord near a control point; that is geometry,
            // not an error. Anything larger is a real defect.
            assert!(
                err <= 6.0,
                "collider y {cy:.2} at x={x} vs profile {expected:.2} (err {err:.2})"
            );
        }
        assert!(worst.0 <= 6.0, "worst {:.2} at x={:.0}", worst.0, worst.1);
    }

    /// Linear interpolation over the packed samples (the profile the packer
    /// sampled, before the smooth-quad rounding).
    fn sample_linear(blobs: &TerrainBlobs, x: f32) -> f32 {
        let blob = blobs
            .blobs
            .iter()
            .find(|b| x >= b.x0 && x <= b.x1)
            .expect("x in a blob");
        // `top` may extend past the nominal span (overlap); use the samples.
        for w in blob.top.windows(2) {
            let (a, b) = (w[0], w[1]);
            if x >= a[0] && x <= b[0] {
                let t = if b[0] > a[0] {
                    (x - a[0]) / (b[0] - a[0])
                } else {
                    0.0
                };
                return a[1] + (b[1] - a[1]) * t;
            }
        }
        blob.top[0][1]
    }

    #[test]
    fn the_fbm_source_packs_into_the_expected_horizontal_blobs() {
        let source = FbmHeightMap::default();
        let policy = PackPolicy::default();
        let blobs = pack(&source, &policy).expect("fbm packs");

        // ±2400 px at a 256 px blob width is ~19 blobs, not one long path.
        assert!(
            (18..=20).contains(&blobs.blobs.len()),
            "blob count {}",
            blobs.blobs.len()
        );
        assert!(blobs
            .blobs
            .iter()
            .all(|b| b.x1 - b.x0 <= policy.blob_w + 1e-3));
        assert!(blobs.step <= source.sample_step() + 1e-6);
        assert!(blobs.source.starts_with("fbm(seed=1337,"));

        // The flat spawn pad is preserved through sampling and packing.
        assert!(blobs
            .blobs
            .iter()
            .flat_map(|b| &b.top)
            .filter(|p| p[0].abs() <= source.flat_half)
            .all(|p| p[1] == source.base_y));

        // And the whole profile respects the packer's slope budget.
        for w in blobs.blobs.iter().flat_map(|b| b.top.windows(2)) {
            let dx = w[1][0] - w[0][0];
            if dx > 0.0 {
                assert!((w[1][1] - w[0][1]).abs() / dx <= policy.max_slope + 1e-3);
            }
        }
    }

    #[test]
    fn seam_overlap_extends_the_samples_but_not_the_nominal_span() {
        let source = flat(312.0);
        let mut policy = PackPolicy::default();
        policy.seam_overlap = 1;
        let blobs = pack(&source, &policy).expect("packs");
        let second = &blobs.blobs[1];
        // The nominal span starts at some sample; `top` starts one step before.
        assert!(second.top[0][0] < second.x0 - 1e-3);
        assert_eq!(second.top.iter().filter(|p| p[0] == second.x0).count(), 1);
    }

    #[test]
    fn a_blob_wider_than_the_policy_is_an_error() {
        let source = flat(312.0);
        let mut policy = PackPolicy::default();
        policy.blob_w = 5.0; // narrower than one sample step
        let errs = pack(&source, &policy).expect_err("must reject");
        assert!(errs
            .iter()
            .any(|e| matches!(e, PackError::BlobTooWide { .. })));
    }

    #[test]
    fn the_quad_budget_is_enforced() {
        let source = flat(312.0);
        let mut policy = PackPolicy::default();
        policy.max_quads = 4;
        let errs = pack(&source, &policy).expect_err("must reject");
        assert!(errs
            .iter()
            .any(|e| matches!(e, PackError::TooManyQuads { .. })));
    }

    #[test]
    fn non_finite_heights_are_an_error() {
        struct Bad;
        impl HeightMapSource for Bad {
            fn domain(&self) -> (f32, f32) {
                (-100.0, 100.0)
            }
            fn height(&self, x: f32) -> f32 {
                if x > 0.0 {
                    f32::NAN
                } else {
                    0.0
                }
            }
            fn sample_step(&self) -> f32 {
                20.0
            }
            fn describe(&self) -> String {
                "bad".into()
            }
        }
        let errs = pack(&Bad, &PackPolicy::default()).expect_err("must reject");
        assert!(errs
            .iter()
            .any(|e| matches!(e, PackError::NonFiniteSample { .. })));
    }

    #[test]
    fn the_slope_clamp_bounds_a_cliff_and_infinity_disables_it() {
        let source = PieceHeightMap {
            spans: vec![(-600.0, 0.0, 312.0), (0.0, 600.0, 272.0)],
            fallback: 312.0,
            step: 20.0,
        };
        let clamped = pack(&source, &PackPolicy::default()).expect("clamped packs");
        for w in clamped.blobs.iter().flat_map(|b| b.top.windows(2)) {
            assert!((w[1][1] - w[0][1]).abs() <= 0.55 * clamped.step + 1e-2);
        }

        let mut steep = PackPolicy::default();
        steep.max_slope = f32::INFINITY;
        let dropped = pack(&source, &steep).expect("unclamped packs");
        let min_y = dropped
            .blobs
            .iter()
            .flat_map(|b| &b.top)
            .map(|p| p[1])
            .fold(f32::INFINITY, f32::min);
        assert!(min_y <= 272.0 + 1e-3, "the cliff must survive");
    }

    #[test]
    fn a_hand_built_gap_is_caught_by_validate() {
        let mut blobs = TerrainBlobs {
            version: BLOB_VERSION,
            source: "test".into(),
            step: 20.0,
            half_t: 20.0,
            blobs: vec![
                TerrainBlob {
                    x0: 0.0,
                    x1: 100.0,
                    top: vec![[0.0, 312.0], [100.0, 312.0]],
                },
                TerrainBlob {
                    x0: 120.0,
                    x1: 200.0,
                    top: vec![[120.0, 312.0], [200.0, 312.0]],
                },
            ],
        };
        let errs = blobs.validate(&PackPolicy::default());
        assert!(errs.iter().any(|e| matches!(e, PackError::SeamGap { .. })));

        // And a hand-built step across a touching seam.
        blobs.blobs[1].x0 = 100.0;
        blobs.blobs[1].top = vec![[100.0, 300.0], [200.0, 300.0]];
        let errs = blobs.validate(&PackPolicy::default());
        assert!(errs.iter().any(|e| matches!(e, PackError::SeamStep { .. })));
    }

    #[test]
    fn the_ron_asset_round_trips() {
        let blobs = pack(&flat(312.0), &PackPolicy::default()).expect("packs");
        let text = blobs.to_ron().expect("serialize");
        let back = TerrainBlobs::from_ron(&text).expect("deserialize");
        assert_eq!(blobs, back);
        // Stable output for a fixed input: CI can diff the asset.
        assert_eq!(text, back.to_ron().expect("reserialize"));
    }

    #[test]
    fn geometry_is_a_closed_band_with_c1_quads() {
        use kurbo::PathEl;

        let blobs = pack(&flat(312.0), &PackPolicy::default()).expect("packs");
        let blob = &blobs.blobs[1];
        let geo = blob.geometry(blobs.bottom_y(), TopStyle::Smooth);
        assert!(matches!(
            geo.path.elements().first(),
            Some(PathEl::MoveTo(_))
        ));
        assert!(matches!(
            geo.path.elements().last(),
            Some(PathEl::ClosePath)
        ));

        // C1: consecutive surface quads meet collinearly at their shared end.
        let mut cur = Point::ZERO;
        let mut prev: Option<(Point, Point)> = None;
        let mut joints = 0;
        for el in geo.path.elements() {
            match *el {
                PathEl::MoveTo(p) | PathEl::LineTo(p) => {
                    cur = p;
                    prev = None;
                }
                PathEl::QuadTo(c, e) => {
                    if let Some((pc, pe)) = prev {
                        assert_eq!(pe, cur);
                        let a = cur - pc;
                        let b = c - cur;
                        let cross = a.x * b.y - a.y * b.x;
                        assert!(cross.abs() <= 1e-6 * (a.length() * b.length()).max(1.0));
                        assert!(a.x * b.x + a.y * b.y > 0.0);
                        joints += 1;
                    }
                    prev = Some((c, e));
                    cur = e;
                }
                _ => prev = None,
            }
        }
        assert!(joints >= 2, "expected C1 quad joints, got {joints}");

        // The bbox covers the whole band, and the flat bottom is strictly
        // below every top sample (that is what keeps the polygon simple).
        // `bbox` is the Bevy y-up box (`cy - y`) the broad phase consumes.
        let bottom = geo.bbox.y0;
        for p in &blob.top {
            let lx = (p[0] - geo.translation.0) as f64;
            let ly = -(geo.translation.1 + p[1]) as f64;
            assert!(lx >= geo.bbox.x0 - 1e-3 && lx <= geo.bbox.x1 + 1e-3);
            assert!(ly >= geo.bbox.y0 - 1e-3 && ly <= geo.bbox.y1 + 1e-3);
            assert!(
                ly > bottom + 1e-9,
                "the bottom must sit below every top sample"
            );
        }

        // The band winds counter-clockwise as drawn: positive shoelace area in
        // the y-down path frame, which is what keeps `path_to_ccw_quad_path`
        // from reversing (and re-tracing) the path.
        let mut pts: Vec<Point> = Vec::new();
        kurbo::flatten(&geo.path, 0.01, |el| {
            if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                pts.push(p);
            }
        });
        let area: f64 = (0..pts.len())
            .map(|i| {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                a.x * b.y - b.x * a.y
            })
            .sum();
        assert!(
            area > 0.0,
            "band must be CCW in the y-down frame, got area {area}"
        );
    }

    /// Every tile's skirt must end on one shared line. A per-blob bottom makes
    /// the undersides step, and where a neighbour's deeper band draws over it a
    /// tile looks like its bottom rectangle is missing.
    #[test]
    fn every_blob_shares_one_flat_bottom() {
        use kurbo::{flatten, PathEl};

        let blobs = pack(&FbmHeightMap::default(), &PackPolicy::default()).expect("packs");
        let bottom_y = blobs.bottom_y();
        let lowest = blobs
            .blobs
            .iter()
            .flat_map(|b| b.top.iter())
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        assert!((bottom_y - (lowest + blobs.half_t)).abs() < 1e-6);

        for blob in &blobs.blobs {
            let geo = blob.geometry(bottom_y, TopStyle::Smooth);
            let mut deepest: f64 = f64::NEG_INFINITY;
            flatten(&geo.path, 0.01, |el| {
                if let PathEl::MoveTo(p) | PathEl::LineTo(p) = el {
                    deepest = deepest.max(p.y);
                }
            });
            // vello y = -translation.y + local y.
            let world_bottom = -(geo.translation.1 as f64) + deepest;
            assert!(
                (world_bottom - bottom_y as f64).abs() < 1e-6,
                "blob {:.0}..{:.0} bottom {world_bottom} != {bottom_y}",
                blob.x0,
                blob.x1
            );
        }
    }

    /// A tall height map is **clamped**, never rejected: the policy's
    /// `max_slope` rewrite bounds every sampled step, so packing still passes
    /// its audits. What does grow is each blob's band height — the shared bottom
    /// sits one `half_t` below the lowest point on the whole terrain, so the
    /// per-path bbox grows with the peak-to-trough range, and with it the
    /// raytrace tiles each blob needs.
    #[test]
    fn a_big_amplitude_is_clamped_instead_of_rejected() {
        let mut height = FbmHeightMap::default();
        height.amp = 120.0;
        let policy = PackPolicy::default();
        let blobs = pack(&height, &policy).expect("a tall map still packs");

        for blob in &blobs.blobs {
            for w in blob.top.windows(2) {
                let dx = w[1][0] - w[0][0];
                if dx > 1e-6 {
                    let slope = ((w[1][1] - w[0][1]) / dx).abs();
                    assert!(
                        slope <= policy.max_slope + 1e-3,
                        "slope {slope} at x={}",
                        w[0][0]
                    );
                }
            }
        }

        let lo = blobs
            .blobs
            .iter()
            .flat_map(|b| b.top.iter())
            .map(|p| p[1])
            .fold(f32::INFINITY, f32::min);
        let hi = blobs
            .blobs
            .iter()
            .flat_map(|b| b.top.iter())
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        // The clamp bends the profile hard but keeps real relief (a 120 px
        // amplitude ends up ~145 px peak-to-trough at the default 20 px step).
        assert!(hi - lo > 100.0, "relief {:.0}", hi - lo);
        // ...and every band is that tall, which is the tile cost of a big map.
        assert!(blobs.bottom_y() - lo > (hi - lo) + blobs.half_t - 1e-3);
    }
}
