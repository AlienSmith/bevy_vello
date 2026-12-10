//! Flat and piecewise height maps.
//!
//! [`FlatHeightMap`] is the `MAP=flat` equivalence case and the simplest audit
//! fixture: a packed flat profile must be exactly `base_y` everywhere.
//!
//! [`PieceHeightMap`] is a list of `(x0, x1, y)` spans — steps, ramps, ledges.
//! It exists so the packer's seam, slope and blob-width audits can be tested
//! with an explicit surface instead of a noise seed, and it is the natural
//! adapter for a future authored map.

use crate::HeightMapSource;

/// A perfectly flat floor over `±span_half`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlatHeightMap {
    pub base_y: f32,
    pub span_half: f32,
    pub step: f32,
}

impl HeightMapSource for FlatHeightMap {
    fn domain(&self) -> (f32, f32) {
        (-self.span_half, self.span_half)
    }

    fn height(&self, _x: f32) -> f32 {
        self.base_y
    }

    fn sample_step(&self) -> f32 {
        self.step.max(1.0)
    }

    fn describe(&self) -> String {
        format!("flat(base={:.1},span={:.1})", self.base_y, self.span_half)
    }
}

/// A piecewise-constant surface: `spans[i] = (x0, x1, y)` with `x1 > x0`.
///
/// Span edges are hard steps — exactly the input a slope clamp exists for. Keep
/// the spans sorted; a gap falls back to [`Self::fallback`].
#[derive(Debug, Clone, PartialEq)]
pub struct PieceHeightMap {
    pub spans: Vec<(f32, f32, f32)>,
    pub fallback: f32,
    pub step: f32,
}

impl HeightMapSource for PieceHeightMap {
    fn domain(&self) -> (f32, f32) {
        let lo = self.spans.iter().map(|s| s.0).fold(f32::INFINITY, f32::min);
        let hi = self
            .spans
            .iter()
            .map(|s| s.1)
            .fold(f32::NEG_INFINITY, f32::max);
        (lo, hi)
    }

    fn height(&self, x: f32) -> f32 {
        self.spans
            .iter()
            .find(|(x0, x1, _)| x >= *x0 && x < *x1)
            .map(|(_, _, y)| *y)
            // The right edge of the last span is inclusive enough for a sample.
            .or_else(|| {
                self.spans
                    .iter()
                    .rev()
                    .find(|(_, x1, _)| (x - *x1).abs() < 1e-3)
                    .map(|(_, _, y)| *y)
            })
            .unwrap_or(self.fallback)
    }

    fn sample_step(&self) -> f32 {
        self.step.max(1.0)
    }

    fn describe(&self) -> String {
        let mut s = String::from("piece(");
        for (i, (x0, x1, y)) in self.spans.iter().enumerate() {
            if i > 0 {
                s.push(',');
            }
            s.push_str(&format!("[{x0:.1},{x1:.1}]={y:.1}"));
        }
        s.push(')');
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn flat_is_flat_everywhere_and_describes_itself() {
        let m = FlatHeightMap {
            base_y: 312.0,
            span_half: 100.0,
            step: 20.0,
        };
        assert_eq!(m.domain(), (-100.0, 100.0));
        assert_eq!(m.height(-99.0), 312.0);
        assert_eq!(m.height(0.0), 312.0);
        assert_eq!(m.describe(), "flat(base=312.0,span=100.0)");
    }

    #[test]
    fn pieces_select_the_span_and_fall_back_in_a_gap() {
        let m = PieceHeightMap {
            spans: vec![(-100.0, 0.0, 312.0), (0.0, 100.0, 292.0)],
            fallback: 400.0,
            step: 5.0,
        };
        assert_eq!(m.height(-50.0), 312.0);
        assert_eq!(m.height(50.0), 292.0);
        assert_eq!(m.height(-100.0), 312.0);
        assert_eq!(m.height(100.0), 292.0, "the last edge is inclusive");
        assert_eq!(m.domain(), (-100.0, 100.0));

        let gap = PieceHeightMap {
            spans: vec![(-100.0, 0.0, 312.0)],
            fallback: 400.0,
            step: 5.0,
        };
        assert_eq!(gap.height(50.0), 400.0);
    }
}
