//! The immutable base terrain: a binary solid mask plus an exact outline with
//! normals.
//!
//! Two things are deliberately separate:
//!
//! - the **mask** is rasterised into the grid's cells; it answers "is this cell
//!   ground?" for deposit eligibility and digging, and never changes;
//! - the **outline samples** are taken from the exact surface (a height
//!   function, a rectangle, or later the collider Bezier paths). Support
//!   queries march from these samples along their own normals, so the support
//!   curve is smooth and grid-resolution-free even though the state is a grid.
//!
//! Coordinates are physics **y-down**.

use glam::Vec2;

use crate::grid::Bounds;

/// One point on the base surface, with the outward (air-side) normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineSample {
    pub p: Vec2,
    pub n: Vec2,
    /// The normal points up enough for a foot to stand here. Walls/ceilings are
    /// drawn with snow but get no support collider.
    pub floor_like: bool,
}

impl OutlineSample {
    pub fn new(p: Vec2, n: Vec2) -> Self {
        let n = n.normalize_or_zero();
        Self {
            p,
            n,
            floor_like: n.y < crate::FLOOR_LIKE_NY,
        }
    }
}

/// The static terrain under the snow.
#[derive(Clone, Debug)]
pub struct Terrain {
    bounds: Bounds,
    cell: f32,
    cols: usize,
    rows: usize,
    solid: Vec<bool>,
    outlines: Vec<Vec<OutlineSample>>,
}

impl Terrain {
    /// A height-field floor: solid below `height(x)`, with outline samples every
    /// `sample_step` px and normals from the slope.
    pub fn heightfield(
        bounds: Bounds,
        cell: f32,
        sample_step: f32,
        height: impl Fn(f32) -> f32,
    ) -> Self {
        assert!(cell > 0.0 && cell.is_finite(), "cell size must be positive");
        let cols = ((bounds.width() / cell).ceil() as usize).max(1);
        let rows = ((bounds.height() / cell).ceil() as usize).max(1);
        let mut solid = vec![false; cols * rows];
        for iy in 0..rows {
            for ix in 0..cols {
                let p = bounds.min + Vec2::new(ix as f32 + 0.5, iy as f32 + 0.5) * cell;
                solid[iy * cols + ix] = p.y >= height(p.x) - 1e-3;
            }
        }

        let mut t = Self {
            bounds,
            cell,
            cols,
            rows,
            solid,
            outlines: Vec::new(),
        };
        t.outlines
            .push(surface_samples(bounds, sample_step, &height));
        t
    }

    /// Add a solid rectangle (a wall, a ledge) and its exact outline loop.
    pub fn add_rect(&mut self, rect: Bounds, sample_step: f32) {
        let cols = self.cols;
        for iy in 0..self.rows {
            for ix in 0..cols {
                let p = self.bounds.min + Vec2::new(ix as f32 + 0.5, iy as f32 + 0.5) * self.cell;
                if rect.contains(p) {
                    self.solid[iy * cols + ix] = true;
                }
            }
        }
        self.outlines.push(rect_samples(rect, sample_step.max(0.1)));
    }

    pub fn bounds(&self) -> Bounds {
        self.bounds
    }

    pub fn cell(&self) -> f32 {
        self.cell
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn outlines(&self) -> &[Vec<OutlineSample>] {
        &self.outlines
    }

    pub fn in_bounds(&self, ix: i32, iy: i32) -> bool {
        ix >= 0 && iy >= 0 && ix < self.cols as i32 && iy < self.rows as i32
    }

    pub fn is_solid_cell(&self, ix: i32, iy: i32) -> bool {
        if !self.in_bounds(ix, iy) {
            return false;
        }
        self.solid[iy as usize * self.cols + ix as usize]
    }

    /// The solid mask at the cell containing `p`.
    pub fn is_solid(&self, p: Vec2) -> bool {
        let g = (p - self.bounds.min) / self.cell;
        self.is_solid_cell(g.x.floor() as i32, g.y.floor() as i32)
    }
}

/// Sample a height function left to right. The outline is one open polyline.
fn surface_samples(
    bounds: Bounds,
    sample_step: f32,
    height: &impl Fn(f32) -> f32,
) -> Vec<OutlineSample> {
    let step = sample_step.max(0.1);
    let n = ((bounds.width() / step).ceil() as usize).max(1);
    let dx = bounds.width() / n as f32;
    let e = (dx * 0.25).clamp(0.01, 1.0);
    let mut out = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let x = bounds.min.x + i as f32 * dx;
        let y = height(x);
        let d = (height(x + e) - height(x - e)) / (2.0 * e);
        // y-down: the air side of y = h(x) is the side of smaller y.
        out.push(OutlineSample::new(Vec2::new(x, y), Vec2::new(d, -1.0)));
    }
    out
}

/// A closed loop around an axis-aligned rectangle, one normal per side.
fn rect_samples(rect: Bounds, step: f32) -> Vec<OutlineSample> {
    let mut out = Vec::new();
    let nx = ((rect.width() / step).ceil() as usize).max(1);
    let ny = ((rect.height() / step).ceil() as usize).max(1);
    let dx = rect.width() / nx as f32;
    let dy = rect.height() / ny as f32;

    let up = Vec2::new(0.0, -1.0);
    let down = Vec2::new(0.0, 1.0);
    let left = Vec2::new(-1.0, 0.0);
    let right = Vec2::new(1.0, 0.0);

    // Each side includes its start corner and excludes its end corner, so the
    // corners appear exactly once.
    for i in 0..nx {
        out.push(OutlineSample::new(
            Vec2::new(rect.min.x + i as f32 * dx, rect.min.y),
            up,
        ));
    }
    for i in 0..ny {
        out.push(OutlineSample::new(
            Vec2::new(rect.max.x, rect.min.y + i as f32 * dy),
            right,
        ));
    }
    for i in 0..nx {
        out.push(OutlineSample::new(
            Vec2::new(rect.max.x - i as f32 * dx, rect.max.y),
            down,
        ));
    }
    for i in 0..ny {
        out.push(OutlineSample::new(
            Vec2::new(rect.min.x, rect.max.y - i as f32 * dy),
            left,
        ));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_flat_heightfield_is_solid_below_and_floor_like() {
        let t = Terrain::heightfield(
            Bounds::new(Vec2::new(-100.0, 200.0), Vec2::new(100.0, 400.0)),
            10.0,
            2.0,
            |_| 300.0,
        );
        assert!(!t.is_solid(Vec2::new(0.0, 295.0)));
        assert!(t.is_solid(Vec2::new(0.0, 305.0)));
        let samples = &t.outlines()[0];
        assert!(samples.iter().all(|s| s.floor_like));
        assert!(samples
            .iter()
            .all(|s| (s.n - Vec2::new(0.0, -1.0)).length() < 1e-6));
    }

    #[test]
    fn a_rect_outline_has_one_floor_like_side() {
        let mut t = Terrain::heightfield(
            Bounds::new(Vec2::new(-100.0, 200.0), Vec2::new(100.0, 400.0)),
            10.0,
            2.0,
            |_| 300.0,
        );
        t.add_rect(
            Bounds::new(Vec2::new(40.0, 220.0), Vec2::new(60.0, 400.0)),
            2.0,
        );
        let samples = t.outlines().last().unwrap();
        let floor = samples.iter().filter(|s| s.floor_like).count();
        // Only the top side is floor-like.
        assert_eq!(floor, 10);
    }
}
