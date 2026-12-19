//! The mutable snow state: a dense world-aligned grid of soft/hard area
//! fractions.
//!
//! A cell stores two numbers, both fractions of the cell's area:
//!
//! - `soft`: loose, compressible snow;
//! - `hard`: compacted snow, the same mass at 1/10 the visible area.
//!
//! Everything the layer needs is derived from those two: `soft + hard` is the
//! visible occupancy, `soft + 10 hard` is (proportional to) mass, and
//! `hard + soft / 10` is the compressed height when read along a ray.
//!
//! Coordinates are physics **y-down**: larger y is lower.

use glam::Vec2;

use crate::AIR_EPS;

/// An axis-aligned world box. `min.y` is the top edge (y-down).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bounds {
    pub min: Vec2,
    pub max: Vec2,
}

impl Bounds {
    pub fn new(min: Vec2, max: Vec2) -> Self {
        Self {
            min: min.min(max),
            max: min.max(max),
        }
    }

    pub fn width(&self) -> f32 {
        self.max.x - self.min.x
    }

    pub fn height(&self) -> f32 {
        self.max.y - self.min.y
    }

    pub fn center(&self) -> Vec2 {
        0.5 * (self.min + self.max)
    }

    pub fn contains(&self, p: Vec2) -> bool {
        p.x >= self.min.x && p.x <= self.max.x && p.y >= self.min.y && p.y <= self.max.y
    }

    /// Grow by `by` on every side.
    pub fn expand(&self, by: f32) -> Self {
        Self {
            min: self.min - Vec2::splat(by),
            max: self.max + Vec2::splat(by),
        }
    }

    pub fn union(&self, other: Self) -> Self {
        Self {
            min: self.min.min(other.min),
            max: self.max.max(other.max),
        }
    }

    /// The world box of cells `ix0..=ix1`, `iy0..=iy1` in `grid`.
    pub fn of_cells(grid: &Grid, ix0: i32, iy0: i32, ix1: i32, iy1: i32) -> Self {
        let a = grid.origin() + Vec2::new(ix0 as f32, iy0 as f32) * grid.cell();
        let b = grid.origin() + Vec2::new((ix1 + 1) as f32, (iy1 + 1) as f32) * grid.cell();
        Self::new(a, b)
    }
}

/// One snow cell: a soft and a hard area fraction.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Cell {
    pub soft: f32,
    pub hard: f32,
}

impl Cell {
    pub fn new(soft: f32, hard: f32) -> Self {
        Self { soft, hard }
    }

    pub fn total(&self) -> f32 {
        self.soft + self.hard
    }

    /// Visible snow is `soft + hard`; compressed height is `hard + soft / 10`.
    pub fn compressed(&self) -> f32 {
        self.hard + self.soft / crate::COMPRESS
    }

    pub fn is_empty(&self) -> bool {
        self.total() <= AIR_EPS
    }

    pub fn capacity(&self) -> f32 {
        (1.0 - self.total()).max(0.0)
    }

    /// Clamp both fractions so the cell cannot hold more than its own area.
    pub fn clamped(self) -> Self {
        let soft = self.soft.clamp(0.0, 1.0);
        let hard = self.hard.clamp(0.0, 1.0);
        if soft + hard <= 1.0 {
            Self { soft, hard }
        } else {
            let k = 1.0 / (soft + hard);
            Self {
                soft: soft * k,
                hard: hard * k,
            }
        }
    }
}

/// The dense, world-aligned grid. Cell `(ix, iy)` has its centre at
/// `origin + (ix + 0.5, iy + 0.5) * cell`.
#[derive(Clone, Debug)]
pub struct Grid {
    bounds: Bounds,
    cell: f32,
    cols: usize,
    rows: usize,
    cells: Vec<Cell>,
}

impl Grid {
    pub fn new(bounds: Bounds, cell: f32) -> Self {
        assert!(cell > 0.0 && cell.is_finite(), "cell size must be positive");
        let cols = ((bounds.width() / cell).ceil() as usize).max(1);
        let rows = ((bounds.height() / cell).ceil() as usize).max(1);
        Self {
            bounds,
            cell,
            cols,
            rows,
            cells: vec![Cell::default(); cols * rows],
        }
    }

    pub fn bounds(&self) -> Bounds {
        self.bounds
    }

    pub fn cell(&self) -> f32 {
        self.cell
    }

    pub fn origin(&self) -> Vec2 {
        self.bounds.min
    }

    pub fn cols(&self) -> usize {
        self.cols
    }

    pub fn rows(&self) -> usize {
        self.rows
    }

    pub fn cells(&self) -> &[Cell] {
        &self.cells
    }

    fn index(&self, ix: i32, iy: i32) -> Option<usize> {
        if ix < 0 || iy < 0 || ix >= self.cols as i32 || iy >= self.rows as i32 {
            return None;
        }
        Some(iy as usize * self.cols + ix as usize)
    }

    /// The cell containing `p` (floor), not rounded to the nearest centre.
    pub fn cell_of(&self, p: Vec2) -> (i32, i32) {
        let g = (p - self.bounds.min) / self.cell;
        (g.x.floor() as i32, g.y.floor() as i32)
    }

    pub fn center(&self, ix: i32, iy: i32) -> Vec2 {
        self.bounds.min + Vec2::new(ix as f32 + 0.5, iy as f32 + 0.5) * self.cell
    }

    pub fn in_bounds(&self, ix: i32, iy: i32) -> bool {
        self.index(ix, iy).is_some()
    }

    pub fn get(&self, ix: i32, iy: i32) -> Cell {
        self.index(ix, iy)
            .map_or(Cell::default(), |i| self.cells[i])
    }

    pub fn get_mut(&mut self, ix: i32, iy: i32) -> Option<&mut Cell> {
        self.index(ix, iy).map(|i| &mut self.cells[i])
    }

    pub fn set(&mut self, ix: i32, iy: i32, cell: Cell) {
        if let Some(i) = self.index(ix, iy) {
            self.cells[i] = cell.clamped();
        }
    }

    /// Bilinear sample of both fractions at a world point. Outside the grid is
    /// empty. Cell values live at cell centres.
    pub fn sample(&self, p: Vec2) -> Cell {
        let g = (p - self.bounds.min) / self.cell - Vec2::splat(0.5);
        let ix = g.x.floor() as i32;
        let iy = g.y.floor() as i32;
        let tx = g.x - ix as f32;
        let ty = g.y - iy as f32;
        let a = self.get(ix, iy);
        let b = self.get(ix + 1, iy);
        let c = self.get(ix, iy + 1);
        let d = self.get(ix + 1, iy + 1);
        Cell {
            soft: lerp2(a.soft, b.soft, c.soft, d.soft, tx, ty),
            hard: lerp2(a.hard, b.hard, c.hard, d.hard, tx, ty),
        }
    }

    pub fn total_area(&self) -> f32 {
        let a = self.cell * self.cell;
        self.cells.iter().map(|c| c.total() * a).sum()
    }

    /// Mass in soft-equivalent area: hard is the same mass in 1/10 the area.
    pub fn mass(&self) -> f32 {
        let a = self.cell * self.cell;
        self.cells
            .iter()
            .map(|c| (c.soft + crate::COMPRESS * c.hard) * a)
            .sum()
    }

    /// Iterate `(ix, iy, cell)` in row-major order.
    pub fn iter(&self) -> impl Iterator<Item = (i32, i32, Cell)> + '_ {
        let cols = self.cols as i32;
        self.cells
            .iter()
            .enumerate()
            .map(move |(i, &c)| ((i as i32) % cols, (i as i32) / cols, c))
    }
}

fn lerp2(a: f32, b: f32, c: f32, d: f32, tx: f32, ty: f32) -> f32 {
    let top = a + (b - a) * tx;
    let bottom = c + (d - c) * tx;
    top + (bottom - top) * ty
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bilinear_sampling_interpolates_between_cell_centres() {
        let mut g = Grid::new(
            Bounds::new(Vec2::new(0.0, 0.0), Vec2::new(20.0, 20.0)),
            10.0,
        );
        g.set(0, 0, Cell::new(1.0, 0.0));
        // At the centre of cell (0,0).
        let c = g.sample(Vec2::new(5.0, 5.0));
        assert!((c.soft - 1.0).abs() < 1e-6);
        // Halfway to the next cell centre in x.
        let c = g.sample(Vec2::new(10.0, 5.0));
        assert!((c.soft - 0.5).abs() < 1e-6);
        // At cell (1,1)'s centre, outside the painted cell's support.
        let c = g.sample(Vec2::new(15.0, 15.0));
        assert!(c.soft.abs() < 1e-6);
    }

    #[test]
    fn mass_accounts_for_the_compression_ratio() {
        let c = Cell::new(0.5, 0.2);
        assert!((c.total() - 0.7).abs() < 1e-6);
        assert!((c.compressed() - (0.2 + 0.05)).abs() < 1e-6);
    }
}
