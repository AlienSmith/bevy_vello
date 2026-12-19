//! The one compression primitive: march along a direction and sum the snow.
//!
//! `compressed` is the height the snow would have if every soft cell were
//! compacted 10:1, which is what a foot stands on. `visible` is the height of
//! all snow as drawn. Both are plain integrals of the cell field; no solve, no
//! load magnitude, no iteration to convergence.
//!
//! The walk is a 2D DDA over cells, so it is exact for the cell model at any
//! angle: each cell contributes its compressed fraction times the ray length
//! through it. Leading solid cells are skipped (the terrain outline point sits
//! on the solid boundary, and rasterisation can leave it up to a cell inside);
//! counting starts at the first non-solid cell, and the first air cell stops
//! the walk.

use glam::Vec2;

use crate::grid::Grid;
use crate::terrain::Terrain;
use crate::{AIR_EPS, MAX_MARCH};

/// The two heights of a snow column along one ray.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct March {
    /// `∫ (hard + soft / 10) ds` through the snow, px.
    pub compressed: f32,
    /// `∫ (soft + hard) ds` through the snow, px.
    pub visible: f32,
}

/// March from `start` along `normal` until the first air cell.
///
/// `normal` is normalised here; a zero normal is treated as up (y-down:
/// `(0, -1)`), the height-field floor's outward normal.
pub fn march(grid: &Grid, terrain: &Terrain, start: Vec2, normal: Vec2) -> March {
    let n = normal.try_normalize().unwrap_or(Vec2::NEG_Y);
    let cell = grid.cell();
    let origin = grid.origin();
    let mut out = March::default();

    let g = (start - origin) / cell;
    let mut ix = g.x.floor() as i32;
    let mut iy = g.y.floor() as i32;
    if !grid.in_bounds(ix, iy) {
        return out;
    }

    let sx = if n.x > 1e-9 {
        1
    } else if n.x < -1e-9 {
        -1
    } else {
        0
    };
    let sy = if n.y > 1e-9 {
        1
    } else if n.y < -1e-9 {
        -1
    } else {
        0
    };
    let inf = f32::INFINITY;
    let t_dx = if sx != 0 { cell / n.x.abs() } else { inf };
    let t_dy = if sy != 0 { cell / n.y.abs() } else { inf };
    let next_x = if sx > 0 {
        origin.x + (ix as f32 + 1.0) * cell
    } else {
        origin.x + ix as f32 * cell
    };
    let next_y = if sy > 0 {
        origin.y + (iy as f32 + 1.0) * cell
    } else {
        origin.y + iy as f32 * cell
    };
    let mut t_max_x = if sx != 0 {
        (next_x - start.x) / n.x
    } else {
        inf
    };
    let mut t_max_y = if sy != 0 {
        (next_y - start.y) / n.y
    } else {
        inf
    };
    let mut t = 0.0f32;
    let mut counted = false;

    while t <= MAX_MARCH {
        if !grid.in_bounds(ix, iy) {
            break;
        }
        if terrain.is_solid_cell(ix, iy) {
            // Skip the solid cell the outline point may sit in; stop if the ray
            // somehow re-enters solid after snow.
            if counted {
                break;
            }
        } else {
            let c = grid.get(ix, iy);
            if c.total() <= AIR_EPS {
                break;
            }
            let t_next = t_max_x.min(t_max_y).min(MAX_MARCH);
            let seg = (t_next - t).max(0.0);
            if seg > 0.0 {
                out.compressed += c.compressed() * seg;
                out.visible += c.total() * seg;
                counted = true;
            }
        }

        if t_max_x < t_max_y {
            t = t_max_x.max(0.0);
            ix += sx;
            t_max_x += t_dx;
        } else {
            t = t_max_y.max(0.0);
            iy += sy;
            t_max_y += t_dy;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Bounds, Cell};
    use crate::terrain::Terrain;
    use crate::Snow;

    #[test]
    fn soft_contributes_a_tenth_and_hard_contributes_all() {
        let bounds = Bounds::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 30.0));
        let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 20.0);
        let mut snow = Snow::new(terrain);
        // iy=2 is solid; iy=1 is 10 px of soft; iy=0 is 10 px of hard.
        snow.set_cell(0, 1, Cell::new(1.0, 0.0));
        snow.set_cell(0, 0, Cell::new(0.0, 1.0));
        let m = snow.march(Vec2::new(5.0, 20.0), Vec2::NEG_Y);
        assert!((m.visible - 20.0).abs() < 1e-3, "{m:?}");
        assert!((m.compressed - 11.0).abs() < 1e-3, "{m:?}");
    }

    #[test]
    fn air_stops_the_march() {
        let bounds = Bounds::new(Vec2::new(0.0, 0.0), Vec2::new(10.0, 40.0));
        let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 30.0);
        let mut snow = Snow::new(terrain);
        snow.set_cell(0, 2, Cell::new(1.0, 0.0));
        let m = snow.march(Vec2::new(5.0, 30.0), Vec2::NEG_Y);
        // The gap above the snow cell stops the march.
        assert!((m.visible - 10.0).abs() < 1e-3, "{m:?}");
    }
}
