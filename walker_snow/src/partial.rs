//! Sub-half cell reconstruction (PLIC).
//!
//! Marching squares at iso 0.5 treats a cell with `total < 0.5` as empty, so a
//! thin layer and the centre of a compacted footprint vanish from the drawn
//! shape. The bulk contour now ignores those cells; this module draws each of
//! them as a polygon whose area is exactly the cell's fraction.
//!
//! In every interface cell (0 < total < iso) the interface is a straight line:
//!
//! 1. the fill direction comes from the nearby solid cells (a 5x5 window), the
//!    snow neighbours and the snow gradient — it points toward the filled side;
//! 2. the line is placed so the clipped area equals `total x cell²`;
//! 3. the cell∩half-plane polygon is returned in world coordinates.
//!
//! The polygons are convex and independent; the visible shape is their union
//! with the bulk contour. No stitching is needed because the renderer fills them
//! together (opaque, or one SVG group with `opacity`).

use glam::Vec2;

use crate::grid::Grid;
use crate::{Snow, AIR_EPS, CONTOUR_ISO};

const SAMPLE_ITERATIONS: usize = 24;

/// One area-exact polygon per cell with `0 < total < CONTOUR_ISO`.
pub fn cells(snow: &Snow) -> Vec<Vec<Vec2>> {
    let grid = snow.grid();
    let cell = grid.cell();
    let mut out = Vec::new();
    for (ix, iy, c) in grid.iter() {
        let f = c.total();
        if f <= AIR_EPS || f >= CONTOUR_ISO {
            continue;
        }
        if snow.terrain().is_solid_cell(ix, iy) {
            continue;
        }
        let n = fill_direction(snow, ix, iy);
        if let Some(poly) = cell_polygon(grid, ix, iy, f, n, cell) {
            out.push(poly);
        }
    }
    out
}

/// The direction toward the filled side of the cell.
fn fill_direction(snow: &Snow, ix: i32, iy: i32) -> Vec2 {
    let grid = snow.grid();
    let terrain = snow.terrain();
    let mut d = Vec2::ZERO;

    // Solids within two cells: for a cell on the floor this points down; on a
    // slope it points roughly along the surface normal.
    for dy in -2..=2 {
        for dx in -2..=2 {
            if dx == 0 && dy == 0 {
                continue;
            }
            if terrain.is_solid_cell(ix + dx, iy + dy) {
                let dir = Vec2::new(dx as f32, dy as f32).normalize();
                d += dir * 2.0;
            }
        }
    }

    // Snow neighbours and the snow gradient: for a fringe cell away from the
    // ground, this points into the thicker snow.
    for (dx, dy) in [
        (1, 0),
        (-1, 0),
        (0, 1),
        (0, -1),
        (1, 1),
        (1, -1),
        (-1, 1),
        (-1, -1),
    ] {
        let f = grid.get(ix + dx, iy + dy).total();
        if f > AIR_EPS {
            d += Vec2::new(dx as f32, dy as f32).normalize() * f;
        }
    }
    let left = grid.get(ix - 1, iy).total();
    let right = grid.get(ix + 1, iy).total();
    let up = grid.get(ix, iy - 1).total();
    let down = grid.get(ix, iy + 1).total();
    d += Vec2::new(right - left, down - up) * 0.5;

    if d.length_squared() < 1e-10 {
        // No neighbour says anything: sit against the ground.
        Vec2::new(0.0, 1.0)
    } else {
        d.normalize()
    }
}

/// Build one cell's filled polygon, area exactly `f * cell²`.
fn cell_polygon(grid: &Grid, ix: i32, iy: i32, f: f32, n: Vec2, cell: f32) -> Option<Vec<Vec2>> {
    // In cell-local coordinates the square is [0,1]² and the line is n·u = a.
    // Area decreases monotonically as `a` grows.
    let mut lo = n.x.min(0.0) + n.y.min(0.0);
    let mut hi = n.x.max(0.0) + n.y.max(0.0);
    for _ in 0..SAMPLE_ITERATIONS {
        let mid = 0.5 * (lo + hi);
        if half_plane_area(n, mid) > f {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let local = clip_half_plane(n, 0.5 * (lo + hi));
    if local.len() < 3 {
        return None;
    }
    let area: f32 = local
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let q = local[(i + 1) % local.len()];
            p.x * q.y - q.x * p.y
        })
        .sum::<f32>()
        .abs()
        * 0.5;
    if area * cell * cell < 1e-4 {
        return None;
    }
    let origin = grid.origin() + Vec2::new(ix as f32, iy as f32) * cell;
    Some(local.iter().map(|p| origin + *p * cell).collect())
}

fn half_plane_area(n: Vec2, alpha: f32) -> f32 {
    let poly = clip_half_plane(n, alpha);
    if poly.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = poly[i];
        let q = poly[(i + 1) % poly.len()];
        a += p.x * q.y - q.x * p.y;
    }
    (0.5 * a).abs()
}

/// Sutherland-Hodgman clip of the unit square to `n·u >= alpha`.
fn clip_half_plane(n: Vec2, alpha: f32) -> Vec<Vec2> {
    let square = [
        Vec2::new(0.0, 0.0),
        Vec2::new(1.0, 0.0),
        Vec2::new(1.0, 1.0),
        Vec2::new(0.0, 1.0),
    ];
    let mut out = Vec::with_capacity(5);
    for i in 0..4 {
        let a = square[i];
        let b = square[(i + 1) % 4];
        let da = n.dot(a) - alpha;
        let db = n.dot(b) - alpha;
        let in_a = da >= 0.0;
        let in_b = db >= 0.0;
        if in_a {
            out.push(a);
        }
        if in_a != in_b {
            let t = da / (da - db);
            out.push(a + (b - a) * t);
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

    fn flat() -> Snow {
        let bounds = Bounds::new(Vec2::new(-200.0, 200.0), Vec2::new(200.0, 400.0));
        let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 312.0);
        Snow::new(terrain)
    }

    fn poly_area(poly: &[Vec2]) -> f32 {
        let mut a = 0.0;
        for i in 0..poly.len() {
            let p = poly[i];
            let q = poly[(i + 1) % poly.len()];
            a += p.x * q.y - q.x * p.y;
        }
        (0.5 * a).abs()
    }

    #[test]
    fn a_uniform_thin_layer_is_one_exact_polygon_per_cell() {
        let mut snow = flat();
        let mut count = 0;
        for ix in 10..20 {
            snow.set_cell(ix, 10, Cell::new(0.2, 0.0));
            count += 1;
        }
        let polys = super::cells(&snow);
        assert_eq!(polys.len(), count);
        for p in &polys {
            assert!((poly_area(p) - 20.0).abs() < 1e-2, "area {}", poly_area(p));
        }
        // The bulk contour has nothing to draw: every cell is below iso 0.5.
        assert!(crate::contour::bulk_contours(snow.grid(), CONTOUR_ISO).is_empty());
    }

    #[test]
    fn a_floor_cell_is_filled_from_the_bottom() {
        let mut snow = flat();
        // Cell (20, 10) spans y 300..310; the solid starts at 310.
        snow.set_cell(20, 10, Cell::new(0.2, 0.0));
        let polys = cells(&snow);
        assert_eq!(polys.len(), 1);
        let p = &polys[0];
        let min_y = p.iter().map(|q| q.y).fold(f32::INFINITY, f32::min);
        let max_y = p.iter().map(|q| q.y).fold(f32::NEG_INFINITY, f32::max);
        let min_x = p.iter().map(|q| q.x).fold(f32::INFINITY, f32::min);
        let max_x = p.iter().map(|q| q.x).fold(f32::NEG_INFINITY, f32::max);
        // 2 px tall, against the bottom of the cell.
        assert!((max_y - 310.0).abs() < 1e-3, "max_y {max_y}");
        assert!((min_y - 308.0).abs() < 0.2, "min_y {min_y}");
        assert!((min_x - 0.0).abs() < 1e-3 && (max_x - 10.0).abs() < 1e-3);
        assert!((poly_area(p) - 20.0).abs() < 1e-2);
    }

    #[test]
    fn a_wall_cell_is_filled_toward_the_wall() {
        let bounds = Bounds::new(Vec2::new(-100.0, 100.0), Vec2::new(200.0, 400.0));
        let mut terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 312.0);
        // A wall whose left face is x = 100, spanning the cell.
        terrain.add_rect(
            Bounds::new(Vec2::new(100.0, 200.0), Vec2::new(140.0, 312.0)),
            2.0,
        );
        let mut snow = Snow::new(terrain);
        // Cell (19, 15) spans x 90..100, y 250..260: just left of the wall.
        snow.set_cell(19, 15, Cell::new(0.25, 0.0));
        let polys = cells(&snow);
        assert_eq!(polys.len(), 1);
        let p = &polys[0];
        let min_x = p.iter().map(|q| q.x).fold(f32::INFINITY, f32::min);
        let max_x = p.iter().map(|q| q.x).fold(f32::NEG_INFINITY, f32::max);
        // 2.5 px thick, against the wall face at x = 100.
        assert!((max_x - 100.0).abs() < 1e-3, "max_x {max_x}");
        assert!((min_x - 97.5).abs() < 0.1, "min_x {min_x}");
        assert!((poly_area(p) - 25.0).abs() < 1e-2);
    }
}
