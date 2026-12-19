//! Marching squares on the visible field (`soft + hard`).
//!
//! The field lives at cell centres. A virtual ring of empty cells surrounds the
//! grid, so every snow boundary closes inside the iterated squares. Segments
//! are stitched by the edge they cross; each crossed edge is shared by two
//! squares and always has exactly two stitched ends.
//!
//! The output is a set of closed polylines. [`contour_quads`] fits them to the
//! engine's quadratic Bezier form.

use std::collections::HashMap;

use glam::Vec2;

use crate::fit;
use crate::grid::Grid;
use crate::Quad;

/// A grid edge: horizontal from `(ix, iy)` to `(ix + 1, iy)`, or vertical from
/// `(ix, iy)` to `(ix, iy + 1)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Axis {
    H,
    V,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct EdgeKey {
    ix: i32,
    iy: i32,
    axis: Axis,
}

#[derive(Clone, Copy, Debug)]
struct Segment {
    a: EdgeKey,
    a_pt: Vec2,
    b: EdgeKey,
    b_pt: Vec2,
}

/// Closed visible contours at the given iso value, in world coordinates.
pub fn contours(grid: &Grid, iso: f32) -> Vec<Vec<Vec2>> {
    contours_impl(grid, iso, false)
}

/// The bulk contours: cells below `iso` are treated as empty. The visible shape
/// is this plus [`crate::partial::cells`], which reconstructs those sub-half
/// cells as area-exact polygons.
pub fn bulk_contours(grid: &Grid, iso: f32) -> Vec<Vec<Vec2>> {
    contours_impl(grid, iso, true)
}

fn contours_impl(grid: &Grid, iso: f32, zero_partial: bool) -> Vec<Vec<Vec2>> {
    let cols = grid.cols() as i32;
    let rows = grid.rows() as i32;
    let mut segments = Vec::new();
    for iy in -1..rows {
        for ix in -1..cols {
            square_segments(grid, iso, zero_partial, ix, iy, &mut segments);
        }
    }
    stitch(&segments)
}

/// The same contours, smoothed and fitted to closed quadratic Bezier loops.
pub fn contour_quads(grid: &Grid, iso: f32) -> Vec<Vec<Quad>> {
    fit_loops(contours(grid, iso))
}

/// Smoothed, fitted bulk contours (see [`bulk_contours`]).
pub fn bulk_contour_quads(grid: &Grid, iso: f32) -> Vec<Vec<Quad>> {
    fit_loops(bulk_contours(grid, iso))
}

fn fit_loops(loops: Vec<Vec<Vec2>>) -> Vec<Vec<Quad>> {
    loops
        .into_iter()
        .map(|loop_points| {
            let smoothed = smooth_closed(&loop_points, crate::CONTOUR_SMOOTHING);
            fit::closed(&smoothed)
        })
        .filter(|q| !q.is_empty())
        .collect()
}

/// Chaikin corner cutting on a closed polyline. Two passes round the marching
/// squares' 10 px corners without erasing the shape.
pub fn smooth_closed(points: &[Vec2], iterations: usize) -> Vec<Vec2> {
    let mut cur = points.to_vec();
    for _ in 0..iterations {
        if cur.len() < 3 {
            break;
        }
        let mut next = Vec::with_capacity(cur.len() * 2);
        for i in 0..cur.len() {
            let p = cur[i];
            let q = cur[(i + 1) % cur.len()];
            next.push(0.75 * p + 0.25 * q);
            next.push(0.25 * p + 0.75 * q);
        }
        cur = next;
    }
    cur
}

fn node_value(grid: &Grid, ix: i32, iy: i32, zero_partial: bool, iso: f32) -> f32 {
    let v = grid.get(ix, iy).total();
    if zero_partial && v < iso {
        0.0
    } else {
        v
    }
}

fn node_pos(grid: &Grid, ix: i32, iy: i32) -> Vec2 {
    grid.origin() + Vec2::new(ix as f32 + 0.5, iy as f32 + 0.5) * grid.cell()
}

fn crossing(va: f32, vb: f32, pa: Vec2, pb: Vec2, iso: f32) -> Vec2 {
    let d = vb - va;
    let t = if d.abs() < 1e-6 {
        0.5
    } else {
        ((iso - va) / d).clamp(0.0, 1.0)
    };
    pa + (pb - pa) * t
}

/// Emit the one or two segments of one square.
fn square_segments(
    grid: &Grid,
    iso: f32,
    zero_partial: bool,
    ix: i32,
    iy: i32,
    out: &mut Vec<Segment>,
) {
    let va = node_value(grid, ix, iy, zero_partial, iso);
    let vb = node_value(grid, ix + 1, iy, zero_partial, iso);
    let vc = node_value(grid, ix + 1, iy + 1, zero_partial, iso);
    let vd = node_value(grid, ix, iy + 1, zero_partial, iso);
    let (ia, ib, ic, id) = (va >= iso, vb >= iso, vc >= iso, vd >= iso);
    if ia == ib && ib == ic && ic == id {
        return;
    }

    let pa = node_pos(grid, ix, iy);
    let pb = node_pos(grid, ix + 1, iy);
    let pc = node_pos(grid, ix + 1, iy + 1);
    let pd = node_pos(grid, ix, iy + 1);

    let keys = [
        EdgeKey {
            ix,
            iy,
            axis: Axis::H,
        }, // top: A-B
        EdgeKey {
            ix: ix + 1,
            iy,
            axis: Axis::V,
        }, // right: B-C
        EdgeKey {
            ix,
            iy: iy + 1,
            axis: Axis::H,
        }, // bottom: D-C
        EdgeKey {
            ix,
            iy,
            axis: Axis::V,
        }, // left: A-D
    ];
    let touched = [ia != ib, ib != ic, id != ic, ia != id];
    let mut edges: Vec<(EdgeKey, Vec2)> = Vec::new();
    for k in 0..4 {
        if !touched[k] {
            continue;
        }
        let (v0, v1, p0, p1) = match k {
            0 => (va, vb, pa, pb),
            1 => (vb, vc, pb, pc),
            2 => (vd, vc, pd, pc),
            _ => (va, vd, pa, pd),
        };
        edges.push((keys[k], crossing(v0, v1, p0, p1, iso)));
    }

    let pair = |i: usize, j: usize| Segment {
        a: edges[i].0,
        a_pt: edges[i].1,
        b: edges[j].0,
        b_pt: edges[j].1,
    };

    match edges.len() {
        2 => out.push(pair(0, 1)),
        4 => {
            // The saddle cases 5 and 10 are the only ones with four crossings.
            // Resolve with the value at the centre.
            let center_inside = (va + vb + vc + vd) * 0.25 >= iso;
            let case_5 = ia && ic; // A and C inside, B and D outside
            if case_5 {
                if center_inside {
                    out.push(pair(0, 1));
                    out.push(pair(2, 3));
                } else {
                    out.push(pair(0, 3));
                    out.push(pair(1, 2));
                }
            } else if center_inside {
                out.push(pair(0, 3));
                out.push(pair(1, 2));
            } else {
                out.push(pair(0, 1));
                out.push(pair(2, 3));
            }
        }
        _ => {}
    }
}

/// Trace segments into closed loops by following shared edges.
fn stitch(segments: &[Segment]) -> Vec<Vec<Vec2>> {
    let mut at_edge: HashMap<EdgeKey, Vec<(usize, u8)>> = HashMap::new();
    for (i, s) in segments.iter().enumerate() {
        at_edge.entry(s.a).or_default().push((i, 0));
        at_edge.entry(s.b).or_default().push((i, 1));
    }

    let mut used = vec![false; segments.len()];
    let mut loops = Vec::new();
    for start_idx in 0..segments.len() {
        if used[start_idx] {
            continue;
        }
        let start = segments[start_idx];
        used[start_idx] = true;
        let mut pts = vec![start.a_pt, start.b_pt];
        let mut edge = start.b;
        let mut cur = start_idx;
        let closed = loop {
            if edge == start.a {
                break true;
            }
            let Some(bucket) = at_edge.get(&edge) else {
                break false;
            };
            let Some(&(next_idx, next_end)) = bucket.iter().find(|(i, _)| *i != cur) else {
                break false;
            };
            used[next_idx] = true;
            cur = next_idx;
            let seg = segments[next_idx];
            let (other_edge, other_pt) = if next_end == 0 {
                (seg.b, seg.b_pt)
            } else {
                (seg.a, seg.a_pt)
            };
            edge = other_edge;
            pts.push(other_pt);
        };
        if !closed {
            continue;
        }
        // The closing point duplicates the start.
        if pts.len() > 1 && (pts[pts.len() - 1] - pts[0]).length() < 1e-4 {
            pts.pop();
        }
        dedup_closed(&mut pts);
        if pts.len() < 3 {
            continue;
        }
        // Winding is not normalised: a contour is a set of loops, to be filled
        // with the even-odd rule. A hole is simply another loop inside it.
        loops.push(pts);
    }
    loops
}

fn dedup_closed(pts: &mut Vec<Vec2>) {
    let mut out = Vec::with_capacity(pts.len());
    for &p in pts.iter() {
        if out.last().is_none_or(|q: &Vec2| (p - *q).length() > 1e-4) {
            out.push(p);
        }
    }
    while out.len() > 1 && (out[0] - out[out.len() - 1]).length() < 1e-4 {
        out.pop();
    }
    *pts = out;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::grid::{Bounds, Cell, Grid};

    fn block(width: i32, height: i32) -> Grid {
        let cell = 10.0;
        let bounds = Bounds::new(
            Vec2::new(0.0, 0.0),
            Vec2::new(cell * (width + 2) as f32, cell * (height + 2) as f32),
        );
        let mut g = Grid::new(bounds, cell);
        for iy in 1..=height {
            for ix in 1..=width {
                g.set(ix, iy, Cell::new(1.0, 0.0));
            }
        }
        g
    }

    #[test]
    fn a_full_rectangle_contours_to_one_closed_loop_with_its_area() {
        let g = block(5, 4);
        let loops = contours(&g, 0.5);
        assert_eq!(loops.len(), 1);
        let area = fit::closed_area(&loops[0]).abs();
        // Marching squares cuts each corner by half a cell: the 5x4 block's
        // 50x40 rectangle loses four right triangles of legs 5 and 5.
        assert!((area - 1950.0).abs() < 1e-3, "area {area}");
        // Closed: the polyline is stored without its duplicate endpoint.
        assert!(loops[0].len() >= 4);
    }

    #[test]
    fn an_empty_grid_has_no_contours() {
        let g = Grid::new(Bounds::new(Vec2::ZERO, Vec2::new(100.0, 100.0)), 10.0);
        assert!(contours(&g, 0.5).is_empty());
    }

    #[test]
    fn a_hole_produces_a_second_loop() {
        let mut g = block(5, 5);
        g.set(3, 3, Cell::default());
        let loops = contours(&g, 0.5);
        assert_eq!(loops.len(), 2);
        let mut areas: Vec<f32> = loops.iter().map(|l| fit::closed_area(l)).collect();
        areas.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
        let (hole, outer) = (areas[0], areas[1]);
        // Outer: 2500 minus four half-cell corner cuts = 2450. Hole: one empty
        // cell becomes a 10x10 diamond = 50.
        assert!((hole.abs() - 50.0).abs() < 1e-3, "hole {hole}");
        assert!((outer.abs() - 2450.0).abs() < 1e-3, "outer {outer}");
        // Filled with even-odd, the hole subtracts.
        let net = outer.abs() - hole.abs();
        assert!((net - 2400.0).abs() < 1e-3, "net {net}");
    }
}
