//! Fit a polyline to quadratic Bezier quads in the engine's smooth style.
//!
//! The chain runs through the segment midpoints, with each polyline vertex as a
//! control point. That is C1 at every joint and exactly the shape the terrain
//! collider builder already uses, so snow curves and terrain curves look alike.

use glam::Vec2;

use crate::Quad;

/// An open polyline as a quad chain starting at `points[0]`.
pub fn open(points: &[Vec2]) -> Vec<Quad> {
    if points.len() < 2 {
        return Vec::new();
    }
    let mut quads = Vec::with_capacity(points.len().saturating_sub(1));
    let mut start = points[0];
    for i in 1..points.len() - 1 {
        let end = 0.5 * (points[i] + points[i + 1]);
        quads.push([start, points[i], end]);
        start = end;
    }
    let last = points[points.len() - 1];
    // A degenerate quad is a straight line in Bezier form.
    quads.push([start, last, last]);
    quads
}

/// A closed polyline as a closed quad loop (first start == last end).
pub fn closed(points: &[Vec2]) -> Vec<Quad> {
    if points.len() < 3 {
        return Vec::new();
    }
    let n = points.len();
    let mut start = 0.5 * (points[n - 1] + points[0]);
    let mut quads = Vec::with_capacity(n);
    for i in 0..n {
        let end = 0.5 * (points[i] + points[(i + 1) % n]);
        quads.push([start, points[i], end]);
        start = end;
    }
    quads
}

/// Signed area of a closed polyline (positive and negative depend on winding).
pub fn closed_area(points: &[Vec2]) -> f32 {
    if points.len() < 3 {
        return 0.0;
    }
    let mut a = 0.0;
    for i in 0..points.len() {
        let p = points[i];
        let q = points[(i + 1) % points.len()];
        a += p.x * q.y - q.x * p.y;
    }
    0.5 * a
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_closed_quad_chain_closes_on_itself() {
        let pts = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            Vec2::new(10.0, 10.0),
            Vec2::new(0.0, 10.0),
        ];
        let q = closed(&pts);
        assert_eq!(q.len(), 4);
        assert!((q[0][0] - q[3][2]).length() < 1e-6);
        assert!((closed_area(&pts) - 100.0).abs() < 1e-6);
    }

    #[test]
    fn an_open_chain_starts_and_ends_on_the_polyline() {
        let pts = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(10.0, 5.0),
            Vec2::new(20.0, 0.0),
        ];
        let q = open(&pts);
        assert_eq!(q.len(), 2);
        assert_eq!(q[0][0], pts[0]);
        assert_eq!(q[1][2], pts[2]);
        assert_eq!(q[0][2], q[1][0]);
    }
}
