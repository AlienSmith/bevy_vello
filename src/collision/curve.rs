//! CPU evaluation of collider paths: enumerate quads, locate a hit on them, and
//! return (point, outward normal) for a `(quad, t)` curve reference.
//!
//! Collider paths are ordered CCW in the y-down collider frame (enforced by
//! `path_to_ccw_quad_path` / the terrain packer). In y-down coordinates the
//! outside is the LEFT side of the traversal: for a tangent `(tx, ty)`, the
//! outward normal is `(ty, -tx)`. This mirrors — and is shared with — the GPU
//! raytrace hit resolution in [`crate::collision::joint_guard`], so an anchor
//! stored as `(curve, quad, t)` can be re-resolved every tick against whatever
//! the collider currently is, rather than trusting a cached world point.
//!
//! The GPU's `cubic_index` is UNRELIABLE — it has returned an index beyond the
//! shape's segment count for a hit whose POINT is dead-on the surface — so the
//! locating direction here is nearest-point on the enumerated quads, and the
//! `(seq, t)` it records is the index into *this enumeration*, which is stable
//! while the path's element count is (the ground-block convention).

use bevy::prelude::*;
use vello::kurbo::{Affine, BezPath, PathEl, Point, QuadBez};

use crate::VelloCollider;

/// Every segment of the collider path as a quad Bézier (collider convention:
/// quads; `LineTo` → degenerate quad, `CurveTo` → subdivided quads). The index
/// into this list is the anchor's `seq`.
pub fn quads_of(path: &BezPath) -> Vec<QuadBez> {
    let mut out = Vec::new();
    let mut current = Point::ORIGIN;
    let mut start = Point::ORIGIN;
    for el in path.elements() {
        match *el {
            PathEl::MoveTo(p) => {
                current = p;
                start = p;
            }
            PathEl::LineTo(p) => {
                out.push(QuadBez::new(current, current.lerp(p, 0.5), p));
                current = p;
            }
            PathEl::QuadTo(c, p) => {
                out.push(QuadBez::new(current, c, p));
                current = p;
            }
            PathEl::CurveTo(c1, c2, p) => {
                for (_, _, quad) in
                    vello::kurbo::CubicBez::new(current, c1, c2, p).to_quads(0.1)
                {
                    out.push(quad);
                }
                current = p;
            }
            PathEl::ClosePath => current = start,
        }
    }
    out
}

/// The collider path's local→bevy-world affine (bevy y-up from the y-down
/// collider frame — flip the basis, keep the translation).
pub fn bevy_affine_of(collider: &VelloCollider) -> Affine {
    let m = collider
        .soft_body_global_transform
        .compute_matrix()
        .to_cols_array();
    Affine::new([
        m[0] as f64,
        m[1] as f64,
        -m[4] as f64,
        -m[5] as f64,
        m[12] as f64,
        m[13] as f64,
    ])
}

/// Nearest parameter `t ∈ [0,1]` of `p` on quad `q`: solve D'(t) = 0, the
/// cubic in `t` from |B(t) − p|², by refining a uniform seed grid with Newton.
/// Direct (no curve-crate nearest-point solver); exact for the on-curve hits
/// the raytrace returns.
pub fn quad_nearest_t(q: QuadBez, p: Point) -> f64 {
    // B(t) = P0 + 2u t + v t², u = P1−P0, v = P0 − 2P1 + P2
    let a = q.p0 - p;
    let u = q.p1 - q.p0;
    let v = q.p0.to_vec2() - q.p1.to_vec2() * 2.0 + q.p2.to_vec2();
    // D'(t)/2 = a·u + (a·v + 2u·u)t + 3(u·v)t² + (v·v)t³
    let c0 = a.x * u.x + a.y * u.y;
    let c1 = a.x * v.x + a.y * v.y + 2.0 * (u.x * u.x + u.y * u.y);
    let c2 = 3.0 * (u.x * v.x + u.y * v.y);
    let c3 = v.x * v.x + v.y * v.y;
    let f = |t: f64| ((c3 * t + c2) * t + c1) * t + c0;
    let fp = |t: f64| (3.0 * c3 * t + 2.0 * c2) * t + c1;
    let eval = |t: f64| {
        let bx = q.p0.x + (2.0 * u.x + v.x * t) * t;
        let by = q.p0.y + (2.0 * u.y + v.y * t) * t;
        let dx = bx - p.x;
        let dy = by - p.y;
        dx * dx + dy * dy
    };
    let mut best_t = 0.0f64;
    let mut best_d = f64::MAX;
    for k in 0..20 {
        let mut t = k as f64 / 19.0;
        for _ in 0..8 {
            let d = fp(t);
            if d.abs() < 1e-12 {
                break;
            }
            let nt = t - f(t) / d;
            if !nt.is_finite() {
                break;
            }
            t = nt;
        }
        // Endpoints are candidates too (the closest point can sit at a corner).
        let t = if k == 0 || k == 19 {
            t.clamp(0.0, 1.0)
        } else {
            t
        };
        if !(0.0..=1.0).contains(&t) {
            continue;
        }
        let d = eval(t);
        if d < best_d {
            best_d = d;
            best_t = t;
        }
    }
    best_t
}

/// Evaluate the `seq`-th quad of `quads` at `t`, mapped into bevy world space by
/// `bevy_affine`: returns the world point and the path-oriented OUTWARD unit
/// normal (y-down local CCW convention, rotated by the affine's linear part).
///
/// `None` on an out-of-range `seq` or a degenerate cusp — the caller falls back.
pub fn quad_frame(
    bevy_affine: &Affine,
    quads: &[QuadBez],
    seq: usize,
    t: f64,
) -> Option<(Vec2, Vec2)> {
    let local_q = *quads.get(seq)?;
    let t = t.clamp(0.0, 1.0);
    // The point: evaluate in the local frame, then map (one affine apply).
    let mt = 1.0 - t;
    let lx = mt * mt * local_q.p0.x + 2.0 * mt * t * local_q.p1.x + t * t * local_q.p2.x;
    let ly = mt * mt * local_q.p0.y + 2.0 * mt * t * local_q.p1.y + t * t * local_q.p2.y;
    let wp = *bevy_affine * Point::new(lx, ly);
    let point = Vec2::new(wp.x as f32, wp.y as f32);

    // The normal: local tangent, local outward, then rotate by the linear part
    // (same convention as the raytrace hit resolution, so stored and resolved
    // frames agree).
    let u = local_q.p1 - local_q.p0;
    let w = local_q.p2 - local_q.p1;
    let tx = 2.0 * mt * u.x + 2.0 * t * w.x;
    let ty = 2.0 * mt * u.y + 2.0 * t * w.y;
    let len = (tx * tx + ty * ty).sqrt();
    if len <= 1e-12 {
        return None; // degenerate cusp: no meaningful tangent
    }
    // Y-down CCW path: outside is left of traversal, (tx, ty) -> (ty, -tx).
    let nx_local = ty / len;
    let ny_local = -tx / len;
    let coeffs = bevy_affine.as_coeffs();
    let nx = coeffs[0] * nx_local + coeffs[2] * ny_local;
    let ny = coeffs[1] * nx_local + coeffs[3] * ny_local;
    let nlen = (nx * nx + ny * ny).sqrt();
    if nlen <= 1e-12 {
        return None;
    }
    Some((point, Vec2::new((nx / nlen) as f32, (ny / nlen) as f32)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_ground_path() -> BezPath {
        // Built like a QA slab: a closed CCW quad of straight edges, top at y=0.
        let mut p = BezPath::new();
        let corners = [
            Point::new(-50.0, 0.0),
            Point::new(50.0, 0.0),
            Point::new(50.0, 40.0),
            Point::new(-50.0, 40.0),
        ];
        p.move_to(corners[0]);
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            p.quad_to(a.lerp(b, 0.5), b);
        }
        p.close_path();
        p
    }

    #[test]
    fn quads_of_enumerates_lines_and_quads_in_path_order() {
        let mut p = BezPath::new();
        p.move_to(Point::new(0.0, 0.0));
        p.line_to(Point::new(10.0, 0.0)); // segment 0
        p.quad_to(Point::new(15.0, 5.0), Point::new(10.0, 10.0)); // segment 1
        let segs = quads_of(&p);
        assert_eq!(segs.len(), 2, "line + quad = 2 segments");
        assert!(
            (segs[0].p2.x - 10.0).abs() < 1e-9 && segs[0].p2.y.abs() < 1e-9,
            "line -> degenerate quad lands on the end"
        );
        assert!(
            (segs[1].p2.x - 10.0).abs() < 1e-9 && (segs[1].p2.y - 10.0).abs() < 1e-9,
            "quad endpoint matches"
        );
    }

    #[test]
    fn quad_nearest_t_is_exact_for_on_curve_point() {
        let q = QuadBez::new(
            Point::new(0.0, 0.0),
            Point::new(5.0, 0.0),
            Point::new(10.0, 0.0),
        );
        let t = quad_nearest_t(q, Point::new(7.0, 0.0));
        assert!((t - 0.7).abs() < 1e-3, "fractional position: {t}");
    }

    #[test]
    fn quad_frame_returns_the_top_face_point_and_outward_normal() {
        // Identity affine = the local y-down frame itself: segment 0 of the CCW
        // loop is the top edge at local y=0, and the outside (air) side of a
        // y-down path's top edge is -y — (tx,ty)=(1,0) -> (ty,-tx)=(0,-1).
        // The bevy-space flip is what the translation test below covers.
        let quads = quads_of(&flat_ground_path());
        let affine = Affine::IDENTITY;
        let (point, normal) = quad_frame(&affine, &quads, 0, 0.2).expect("valid frame");
        assert!((point.x - (-50.0 + 0.2 * 100.0)).abs() < 1e-3, "{point}");
        assert!(point.y.abs() < 1e-3, "{point}");
        assert!(normal.dot(Vec2::NEG_Y) > 0.99, "outward (air-side) normal: {normal}");
    }

    #[test]
    fn quad_frame_maps_through_a_y_flipping_translation() {
        // The bevy_affine_of convention: a collider placed at bevy y = -320 with
        // local y-down. Local top face y=0 lands at bevy y=-320; the outward
        // (air-side) normal lands up in bevy space.
        let quads = quads_of(&flat_ground_path());
        let affine = Affine::new([1.0, 0.0, 0.0, -1.0, 0.0, -320.0]);
        let (point, normal) = quad_frame(&affine, &quads, 0, 0.5).expect("valid frame");
        assert!((point.x - 0.0).abs() < 1e-3, "{point}");
        assert!((point.y - (-320.0)).abs() < 1e-3, "{point}");
        assert!(normal.dot(Vec2::Y) > 0.99, "up-facing: {normal}");
    }

    #[test]
    fn quad_frame_stands_down_on_out_of_range_seq() {
        let quads = quads_of(&flat_ground_path());
        assert!(quad_frame(&Affine::IDENTITY, &quads, quads.len(), 0.5).is_none());
    }
}
