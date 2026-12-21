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

/// One collider's curve for point queries: its quads (collider-local, y-down
/// path convention) and the local->bevy-world affine from [`bevy_affine_of`].
#[derive(Clone, Debug)]
pub struct Curve {
    pub affine: Affine,
    pub quads: Vec<QuadBez>,
}

impl Curve {
    pub fn of(collider: &VelloCollider) -> Self {
        Self {
            affine: bevy_affine_of(collider),
            quads: quads_of(&collider.shape),
        }
    }
}

/// The closest point on a set of curves to `p`, with the SIGNED side of `p`
/// against the curve's outward normal there: `side >= 0` outside, `< 0` inside.
#[derive(Clone, Copy, Debug)]
pub struct Closest {
    pub point: Vec2,
    pub normal: Vec2,
    pub side: f32,
}

fn quad_point(q: &QuadBez, t: f64) -> Point {
    let mt = 1.0 - t;
    Point::new(
        mt * mt * q.p0.x + 2.0 * mt * t * q.p1.x + t * t * q.p2.x,
        mt * mt * q.p0.y + 2.0 * mt * t * q.p1.y + t * t * q.p2.y,
    )
}

/// [`quad_frame`] that steps inward from a cusp. The ground blocks' last surface
/// quad is `[start, last, last]` (`fit::open`'s degenerate straight segment), whose
/// tangent is ZERO at `t = 1`, so the exact frame there is undefined — and a query
/// whose nearest point is a block's end corner would lose its top-surface candidate
/// and be left with the neighbouring side face alone. A hair inside the quad has the
/// same point and a well-defined tangent.
fn frame_near(affine: &Affine, quads: &[QuadBez], seq: usize, t: f64) -> Option<(Vec2, Vec2)> {
    quad_frame(affine, quads, seq, t)
        .or_else(|| quad_frame(affine, quads, seq, if t >= 0.5 { t - 1e-3 } else { t + 1e-3 }))
        .or_else(|| quad_frame(affine, quads, seq, if t >= 0.5 { t - 1e-2 } else { t + 1e-2 }))
}

/// Every quad of `c` within `radius` of `p`: (distance, quad ordinal, t). Only
/// quads whose control-polygon box (grown by `radius`) holds `p` are solved, so
/// a query touches a handful of quads however long the path is.
fn quad_hits(c: &Curve, p: Vec2, radius: f32) -> Vec<(f64, usize, f64)> {
    let pp = Point::new(p.x as f64, p.y as f64);
    let r = radius as f64;
    let mut hits = Vec::new();
    for (seq, lq) in c.quads.iter().enumerate() {
        let q = QuadBez::new(c.affine * lq.p0, c.affine * lq.p1, c.affine * lq.p2);
        let (x0, x1) = (
            q.p0.x.min(q.p1.x).min(q.p2.x) - r,
            q.p0.x.max(q.p1.x).max(q.p2.x) + r,
        );
        let (y0, y1) = (
            q.p0.y.min(q.p1.y).min(q.p2.y) - r,
            q.p0.y.max(q.p1.y).max(q.p2.y) + r,
        );
        if pp.x < x0 || pp.x > x1 || pp.y < y0 || pp.y > y1 {
            continue;
        }
        let t = quad_nearest_t(q, pp);
        let b = quad_point(&q, t);
        let d = (b.x - pp.x).hypot(b.y - pp.y);
        if d <= r {
            hits.push((d, seq, t));
        }
    }
    hits
}

/// Nearest point of ONE collider's curve to `p` within `radius`, or `None` when
/// nothing is that close.
///
/// Where several points of the same curve are equally near (a convex corner),
/// the one `p` is most OUTSIDE of wins, so a point resting just beyond a corner
/// is not read as inside one of its two faces.
///
/// This is per COLLIDER on purpose: each ground block is a closed band whose
/// vertical side faces are interior to the union of blocks, so "inside" is
/// decided band by band and never against a pool of everybody's faces.
pub fn closest_on_curve(c: &Curve, p: Vec2, radius: f32) -> Option<Closest> {
    const TIE: f64 = 1e-3;
    let hits = quad_hits(c, p, radius);
    let dmin = hits.iter().map(|h| h.0).fold(f64::INFINITY, f64::min);
    let mut best: Option<Closest> = None;
    for &(d, seq, t) in &hits {
        if d > dmin + TIE {
            continue;
        }
        let Some((point, normal)) = frame_near(&c.affine, &c.quads, seq, t) else {
            continue;
        };
        let side = (p - point).dot(normal);
        if best.is_none_or(|b| side > b.side) {
            best = Some(Closest { point, normal, side });
        }
    }
    best
}

/// Is `p` inside ANY of the curves (shallow-point sign test per collider)?
fn inside_any(curves: &[Curve], p: Vec2, radius: f32) -> bool {
    curves
        .iter()
        .filter_map(|c| closest_on_curve(c, p, radius))
        .any(|c| c.side < -1e-4)
}

/// What [`port_outside`] did with a position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Port {
    /// Already outside every nearby curve (or nothing is near): left as is.
    Outside,
    /// Was inside; this is the nearest outside position (surface + standoff).
    Ported(Vec2),
    /// No outside position within `reach`: inside too deep, or boxed in. The
    /// nearest face may be the far one, so the position is not a usable seed.
    TooDeep,
}

/// Move `p` out of the nearby curves **only if it is inside one**.
///
/// A seed that should be outside is already outside while the collider is
/// static, so this is a no-op there; it fires on a tick where a collider grew
/// over the seed. Shallow growth (<= `reach`, which the host bounds per tick)
/// makes the nearest usable face the one the seed came from.
///
/// The exit is the NEAREST FACE WHOSE OUTSIDE IS ACTUALLY FREE: each face of a
/// collider that `p` is inside offers `point + normal * standoff`, and an offer
/// is taken only if it is outside every nearby collider. That is the boundary of
/// the UNION, so the vertical side faces two neighbouring ground blocks share
/// (interior to the union) are never an exit, and the seed leaves through the
/// top instead of ping-ponging between the two bands.
pub fn port_outside(curves: &[Curve], p: Vec2, standoff: f32, reach: f32) -> Port {
    let search = 2.0 * reach;
    if !inside_any(curves, p, search) {
        return Port::Outside;
    }
    // (distance, exit position)
    let mut best: Option<(f64, Vec2)> = None;
    for c in curves {
        // Only the colliders `p` is inside offer an exit.
        match closest_on_curve(c, p, search) {
            Some(cl) if cl.side < -1e-4 => {}
            _ => continue,
        }
        for (d, seq, t) in quad_hits(c, p, search) {
            let Some((point, normal)) = frame_near(&c.affine, &c.quads, seq, t) else {
                continue;
            };
            let exit = point + normal * standoff;
            if best.is_some_and(|(bd, _)| d >= bd) {
                continue;
            }
            if (exit - p).length() > reach + standoff {
                continue;
            }
            if inside_any(curves, exit, search) {
                continue; // the far side of this face is solid ground too
            }
            best = Some((d, exit));
        }
    }
    match best {
        Some((_, exit)) => Port::Ported(exit),
        None => Port::TooDeep,
    }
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

    /// A closed ground band over world x in [x0, x1]: surface at world y = `top`,
    /// 40 px thick, built like the QA blocks (line edges as degenerate quads) and
    /// returned with the y-flipping affine the engine uses for bevy space.
    fn band(x0: f64, x1: f64, top: f64) -> Curve {
        let mut p = BezPath::new();
        // local y-down: world y = -local y
        let corners = [
            Point::new(x0, -top),
            Point::new(x1, -top),
            Point::new(x1, -top + 40.0),
            Point::new(x0, -top + 40.0),
        ];
        p.move_to(corners[0]);
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            p.quad_to(a.lerp(b, 0.5), b);
        }
        p.close_path();
        Curve {
            affine: Affine::new([1.0, 0.0, 0.0, -1.0, 0.0, 0.0]),
            quads: quads_of(&p),
        }
    }

    #[test]
    fn a_position_outside_a_static_surface_is_left_alone() {
        let c = [band(-50.0, 50.0, 0.0)];
        for y in [0.0f32, 0.3, 1.5, 6.0, 30.0] {
            assert_eq!(port_outside(&c, Vec2::new(10.0, y), 0.5, 8.0), Port::Outside, "y={y}");
        }
    }

    #[test]
    fn a_position_the_surface_grew_over_is_ported_to_the_new_surface() {
        // The surface rose from y=0 to y=4 under a seed that rested at y=2.
        let c = [band(-50.0, 50.0, 4.0)];
        let Port::Ported(q) = port_outside(&c, Vec2::new(10.0, 2.0), 0.5, 8.0) else {
            panic!("a seed inside the grown surface must be ported");
        };
        assert!((q.y - 4.5).abs() < 1e-3, "surface + standoff: {q}");
        assert!((q.x - 10.0).abs() < 1e-3, "straight out along the normal: {q}");
        assert_eq!(port_outside(&c, q, 0.5, 8.0), Port::Outside, "idempotent");
    }

    #[test]
    fn a_position_deeper_than_reach_is_too_deep_not_ported_through() {
        let c = [band(-50.0, 50.0, 0.0)];
        // 12 px inside a 40 px slab: the top is 12 away, the bottom 28. Past reach 8.
        assert_eq!(port_outside(&c, Vec2::new(0.0, -12.0), 0.5, 8.0), Port::TooDeep);
    }

    #[test]
    fn a_seam_between_blocks_is_not_a_wall() {
        // Two closed bands share the edge x = 0, and its vertical faces are interior to
        // the union. A point above the seam must stay outside; a point just inside
        // block B, 0.3 px from the seam, must come out ON TOP, not out of A's side.
        let c = [band(-50.0, 0.0, 0.0), band(0.0, 50.0, 0.0)];
        assert_eq!(port_outside(&c, Vec2::new(0.0, 1.0), 0.5, 8.0), Port::Outside);
        let Port::Ported(q) = port_outside(&c, Vec2::new(0.3, -1.0), 0.5, 8.0) else {
            panic!("a point 1 px under the surface is inside");
        };
        assert!(q.y >= -1e-3, "ends up above the ground, not inside A: {q}");
        assert_eq!(port_outside(&c, q, 0.5, 8.0), Port::Outside);
    }

    /// A band built like the QA ground blocks: the surface ends in `fit::open`'s
    /// degenerate last quad `[start, last, last]`, whose tangent is zero at its end.
    fn open_band(x0: f64, x1: f64, top: f64) -> Curve {
        let mut p = BezPath::new();
        let y = -top;
        p.move_to(Point::new(x0, y));
        p.quad_to(Point::new(0.5 * (x0 + x1), y), Point::new(x1 - 2.0, y));
        p.quad_to(Point::new(x1, y), Point::new(x1, y)); // degenerate: control == end
        // `path_to_ccw_quad_path` turns straight edges into quads whose control is
        // 0.1 px off the chord, which tilts a vertical face's normal by ~0.005.
        p.quad_to(Point::new(x1 - 0.1, y + 20.0), Point::new(x1, y + 40.0));
        p.quad_to(Point::new(0.5 * (x0 + x1), y + 40.0), Point::new(x0, y + 40.0));
        p.quad_to(Point::new(x0 - 0.1, y + 20.0), Point::new(x0, y));
        p.close_path();
        Curve {
            affine: Affine::new([1.0, 0.0, 0.0, -1.0, 0.0, 0.0]),
            quads: quads_of(&p),
        }
    }

    #[test]
    fn a_point_above_a_blocks_end_corner_is_outside_despite_the_degenerate_last_quad() {
        // Regression: above x = 500 (a seam) the nearest point of the left block is its
        // end corner, where the degenerate quad has no tangent. The top-surface
        // candidate was dropped and the side face alone read the point as inside.
        let c = [open_band(400.0, 500.0, 0.0), open_band(500.0, 600.0, 0.0)];
        for x in [499.0f32, 499.99, 500.0, 500.01, 501.0] {
            assert_eq!(
                port_outside(&c, Vec2::new(x, 12.0), 0.5, 8.0),
                Port::Outside,
                "x={x}"
            );
        }
    }
}
