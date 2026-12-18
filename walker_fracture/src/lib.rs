//! Voronoi fracture of a shape bounded by **quadratic Bezier** curves.
//!
//! The engine's colliders are closed rings of quadratic Beziers, so a split has to
//! keep that form. A Voronoi cell is a convex polygon (the bisector of two seeds is a
//! straight line) and a piece is `cell ∩ shape`:
//!
//! - a quadratic meets a line `n·x = c` where `n·B(t) = c`, a *quadratic* in `t`, so the
//!   crossings are closed form, with no flattening;
//! - the curve is split there with de Casteljau (exact) and the sub-curves inside the cell
//!   are the piece's own outline, still true quadratic Beziers ([`Seg::Arc`]);
//! - the piece's other edges are the cell's straight edges clipped to the shape
//!   ([`Seg::Chord`], a degenerate quad);
//! - the arcs and chords stitch into one closed loop.
//!
//! A ball squashed by an impact is just a different control polygon: feed the live ring of
//! fine particles as the shape. [`plan`] chooses the seeds for an impact (small cells near
//! the contact, a bigger lump behind, more cells for a harder hit) and tiers the pieces into
//! collider-worthy chunks and small crumbs.
//!
//! The look rules (seed density, speeds) are heuristics for how a crash should *look*, not a
//! material model. Positions are in whatever space the shape is in (px).

use glam::DVec2 as V;

/// One quadratic Bezier: start, control, end.
pub type Quad = [V; 3];

/// A piece of a piece's outline.
#[derive(Debug, Clone, Copy)]
pub enum Seg {
    /// A (sub-)curve of the original outline: exact.
    Arc(Quad),
    /// A straight cut edge.
    Chord(V, V),
}

impl Seg {
    pub fn start(&self) -> V {
        match self {
            Seg::Arc(q) => q[0],
            Seg::Chord(a, _) => *a,
        }
    }
    pub fn end(&self) -> V {
        match self {
            Seg::Arc(q) => q[2],
            Seg::Chord(_, b) => *b,
        }
    }
    fn reversed(&self) -> Seg {
        match self {
            Seg::Arc(q) => Seg::Arc([q[2], q[1], q[0]]),
            Seg::Chord(a, b) => Seg::Chord(*b, *a),
        }
    }
    /// The segment as a quadratic (a chord's control point is its midpoint), for emitting
    /// a closed ring of quads.
    pub fn as_quad(&self) -> Quad {
        match self {
            Seg::Arc(q) => *q,
            Seg::Chord(a, b) => [*a, (*a + *b) * 0.5, *b],
        }
    }
}

/// One fragment: a closed loop of segments.
#[derive(Debug, Clone)]
pub struct Piece {
    pub segs: Vec<Seg>,
    pub area: f32,
    pub centroid: V,
}

impl Piece {
    /// The closed loop as quads (chords included), start to end.
    pub fn quads(&self) -> Vec<Quad> {
        self.segs.iter().map(Seg::as_quad).collect()
    }
}

// ---------------------------------------------------------------- quadratic Beziers

pub fn q_eval(q: &Quad, t: f64) -> V {
    let s = 1.0 - t;
    q[0] * (s * s) + q[1] * (2.0 * s * t) + q[2] * (t * t)
}

/// de Casteljau: the quad on `[0, t]` and on `[t, 1]`.
pub fn q_split(q: &Quad, t: f64) -> (Quad, Quad) {
    let a = q[0] + (q[1] - q[0]) * t;
    let b = q[1] + (q[2] - q[1]) * t;
    let m = a + (b - a) * t;
    ([q[0], a, m], [m, b, q[2]])
}

/// `t` in the open interval with `n·B(t) = c`, ascending.
fn q_line_roots(q: &Quad, n: V, c: f64) -> Vec<f64> {
    q_line_roots_in(q, n, c, 1e-9)
}

/// Like [`q_line_roots`] but also returns a root AT an end point (clamped to `[0, 1]`):
/// a cell edge can pass exactly through a quad's end point, and that crossing must not be
/// lost when cutting the cell's own edges against the outline.
fn q_line_roots_incl(q: &Quad, n: V, c: f64) -> Vec<f64> {
    q_line_roots_in(q, n, c, -1e-9).into_iter().map(|t| t.clamp(0.0, 1.0)).collect()
}

fn q_line_roots_in(q: &Quad, n: V, c: f64, lo: f64) -> Vec<f64> {
    let a = n.dot(q[0] - 2.0 * q[1] + q[2]);
    let b = 2.0 * n.dot(q[1] - q[0]);
    let d = n.dot(q[0]) - c;
    let mut r = Vec::new();
    if a.abs() < 1e-12 {
        if b.abs() > 1e-12 {
            r.push(-d / b);
        }
    } else {
        let disc = b * b - 4.0 * a * d;
        if disc >= 0.0 {
            let s = disc.sqrt();
            r.push((-b - s) / (2.0 * a));
            r.push((-b + s) / (2.0 * a));
        }
    }
    r.retain(|t| *t > lo && *t < 1.0 - lo);
    r.sort_by(|x, y| x.partial_cmp(y).unwrap());
    r
}

/// Keep the sub-curves with `n·x <= c`: split at the crossings, keep by midpoint.
fn clip_curves(curves: &[Quad], n: V, c: f64) -> Vec<Quad> {
    let mut out = Vec::new();
    for q in curves {
        let mut pieces = Vec::new();
        let (mut rest, mut base) = (*q, 0.0);
        for t in q_line_roots(q, n, c) {
            let local = (t - base) / (1.0 - base);
            let (a, b) = q_split(&rest, local);
            pieces.push(a);
            rest = b;
            base = t;
        }
        pieces.push(rest);
        out.extend(pieces.into_iter().filter(|p| n.dot(q_eval(p, 0.5)) <= c + 1e-9));
    }
    out
}

/// A shape's outline as a polyline (`per` points per quad).
pub fn flatten(shape: &[Quad], per: usize) -> Vec<V> {
    shape
        .iter()
        .flat_map(|q| (0..per).map(move |i| q_eval(q, i as f64 / per as f64)))
        .collect()
}

pub fn polygon_area(poly: &[V]) -> f64 {
    let mut s = 0.0;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        s += a.x * b.y - b.x * a.y;
    }
    0.5 * s
}

fn polygon_centroid(poly: &[V]) -> V {
    let (mut cx, mut cy, mut a2) = (0.0, 0.0, 0.0);
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let cr = p.x * q.y - q.x * p.y;
        cx += (p.x + q.x) * cr;
        cy += (p.y + q.y) * cr;
        a2 += cr;
    }
    if a2.abs() < 1e-12 {
        return poly.iter().copied().sum::<V>() / poly.len().max(1) as f64;
    }
    V::new(cx, cy) / (3.0 * a2)
}

/// Even-odd point-in-polygon.
pub fn inside(poly: &[V], p: V) -> bool {
    let mut c = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            c = !c;
        }
        j = i;
    }
    c
}

// ---------------------------------------------------------------- Voronoi cells

/// `n·x <= c` for the points closer to seed `i` than to every other seed.
fn cell_halfplanes(seeds: &[V], i: usize) -> Vec<(V, f64)> {
    seeds
        .iter()
        .enumerate()
        .filter(|(j, _)| *j != i)
        .map(|(_, sj)| (*sj - seeds[i], (sj.dot(*sj) - seeds[i].dot(seeds[i])) * 0.5))
        .collect()
}

fn clip_polygon(poly: &[V], n: V, c: f64) -> Vec<V> {
    let mut out = Vec::new();
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        let (ia, ib) = (n.dot(a) <= c, n.dot(b) <= c);
        if ia {
            out.push(a);
        }
        if ia != ib {
            out.push(a + (b - a) * ((c - n.dot(a)) / n.dot(b - a)));
        }
    }
    out
}

fn cell_polygon(seeds: &[V], i: usize, big: f64) -> Vec<V> {
    let mut poly = vec![V::new(-big, -big), V::new(big, -big), V::new(big, big), V::new(-big, big)];
    for (n, c) in cell_halfplanes(seeds, i) {
        poly = clip_polygon(&poly, n, c);
        if poly.len() < 3 {
            return Vec::new();
        }
    }
    poly
}

/// The parts of segment `a -> b` inside the shape: cut at every crossing with the boundary
/// quads (closed form), keep the sub-segments whose midpoint is inside.
fn segment_pieces(a: V, b: V, shape: &[Quad], poly: &[V]) -> Vec<(V, V)> {
    let d = b - a;
    let ln = d.length();
    if ln < 1e-12 {
        return Vec::new();
    }
    let nrm = V::new(-d.y, d.x) / ln;
    let c = nrm.dot(a);
    let mut ts = vec![0.0, 1.0];
    for q in shape {
        for t in q_line_roots_incl(q, nrm, c) {
            let s = (q_eval(q, t) - a).dot(d) / (ln * ln);
            if s > 1e-9 && s < 1.0 - 1e-9 {
                ts.push(s);
            }
        }
    }
    ts.sort_by(|x, y| x.partial_cmp(y).unwrap());
    ts.dedup_by(|x, y| (*x - *y).abs() < 1e-10);
    ts.windows(2)
        .filter(|w| w[1] - w[0] > 1e-9 && inside(poly, a + d * ((w[0] + w[1]) * 0.5)))
        .map(|w| (a + d * w[0], a + d * w[1]))
        .collect()
}

/// Order the segments into one closed loop by matching ends to starts. A chord that came
/// out reversed is flipped. `None` if they do not close.
fn stitch(mut segs: Vec<Seg>, tol: f64) -> Option<Vec<Seg>> {
    if segs.is_empty() {
        return None;
    }
    let mut lp = vec![segs.remove(0)];
    while !segs.is_empty() {
        let tail = lp.last().unwrap().end();
        if let Some(k) = segs.iter().position(|s| (s.start() - tail).length() < tol) {
            lp.push(segs.remove(k));
        } else if let Some(k) = segs.iter().position(|s| (s.end() - tail).length() < tol) {
            lp.push(segs.remove(k).reversed());
        } else {
            return None;
        }
    }
    ((lp.last().unwrap().end() - lp[0].start()).length() < tol * 10.0).then_some(lp)
}

/// Cut `shape` by the Voronoi cells of `seeds`: one closed loop per seed whose cell meets
/// the shape. The shape may be either winding; pieces come out in the winding of the shape.
pub fn fracture(shape: &[Quad], seeds: &[V]) -> Vec<Piece> {
    let flat = flatten(shape, 40);
    let reversed = polygon_area(&flat) < 0.0;
    // Work with a positive-area ring so arcs and chords agree on direction.
    let ring: Vec<Quad> = if reversed {
        shape.iter().rev().map(|q| [q[2], q[1], q[0]]).collect()
    } else {
        shape.to_vec()
    };
    let flat = flatten(&ring, 40);
    let extent = flat.iter().fold(1.0f64, |m, p| m.max(p.x.abs()).max(p.y.abs()));
    let tol = 1e-7 * extent.max(1.0);
    let mut out = Vec::new();
    for i in 0..seeds.len() {
        let poly = cell_polygon(seeds, i, extent * 8.0);
        if poly.is_empty() {
            continue;
        }
        let mut arcs = ring.clone();
        for (n, c) in cell_halfplanes(seeds, i) {
            arcs = clip_curves(&arcs, n, c);
        }
        let mut segs: Vec<Seg> = arcs
            .into_iter()
            .filter(|q| (q[2] - q[0]).length() + (q[1] - q[0]).length() > tol)
            .map(Seg::Arc)
            .collect();
        for k in 0..poly.len() {
            for (a, b) in segment_pieces(poly[k], poly[(k + 1) % poly.len()], &ring, &flat) {
                segs.push(Seg::Chord(a, b));
            }
        }
        let Some(mut lp) = stitch(segs, tol) else { continue };
        if reversed {
            lp = lp.iter().rev().map(Seg::reversed).collect();
        }
        let pts = flatten(&lp.iter().map(Seg::as_quad).collect::<Vec<_>>(), 24);
        out.push(Piece { area: polygon_area(&pts).abs() as f32, centroid: polygon_centroid(&pts), segs: lp });
    }
    out
}

// ---------------------------------------------------------------- how it should look

/// A tiny deterministic generator (xorshift64*), so a burst is reproducible from a seed.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Self(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn next_f64(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64) / (1u64 << 53) as f64
    }
}

/// The look rules of a burst.
#[derive(Debug, Clone, Copy)]
pub struct Params {
    /// Below this impact speed the ball does not split (px/s).
    pub min_speed: f64,
    /// The speed at which the piece count reaches its reference value (px/s).
    pub speed_ref: f64,
    pub n_min: usize,
    pub n_max: usize,
    /// Seeds stay inside the shape scaled by this, so no cell is a thin sliver.
    pub inset: f64,
    /// A piece with at least this fraction of the shape's area is a chunk (a collider);
    /// smaller ones are crumbs (particles).
    pub chunk_area_frac: f64,
}

impl Default for Params {
    fn default() -> Self {
        Self { min_speed: 350.0, speed_ref: 900.0, n_min: 3, n_max: 16, inset: 0.72, chunk_area_frac: 0.10 }
    }
}

/// The result of a burst: collider-worthy chunks and small crumbs.
#[derive(Debug, Clone, Default)]
pub struct Burst {
    pub chunks: Vec<Piece>,
    pub crumbs: Vec<Piece>,
    /// The shape's own area, for mass shares.
    pub shape_area: f32,
}

/// Seed points for an impact at `contact` (on the shape's boundary) at `speed`: dart
/// throwing with a spacing that is small near the contact and large far from it, inside
/// the inset shape, then one Lloyd step to even the cells. Empty if the hit is too slow.
pub fn plan_seeds(shape: &[Quad], contact: V, speed: f64, p: &Params, rng: &mut Rng) -> Vec<V> {
    if speed < p.min_speed {
        return Vec::new();
    }
    let ring = flatten(shape, 10);
    let n_pts = ring.len() as f64;
    let centre = ring.iter().copied().sum::<V>() / n_pts;
    let r = (polygon_area(&ring).abs() / std::f64::consts::PI).sqrt();
    let n_target = ((p.n_min as f64 - 1.0 + 11.0 * (speed / p.speed_ref).powi(2)).round() as usize).clamp(p.n_min, p.n_max);
    let core: Vec<V> = ring.iter().map(|q| centre + (*q - centre) * p.inset).collect();
    let mut seeds = vec![contact + (centre - contact) * 0.45]; // the front is always cut
    let mut tries = 0;
    while seeds.len() < n_target && tries < 1500 {
        tries += 1;
        let q = centre + V::new((rng.next_f64() * 2.0 - 1.0) * r, (rng.next_f64() * 2.0 - 1.0) * r);
        if !inside(&core, q) {
            continue;
        }
        let d = ((q - contact).length() / (2.0 * r)).min(1.5); // 0 at the contact, 1 far side
        let rad = r * (0.30 + 0.9 * d.powf(0.8)) * (2.2 / (n_target as f64).sqrt());
        if seeds.iter().all(|s| (q - *s).length() > rad) {
            seeds.push(q);
        }
    }
    // One Lloyd step: move each seed halfway to the centroid of the shape points nearest to it.
    let samples: Vec<V> = (0..300)
        .map(|_| centre + V::new((rng.next_f64() * 2.0 - 1.0) * r * 1.3, (rng.next_f64() * 2.0 - 1.0) * r * 1.3))
        .filter(|q| inside(&ring, *q))
        .collect();
    let mut sum = vec![V::ZERO; seeds.len()];
    let mut cnt = vec![0usize; seeds.len()];
    for q in &samples {
        let k = (0..seeds.len()).min_by(|&a, &b| (*q - seeds[a]).length_squared().partial_cmp(&(*q - seeds[b]).length_squared()).unwrap()).unwrap();
        sum[k] += *q;
        cnt[k] += 1;
    }
    for k in 0..seeds.len() {
        if cnt[k] >= 3 {
            seeds[k] = seeds[k] * 0.5 + sum[k] / cnt[k] as f64 * 0.5;
        }
    }
    seeds
}

/// Split `shape` for an impact: choose seeds, fracture, tier. `None` when the hit is too
/// slow to split (or the cut failed): the caller keeps the ball.
pub fn plan(shape: &[Quad], contact: V, speed: f64, p: &Params, rng: &mut Rng) -> Option<Burst> {
    let seeds = plan_seeds(shape, contact, speed, p, rng);
    if seeds.len() < 2 {
        return None;
    }
    let shape_area = polygon_area(&flatten(shape, 40)).abs() as f32;
    let pieces = fracture(shape, &seeds);
    if pieces.len() < 2 {
        return None;
    }
    let thresh = shape_area as f64 * p.chunk_area_frac;
    let (chunks, crumbs) = pieces.into_iter().partition(|pc| pc.area as f64 >= thresh);
    Some(Burst { chunks, crumbs, shape_area })
}

/// A piece's velocity: the ring's particle velocities, inverse-distance weighted at the
/// piece's centroid, so a piece starts with what the soft body was actually doing there.
pub fn piece_velocity(centroid: V, ring_pos: &[V], ring_vel: &[V]) -> V {
    let soft = 4.0; // px^2: keeps a piece right on a particle finite
    let (mut acc, mut wsum) = (V::ZERO, 0.0);
    for (p, v) in ring_pos.iter().zip(ring_vel) {
        let w = 1.0 / ((*p - centroid).length_squared() + soft);
        acc += *v * w;
        wsum += w;
    }
    if wsum > 0.0 { acc / wsum } else { V::ZERO }
}

#[cfg(test)]
mod tests;
