use super::*;
use std::f64::consts::PI;

/// A circle of `n` quads; `squash` flattens it along +x and shifts it so the flat face
/// stays at x = r, like a ball pressed on a wall at its right.
fn circle(r: f64, n: usize, squash: f64) -> Vec<Quad> {
    let d = 2.0 * PI / n as f64;
    let deform = |p: V| V::new(p.x * (1.0 - squash) + r * squash, p.y * (1.0 + 0.6 * squash));
    (0..n)
        .map(|k| {
            let a = k as f64 * d;
            let at = |ang: f64, rad: f64| V::new(ang.cos(), ang.sin()) * rad;
            [deform(at(a, r)), deform(at(a + d / 2.0, r / (d / 2.0).cos())), deform(at(a + d, r))]
        })
        .collect()
}

fn area_of(shape: &[Quad]) -> f64 {
    polygon_area(&flatten(shape, 60)).abs()
}

fn pieces_area(pieces: &[Piece]) -> f64 {
    pieces.iter().map(|p| p.area as f64).sum()
}

fn random_seeds(shape: &[Quad], n: usize, rng: &mut Rng) -> Vec<V> {
    let ring = flatten(shape, 30);
    let mut out = Vec::new();
    while out.len() < n {
        let q = V::new((rng.next_f64() * 2.0 - 1.0) * 14.0, (rng.next_f64() * 2.0 - 1.0) * 14.0);
        if inside(&ring, q) {
            out.push(q);
        }
    }
    out
}

fn dist_to_polyline(poly: &[V], p: V) -> f64 {
    (0..poly.len())
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-18)).clamp(0.0, 1.0);
            (p - (a + ab * t)).length()
        })
        .fold(f64::MAX, f64::min)
}

#[test]
fn the_pieces_tile_the_circle_without_gaps_or_overlaps() {
    let shape = circle(12.0, 8, 0.0);
    let mut rng = Rng::new(1);
    for n in [2, 3, 7, 12, 20] {
        let seeds = random_seeds(&shape, n, &mut rng);
        let pieces = fracture(&shape, &seeds);
        let (whole, parts) = (area_of(&shape), pieces_area(&pieces));
        assert!((whole - parts).abs() / whole < 1e-3, "{n} seeds: {whole} vs {parts}");
    }
}

#[test]
fn a_squashed_shape_tiles_too() {
    let shape = circle(12.0, 8, 0.25);
    let mut rng = Rng::new(2);
    let seeds = random_seeds(&shape, 9, &mut rng);
    let pieces = fracture(&shape, &seeds);
    assert!(pieces.len() >= 8);
    assert!((area_of(&shape) - pieces_area(&pieces)).abs() / area_of(&shape) < 1e-3);
}

#[test]
fn either_winding_gives_closed_pieces_that_tile() {
    let shape = circle(12.0, 8, 0.1);
    let flipped: Vec<Quad> = shape.iter().rev().map(|q| [q[2], q[1], q[0]]).collect();
    let mut rng = Rng::new(3);
    let seeds = random_seeds(&shape, 8, &mut rng);
    for s in [&shape, &flipped] {
        let pieces = fracture(s, &seeds);
        assert_eq!(pieces.len(), 8);
        for p in &pieces {
            // Closed: every segment starts where the previous one ended.
            for w in 0..p.segs.len() {
                let (a, b) = (p.segs[w].end(), p.segs[(w + 1) % p.segs.len()].start());
                assert!((a - b).length() < 1e-6, "open loop");
            }
        }
        assert!((area_of(s) - pieces_area(&pieces)).abs() / area_of(s) < 1e-3);
    }
}

#[test]
fn arcs_are_the_original_outline_and_chords_are_straight() {
    let shape = circle(12.0, 8, 0.2);
    let outline = flatten(&shape, 400);
    let mut rng = Rng::new(4);
    let seeds = random_seeds(&shape, 10, &mut rng);
    let mut arcs = 0;
    for p in fracture(&shape, &seeds) {
        for s in &p.segs {
            if let Seg::Arc(q) = s {
                arcs += 1;
                // An arc's ends and middle lie on the original outline (flatten error aside).
                for t in [0.0, 0.5, 1.0] {
                    assert!(dist_to_polyline(&outline, q_eval(q, t)) < 0.02);
                }
            }
        }
    }
    assert!(arcs >= 10);
}

#[test]
fn a_cell_that_never_reaches_the_rim_is_a_loop_of_chords() {
    let shape = circle(12.0, 8, 0.0);
    // A seed at the centre surrounded by a ring of six: the centre cell is a hexagon.
    let mut seeds = vec![V::ZERO];
    for k in 0..6 {
        let a = k as f64 * PI / 3.0;
        seeds.push(V::new(a.cos(), a.sin()) * 8.0);
    }
    let pieces = fracture(&shape, &seeds);
    assert_eq!(pieces.len(), 7);
    let centre = pieces.iter().find(|p| p.centroid.length() < 0.5).unwrap();
    assert!(centre.segs.iter().all(|s| matches!(s, Seg::Chord(..))));
    assert!((area_of(&shape) - pieces_area(&pieces)).abs() / area_of(&shape) < 1e-3);
}

#[test]
fn a_slow_hit_does_not_split_and_a_harder_one_makes_more_pieces() {
    let shape = circle(12.0, 8, 0.15);
    let contact = V::new(12.0, 0.0);
    let p = Params::default();
    assert!(plan(&shape, contact, 200.0, &p, &mut Rng::new(5)).is_none());
    let count = |speed: f64| -> f64 {
        (0..20)
            .map(|s| {
                let b = plan(&shape, contact, speed, &p, &mut Rng::new(100 + s)).expect("splits");
                (b.chunks.len() + b.crumbs.len()) as f64
            })
            .sum::<f64>()
            / 20.0
    };
    let (medium, fast) = (count(600.0), count(1000.0));
    assert!(fast > medium + 1.5, "{medium} -> {fast}");
}

#[test]
fn a_burst_is_reproducible_from_its_seed() {
    let shape = circle(12.0, 8, 0.15);
    let contact = V::new(12.0, 0.0);
    let p = Params::default();
    let a = plan(&shape, contact, 800.0, &p, &mut Rng::new(9)).unwrap();
    let b = plan(&shape, contact, 800.0, &p, &mut Rng::new(9)).unwrap();
    assert_eq!(a.chunks.len(), b.chunks.len());
    assert_eq!(a.crumbs.len(), b.crumbs.len());
    assert!((a.chunks[0].centroid - b.chunks[0].centroid).length() < 1e-12);
}

#[test]
fn pieces_near_the_contact_are_smaller_than_the_lump_behind() {
    let shape = circle(12.0, 8, 0.15);
    let contact = V::new(12.0, 0.0);
    let p = Params::default();
    let (mut front, mut back) = (Vec::new(), Vec::new());
    for s in 0..30 {
        let b = plan(&shape, contact, 900.0, &p, &mut Rng::new(200 + s)).unwrap();
        for pc in b.chunks.iter().chain(&b.crumbs) {
            if (pc.centroid - contact).length() < 12.0 { front.push(pc.area) } else { back.push(pc.area) }
        }
    }
    let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
    assert!(mean(&front) < mean(&back), "front {} back {}", mean(&front), mean(&back));
}

#[test]
fn chunks_are_the_big_pieces_and_crumbs_the_small_ones() {
    let shape = circle(12.0, 8, 0.15);
    let p = Params::default();
    let (mut chunks, mut crumbs) = (0, 0);
    for seed in 0..20 {
        let b = plan(&shape, V::new(12.0, 0.0), 1000.0, &p, &mut Rng::new(300 + seed)).unwrap();
        let thresh = b.shape_area as f64 * p.chunk_area_frac;
        assert!(b.chunks.iter().all(|c| c.area as f64 >= thresh));
        assert!(b.crumbs.iter().all(|c| (c.area as f64) < thresh));
        chunks += b.chunks.len();
        crumbs += b.crumbs.len();
    }
    // A hard hit makes a few chunks and several crumbs, on average.
    assert!((2.0..7.0).contains(&(chunks as f64 / 20.0)), "chunks per burst {}", chunks as f64 / 20.0);
    assert!(crumbs as f64 / 20.0 > 2.0, "crumbs per burst {}", crumbs as f64 / 20.0);
}

#[test]
fn a_uniform_ring_velocity_is_every_pieces_velocity() {
    let shape = circle(12.0, 8, 0.0);
    let ring = flatten(&shape, 6);
    let vel = vec![V::new(300.0, -40.0); ring.len()];
    let v = piece_velocity(V::new(1.0, 2.0), &ring, &vel);
    assert!((v - V::new(300.0, -40.0)).length() < 1e-9);
}

/// `cargo test -p walker_fracture --release -- --ignored --nocapture`
#[test]
#[ignore]
fn timing_of_a_burst() {
    let shape = circle(12.0, 8, 0.2);
    let contact = V::new(12.0, 0.0);
    let p = Params::default();
    for speed in [600.0, 900.0, 1100.0] {
        let t0 = std::time::Instant::now();
        let n = 2000;
        let mut pieces = 0;
        for s in 0..n {
            let b = plan(&shape, contact, speed, &p, &mut Rng::new(s)).unwrap();
            pieces += b.chunks.len() + b.crumbs.len();
        }
        let us = t0.elapsed().as_secs_f64() * 1e6 / n as f64;
        println!("{speed:5.0} px/s: {:.1} pieces, {us:.0} us per burst", pieces as f64 / n as f64);
    }
}
