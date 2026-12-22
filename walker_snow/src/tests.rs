//! Invariants from `plans/snow-layer-design.md`.

use glam::Vec2;

use crate::grid::{Bounds, Cell};
use crate::*;

const SURFACE: f32 = 312.0;

fn flat() -> Snow {
    let bounds = Bounds::new(Vec2::new(-200.0, 200.0), Vec2::new(200.0, 400.0));
    let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| SURFACE);
    Snow::new(terrain)
}

fn base(x: f32) -> Vec2 {
    Vec2::new(x, SURFACE)
}

#[test]
fn column_depth_does_not_depend_on_the_cell_row_alignment() {
    // A half-cell terrain step puts the same two-cell snow run on different
    // grid rows in the two halves. The column depth (the run's area) must be
    // identical; a march from the exact surface is not (it reports 20 vs 17).
    let bounds = Bounds::new(Vec2::new(-20.0, 200.0), Vec2::new(20.0, 340.0));
    let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |x| if x < 0.0 { 312.0 } else { 317.0 });
    let mut snow = Snow::new(terrain);
    for (x, surface) in [(-5.0f32, 312.0f32), (5.0, 317.0)] {
        let (ix, iy) = snow.grid().cell_of(Vec2::new(x, surface));
        let rows = snow.grid().rows() as i32;
        let mut base = iy;
        while base < rows && !snow.terrain().is_solid_cell(ix, base) {
            base += 1;
        }
        snow.set_cell(ix, base - 1, Cell::new(1.0, 0.0));
        snow.set_cell(ix, base - 2, Cell::new(1.0, 0.0));
    }
    let left = snow.column_depth(Vec2::new(-5.0, 312.0));
    let right = snow.column_depth(Vec2::new(5.0, 317.0));
    assert!((left - 20.0).abs() < 1e-3, "left {left}");
    assert!((right - 20.0).abs() < 1e-3, "right {right}");
}

#[test]
fn deposit_conserves_visible_area() {
    let mut snow = flat();
    let before = snow.total_area();
    let dirty = snow
        .deposit(base(0.0), Vec2::NEG_Y, 452.0)
        .expect("deposit");
    let placed = snow.total_area() - before;
    assert!((placed - 452.0).abs() < 1.0, "placed {placed}");
    assert!(dirty.min.x < 0.0 && dirty.max.x > 0.0);
    // Every cell that received snow is inside the reported dirty box.
    for (ix, iy, c) in snow.grid().iter() {
        if c.total() > 0.0 {
            let p = snow.grid().center(ix, iy);
            assert!(
                dirty.contains(p),
                "cell {ix},{iy} at {p:?} outside {dirty:?}"
            );
        }
    }
}

#[test]
fn compaction_keeps_the_support_and_stops_when_fully_pressed() {
    let mut snow = flat();
    // One full soft cell directly above the solid.
    snow.set_cell(20, 10, Cell::new(1.0, 0.0));
    let contact = Vec2::new(5.0, SURFACE);
    let before = snow.march(contact, Vec2::NEG_Y);
    let mass_before = snow.mass();
    let support_before = snow.support_chunks();

    let dirty = snow
        .compact(contact, Vec2::NEG_Y, 20.0, 0.5)
        .expect("first contact compacts");
    assert!(dirty.contains(Vec2::new(5.0, 305.0)));

    let after = snow.march(contact, Vec2::NEG_Y);
    assert!(
        (after.compressed - before.compressed).abs() < 1e-3,
        "compressed {} -> {}",
        before.compressed,
        after.compressed
    );
    // 3.0/s * 0.5 s = 1.5, capped at the whole cell (residual 0): visible
    // drops by 0.9 * 10.
    assert!(
        (before.visible - after.visible - 9.0).abs() < 1e-2,
        "visible {} -> {}",
        before.visible,
        after.visible
    );
    assert!((snow.mass() - mass_before).abs() < 1e-2);

    // Cell-level invariant, and the support curve did not move at all.
    let cell = snow.get_cell(20, 10);
    assert!((cell.compressed() - 0.1).abs() < 1e-5, "{cell:?}");
    assert!((cell.soft - RESIDUAL_SOFT).abs() < 1e-5, "{cell:?}");
    assert!((cell.hard - 0.1).abs() < 1e-5, "{cell:?}");
    let support_after = snow.support_chunks();
    for (a, b) in support_before.iter().zip(support_after.iter()) {
        for (pa, pb) in a.points.iter().zip(b.points.iter()) {
            assert!((*pa - *pb).length() < 1e-4, "{pa:?} != {pb:?}");
        }
    }

    // At the residual the same contact is a no-op.
    assert!(snow.compact(contact, Vec2::NEG_Y, 20.0, 0.5).is_none());
}

#[test]
fn compaction_repacks_the_pressed_column_against_the_solid() {
    let mut snow = flat();
    // Two full soft cells above the solid: 20 px visible, 2 px compressed.
    for iy in 9..=10 {
        snow.set_cell(20, iy, Cell::new(1.0, 0.0));
    }
    let contact = Vec2::new(5.0, SURFACE);
    let before = snow.march(contact, Vec2::NEG_Y);
    assert!((before.visible - 20.0).abs() < 1e-3);
    assert!((before.compressed - 2.0).abs() < 1e-3);

    // dt = 1 s saturates the rate: all of each cell's soft converts.
    snow.compact(contact, Vec2::NEG_Y, 30.0, 1.0)
        .expect("the contact compacts");

    // 20 px of soft became 2 px of hard: the visible top drops by 0.9 * 20 to
    // the compressed support, so the foot's surface is exposed.
    let after = snow.march(contact, Vec2::NEG_Y);
    assert!(
        (after.visible - 2.0).abs() < 1e-2,
        "visible {}",
        after.visible
    );
    assert!((after.compressed - before.compressed).abs() < 1e-3);

    // The hard sits against the solid: the run is contiguous and the cell that
    // is now above the surface is empty (the old in-place conversion left both
    // cells partly filled).
    let bottom = snow.get_cell(20, 10);
    assert!((bottom.hard - 0.2).abs() < 1e-4, "{bottom:?}");
    assert!(bottom.soft.abs() < 1e-4, "{bottom:?}");
    assert!(snow.get_cell(20, 9).is_empty());
}

#[test]
fn the_soft_cap_preserves_the_compressed_depth() {
    let mut snow = flat();
    // Three full soft cells -> 30 px visible, 3 px compressed.
    for iy in 8..=10 {
        snow.set_cell(20, iy, Cell::new(1.0, 0.0));
    }
    let contact = Vec2::new(5.0, SURFACE);
    let before = snow.march(contact, Vec2::NEG_Y);
    let support_before = snow.support_chunks();
    assert!((before.visible - 30.0).abs() < 1e-3);
    assert!((before.compressed - 3.0).abs() < 1e-3);

    let dirty = snow.cap().expect("the cap settled snow");
    assert!(dirty.contains(Vec2::new(5.0, 295.0)));
    let after = snow.march(contact, Vec2::NEG_Y);
    assert!(
        (after.compressed - before.compressed).abs() < 1e-3,
        "compressed {} -> {}",
        before.compressed,
        after.compressed
    );
    // 16 px soft remain plus the 1.4 px of hard formed by settling.
    assert!(
        (after.visible - 17.4).abs() < 1e-3,
        "visible {}",
        after.visible
    );
    let soft: f32 = (8..=10).map(|iy| snow.get_cell(20, iy).soft * 10.0).sum();
    assert!((soft - SOFT_CAP_DEPTH).abs() < 1e-3, "soft {soft}");
    let support_after = snow.support_chunks();
    for (a, b) in support_before.iter().zip(support_after.iter()) {
        for (pa, pb) in a.points.iter().zip(b.points.iter()) {
            assert!((*pa - *pb).length() < 1e-4);
        }
    }
}

#[test]
fn the_soft_cap_repacks_the_column_contiguously() {
    let mut snow = flat();
    // Six full soft cells above the solid: 60 px soft -> 6 px compressed.
    for iy in 5..=10 {
        snow.set_cell(20, iy, Cell::new(1.0, 0.0));
    }
    let contact = Vec2::new(5.0, SURFACE);
    let before = snow.march(contact, Vec2::NEG_Y);
    snow.cap();
    let after = snow.march(contact, Vec2::NEG_Y);
    assert!((after.compressed - before.compressed).abs() < 1e-3);
    assert!(
        (after.visible - 20.4).abs() < 1e-3,
        "visible {}",
        after.visible
    );

    // From the solid upward: two full cells, then the 0.4 px soft top; no air
    // gap between them (the old in-place conversion left slivers everywhere).
    assert!((snow.get_cell(20, 10).total() - 1.0).abs() < 1e-4);
    assert!((snow.get_cell(20, 9).total() - 1.0).abs() < 1e-4);
    assert!((snow.get_cell(20, 8).total() - 0.04).abs() < 1e-4);
    for iy in 5..=7 {
        assert!(snow.get_cell(20, iy).is_empty(), "cell {iy} not empty");
    }
}

#[test]
fn dig_removes_the_brush_volume_or_all_that_exists() {
    let mut snow = flat();
    snow.deposit(base(0.0), Vec2::NEG_Y, 700.0);
    let before = snow.total_area();
    let dig = snow.dig(Vec2::new(0.0, 305.0), 20.0, 200.0);
    assert!(
        (dig.removed - 200.0).abs() < 1e-2,
        "removed {}",
        dig.removed
    );
    assert!((snow.total_area() - (before - dig.removed)).abs() < 1e-2);

    // An unbounded brush over the whole mound takes everything left in it.
    let left = snow.total_area();
    let all = snow.dig(Vec2::new(0.0, 305.0), 100.0, f32::INFINITY);
    assert!(
        (left - all.removed).abs() < 1e-2,
        "{} vs {left}",
        all.removed
    );
    assert!(snow.total_area() < 1e-3);
}

#[test]
fn collapse_releases_only_snow_with_no_path_to_the_ground() {
    let mut snow = flat();
    snow.set_cell(20, 10, Cell::new(1.0, 0.0)); // touches the solid
    snow.set_cell(20, 5, Cell::new(1.0, 0.0)); // floating
    let c = snow.collapse();
    assert!((c.removed - 100.0).abs() < 1e-3, "removed {}", c.removed);
    assert!(snow.get_cell(20, 10).total() > 0.99);
    assert!(snow.get_cell(20, 5).is_empty());
}

#[test]
fn the_visible_shape_is_closed_and_matches_the_snow_area() {
    // Rough landings leave many half-full cells rather than a row of whole ones,
    // which is the case the outline has to survive: every partial cell is its own
    // polygon and a missed one opens the shape.
    for rough in [0.0f32, 0.5] {
        let mut snow = flat();
        snow.deposit_rough(base(0.0), Vec2::NEG_Y, 900.0, rough, 3);
        let loops = snow.contours();
        let partials = snow.partial_cells();
        assert!(!loops.is_empty());
        let contour_area: f32 = loops.iter().map(|l| fit::closed_area(l).abs()).sum();
        let partial_area: f32 = partials.iter().map(|p| fit::closed_area(p).abs()).sum();
        let snow_area = snow.total_area();
        let visible = contour_area + partial_area;
        assert!(
            (visible - snow_area).abs() < snow_area * 0.2,
            "rough {rough}: bulk {contour_area} + partial {partial_area} vs snow {snow_area}"
        );

        let quads = snow.contour_quads();
        assert!(!quads.is_empty());
        for q in &quads {
            let start = q[0][0];
            let end = q[q.len() - 1][2];
            assert!((start - end).length() < 1e-4, "open quad loop");
        }
    }
}

#[test]
fn a_compacted_cell_is_kept_by_the_partial_cells() {
    let mut snow = flat();
    snow.set_cell(20, 10, Cell::new(1.0, 0.0));
    let contact = Vec2::new(5.0, SURFACE);
    snow.compact(contact, Vec2::NEG_Y, 20.0, 1.0)
        .expect("the contact compacts");

    // 0.1 hard with no soft: below the bulk iso, so the bulk contour is empty
    // and the polygon carries the whole cell.
    assert!(snow.contours().is_empty());
    let partials = snow.partial_cells();
    assert_eq!(partials.len(), 1);
    let area: f32 = partials.iter().map(|p| fit::closed_area(p).abs()).sum();
    assert!(
        (area - snow.total_area()).abs() < 1e-2,
        "partial {area} vs snow {}",
        snow.total_area()
    );
}

#[test]
fn a_rough_deposit_places_the_same_area_as_a_smooth_one() {
    for roughness in [0.0, 0.4, 1.0] {
        let mut snow = flat();
        snow.deposit_rough(base(0.0), Vec2::NEG_Y, 260.0, roughness, 11);
        assert!(
            (snow.total_area() - 260.0).abs() < 1e-2,
            "roughness {roughness} placed {}",
            snow.total_area()
        );
    }
}

#[test]
fn roughness_zero_is_the_plain_deposit() {
    let mut smooth = flat();
    let mut still = flat();
    let a = smooth.deposit(base(30.0), Vec2::NEG_Y, 300.0);
    let b = still.deposit_rough(base(30.0), Vec2::NEG_Y, 300.0, 0.0, 7);
    assert_eq!(a, b, "the same dirty box");
    for i in 0..smooth.grid.cols() {
        for j in 0..smooth.grid.rows() {
            assert_eq!(
                smooth.get_cell(i as i32, j as i32),
                still.get_cell(i as i32, j as i32),
                "cell ({i},{j})"
            );
        }
    }
}

#[test]
fn a_rough_deposit_leans_differently_per_landing() {
    // 750 px² is 7.5 cells, so which cells end up full and which are the odd one
    // out is decided by the fill alone — no cap, no compaction involved.
    let fill = |roughness: f32, salt: u32| {
        let mut s = flat();
        s.deposit_rough(base(0.0), Vec2::NEG_Y, 750.0, roughness, salt);
        (0..s.grid.cols())
            .flat_map(|i| (0..s.grid.rows()).map(move |j| (i as i32, j as i32)))
            .map(|(i, j)| ((i, j), s.get_cell(i, j).total()))
            .filter(|(_, total)| *total > 0.0)
            .collect::<Vec<_>>()
    };
    let smooth = fill(0.0, 0);
    assert_eq!(smooth.len(), 8, "seven full cells and one half");
    assert!(
        (smooth.iter().map(|(_, t)| t).sum::<f32>() - 7.5).abs() < 1e-3,
        "the placed fractions sum to {}",
        smooth.iter().map(|(_, t)| t).sum::<f32>()
    );
    assert!(
        (1..8).any(|salt| fill(0.8, salt) != smooth),
        "no salt changed the fill: {smooth:?}"
    );
    // Same total, different arrangement: the mound is irregular, not bigger.
    for salt in 1..8 {
        let mut s = flat();
        s.deposit_rough(base(0.0), Vec2::NEG_Y, 750.0, 0.8, salt);
        assert!(
            (s.total_area() - 750.0).abs() < 1e-2,
            "salt {salt} placed {}",
            s.total_area()
        );
    }
}

#[test]
fn the_same_salt_replays_the_same_mound() {
    let mut a = flat();
    let mut b = flat();
    a.deposit_rough(base(-40.0), Vec2::NEG_Y, 300.0, 0.7, 99);
    b.deposit_rough(base(-40.0), Vec2::NEG_Y, 300.0, 0.7, 99);
    assert_eq!(a.total_area(), b.total_area());
    for i in 0..a.grid.cols() {
        for j in 0..a.grid.rows() {
            assert_eq!(
                a.get_cell(i as i32, j as i32),
                b.get_cell(i as i32, j as i32),
                "cell ({i},{j}) must replay"
            );
        }
    }
}

#[test]
fn support_with_no_snow_is_exactly_the_base_surface() {
    let snow = flat();
    let chunks = snow.support_chunks();
    assert!(!chunks.is_empty());
    let mut sampled = 0;
    for c in &chunks {
        assert!(!c.usable());
        for p in &c.points {
            assert!((p.y - SURFACE).abs() < 1e-3, "{p:?}");
            sampled += 1;
        }
    }
    assert!(sampled > 100);
}

#[test]
fn a_deposit_lifts_the_support_by_the_compressed_amount() {
    let mut snow = flat();
    snow.deposit(base(0.0), Vec2::NEG_Y, 900.0);
    let chunks = snow.support_chunks();
    assert!(chunks.iter().any(|c| c.usable()));
    let lifted = chunks
        .iter()
        .flat_map(|c| c.points.iter())
        .filter(|p| p.y < SURFACE - 0.5)
        .count();
    assert!(lifted > 5, "support did not lift ({lifted} points)");
}

#[test]
fn the_soft_and_hard_fractions_cannot_exceed_a_cell() {
    let mut snow = flat();
    snow.set_cell(20, 10, Cell::new(0.9, 0.9));
    let c = snow.get_cell(20, 10);
    assert!(c.total() <= 1.0 + 1e-6, "{c:?}");
}

#[test]
#[ignore = "timing only; run with --release --ignored"]
fn timings_on_the_noise_map() {
    use std::time::Instant;
    use walker_terrain::{FbmHeightMap, HeightMapSource};

    let height = FbmHeightMap::default();
    let bounds = Bounds::new(Vec2::new(-1200.0, 100.0), Vec2::new(1200.0, 400.0));
    let surface = |x: f32| height.height(x);
    let terrain = Terrain::heightfield(bounds, DEFAULT_CELL, DEFAULT_OUTLINE_STEP, surface);
    let mut snow = Snow::new(terrain);

    let t = Instant::now();
    for i in 0..20 {
        let x = -1000.0 + i as f32 * 100.0;
        snow.deposit(Vec2::new(x, surface(x)), Vec2::NEG_Y, 452.0);
    }
    let deposit = t.elapsed();

    let t = Instant::now();
    snow.cap();
    let cap = t.elapsed();

    let t = Instant::now();
    let loops = snow.contours();
    let contour = t.elapsed();

    let t = Instant::now();
    let partials = snow.partial_cells();
    let partial = t.elapsed();

    let t = Instant::now();
    let chunks = snow.support_chunks();
    let support = t.elapsed();

    let t = Instant::now();
    for _ in 0..100 {
        snow.compact(Vec2::new(0.0, surface(0.0)), Vec2::NEG_Y, 20.0, 1.0 / 90.0);
    }
    let compact = t.elapsed();

    let t = Instant::now();
    let partials_after = snow.partial_cells();
    let partial_after = t.elapsed();

    println!(
        "deposit x20 {deposit:?}, cap {cap:?}, contour {contour:?}, \
         partial {partial:?}/{partial_after:?}, support {support:?}, compact x100 {compact:?} \
         ({} loops, {}/{} partial cells, {} support chunks)",
        loops.len(),
        partials.len(),
        partials_after.len(),
        chunks.len()
    );
    assert!(!loops.is_empty());
    assert!(!chunks.is_empty());
    assert!(!partials_after.is_empty());
}

/// Not a check, a picture: print the silhouette one landing leaves, for a few
/// salts and roughnesses, on a floor and against a wall. Run with
/// `cargo test -p walker_snow -- --ignored show_a_rough_mound --nocapture`.
#[test]
#[ignore = "printing only; run with --ignored --nocapture to look at the shape"]
fn show_a_rough_mound() {
    fn dump(snow: &Snow, tag: &str) {
        println!("{tag}");
        for iy in 0..snow.grid().rows() as i32 {
            let mut line = String::new();
            for ix in 0..snow.grid().cols() as i32 {
                let c = snow.grid().get(ix, iy);
                line.push(if snow.terrain().is_solid_cell(ix, iy) {
                    '#'
                } else if c.total() > 0.99 {
                    '@'
                } else if c.total() > AIR_EPS {
                    'o'
                } else {
                    '.'
                });
            }
            if line.contains(['@', 'o', '#']) {
                println!("  {line}");
            }
        }
    }
    for rough in [0.0f32, 0.25, 0.5] {
        for salt in 1..=4u32 {
            let mut snow = flat();
            snow.deposit_rough(base(0.0), Vec2::NEG_Y, 450.0, rough, salt);
            snow.cap();
            dump(&snow, &format!("floor rough {rough} salt {salt}"));
        }
    }
    // A wall face: solid columns on the right, snow hanging to their left.
    let bounds = Bounds::new(Vec2::new(-200.0, 100.0), Vec2::new(200.0, 400.0));
    let terrain =
        Terrain::heightfield(bounds, 10.0, 2.0, |x| if x > 40.0 { -1e3 } else { SURFACE });
    for rough in [0.0f32, 0.5] {
        for salt in 1..=3u32 {
            let mut snow = Snow::new(terrain.clone());
            snow.deposit_rough(Vec2::new(40.0, 200.0), Vec2::X, 450.0, rough, salt);
            snow.cap();
            dump(&snow, &format!("wall rough {rough} salt {salt}"));
        }
    }
}

/// Every cell of two fields the same.
fn same_field(a: &Snow, b: &Snow) -> bool {
    for ix in 0..a.grid().cols() as i32 {
        for iy in 0..a.grid().rows() as i32 {
            if a.get_cell(ix, iy) != b.get_cell(ix, iy) {
                return false;
            }
        }
    }
    true
}

#[test]
fn a_batch_leaves_the_same_field_as_the_same_calls() {
    // The batch is one place to do the work, not different rules for doing it: the
    // same landings, dig and press, capped once after the landings, must leave the
    // identical grid. This is what lets the QA scene's scattered call sites fold
    // into one without moving a single pixel.
    let ops = [
        GroundOp::Deposit {
            pos: base(-40.0),
            normal: Vec2::NEG_Y,
            area: 400.0,
            salt: 1,
        },
        GroundOp::Deposit {
            pos: base(-30.0),
            normal: Vec2::NEG_Y,
            area: 400.0,
            salt: 2,
        },
        GroundOp::Dig {
            center: base(-35.0),
            radius: 14.0,
            volume: 120.0,
        },
        GroundOp::Compact {
            contact: base(40.0),
            normal: Vec2::NEG_Y,
            width: 20.0,
            dt: 1.0,
        },
    ];
    let mut batched = flat();
    batched.apply_ops(&ops);

    let mut stepped = flat();
    for op in ops {
        match op {
            GroundOp::Deposit {
                pos,
                normal,
                area,
                salt,
            } => {
                stepped.deposit_rough(pos, normal, area, 0.0, salt);
            }
            GroundOp::Cover { lo_x, hi_x, area } => {
                stepped.cover(lo_x, hi_x, area);
            }
            GroundOp::Dig {
                center,
                radius,
                volume,
            } => {
                stepped.dig(center, radius, volume);
            }
            GroundOp::Compact {
                contact,
                normal,
                width,
                dt,
            } => {
                stepped.compact(contact, normal, width, dt);
            }
        }
    }
    stepped.cap();
    assert!(
        same_field(&batched, &stepped),
        "batching changed the field, not just when it was written"
    );
}

#[test]
fn only_a_landing_or_a_dig_moves_the_support() {
    // The rule the colliders hang on: converting soft to hard in place keeps the
    // compressed depth, so a press redraws the snow and rebuilds nothing under the
    // feet. A landing or a dig is the opposite.
    let mut snow = flat();
    let air_press = snow.apply_ops(&[GroundOp::Compact {
        contact: base(0.0),
        normal: Vec2::NEG_Y,
        width: 20.0,
        dt: 1.0,
    }]);
    assert!(
        air_press.is_clean() && !air_press.support_moved,
        "pressing bare ground is not a change"
    );

    let landed = snow.apply_ops(&[GroundOp::Deposit {
        pos: base(0.0),
        normal: Vec2::NEG_Y,
        area: 400.0,
        salt: 7,
    }]);
    assert!(landed.support_moved, "a landing raises the support");

    let pressed = snow.apply_ops(&[GroundOp::Compact {
        contact: base(0.0),
        normal: Vec2::NEG_Y,
        width: 20.0,
        dt: 1.0,
    }]);
    assert!(
        !pressed.support_moved,
        "a press must not ask for the feet's colliders to be rebuilt"
    );
    assert!(
        !pressed.is_clean(),
        "and must still redraw what it converted"
    );

    let dug = snow.apply_ops(&[GroundOp::Dig {
        center: base(0.0),
        radius: 14.0,
        volume: 200.0,
    }]);
    assert!(dug.support_moved, "a dig takes the support back down");
}

#[test]
fn the_batch_reports_the_cells_it_touched() {
    // Nothing reads the union yet; step 4 rebuilds one block at a time and this is
    // the box it rebuilds inside. Two landings at opposite ends of the map must not
    // report a box that could be a single landing's.
    let mut both = flat();
    let applied = both.apply_ops(&[
        GroundOp::Deposit {
            pos: base(-120.0),
            normal: Vec2::NEG_Y,
            area: 400.0,
            salt: 3,
        },
        GroundOp::Deposit {
            pos: base(120.0),
            normal: Vec2::NEG_Y,
            area: 400.0,
            salt: 4,
        },
    ]);
    assert_eq!(applied.outcomes.len(), 2);
    assert!(
        applied.outcomes.iter().all(|o| o.amount > 0.0),
        "both landings placed snow"
    );
    let span = applied.dirty.expect("two landings touched cells");
    assert!(
        span.min.x <= -120.0 && span.max.x >= 120.0,
        "the union must span both landings: {span:?}"
    );

    let mut one = flat();
    let alone = one
        .apply_ops(&[GroundOp::Deposit {
            pos: base(-120.0),
            normal: Vec2::NEG_Y,
            area: 400.0,
            salt: 3,
        }])
        .dirty
        .expect("a landing touched cells");
    assert!(
        alone.max.x < 120.0,
        "one landing must not report the whole map: {alone:?} vs {span:?}"
    );
}

#[test]
fn cover_conserves_area_and_is_uniform_on_flat_ground() {
    let mut snow = flat();
    let before = snow.total_area();
    // 20 columns whose centres (-95..=95) lie in [-100, 100): 100 px² each.
    let out = snow.cover(-100.0, 100.0, 2000.0);
    assert!((out.amount - 2000.0).abs() < 1e-3, "placed {}", out.amount);
    assert!((snow.total_area() - before - 2000.0).abs() < 1e-3);
    let dirty = out.dirty.expect("cover touched cells");
    assert!(dirty.min.x <= -100.0 && dirty.max.x >= 100.0);
    for ix in 0..snow.grid().cols() as i32 {
        let x = snow.grid().center(ix, 0).x;
        let depth = (0..snow.grid().rows() as i32)
            .map(|iy| snow.get_cell(ix, iy).total())
            .sum::<f32>()
            * snow.cell();
        if (-100.0..100.0).contains(&x) {
            assert!((depth - 10.0).abs() < 1e-3, "column {ix} depth {depth}");
        } else {
            assert!(depth.abs() < 1e-5, "column {ix} outside span got {depth}");
        }
    }
}

#[test]
fn cover_is_linear_in_area() {
    let mut one = flat();
    let mut two = flat();
    one.cover(-100.0, 100.0, 2000.0);
    two.cover(-100.0, 100.0, 500.0);
    two.cover(-100.0, 100.0, 1500.0);
    for ix in 0..one.grid().cols() as i32 {
        for iy in 0..one.grid().rows() as i32 {
            let a = one.get_cell(ix, iy);
            let b = two.get_cell(ix, iy);
            assert!(
                (a.soft - b.soft).abs() < 1e-4 && (a.hard - b.hard).abs() < 1e-4,
                "cell {ix},{iy}: {a:?} vs {b:?}"
            );
        }
    }
}

#[test]
fn cover_lands_on_the_topmost_surface_not_under_it() {
    let bounds = Bounds::new(Vec2::new(-100.0, 0.0), Vec2::new(100.0, 400.0));
    let mut terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 300.0);
    // A roof slab over the middle six columns (centres -25..=25), rows 10..=11.
    terrain.add_rect(
        Bounds::new(Vec2::new(-30.0, 100.0), Vec2::new(30.0, 120.0)),
        2.0,
    );
    let mut snow = Snow::new(terrain);
    // 20 columns, 100 px² each.
    let out = snow.cover(-100.0, 100.0, 2000.0);
    assert!((out.amount - 2000.0).abs() < 1e-3);
    for ix in 0..snow.grid().cols() as i32 {
        let x = snow.grid().center(ix, 0).x;
        let snow_rows: Vec<i32> = (0..snow.grid().rows() as i32)
            .filter(|&iy| snow.get_cell(ix, iy).total() > 0.0)
            .collect();
        assert!(!snow_rows.is_empty(), "column {ix} got no snow");
        if (-30.0..30.0).contains(&x) {
            // Only the cell directly above the roof (row 9) holds the share.
            assert_eq!(snow_rows, vec![9], "roof column {ix} got {snow_rows:?}");
        } else {
            // The floor row is 30, so the first air cell above it is 29.
            assert_eq!(snow_rows, vec![29], "floor column {ix} got {snow_rows:?}");
        }
    }
}

#[test]
fn cover_settles_and_moves_the_support_in_a_batch() {
    let bounds = Bounds::new(Vec2::new(-100.0, 0.0), Vec2::new(100.0, 400.0));
    let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |x| if x >= 0.0 { 285.0 } else { 300.0 });
    let mut snow = Snow::new(terrain);
    // 20 columns, 2500 px² each = 250 px visible = 25 px compressed once settled.
    let area = 20.0 * 2500.0;
    let applied = snow.apply_ops(&[GroundOp::Cover {
        lo_x: -100.0,
        hi_x: 100.0,
        area,
    }]);
    assert!(applied.support_moved, "a cover raises the support");
    assert_eq!(applied.outcomes.len(), 1);
    assert!(
        (applied.outcomes[0].amount - area).abs() < 1e-1,
        "placed {} of {area}",
        applied.outcomes[0].amount
    );
    // Both treads settle to the same compressed depth.
    for ix in 0..snow.grid().cols() as i32 {
        let compressed = (0..snow.grid().rows() as i32)
            .map(|iy| snow.get_cell(ix, iy).compressed())
            .sum::<f32>()
            * snow.cell();
        assert!(
            (compressed - 25.0).abs() < 0.5,
            "column {ix} compressed {compressed}"
        );
    }
}

#[test]
fn cover_reports_area_it_could_not_place() {
    let bounds = Bounds::new(Vec2::new(0.0, 0.0), Vec2::new(100.0, 400.0));
    let terrain = Terrain::heightfield(bounds, 10.0, 2.0, |_| 1000.0);
    let mut snow = Snow::new(terrain);
    let out = snow.cover(0.0, 100.0, 500.0);
    assert_eq!(out.amount, 0.0);
    assert!(out.dirty.is_none());
}
