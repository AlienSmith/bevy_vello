//! Visual prototype of the snow layer: FBM hills, ball deposits, a wall hit, a
//! footprint, and a dig.
//!
//! Run from the repository root:
//!
//! ```text
//! cargo run --release -p walker_snow --example preview
//! ```
//!
//! Writes `tmp/snow/preview-<step>-<label>.svg` and a `preview.svg` copy of the
//! final frame. The SVGs draw, in order: the cell state (soft blue, hard grey),
//! the visible contour (even-odd filled), the terrain and wall over the snow
//! (hiding the seam), and the support curve in red.

use std::fmt::Write as _;
use std::fs;

use glam::Vec2;
use walker_snow::{Bounds, Snow, Terrain, DEFAULT_CELL, DEFAULT_OUTLINE_STEP};
use walker_terrain::{FbmHeightMap, HeightMapSource};

/// A 12 px-radius ball: π r².
const BALL_AREA: f32 = std::f32::consts::PI * 12.0 * 12.0;

/// How irregularly each landing fills its cells (`Snow::deposit_rough`). Set it to
/// `0.0` to see the old row of identical domes.
const ROUGHNESS: f32 = 0.5;

fn main() {
    let height = FbmHeightMap::default();
    let bounds = Bounds::new(Vec2::new(-1200.0, 80.0), Vec2::new(1200.0, 380.0));
    let mut terrain = Terrain::heightfield(bounds, DEFAULT_CELL, DEFAULT_OUTLINE_STEP, |x| {
        height.height(x)
    });
    let wall = Bounds::new(Vec2::new(760.0, 150.0), Vec2::new(800.0, 380.0));
    terrain.add_rect(wall, DEFAULT_OUTLINE_STEP);
    let mut snow = Snow::new(terrain);

    fs::create_dir_all("tmp/snow").expect("create tmp/snow");
    let mut frame = 0;
    snapshot(&snow, &height, wall, &mut frame, "start");

    // A row of thrown balls on the floor, plus one that hits the wall.
    let floor_xs = [
        -900.0, -750.0, -600.0, -450.0, -300.0, -150.0, 0.0, 150.0, 300.0, 450.0, 600.0,
    ];
    // `ROUGHNESS` tilts each landing's fill (0 gives the old row of identical
    // domes). The salt differs per ball so the row reads as twelve separate throws.
    for (i, x) in floor_xs.iter().enumerate() {
        snow.deposit_rough(
            Vec2::new(*x, height.height(*x)),
            surface_normal(&height, *x),
            BALL_AREA,
            ROUGHNESS,
            1000 + i as u32,
        );
    }
    snow.deposit_rough(
        Vec2::new(wall.min.x, 220.0),
        Vec2::new(-1.0, 0.0),
        BALL_AREA,
        ROUGHNESS,
        77,
    );
    snow.cap();
    snapshot(&snow, &height, wall, &mut frame, "deposits");

    // A foot presses at x = 0 for ~0.5 s.
    if let Some(contact) = nearest_support(&snow, 0.0) {
        for _ in 0..45 {
            snow.compact(contact, Vec2::NEG_Y, 24.0, 1.0 / 90.0);
        }
    }
    snapshot(&snow, &height, wall, &mut frame, "footprint");

    // Dig a hole in the mound at x = -450 and release anything it cuts loose.
    if let Some(contact) = nearest_support(&snow, -450.0) {
        let radius = 28.0;
        let dig = snow.dig(contact, radius, std::f32::consts::PI * radius * radius);
        let collapse = snow.collapse();
        println!(
            "dig: removed {:.0} px²; collapse released {:.0} px²",
            dig.removed, collapse.removed
        );
    }
    snapshot(&snow, &height, wall, &mut frame, "dig");

    let _ = fs::copy("tmp/snow/preview-3-dig.svg", "tmp/snow/preview.svg");

    let chunks = snow.support_chunks();
    println!(
        "final: visible {:.0} px², mass {:.0} px², {} contour loops + {} partial cells, \
         {} support chunks ({} usable)",
        snow.total_area(),
        snow.mass(),
        snow.contours().len(),
        snow.partial_cells().len(),
        chunks.len(),
        chunks.iter().filter(|c| c.usable()).count()
    );
}

fn surface_normal(height: &FbmHeightMap, x: f32) -> Vec2 {
    let e = 1.0;
    let d = (height.height(x + e) - height.height(x - e)) / (2.0 * e);
    Vec2::new(d, -1.0).normalize()
}

fn nearest_support(snow: &Snow, x: f32) -> Option<Vec2> {
    snow.support_chunks()
        .iter()
        .flat_map(|c| c.points.iter().copied())
        .min_by(|a, b| (a.x - x).abs().total_cmp(&(b.x - x).abs()))
}

fn snapshot(snow: &Snow, height: &FbmHeightMap, wall: Bounds, frame: &mut usize, label: &str) {
    let path = format!("tmp/snow/preview-{}-{label}.svg", *frame);
    *frame += 1;
    let svg = render(snow, height, wall, label);
    fs::write(&path, svg).expect("write svg");
    println!("wrote {path}: {:.0} px² snow", snow.total_area());
}

fn render(snow: &Snow, height: &FbmHeightMap, wall: Bounds, label: &str) -> String {
    let b = snow.bounds();
    let (w, h) = (b.width(), b.height());
    let mut s = String::new();
    writeln!(
        s,
        r##"<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0}" height="{h:.0}" viewBox="{:.1} {:.1} {w:.1} {h:.1}">"##,
        b.min.x, b.min.y
    )
    .unwrap();
    writeln!(
        s,
        r##"<rect x="{:.1}" y="{:.1}" width="{w:.1}" height="{h:.1}" fill="#0f141d"/>"##,
        b.min.x, b.min.y
    )
    .unwrap();

    // The cell state, before the shape covers it.
    let g = snow.grid();
    for (ix, iy, c) in g.iter() {
        if c.total() <= 0.0 {
            continue;
        }
        let p = g.center(ix, iy) - Vec2::splat(g.cell() * 0.5);
        let hard_fraction = c.hard / c.total().max(1e-6);
        let colour = if hard_fraction > 0.5 {
            "#7fa6cf"
        } else {
            "#d6e9ff"
        };
        writeln!(
            s,
            r##"<rect x="{:.1}" y="{:.1}" width="{:.1}" height="{:.1}" fill="{colour}" fill-opacity="0.15"/>"##,
            p.x,
            p.y,
            g.cell(),
            g.cell()
        )
        .unwrap();
    }

    // Visible shape: the smooth bulk contour plus the area-exact sub-half cell
    // polygons. One group opacity so overlaps do not darken.
    let loops = snow.contour_quads();
    let partials = snow.partial_cells();
    let mut bulk = String::new();
    for lp in &loops {
        if lp.is_empty() {
            continue;
        }
        write!(bulk, "M {:.2} {:.2} ", lp[0][0].x, lp[0][0].y).unwrap();
        for q in lp {
            write!(
                bulk,
                "Q {:.2} {:.2} {:.2} {:.2} ",
                q[1].x, q[1].y, q[2].x, q[2].y
            )
            .unwrap();
        }
        bulk.push_str("Z ");
    }
    let mut part = String::new();
    for poly in &partials {
        if poly.len() < 3 {
            continue;
        }
        write!(part, "M {:.2} {:.2} ", poly[0].x, poly[0].y).unwrap();
        for p in &poly[1..] {
            write!(part, "L {:.2} {:.2} ", p.x, p.y).unwrap();
        }
        part.push_str("Z ");
    }
    if !bulk.is_empty() || !part.is_empty() {
        writeln!(
            s,
            r##"<g opacity="0.72" fill="#f4f9ff" fill-rule="evenodd"><path d="{bulk}"/><path d="{part}"/></g>"##
        )
        .unwrap();
        if !bulk.is_empty() {
            writeln!(
                s,
                r##"<path d="{bulk}" fill="none" stroke="#a9d4ff" stroke-width="0.8"/>"##
            )
            .unwrap();
        }
    }

    // Terrain and wall over the snow: the layer extends a little into the solid
    // ground and is clipped by it, so the junction has no seam.
    let mut ground = String::new();
    let step = 4.0;
    let mut x = b.min.x;
    while x <= b.max.x {
        write!(ground, "{:.1},{:.1} ", x, height.height(x)).unwrap();
        x += step;
    }
    writeln!(
        s,
        r##"<polygon points="{ground}{:.1},{:.1} {:.1},{:.1}" fill="#394354"/>"##,
        b.max.x, b.max.y, b.min.x, b.max.y
    )
    .unwrap();
    writeln!(
        s,
        r##"<rect x="{:.1}" y="{:.1}" width="{:.1}" height="{:.1}" fill="#394354"/>"##,
        wall.min.x,
        wall.min.y,
        wall.width(),
        wall.height()
    )
    .unwrap();

    // Support curve: only the chunks that actually stand off the ground.
    let mut d = String::new();
    for c in snow.support_chunks().iter().filter(|c| c.max_depth >= 0.5) {
        if c.quads.is_empty() {
            continue;
        }
        write!(d, "M {:.2} {:.2} ", c.quads[0][0].x, c.quads[0][0].y).unwrap();
        for q in &c.quads {
            write!(
                d,
                "Q {:.2} {:.2} {:.2} {:.2} ",
                q[1].x, q[1].y, q[2].x, q[2].y
            )
            .unwrap();
        }
    }
    if !d.is_empty() {
        writeln!(
            s,
            r##"<path d="{d}" fill="none" stroke="#ff6b6b" stroke-width="1.6" stroke-opacity="0.9"/>"##
        )
        .unwrap();
    }

    writeln!(
        s,
        r##"<text x="{:.1}" y="{:.1}" fill="#9fb3c8" font-family="monospace" font-size="14">{label} — visible {:.0} px², {} loops, {} partial cells</text>"##,
        b.min.x + 16.0,
        b.min.y + 22.0,
        snow.total_area(),
        loops.len(),
        partials.len()
    )
    .unwrap();
    writeln!(
        s,
        r##"<text x="{:.1}" y="{:.1}" fill="#9fb3c8" font-family="monospace" font-size="12">soft cells · hard cells · visible contour · red = support</text>"##,
        b.min.x + 16.0,
        b.max.y - 14.0
    )
    .unwrap();
    writeln!(s, "</svg>").unwrap();
    s
}
