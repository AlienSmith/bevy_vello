//! Debug helper: print the packed surface samples in a world-x window, so a QA
//! terrain-grid trace can be compared against what the packer actually emitted.
//!
//! `cargo run -p walker_terrain --example dump_profile -- 400 520`

use walker_terrain::{pack, FbmHeightMap, PackPolicy};

fn main() {
    let mut args = std::env::args().skip(1);
    let lo: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(-100.0);
    let hi: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(100.0);

    let source = FbmHeightMap::default();
    let blobs = match pack(&source, &PackPolicy::default()) {
        Ok(b) => b,
        Err(errs) => {
            for e in errs {
                eprintln!("pack error: {e}");
            }
            std::process::exit(1);
        }
    };
    println!("source: {}", blobs.source);
    println!("step {}, half_t {}", blobs.step, blobs.half_t);
    for (i, blob) in blobs.blobs.iter().enumerate() {
        let lo = blob.top.iter().map(|p| p[1]).fold(f32::INFINITY, f32::min);
        let hi = blob
            .top
            .iter()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max);
        println!(
            "blob {i}: x {:.0}..{:.0} top {:.1}..{:.1} bottom {:.1}",
            blob.x0,
            blob.x1,
            lo,
            hi,
            hi + blobs.half_t
        );
    }
    for (i, blob) in blobs.blobs.iter().enumerate() {
        let hits: Vec<&[f32; 2]> = blob
            .top
            .iter()
            .filter(|p| p[0] >= lo && p[0] <= hi)
            .collect();
        if hits.is_empty() {
            continue;
        }
        println!("blob {i}: x {:.0}..{:.0}", blob.x0, blob.x1);
        for p in hits {
            println!("  {:8.1}  {:8.3}", p[0], p[1]);
        }
    }
}
