//! `mocap_convert <in.bvh> <out.json> [options]`: BVH to a rig-independent
//! [`walker_mocap::Anim2d`] JSON clip.
//!
//! Options:
//!   --start S --end E      keep source seconds [S, E] (after the T-pose frame)
//!   --fps N                output samples per second (default 30)
//!   --side left|right      which actor side is rig limb 0 (default left)
//!   --no-hand-filter       keep the raw hand direction near the view-plane normal
//!   --hand-r LO HI         in-plane fraction where the hand direction is untrusted/trusted (0.20 0.40)
//!   --hand-tuck-rate R     1/s an untrusted hand relaxes toward hanging (8)
//!   --hand-max-rate R      rad/s cap on re-acquiring a trusted direction (6)
//!   --facing frame|clip|hand|<degrees>
//!                          view heading: per-frame body facing (default), the
//!                          window's mean facing, the hand-travel plane, or fixed
//!   --smooth SIGMA_S       gaussian smoothing sigma in seconds (default 0.04)
//!   --speed K              playback speed multiplier (default 1)
//!   --mirror               swap left and right limbs
//!   --exaggerate K         scale poses' deviation from the first frame
//!   --name NAME            clip name (default: the input file stem)

use std::process::ExitCode;

use walker_mocap::{convert, ConvertOpts, Facing, ViewSide};

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("mocap_convert: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut pos = Vec::new();
    let mut o = ConvertOpts::default();
    let mut name: Option<String> = None;
    let mut i = 0;
    let val = |i: &mut usize| -> Result<String, String> {
        *i += 1;
        args.get(*i)
            .cloned()
            .ok_or_else(|| format!("{} needs a value", args[*i - 1]))
    };
    let f32v = |s: String| s.parse::<f32>().map_err(|_| format!("bad number `{s}`"));
    while i < args.len() {
        match args[i].as_str() {
            "--start" => o.process.start = Some(f32v(val(&mut i)?)?),
            "--end" => o.process.end = Some(f32v(val(&mut i)?)?),
            "--fps" => o.process.fps = f32v(val(&mut i)?)?,
            "--smooth" => o.process.smooth_sigma_s = f32v(val(&mut i)?)?,
            "--speed" => o.process.speed = f32v(val(&mut i)?)?,
            "--exaggerate" => o.process.exaggerate = f32v(val(&mut i)?)?,
            "--mirror" => o.process.mirror = true,
            "--name" => name = Some(val(&mut i)?),
            "--side" => {
                o.project.side = match val(&mut i)?.as_str() {
                    "left" => ViewSide::Left,
                    "right" => ViewSide::Right,
                    s => return Err(format!("--side must be left|right, got `{s}`")),
                }
            }
            "--facing" => {
                o.project.facing = match val(&mut i)?.as_str() {
                    "frame" => Facing::PerFrame,
                    "clip" => Facing::ClipMean,
                    "hand" => Facing::HandPlane,
                    s => Facing::Degrees(
                        s.parse::<f32>()
                            .map_err(|_| format!("--facing: frame|clip|hand|<degrees>, got `{s}`"))?,
                    ),
                }
            }
            "--no-hand-filter" => o.project.hand_filter.enabled = false,
            "--hand-r" => {
                o.project.hand_filter.r_lo = f32v(val(&mut i)?)?;
                o.project.hand_filter.r_hi = f32v(val(&mut i)?)?;
            }
            "--hand-max-rate" => o.project.hand_filter.max_rate = f32v(val(&mut i)?)?,
            "--hand-tuck-rate" => o.project.hand_filter.tuck_rate = f32v(val(&mut i)?)?,
            a if a.starts_with("--") => return Err(format!("unknown option `{a}`")),
            a => pos.push(a.to_string()),
        }
        i += 1;
    }
    if pos.len() != 2 {
        return Err("usage: mocap_convert <in.bvh> <out.json> [options]".into());
    }
    let text = std::fs::read_to_string(&pos[0]).map_err(|e| format!("{}: {e}", pos[0]))?;
    let stem = std::path::Path::new(&pos[0])
        .file_stem()
        .map_or("clip".to_string(), |s| s.to_string_lossy().into_owned());
    o.name = name.unwrap_or(stem);
    let mut anim = convert(&text, &o)?;
    anim.source = format!(
        "{} start={:?} end={:?} side={:?} facing={:?}",
        pos[0], o.process.start, o.process.end, o.project.side, o.project.facing
    );
    std::fs::write(&pos[1], anim.to_json()).map_err(|e| format!("{}: {e}", pos[1]))?;
    let q: Vec<f32> = anim.frames.iter().map(|f| f.quality).collect();
    let mean = q.iter().sum::<f32>() / q.len().max(1) as f32;
    let min = q.iter().cloned().fold(f32::INFINITY, f32::min);
    println!(
        "{}: {} frames @ {} fps, {:.2} s, quality mean {:.2} min {:.2}",
        o.name,
        anim.frames.len(),
        anim.fps,
        anim.duration(),
        mean,
        min
    );
    for e in &anim.events {
        println!("  event {:?} limb {:?} at {:.2} s (hand speed {:.1} arm lengths/s)", e.kind, e.limb, e.t, e.speed);
    }
    Ok(())
}
