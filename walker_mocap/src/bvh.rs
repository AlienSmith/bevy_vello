//! A small, defensive **BVH parser**.
//!
//! BVH files are untrusted input: every failure is an `Err(String)` (never a
//! panic) and every size is capped ([`MAX_JOINTS`], [`MAX_FRAMES`],
//! [`MAX_CHANNELS`], [`MAX_VALUES`], [`MAX_BYTES`]).
//!
//! Handles `ROOT` / `JOINT` / `End Site`, `OFFSET`, `CHANNELS` with any mix and
//! order of `X/Y/Zposition` and `X/Y/Zrotation`, and `MOTION` with `Frames:` and
//! `Frame Time:`. CRLF and trailing whitespace are fine (the tokenizer splits on
//! any whitespace). Joints are stored parent-before-child, so a single forward
//! pass is enough for forward kinematics.

/// One motion channel, in the order the file lists them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Channel {
    Xpos,
    Ypos,
    Zpos,
    Xrot,
    Yrot,
    Zrot,
}

impl Channel {
    fn parse(s: &str) -> Option<Channel> {
        Some(match s.to_ascii_lowercase().as_str() {
            "xposition" => Channel::Xpos,
            "yposition" => Channel::Ypos,
            "zposition" => Channel::Zpos,
            "xrotation" => Channel::Xrot,
            "yrotation" => Channel::Yrot,
            "zrotation" => Channel::Zrot,
            _ => return None,
        })
    }
}

#[derive(Debug, Clone)]
pub struct Joint {
    pub name: String,
    /// Index of the parent joint (`None` for the root).
    pub parent: Option<usize>,
    pub offset: [f32; 3],
    pub channels: Vec<Channel>,
    /// Index of this joint's first value inside a frame's flat value list.
    pub first_channel: usize,
}

#[derive(Debug, Clone)]
pub struct Bvh {
    pub joints: Vec<Joint>,
    /// Seconds per frame.
    pub frame_time: f32,
    /// Total channels per frame.
    pub n_channels: usize,
    /// `frames[f]` is the flat channel list for frame `f`.
    pub frames: Vec<Vec<f32>>,
}

pub const MAX_JOINTS: usize = 256;
pub const MAX_FRAMES: usize = 200_000;
pub const MAX_CHANNELS: usize = 2048;
pub const MAX_VALUES: usize = 60_000_000;
pub const MAX_BYTES: usize = 256 * 1024 * 1024;
const MAX_DEPTH: usize = 64;

pub fn parse(text: &str) -> Result<Bvh, String> {
    if text.len() > MAX_BYTES {
        return Err(format!("file too large ({} bytes)", text.len()));
    }
    let motion_at = text
        .find("MOTION")
        .ok_or_else(|| "no MOTION section".to_string())?;
    let (hier, motion) = text.split_at(motion_at);

    let (joints, n_channels) = parse_hierarchy(hier)?;
    let (frame_time, frames) = parse_motion(motion, n_channels)?;
    Ok(Bvh {
        joints,
        frame_time,
        n_channels,
        frames,
    })
}

fn parse_hierarchy(hier: &str) -> Result<(Vec<Joint>, usize), String> {
    let mut toks = hier.split_whitespace();
    match toks.next() {
        Some(t) if t.eq_ignore_ascii_case("HIERARCHY") => {}
        _ => return Err("file does not start with HIERARCHY".into()),
    }
    let mut joints: Vec<Joint> = Vec::new();
    // Stack of open scopes: `Some(joint)` or `None` for an End Site.
    let mut stack: Vec<Option<usize>> = Vec::new();
    let mut pending: Option<Option<usize>> = None; // scope waiting for its `{`
    let mut n_channels = 0usize;
    let mut closed_root = false;

    while let Some(t) = toks.next() {
        match t {
            "ROOT" | "JOINT" => {
                if closed_root {
                    return Err("more than one ROOT".into());
                }
                if joints.len() >= MAX_JOINTS {
                    return Err("too many joints".into());
                }
                let name = toks.next().ok_or("joint without a name")?.to_string();
                let parent = if t == "ROOT" {
                    if !joints.is_empty() {
                        return Err("ROOT after other joints".into());
                    }
                    None
                } else {
                    match stack.last() {
                        Some(Some(p)) => Some(*p),
                        _ => return Err("JOINT outside a joint scope".into()),
                    }
                };
                joints.push(Joint {
                    name,
                    parent,
                    offset: [0.0; 3],
                    channels: Vec::new(),
                    first_channel: 0,
                });
                pending = Some(Some(joints.len() - 1));
            }
            "End" => {
                match toks.next() {
                    Some(s) if s.eq_ignore_ascii_case("Site") => {}
                    _ => return Err("expected `End Site`".into()),
                }
                pending = Some(None);
            }
            "{" => {
                let scope = pending.take().ok_or("unexpected `{`")?;
                if stack.len() >= MAX_DEPTH {
                    return Err("hierarchy too deep".into());
                }
                stack.push(scope);
            }
            "}" => {
                if stack.pop().is_none() {
                    return Err("unbalanced `}`".into());
                }
                if stack.is_empty() {
                    closed_root = true;
                }
            }
            "OFFSET" => {
                let mut v = [0.0f32; 3];
                for x in v.iter_mut() {
                    *x = num(toks.next())?;
                }
                if let Some(Some(j)) = stack.last() {
                    joints[*j].offset = v;
                }
            }
            "CHANNELS" => {
                let n: usize = toks
                    .next()
                    .ok_or("CHANNELS without a count")?
                    .parse()
                    .map_err(|_| "bad CHANNELS count".to_string())?;
                if n > 16 {
                    return Err("too many channels on one joint".into());
                }
                let mut chans = Vec::with_capacity(n);
                for _ in 0..n {
                    let name = toks.next().ok_or("missing channel name")?;
                    chans.push(
                        Channel::parse(name).ok_or_else(|| format!("unknown channel `{name}`"))?,
                    );
                }
                let Some(Some(j)) = stack.last().copied() else {
                    return Err("CHANNELS outside a joint".into());
                };
                if n_channels + n > MAX_CHANNELS {
                    return Err("too many channels".into());
                }
                joints[j].first_channel = n_channels;
                joints[j].channels = chans;
                n_channels += n;
            }
            _ => {} // tolerate unknown tokens (comments etc.)
        }
    }
    if joints.is_empty() {
        return Err("no joints".into());
    }
    if !stack.is_empty() || !closed_root {
        return Err("unterminated hierarchy".into());
    }
    Ok((joints, n_channels))
}

fn num(t: Option<&str>) -> Result<f32, String> {
    let s = t.ok_or("missing number")?;
    let v: f32 = s.parse().map_err(|_| format!("bad number `{s}`"))?;
    if v.is_finite() {
        Ok(v)
    } else {
        Err(format!("non-finite number `{s}`"))
    }
}

fn parse_motion(motion: &str, n_channels: usize) -> Result<(f32, Vec<Vec<f32>>), String> {
    let mut toks = motion.split_whitespace();
    toks.next(); // MOTION
    let mut frames_n: Option<usize> = None;
    let mut frame_time: Option<f32> = None;
    // Header: `Frames: N` and `Frame Time: dt` (the colon may be glued or not).
    while frames_n.is_none() || frame_time.is_none() {
        let t = toks.next().ok_or("truncated MOTION header")?;
        let lower = t.to_ascii_lowercase();
        if lower == "frames:" || lower == "frames" {
            let mut v = toks.next().ok_or("missing Frames value")?;
            if v == ":" {
                v = toks.next().ok_or("missing Frames value")?;
            }
            frames_n = Some(v.parse().map_err(|_| "bad Frames value".to_string())?);
        } else if lower == "frame" {
            // `Frame Time:` then the value.
            let t2 = toks.next().ok_or("truncated Frame Time")?;
            if !t2.to_ascii_lowercase().starts_with("time") {
                return Err("expected `Frame Time:`".into());
            }
            let mut v = toks.next().ok_or("missing Frame Time value")?;
            if v == ":" {
                v = toks.next().ok_or("missing Frame Time value")?;
            }
            frame_time = Some(num(Some(v))?);
        } else {
            return Err(format!("unexpected token `{t}` in MOTION header"));
        }
    }
    let n = frames_n.unwrap();
    let dt = frame_time.unwrap();
    if n > MAX_FRAMES {
        return Err("too many frames".into());
    }
    if !(dt > 0.0 && dt < 1.0) {
        return Err(format!("implausible frame time {dt}"));
    }
    if n_channels == 0 {
        return Err("skeleton has no channels".into());
    }
    if n.checked_mul(n_channels).map_or(true, |v| v > MAX_VALUES) {
        return Err("motion too large".into());
    }

    let mut frames = Vec::with_capacity(n);
    let mut cur: Vec<f32> = Vec::with_capacity(n_channels);
    for t in toks {
        cur.push(num(Some(t))?);
        if cur.len() == n_channels {
            frames.push(std::mem::replace(&mut cur, Vec::with_capacity(n_channels)));
            if frames.len() > n {
                return Err("more motion data than Frames declares".into());
            }
        }
    }
    if !cur.is_empty() {
        return Err("motion data ends mid-frame".into());
    }
    if frames.len() != n {
        return Err(format!(
            "Frames says {n} but the file holds {}",
            frames.len()
        ));
    }
    Ok((dt, frames))
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) const TINY: &str = "HIERARCHY\r\nROOT Hips\r\n{\r\n\tOFFSET 0 0 0\r\n\tCHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation Xrotation \r\n\tJOINT Spine\r\n\t{\r\n\t\tOFFSET 0 10 0\r\n\t\tCHANNELS 3 Zrotation Yrotation Xrotation\r\n\t\tEnd Site\r\n\t\t{\r\n\t\t\tOFFSET 0 5 0\r\n\t\t}\r\n\t}\r\n}\r\nMOTION\r\nFrames: 2\r\nFrame Time: .0083333\r\n0 0 0 0 0 0 0 0 0 \r\n1 2 3 0 0 0 0 0 30 \r\n";

    #[test]
    fn parses_a_crlf_file() {
        let b = parse(TINY).unwrap();
        assert_eq!(b.joints.len(), 2);
        assert_eq!(b.joints[1].parent, Some(0));
        assert_eq!(b.joints[1].offset, [0.0, 10.0, 0.0]);
        assert_eq!(b.n_channels, 9);
        assert_eq!(b.joints[1].first_channel, 6);
        assert_eq!(b.frames.len(), 2);
        assert!((b.frame_time - 0.0083333).abs() < 1e-6);
        assert_eq!(b.frames[1][8], 30.0);
    }

    #[test]
    fn channel_order_is_kept() {
        let b = parse(TINY).unwrap();
        assert_eq!(
            b.joints[0].channels,
            vec![
                Channel::Xpos,
                Channel::Ypos,
                Channel::Zpos,
                Channel::Zrot,
                Channel::Yrot,
                Channel::Xrot
            ]
        );
    }

    #[test]
    fn rejects_garbage_without_panicking() {
        for bad in [
            "",
            "HIERARCHY",
            "not a bvh MOTION",
            "HIERARCHY ROOT A { OFFSET 0 0 0 CHANNELS 3 Xrotation Yrotation Zrotation } MOTION Frames: 1 Frame Time: 0.01 1 2",
            "HIERARCHY ROOT A { OFFSET 0 0 nan CHANNELS 0 } MOTION Frames: 0 Frame Time: 0.01",
            "HIERARCHY ROOT A { CHANNELS 1 Qrotation } MOTION Frames: 0 Frame Time: 0.01",
            "HIERARCHY ROOT A { CHANNELS 1 Xrotation } MOTION Frames: 999999999 Frame Time: 0.01",
            "HIERARCHY ROOT A { CHANNELS 1 Xrotation } MOTION Frames: 1 Frame Time: -1 5",
            "HIERARCHY } } }",
        ] {
            assert!(parse(bad).is_err(), "should reject: {bad:?}");
        }
    }

    #[test]
    fn rejects_a_frame_count_mismatch() {
        let s = TINY.replace("Frames: 2", "Frames: 3");
        assert!(parse(&s).is_err());
    }
}
