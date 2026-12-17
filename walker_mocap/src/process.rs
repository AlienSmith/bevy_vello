//! Clip processing: smooth, trim, resample, retime, exaggerate, mirror, clamp.
//!
//! Nothing here has to be physically accurate (the game drives the body with
//! targets), so these are plain visual-reference operations.

use crate::anim::{Anim2d, Frame2d};

/// How to turn dense source-rate frames into the final clip.
#[derive(Debug, Clone)]
pub struct ProcessOpts {
    /// Gaussian smoothing sigma in seconds at the source rate (`0` = off).
    pub smooth_sigma_s: f32,
    /// Keep source time `[start, end]` seconds (after the T-pose skip).
    pub start: Option<f32>,
    pub end: Option<f32>,
    /// Output samples per second.
    pub fps: f32,
    /// Playback speed multiplier (`>1` is faster).
    pub speed: f32,
    /// Scale every pose's deviation from the first frame (`1` = unchanged).
    pub exaggerate: f32,
    /// Swap the left and right limbs (a left-handed performance becomes right-handed).
    pub mirror: bool,
}

impl Default for ProcessOpts {
    fn default() -> Self {
        Self {
            smooth_sigma_s: 0.04,
            start: None,
            end: None,
            fps: 30.0,
            speed: 1.0,
            exaggerate: 1.0,
            mirror: false,
        }
    }
}

const N: usize = 13;

fn to_arr(f: &Frame2d) -> [f32; N] {
    [
        f.lean,
        f.feet[0][0],
        f.feet[0][1],
        f.feet[1][0],
        f.feet[1][1],
        f.shoulder[0],
        f.shoulder[1],
        f.hands[0][0],
        f.hands[0][1],
        f.hands[1][0],
        f.hands[1][1],
        f.quality,
        0.0,
    ]
}

fn from_arr(a: &[f32; N]) -> Frame2d {
    Frame2d {
        lean: a[0],
        feet: [[a[1], a[2]], [a[3], a[4]]],
        shoulder: [a[5], a[6]],
        hands: [[a[7], a[8]], [a[9], a[10]]],
        quality: a[11],
    }
}

/// Gaussian-smooth the clip (edges renormalised over the weights that exist).
pub fn smooth(frames: &[Frame2d], dt: f32, sigma_s: f32) -> Vec<Frame2d> {
    if sigma_s <= 0.0 || frames.len() < 3 || dt <= 0.0 {
        return frames.to_vec();
    }
    let sigma = sigma_s / dt;
    let r = (3.0 * sigma).ceil().max(1.0) as isize;
    let kern: Vec<f32> = (-r..=r)
        .map(|k| (-(k * k) as f32 / (2.0 * sigma * sigma)).exp())
        .collect();
    let arr: Vec<[f32; N]> = frames.iter().map(to_arr).collect();
    let n = arr.len() as isize;
    (0..n)
        .map(|i| {
            let mut acc = [0.0f32; N];
            let mut wsum = 0.0f32;
            for (ki, w) in kern.iter().enumerate() {
                let j = i + ki as isize - r;
                if j < 0 || j >= n {
                    continue;
                }
                wsum += w;
                for c in 0..N {
                    acc[c] += w * arr[j as usize][c];
                }
            }
            for c in acc.iter_mut() {
                *c /= wsum;
            }
            from_arr(&acc)
        })
        .collect()
}

/// Clamp each foot and hand to length `<= 1`.
pub fn clamp_reach(f: &mut Frame2d) {
    let clamp = |v: &mut [f32; 2]| {
        let l = (v[0] * v[0] + v[1] * v[1]).sqrt();
        if l > 1.0 {
            v[0] /= l;
            v[1] /= l;
        }
    };
    for i in 0..2 {
        clamp(&mut f.feet[i]);
        clamp(&mut f.hands[i]);
    }
}

/// Run the whole pipeline on dense source-rate frames.
pub fn process(frames: &[Frame2d], src_dt: f32, o: &ProcessOpts) -> Anim2d {
    let sm = smooth(frames, src_dt, o.smooth_sigma_s);
    let n = sm.len();
    let i0 = o
        .start
        .map_or(0, |s| ((s / src_dt).round().max(0.0) as usize).min(n.saturating_sub(1)));
    let i1 = o
        .end
        .map_or(n.saturating_sub(1), |e| ((e / src_dt).round().max(0.0) as usize).min(n.saturating_sub(1)))
        .max(i0);
    let src = Anim2d {
        name: String::new(),
        source: String::new(),
        fps: 1.0 / src_dt,
        frames: sm[i0..=i1].to_vec(),
        events: Vec::new(),
    };
    let speed = o.speed.max(1e-3);
    let fps = o.fps.max(1.0);
    let out_n = ((src.duration() / speed) * fps + 1e-3).floor() as usize + 1;
    let mut out: Vec<Frame2d> = (0..out_n)
        .filter_map(|i| src.sample(i as f32 / fps * speed))
        .collect();

    if (o.exaggerate - 1.0).abs() > 1e-6 && !out.is_empty() {
        let f0 = to_arr(&out[0]);
        for f in out.iter_mut() {
            let mut a = to_arr(f);
            for c in 0..11 {
                a[c] = f0[c] + (a[c] - f0[c]) * o.exaggerate;
            }
            *f = from_arr(&a);
        }
    }
    if o.mirror {
        for f in out.iter_mut() {
            f.feet.swap(0, 1);
            f.hands.swap(0, 1);
        }
    }
    for f in out.iter_mut() {
        clamp_reach(f);
    }
    let events = crate::events::detect(&out, fps);
    Anim2d {
        name: String::new(),
        source: String::new(),
        fps,
        frames: out,
        events,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ramp(n: usize) -> Vec<Frame2d> {
        (0..n)
            .map(|i| {
                let mut f = Frame2d::default();
                f.lean = i as f32 * 0.01;
                f.feet[0] = [0.0, 0.5];
                f.quality = 1.0;
                f
            })
            .collect()
    }

    #[test]
    fn trim_and_resample_set_the_length() {
        let a = process(
            &ramp(121),
            1.0 / 120.0,
            &ProcessOpts {
                smooth_sigma_s: 0.0,
                start: Some(0.25),
                end: Some(0.75),
                fps: 30.0,
                ..Default::default()
            },
        );
        assert_eq!(a.fps, 30.0);
        assert_eq!(a.frames.len(), 16); // 0.5 s at 30 fps, both ends
        assert!((a.frames[0].lean - 0.30).abs() < 1e-4);
    }

    #[test]
    fn speed_shortens_the_clip() {
        let o = |speed| ProcessOpts {
            smooth_sigma_s: 0.0,
            speed,
            ..Default::default()
        };
        let slow = process(&ramp(121), 1.0 / 120.0, &o(1.0));
        let fast = process(&ramp(121), 1.0 / 120.0, &o(2.0));
        assert!(fast.frames.len() < slow.frames.len());
    }

    #[test]
    fn exaggerate_scales_deviation_from_the_first_frame() {
        let a = process(
            &ramp(121),
            1.0 / 120.0,
            &ProcessOpts {
                smooth_sigma_s: 0.0,
                exaggerate: 2.0,
                ..Default::default()
            },
        );
        let last = a.frames.last().unwrap();
        assert!((last.lean - 2.0 * 1.2).abs() < 0.05, "{}", last.lean);
    }

    #[test]
    fn mirror_swaps_limbs() {
        let a = process(
            &ramp(10),
            1.0 / 120.0,
            &ProcessOpts {
                smooth_sigma_s: 0.0,
                mirror: true,
                ..Default::default()
            },
        );
        assert_eq!(a.frames[0].feet[1], [0.0, 0.5]);
        assert_eq!(a.frames[0].feet[0], [0.0, 0.0]);
    }

    #[test]
    fn reach_is_clamped() {
        let mut f = Frame2d::default();
        f.feet[0] = [3.0, 4.0];
        clamp_reach(&mut f);
        let l = (f.feet[0][0].powi(2) + f.feet[0][1].powi(2)).sqrt();
        assert!((l - 1.0).abs() < 1e-5);
    }

    #[test]
    fn smoothing_flattens_a_spike() {
        let mut v = ramp(41);
        v[20].lean = 5.0;
        let s = smooth(&v, 1.0 / 120.0, 0.04);
        assert!(s[20].lean < 2.0);
    }
}
