//! Flatten 3D joint motion to the 2D **side view** (x forward, y DOWN).
//!
//! Orthographic only: no perspective, so no length warping from the camera. The
//! only length change is *foreshortening* (a vector pointing partly out of the
//! view plane). Each projected vector keeps its in-plane DIRECTION and gets its
//! true 3D length back, blended: when the vector is mostly in-plane (`r >= 0.8`)
//! the full 3D length is restored; when it is mostly out of plane (`r <= 0.3`)
//! the 2D direction is a guess, so the projected (short) length is kept; between,
//! it blends. So a squat's hip-to-foot chord and a bent torso keep their length,
//! but a foot swung sideways does not become a long forward foot.
//! [`Pf::quality`] reports how in-plane the limbs were.
//!
//! # The view plane
//! BVH here is Y-up with the actor facing `+Z` and their left on `+X`
//! (`forward = left × up`). The plane is spanned by a horizontal heading `f` and
//! up. [`Facing`] chooses `f`:
//! - `PerFrame`: the actor's own facing each frame (hips + shoulders), unwrapped
//!   and lightly smoothed. Good for pick-ups, where the body faces the work.
//! - `ClipMean`: one heading, the mean facing over the window. Good when the
//!   actor turns only a little.
//! - `HandPlane`: one heading, the principal axis of the faster hand's horizontal
//!   travel over the window, signed toward the mean facing. Good for throws,
//!   where the arm swings in a vertical plane that is *not* the chest's plane.
//! - `Degrees(a)`: a fixed heading `a` (`atan2(f.x, f.z)` in degrees).

use crate::skeleton::Motion3d;

/// Which actor side the rig's limb index `0` takes (the camera-near side).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ViewSide {
    Left,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Facing {
    PerFrame,
    ClipMean,
    HandPlane,
    Degrees(f32),
}

/// Joint indices the converter needs. Index `0` is the actor's LEFT, `1` RIGHT.
#[derive(Debug, Clone, Copy)]
pub struct JointMap {
    pub up_leg: [usize; 2],
    pub knee: [usize; 2],
    pub ankle: [usize; 2],
    pub neck: usize,
    pub arm: [usize; 2],
    pub forearm: [usize; 2],
    pub hand: [usize; 2],
}

impl JointMap {
    pub fn resolve(names: &[String]) -> Result<Self, String> {
        let find = |cands: &[&str]| -> Result<usize, String> {
            for c in cands {
                if let Some(i) = names.iter().position(|n| n.eq_ignore_ascii_case(c)) {
                    return Ok(i);
                }
            }
            Err(format!("skeleton has no joint named {}", cands.join(" / ")))
        };
        Ok(JointMap {
            up_leg: [find(&["LeftUpLeg"])?, find(&["RightUpLeg"])?],
            knee: [find(&["LeftLeg"])?, find(&["RightLeg"])?],
            ankle: [find(&["LeftFoot"])?, find(&["RightFoot"])?],
            neck: find(&["Neck", "Neck1"])?,
            arm: [find(&["LeftArm"])?, find(&["RightArm"])?],
            forearm: [find(&["LeftForeArm"])?, find(&["RightForeArm"])?],
            hand: [find(&["LeftHand"])?, find(&["RightHand"])?],
        })
    }
}

/// One projected frame. Everything is relative to the pelvis centre, in BVH
/// units, x forward, y DOWN. Limb arrays are indexed by RIG index (`0` = the
/// near side chosen by [`ViewSide`]).
#[derive(Debug, Clone, Copy)]
pub struct Pf {
    pub ankle: [[f32; 2]; 2],
    pub neck: [f32; 2],
    /// The midpoint of the two shoulder joints (length restored as ONE vector, so
    /// the lateral half-width of the shoulders does not inflate the height).
    pub shoulder: [f32; 2],
    /// Each hand relative to its OWN shoulder joint (length restored).
    pub hand_rel: [[f32; 2]; 2],
    pub quality: f32,
}

#[derive(Debug, Clone)]
pub struct Projected {
    pub dt: f32,
    /// Straight hip-to-ankle length (thigh + shin), BVH units.
    pub leg_len: f32,
    /// Straight shoulder-to-hand length (upper arm + forearm), BVH units.
    pub arm_len: f32,
    pub frames: Vec<Pf>,
}

#[derive(Debug, Clone, Copy)]
pub struct ProjectOpts {
    pub side: ViewSide,
    pub facing: Facing,
    /// Frame range (in motion frames, after the T-pose skip) used to derive a
    /// fixed heading. `None` = the whole clip.
    pub window: Option<(usize, usize)>,
}

type V3 = [f32; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn len(a: V3) -> f32 {
    (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt()
}
fn mid(a: V3, b: V3) -> V3 {
    [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5]
}

/// Heading angle (`atan2(f.x, f.z)`) of the actor's facing this frame.
fn facing_angle(p: &[V3], m: &JointMap) -> f32 {
    // Left axis from the hips and the shoulders, horizontal.
    let lh = sub(p[m.up_leg[0]], p[m.up_leg[1]]);
    let ls = sub(p[m.arm[0]], p[m.arm[1]]);
    let l = [lh[0] + ls[0], 0.0, lh[2] + ls[2]];
    // forward = left × up = (-Lz, 0, Lx)
    let f = [-l[2], 0.0, l[0]];
    f[0].atan2(f[2])
}

fn unwrap(angles: &mut [f32]) {
    for i in 1..angles.len() {
        let mut d = angles[i] - angles[i - 1];
        while d > std::f32::consts::PI {
            angles[i] -= 2.0 * std::f32::consts::PI;
            d = angles[i] - angles[i - 1];
        }
        while d < -std::f32::consts::PI {
            angles[i] += 2.0 * std::f32::consts::PI;
            d = angles[i] - angles[i - 1];
        }
    }
}

fn box_smooth(a: &mut [f32], radius: usize) {
    if radius == 0 || a.len() < 3 {
        return;
    }
    let src = a.to_vec();
    for i in 0..a.len() {
        let lo = i.saturating_sub(radius);
        let hi = (i + radius).min(a.len() - 1);
        let s: f32 = src[lo..=hi].iter().sum();
        a[i] = s / (hi - lo + 1) as f32;
    }
}

pub fn project(motion: &Motion3d, opts: &ProjectOpts) -> Result<Projected, String> {
    let m = JointMap::resolve(&motion.names)?;
    let n = motion.frames.len();
    if n == 0 {
        return Err("motion has no frames".into());
    }
    let (w0, w1) = match opts.window {
        Some((a, b)) => (a.min(n - 1), b.min(n - 1).max(a.min(n - 1))),
        None => (0, n - 1),
    };

    // Bone lengths from the first frame (constant by construction).
    let f0 = &motion.frames[0];
    let leg = |i: usize| len(sub(f0[m.knee[i]], f0[m.up_leg[i]])) + len(sub(f0[m.ankle[i]], f0[m.knee[i]]));
    let arm = |i: usize| len(sub(f0[m.forearm[i]], f0[m.arm[i]])) + len(sub(f0[m.hand[i]], f0[m.forearm[i]]));
    let leg_len = 0.5 * (leg(0) + leg(1));
    let arm_len = 0.5 * (arm(0) + arm(1));
    if leg_len < 1e-4 || arm_len < 1e-4 {
        return Err("degenerate limb lengths".into());
    }

    // Per-frame facing angle, unwrapped.
    let mut face: Vec<f32> = motion.frames.iter().map(|p| facing_angle(p, &m)).collect();
    unwrap(&mut face);

    let window_mean_heading = || -> f32 {
        let (mut s, mut c) = (0.0f32, 0.0f32);
        for a in &face[w0..=w1] {
            s += a.sin();
            c += a.cos();
        }
        s.atan2(c)
    };

    // Heading per frame.
    let headings: Vec<f32> = match opts.facing {
        Facing::PerFrame => {
            let mut h = face.clone();
            box_smooth(&mut h, 4);
            h
        }
        Facing::ClipMean => vec![window_mean_heading(); n],
        Facing::Degrees(d) => vec![d.to_radians(); n],
        Facing::HandPlane => {
            // Principal axis of the more mobile hand's horizontal travel.
            let mut best = (0.0f32, window_mean_heading());
            for side in 0..2 {
                let pts: Vec<[f32; 2]> = (w0..=w1)
                    .map(|f| {
                        let hnd = motion.frames[f][m.hand[side]];
                        let hip = mid(motion.frames[f][m.up_leg[0]], motion.frames[f][m.up_leg[1]]);
                        [hnd[0] - hip[0], hnd[2] - hip[2]]
                    })
                    .collect();
                let k = pts.len() as f32;
                let (mx, mz) = (
                    pts.iter().map(|p| p[0]).sum::<f32>() / k,
                    pts.iter().map(|p| p[1]).sum::<f32>() / k,
                );
                let (mut sxx, mut szz, mut sxz) = (0.0f32, 0.0f32, 0.0f32);
                for p in &pts {
                    let (dx, dz) = (p[0] - mx, p[1] - mz);
                    sxx += dx * dx;
                    szz += dz * dz;
                    sxz += dx * dz;
                }
                let spread = sxx + szz;
                // Principal axis angle of the 2x2 covariance (x, z).
                let theta = 0.5 * (2.0 * sxz).atan2(sxx - szz);
                if spread > best.0 {
                    // axis direction (x, z) = (cos theta, sin theta); heading = atan2(x, z)
                    best = (spread, (theta.cos()).atan2(theta.sin()));
                }
            }
            // Sign the axis toward the mean facing.
            let mean = window_mean_heading();
            let mut h = best.1;
            if (h - mean).cos() < 0.0 {
                h += std::f32::consts::PI;
            }
            vec![h; n]
        }
    };

    let near = match opts.side {
        ViewSide::Left => [0usize, 1],
        ViewSide::Right => [1usize, 0],
    };

    let mut frames = Vec::with_capacity(n);
    for (fi, p) in motion.frames.iter().enumerate() {
        let h = headings[fi];
        // Horizontal heading f = (sin h, 0, cos h); lateral n = (cos h, 0, -sin h).
        let f = [h.sin(), 0.0, h.cos()];
        let lat = [h.cos(), 0.0, -h.sin()];
        let hip3 = mid(p[m.up_leg[0]], p[m.up_leg[1]]);
        // In-plane direction of `d` with its true length restored (see module docs).
        let restore = |d: V3, default_dir: [f32; 2]| -> [f32; 2] {
            let v2 = [d[0] * f[0] + d[2] * f[2], -d[1]];
            let l3 = len(d);
            let l2 = (v2[0] * v2[0] + v2[1] * v2[1]).sqrt();
            let dir = if l2 > 1e-5 { [v2[0] / l2, v2[1] / l2] } else { default_dir };
            let r = if l3 > 1e-6 { l2 / l3 } else { 1.0 };
            let w = ((r - 0.3) / 0.5).clamp(0.0, 1.0);
            let l = l2 + (l3 - l2) * w;
            [dir[0] * l, dir[1] * l]
        };
        let oop = |a: V3, b: V3| -> f32 {
            let d = sub(b, a);
            let l = len(d);
            if l < 1e-6 {
                0.0
            } else {
                ((d[0] * lat[0] + d[2] * lat[2]).abs() / l).min(1.0)
            }
        };
        let mut oops = Vec::with_capacity(9);
        for i in 0..2 {
            oops.push(oop(p[m.up_leg[i]], p[m.knee[i]]));
            oops.push(oop(p[m.knee[i]], p[m.ankle[i]]));
            oops.push(oop(p[m.arm[i]], p[m.forearm[i]]));
            oops.push(oop(p[m.forearm[i]], p[m.hand[i]]));
        }
        oops.push(oop(hip3, p[m.neck]));
        let quality = 1.0 - oops.iter().sum::<f32>() / oops.len() as f32;

        let mut pf = Pf {
            ankle: [[0.0; 2]; 2],
            neck: restore(sub(p[m.neck], hip3), [0.0, -1.0]),
            shoulder: restore(sub(mid(p[m.arm[0]], p[m.arm[1]]), hip3), [0.0, -1.0]),
            hand_rel: [[0.0; 2]; 2],
            quality,
        };
        for (rig, &actor) in near.iter().enumerate() {
            pf.ankle[rig] = restore(sub(p[m.ankle[actor]], hip3), [0.0, 1.0]);
            pf.hand_rel[rig] = restore(sub(p[m.hand[actor]], p[m.arm[actor]]), [0.0, 1.0]);
        }
        frames.push(pf);
    }

    Ok(Projected {
        dt: motion.dt,
        leg_len,
        arm_len,
        frames,
    })
}
