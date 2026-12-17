//! Projected 2D motion to proportion-free [`Frame2d`]s.
//!
//! Choices (all lengths end up in the source actor's own limb lengths, so any
//! rig can rescale them):
//! - **Leg length** is the actor's straight hip-to-ankle length: the sum of the
//!   thigh and shin bone lengths from the skeleton (the longest chord a foot can
//!   ever be from the hip). This is exact and does not depend on the actor
//!   standing straight anywhere in the clip, unlike a median over "standing
//!   frames".
//! - **Feet** are `(ankle - pelvis) / leg_len`, x forward, y down.
//! - **Shoulder** is the midpoint of the two shoulder joints relative to the
//!   pelvis, in leg lengths.
//! - **Hands** are `(hand - own shoulder joint) / arm_len` (length-restored), each clamped to length
//!   `<= 1` so the rig's own arm can always reach.
//! - **Lean** is the angle of the pelvis-to-neck vector off vertical, `+` toward
//!   `+x`.
//! - Root travel is gone because everything is relative to the pelvis.

use crate::anim::Frame2d;
use crate::project::Projected;

fn clamp_len(v: [f32; 2], max: f32) -> [f32; 2] {
    let l = (v[0] * v[0] + v[1] * v[1]).sqrt();
    if l > max && l > 1e-9 {
        [v[0] * max / l, v[1] * max / l]
    } else {
        v
    }
}

pub fn retarget(p: &Projected) -> Vec<Frame2d> {
    p.frames
        .iter()
        .map(|f| {
            let lean = f.neck[0].atan2(-f.neck[1]);
            let feet = [
                clamp_len([f.ankle[0][0] / p.leg_len, f.ankle[0][1] / p.leg_len], 1.0),
                clamp_len([f.ankle[1][0] / p.leg_len, f.ankle[1][1] / p.leg_len], 1.0),
            ];
            let shoulder = [f.shoulder[0] / p.leg_len, f.shoulder[1] / p.leg_len];
            let mut hands = [[0.0; 2]; 2];
            for i in 0..2 {
                let d = [f.hand_rel[i][0] / p.arm_len, f.hand_rel[i][1] / p.arm_len];
                hands[i] = clamp_len(d, 1.0);
            }
            Frame2d {
                lean,
                feet,
                shoulder,
                hands,
                quality: f.quality.clamp(0.0, 1.0),
            }
        })
        .collect()
}
