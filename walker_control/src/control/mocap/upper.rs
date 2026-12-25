//! The **upper body** of the mocap clip: the torso lean and the authored hands.
//!
//! - **Torso**: `upper_angle` is the entry lean plus the clip's lean change.
//! - **Hands**: the clip's hand-from-shoulder keys, scaled by the rig arm length,
//!   are handed to the action's [`ActionHooks::hand_offset`] (in the character's
//!   own frame, px) and then mirrored for facing to become the pose's
//!   shoulder-relative hands. The actuator solves the arm IK (elbow bends toward
//!   the back of the body) exactly as it does for the legs; the arm controller
//!   stays disabled. The hands are commanded only while the clip plays; before
//!   and after, the pose leaves them `None` and the actuator holds its idle arm
//!   pose, so the controller provides just the target and the joints, IK and
//!   physics carry the arm between the idle pose and the clip.
//!
//! [`release_steer`] is the shared release-window helper: the hand-path rotation
//! weighted 0 -> 1 over `mocap_throw_in` before the clip's `release` event and
//! back to 0 over `mocap_throw_out` after it. The default hook applies it with
//! `mocap_throw_rot`; `PitchCtrl` owns the same rotation as its action hook.
//!
//! It reads the clip and the playhead and the measured lean at entry; it never looks at
//! the feet, so it can run without the lower body.

use glam::Vec2;
use walker_mocap::Anim2d;

use crate::actuate::{HandPose, TorsoPose};
use crate::control::math::smoothstep01;

use super::{ActionHooks, Ctx};

#[derive(Debug, Clone)]
pub(super) struct UpperPart {
    seeded: bool,
    /// The measured lean at entry.
    entry_lean: f32,
}

/// What the upper body asks for this tick.
pub(super) struct UpperOut {
    pub upper_angle: f32,
    pub left_hand: Option<HandPose>,
    pub right_hand: Option<HandPose>,
    pub torso: TorsoPose,
}

/// The hand-path rotation for limb `limb` around the clip's `release` event,
/// radians: `steer` weighted 0 -> 1 over `mocap_throw_in` before the release and
/// back to 0 over `mocap_throw_out` after it. Zero when the clip has no release
/// on that limb.
///
/// A positive angle rotates toward the floor (Vello y-down).
pub(super) fn release_steer(clip: &Anim2d, c: &Ctx, limb: usize, steer: f32) -> f32 {
    let Some(ev) = clip
        .events
        .iter()
        .find(|e| e.kind == walker_mocap::EventKind::Release && e.limb == Some(limb as u8))
    else {
        return 0.0;
    };
    let (tin, tout) = (
        c.cfg.mocap_throw_in.max(1e-3),
        c.cfg.mocap_throw_out.max(1e-3),
    );
    let w = if c.ph.t <= ev.t {
        smoothstep01(((c.ph.t - (ev.t - tin)) / tin).clamp(0.0, 1.0))
    } else {
        1.0 - smoothstep01(((c.ph.t - ev.t) / tout).clamp(0.0, 1.0))
    };
    steer * w
}

impl UpperPart {
    pub fn new() -> Self {
        Self {
            seeded: false,
            entry_lean: 0.0,
        }
    }

    pub fn step(&mut self, clip: &Anim2d, c: &Ctx, hooks: &mut dyn ActionHooks) -> UpperOut {
        if !self.seeded {
            self.seeded = true;
            self.entry_lean = c.fiction.lean;
        }
        let upper_angle = self.entry_lean * (1.0 - c.ph.w_in)
            + (c.f.lean - c.f0.lean) * c.cfg.mocap_lean_gain * c.fwd * (1.0 - c.ph.w_out);

        let hands_on = c.cfg.mocap_hands
            && (c.ph.playing() || (hooks.hands_through_out_blend() && c.ph.through_out()));
        let (left_hand, right_hand) = if hands_on {
            let mut hand = |i: usize| {
                // The clip key in px, the character's own frame (+x = facing).
                let authored = Vec2::new(c.s.hands[i][0], c.s.hands[i][1]);
                let off = hooks.hand_offset(clip, c, i, authored);
                HandPose {
                    offset: Vec2::new(off.x * c.fwd, off.y),
                }
            };
            (Some(hand(0)), Some(hand(1)))
        } else {
            (None, None)
        };
        UpperOut {
            upper_angle,
            left_hand,
            right_hand,
            torso: TorsoPose {
                lean: upper_angle,
                chest_bend: 0.0,
            },
        }
    }
}
