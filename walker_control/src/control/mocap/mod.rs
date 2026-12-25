//! The **mocap clip** controller: plays a [`walker_mocap::Anim2d`] through the
//! pose seam.
//!
//! The clip is a visual reference (the body is driven by targets with the upright
//! constraint doing the balancing, so it does not have to be physically
//! accurate). The controller is three parts, so the upper and lower body can be
//! used apart:
//!
//! - [`timeline`]: the shared playback clock, the blend weights and the events.
//! - [`lower`]: the hip, the feet and the hip hold.
//! - [`upper`]: the torso lean, the hands and the shared release steer helper.
//!
//! `step` advances the timeline, builds the [`Ctx`] the parts read, and assembles the
//! parts' outputs into one [`Pose`]. The controller reports [`MocapCtrl::done`] once
//! the clip and the end hold have played out; the control stage hands back to standing.
//!
//! # Shared clip, action hooks
//! The clip playback is shared by every action: [`MocapCtrl`] is the plain
//! `Clip` action (what the scripted QA scenes play), and [`pick`]/[`pitch`] are
//! thin action controllers over the same [`MocapCtrl::step_with_hooks`]. An
//! action only supplies [`ActionHooks`]: the hand target (the authored clip key
//! turned by the action, e.g. the pitch's release steer or the pick's reach to
//! the surface) and any events it synthesizes (merged with the clip's own).
//! [`MocapActionCtrl`] is the enum the state machine holds, selected from the
//! [`MocapAction`] launch kind on the walker config.

mod action;
mod lower;
mod pick;
mod pitch;
#[cfg(test)]
mod tests;
mod timeline;
mod upper;

use std::sync::Arc;

use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Frame2d, Rig, ScaledFrame};

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::output::{ControlOut, Impulse};
use super::step::Step;

pub use action::{MocapAction, MocapActionCtrl, PickSpec, PitchSpec};
pub use pick::PickCtrl;
pub use pitch::PitchCtrl;

use lower::LowerPart;
use timeline::{Playhead, Timeline};
use upper::{release_steer, UpperPart};

/// What every part reads on a tick: the measured world, the config, the playhead, the
/// clip's frame now and at its start (raw and scaled for this rig), and the facing sign.
pub(self) struct Ctx<'a> {
    pub fiction: &'a Fiction,
    pub cfg: &'a ControlConfig,
    pub dt: f32,
    /// `+1` facing `+x`, `-1` facing `-x`.
    pub fwd: f32,
    pub ph: Playhead,
    pub f: Frame2d,
    pub f0: Frame2d,
    pub s: ScaledFrame,
    pub s0: ScaledFrame,
}

/// What an action controller adds on top of the shared clip playback.
///
/// The clip core owns the timeline, the lower source and the authored hands; an
/// action owns only the **hand target** and the **events** it synthesizes. Every
/// method has a default that keeps the plain clip behaviour, so a new action
/// implements just what it changes.
trait ActionHooks {
    /// Turn the authored hand target for `limb`: shoulder-relative, px, in the
    /// character's own frame (`+x` toward the facing, y-down). The clip core
    /// mirrors for facing afterwards, so an action never thinks about the facing.
    ///
    /// The default is the shared release steer: rotate about the shoulder by
    /// `ControlConfig::mocap_throw_rot`, weighted around the clip's `release`
    /// event (`mocap_throw_in` / `mocap_throw_out`). A clip with no release on
    /// that limb is untouched.
    fn hand_offset(
        &mut self,
        clip: &Anim2d,
        c: &Ctx,
        limb: usize,
        authored: glam::Vec2,
    ) -> glam::Vec2 {
        let a = release_steer(clip, c, limb, c.cfg.mocap_throw_rot);
        let (sa, ca) = a.sin_cos();
        glam::Vec2::new(
            authored.x * ca - authored.y * sa,
            authored.x * sa + authored.y * ca,
        )
    }

    /// Whether the action keeps commanding the hands through the out-blend
    /// (from the clip start until the out-blend ends), so it can ease them into
    /// the idle pose itself instead of dropping them when the end hold ends.
    /// The default keeps the plain clip's window (the clip plus its end hold).
    fn hands_through_out_blend(&self) -> bool {
        false
    }

    /// Events the action synthesizes this tick (e.g. the pick's `Dig`). They are
    /// merged into the clip's own event list and drained by `take_events`.
    fn action_events(&mut self, _c: &Ctx) -> Vec<walker_mocap::Event> {
        Vec::new()
    }
}

/// The plain clip's hooks: no change to the hands, no extra events (the default
/// hook's release steer is what a scripted `MOCAP_CLIP` throw plays).
struct ClipHooks;

impl ActionHooks for ClipHooks {}

#[derive(Debug, Clone)]
pub struct MocapCtrl {
    clip: Arc<Anim2d>,
    /// The clip's first frame (the reference the deltas are taken from).
    f0: Frame2d,
    /// Straight hip-to-ankle length, px (scales the clip's feet).
    reach: f32,
    timeline: Timeline,
    lower: LowerPart,
    upper: UpperPart,
}

impl MocapCtrl {
    pub fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig) -> Self {
        let f0 = clip.frames.first().copied().unwrap_or_default();
        let reach = (lower.thigh_len + lower.calf_len).max(1.0);
        Self {
            clip,
            f0,
            reach,
            timeline: Timeline::new(),
            lower: LowerPart::new(lower),
            upper: UpperPart::new(),
        }
    }

    /// The clip events that fired since the last call (each marker fires once, on
    /// the tick the clip clock crosses it).
    pub fn take_events(&mut self) -> Vec<walker_mocap::Event> {
        self.timeline.take_events()
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        self.timeline.done()
    }

    /// Seconds into the clip (telemetry / tests).
    pub fn time(&self) -> f32 {
        self.timeline.time()
    }

    /// One tick of the shared clip with an action's [`ActionHooks`]. The plain
    /// [`Step`] impl calls this with [`ClipHooks`]; the action controllers call
    /// it with their own hook so they share every bit of playback, lower body
    /// and hand framing.
    fn step_with_hooks(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
        hooks: &mut dyn ActionHooks,
    ) -> ControlOut {
        let ph = self.timeline.advance(&self.clip, cfg, dt);
        let f = self.clip.sample(ph.t.min(ph.dur)).unwrap_or(self.f0);
        let rig = Rig {
            leg_len: self.reach,
            arm_len: cfg.mocap_arm_len,
        };
        let c = Ctx {
            fiction,
            cfg,
            dt,
            fwd: if facing < 0.0 { -1.0 } else { 1.0 },
            ph,
            f,
            f0: self.f0,
            s: f.scaled(&rig),
            s0: self.f0.scaled(&rig),
        };
        let lo = self.lower.step(&c);
        let up = self.upper.step(&self.clip, &c, hooks);
        for ev in hooks.action_events(&c) {
            self.timeline.push_event(ev);
        }

        ControlOut {
            pose: Pose {
                hip: lo.hip,
                left_foot: FootPose {
                    pos: lo.feet[0],
                    stance: lo.stance[0],
                },
                right_foot: FootPose {
                    pos: lo.feet[1],
                    stance: lo.stance[1],
                },
                facing,
                upper_angle: up.upper_angle,
                stance_split: false,
                left_hand: up.left_hand,
                right_hand: up.right_hand,
                torso: Some(up.torso),
            },
            hip_vel: lo.root_v,
            // Drive the reconstructed root through the upright pair (hip P3 +
            // waist P2): the same velocity target on both translates them
            // together, so the upright couple sees no relative error.
            impulse: cfg.mocap_hold.then_some(Impulse::TorsoVel(lo.root_v)),
            plan: lo.plan,
            mode: LocoMode::Mocap,
            debug: None,
        }
    }
}

impl Step for MocapCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        self.step_with_hooks(cmd, fiction, cfg, dt, facing, &mut ClipHooks)
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
