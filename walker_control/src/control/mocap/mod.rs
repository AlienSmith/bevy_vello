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
//! - [`upper`]: the torso lean, the hands and the throw steer.
//!
//! `step` advances the timeline, builds the [`Ctx`] the parts read, and assembles the
//! parts' outputs into one [`Pose`]. The controller reports [`MocapCtrl::done`] once
//! the clip and the end hold have played out; the control stage hands back to standing.

mod lower;
mod terrain;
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

use lower::LowerPart;
use timeline::{Playhead, Timeline};
use upper::UpperPart;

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
            lower: LowerPart::new(reach),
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
}

impl Step for MocapCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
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
        let up = self.upper.step(&self.clip, &c);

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
            plan: lo.feet,
            mode: LocoMode::Mocap,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
