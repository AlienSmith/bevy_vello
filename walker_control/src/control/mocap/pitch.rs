//! The **pitch** clip controller: the pitch clip's release hand steer.
//!
//! The release steer is a hand-path rotation about the shoulder, weighted
//! 0 -> 1 over `mocap_throw_in` before the clip's `release` event and back to 0
//! over `mocap_throw_out` after it ([`release_steer`]). The shared clip core's
//! default hook already applies `ControlConfig::mocap_throw_rot`; this
//! controller owns the steer for the pitch action (so per-launch options and
//! the future hold/size adaptation live here) with the exact same math.

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Event};

use crate::control::command::{Command, LocoMode};
use crate::control::config::ControlConfig;
use crate::control::output::ControlOut;
use crate::control::step::Step;
use crate::observe::Fiction;

use super::upper::release_steer;
use super::{ActionHooks, Ctx, MocapCtrl, PitchSpec};

#[derive(Debug, Clone)]
pub struct PitchCtrl {
    clip: MocapCtrl,
    spec: PitchSpec,
}

impl PitchCtrl {
    pub(super) fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig, spec: PitchSpec) -> Self {
        Self {
            clip: MocapCtrl::new(clip, lower),
            spec,
        }
    }

    /// The events that fired since the last call.
    pub fn take_events(&mut self) -> Vec<Event> {
        self.clip.take_events()
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        self.clip.done()
    }
}

/// The pitch's hooks: rotate the releasing hand about its shoulder.
struct PitchHooks {
    /// Per-launch steer; `None` reads `ControlConfig::mocap_throw_rot` live.
    steer: Option<f32>,
}

impl ActionHooks for PitchHooks {
    fn hand_offset(&mut self, clip: &Anim2d, c: &Ctx, limb: usize, authored: Vec2) -> Vec2 {
        let steer = self.steer.unwrap_or(c.cfg.mocap_throw_rot);
        let a = release_steer(clip, c, limb, steer);
        let (sa, ca) = a.sin_cos();
        Vec2::new(
            authored.x * ca - authored.y * sa,
            authored.x * sa + authored.y * ca,
        )
    }
}

impl Step for PitchCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let mut hooks = PitchHooks {
            steer: self.spec.steer,
        };
        self.clip
            .step_with_hooks(cmd, fiction, cfg, dt, facing, &mut hooks)
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
