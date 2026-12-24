//! The **pick-up** clip controller: the pick clip on the shared clip core.
//!
//! The pick's own logic lives here on top of [`MocapCtrl`]: the dig phase, the
//! hand's reach to the snow surface and the `Dig` event. The clip playback, the
//! lower body and the hand framing are the shared core's.
//!
//! In this first cut the hand hook is the identity — the pickup clip has no
//! release event, so the default steer is a no-op and the clip plays exactly as
//! the plain clip — and the adaptive hand comes next
//! (see `plans/mocap-actions-pick-pitch.md` §6).

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Event};

use crate::control::command::{Command, LocoMode};
use crate::control::config::ControlConfig;
use crate::control::output::ControlOut;
use crate::control::step::Step;
use crate::observe::Fiction;

use super::{ActionHooks, Ctx, MocapCtrl, PickSpec};

#[derive(Debug, Clone)]
pub struct PickCtrl {
    clip: MocapCtrl,
    spec: PickSpec,
}

impl PickCtrl {
    pub(super) fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig, spec: PickSpec) -> Self {
        Self {
            clip: MocapCtrl::new(clip, lower),
            spec,
        }
    }

    /// The events that fired since the last call (the clip's own and the dig
    /// the pick synthesizes).
    pub fn take_events(&mut self) -> Vec<Event> {
        self.clip.take_events()
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        self.clip.done()
    }
}

/// The pick's hooks: keep the authored hand (no release steer on a pickup clip)
/// and, later, steer the dig hand to the snow surface and synthesize `Dig`.
struct PickHooks {
    /// Which arm digs (kept for the adaptive step; the clip itself is untouched).
    hand: usize,
}

impl ActionHooks for PickHooks {
    fn hand_offset(&mut self, _clip: &Anim2d, _c: &Ctx, limb: usize, authored: Vec2) -> Vec2 {
        let _ = (self.hand, limb);
        authored
    }
}

impl Step for PickCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let mut hooks = PickHooks {
            hand: self.spec.hand,
        };
        self.clip
            .step_with_hooks(cmd, fiction, cfg, dt, facing, &mut hooks)
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
