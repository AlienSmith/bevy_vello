//! The mocap **action** controllers: the shared clip plus the action's own hand
//! target and events.
//!
//! [`MocapAction`] is the launch kind on the walker config; [`MocapActionCtrl`]
//! is the controller in the state machine's slot. The mode is always
//! `LocoMode::Mocap`: the state machine only cares that a clip owns the body
//! until it plays out (see `plans/mocap-actions-pick-pitch.md`).
//!
//! - [`MocapAction::Clip`] — the plain clip (`MocapCtrl`), what the scripted QA
//!   scenes play. Its default hook still applies the release steer, so a
//!   `MOCAP_CLIP` throw plays as before.
//! - [`MocapAction::Pick`] — the pick-up action ([`PickCtrl`]).
//! - [`MocapAction::Pitch`] — the pitch action ([`PitchCtrl`]).

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Event};

use crate::control::command::{Command, LocoMode};
use crate::control::config::ControlConfig;
use crate::control::output::ControlOut;
use crate::control::step::Step;
use crate::observe::Fiction;

use super::pick::PickCtrl;
use super::pitch::PitchCtrl;
use super::MocapCtrl;

/// Which action a mocap launch plays.
#[derive(Debug, Clone, Default)]
pub enum MocapAction {
    /// Plain clip display: the scripted QA scenes (`MOCAP_CLIP`). The release
    /// steer still applies through the default hand hook.
    #[default]
    Clip,
    /// The pick-up clip: the dig hand and its reach to the snow (see `pick`).
    Pick(PickSpec),
    /// The pitch clip: the release hand steer (see `pitch`).
    Pitch(PitchSpec),
}

/// What the pick controller is told at launch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PickSpec {
    /// Dig hand: `0` left, `1` right.
    pub hand: usize,
    /// Clip time at which the pull toward the snow is fully on, seconds (the
    /// ramp starts `dig_in` before it). `None` derives it from the clip's
    /// deepest body lean. The dig itself fires at the hand's **first contact**
    /// with the snow, not at this time.
    pub dig_t: Option<f32>,
    /// How far the hand is driven below the surface at the dig, px (y-down;
    /// small and positive so the hand enters the snow just enough to scoop).
    pub dig_depth: f32,
    /// Seconds the pull from the authored hand key down to the snow ramps in
    /// before `dig_t` (thin snow / bare floor). The wind-up keys stay untouched.
    pub dig_in: f32,
    /// Seconds the hand stays pinned at the scoop point after first contact
    /// before it starts to retrieve.
    pub dwell_s: f32,
    /// Seconds the hand takes to retrieve from the scoop point to `carry`.
    pub retrieve_s: f32,
    /// Carry hand offset after the scoop, in arm lengths from the shoulder,
    /// character frame (`+x` toward the facing, y-down).
    pub carry: Vec2,
}

impl Default for PickSpec {
    fn default() -> Self {
        Self {
            hand: 1,
            dig_t: None,
            dig_depth: 6.0,
            dig_in: 0.35,
            dwell_s: 0.06,
            retrieve_s: 0.35,
            carry: Vec2::new(0.15, 0.45),
        }
    }
}

/// What the pitch controller is told at launch.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct PitchSpec {
    /// Hand-path rotation about the shoulder at the release, radians (positive
    /// toward the floor). `None` reads `ControlConfig::mocap_throw_rot` live.
    pub steer: Option<f32>,
}

/// The action controller in the state machine's controller slot.
#[derive(Debug, Clone)]
pub enum MocapActionCtrl {
    Clip(MocapCtrl),
    Pick(PickCtrl),
    Pitch(PitchCtrl),
}

impl MocapActionCtrl {
    /// Build the controller for a launch: the clip plus the action kind.
    pub fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig, action: &MocapAction) -> Self {
        match action {
            MocapAction::Clip => MocapActionCtrl::Clip(MocapCtrl::new(clip, lower)),
            MocapAction::Pick(spec) => MocapActionCtrl::Pick(PickCtrl::new(clip, lower, *spec)),
            MocapAction::Pitch(spec) => MocapActionCtrl::Pitch(PitchCtrl::new(clip, lower, *spec)),
        }
    }

    /// The events that fired since the last call (the clip's own and the ones
    /// the action synthesized), each returned once.
    pub fn take_events(&mut self) -> Vec<Event> {
        match self {
            MocapActionCtrl::Clip(c) => c.take_events(),
            MocapActionCtrl::Pick(c) => c.take_events(),
            MocapActionCtrl::Pitch(c) => c.take_events(),
        }
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        match self {
            MocapActionCtrl::Clip(c) => c.done(),
            MocapActionCtrl::Pick(c) => c.done(),
            MocapActionCtrl::Pitch(c) => c.done(),
        }
    }
}

impl Step for MocapActionCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        match self {
            MocapActionCtrl::Clip(c) => c.step(cmd, fiction, cfg, dt, facing),
            MocapActionCtrl::Pick(c) => c.step(cmd, fiction, cfg, dt, facing),
            MocapActionCtrl::Pitch(c) => c.step(cmd, fiction, cfg, dt, facing),
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
