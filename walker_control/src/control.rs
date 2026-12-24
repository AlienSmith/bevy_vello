//! The **control** module — fiction + command → [`ControlOut`] (plan §1).
//!
//! This module is the *only* place the walking algorithm lives. It is split
//! into one submodule per concern:
//!
//! - **Contracts** — [`Command`], [`ControlOut`], [`LocoMode`],
//!   [`ControlConfig`] — data-only, no ECS. The pose itself is
//!   [`crate::actuate::Pose`]; control builds it and wraps it in [`ControlOut`]
//!   with the non-actuation fields (`hip_vel`, `mode`, `debug`).
//! - **[`LocoState`]** ([`machine`]) — the state machine whose *only* job is
//!   deciding which controller is active. It reads command + fiction and
//!   nothing else.
//! - **[`Controller`]** ([`machine`]) — an enum of the controllers sharing one
//!   slot: [`StandingCtrl`] (rest-pose hold), [`WalkingCtrl`] (the simple
//!   force-driven gait), [`BoostStartCtrl`] (the leaned-stance launch, plan
//!   §5), [`HopCtrl`] (the vertical hop), plus the kinematic/learned/jump
//!   controllers that live in their own top-level modules.
//! - **Shared plumbing** — [`Step`]/[`hold_pose`] ([`step`]), pure helpers
//!   ([`math`]), and the rest offsets shared by the pose controllers
//!   ([`standing`]).
//!
//! # Law 2 — controller state is schedule + reference only
//! Every *body* field the controller needs arrives in [`crate::observe::Fiction`]
//! (measured by observe). The controller may integrate only what physics cannot
//! measure: the `v_ref` ramp, foot-placement plans, FSM timers. There is no
//! `hip_pos += v·dt` here, by construction — there is nowhere to write it.
//!
//! # Frame
//! Vello **y-down**, same as [`crate::observe`] and [`crate::actuate`]. The
//! `walker_math` seam (y-up) flips at the stamp; nothing else does.

mod airborne;
mod boost;
mod command;
mod config;
mod hop;
mod jump_gait;
mod lower;
mod machine;
mod math;
mod mocap;
mod output;
mod recover;
mod standing;
mod step;
mod support;
mod walk;

#[cfg(test)]
pub(crate) mod test_support;

pub use airborne::{AirborneCtrl, AIRBORNE_TUCK_TS};
pub use boost::BoostStartCtrl;
pub use command::{Command, LocoMode};
pub use config::ControlConfig;
pub use hop::{HopCtrl, HopPhase};
pub use jump_gait::SimpleJumpCtrl;
pub use machine::{Controller, LocoState};
pub use mocap::{
    MocapAction, MocapActionCtrl, MocapCtrl, PickCtrl, PickSpec, PitchCtrl, PitchSpec,
};
pub use output::{ControlOut, Impulse};
pub use recover::RecoverCtrl;
pub use standing::StandingCtrl;
pub use step::{hold_pose, Step};
pub use walk::WalkingCtrl;
