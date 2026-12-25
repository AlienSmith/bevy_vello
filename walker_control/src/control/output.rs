use glam::Vec2;
use walker_math::DebugInfo;

use crate::actuate::Pose;

use super::command::LocoMode;

/// One control tick's output.
///
/// The **pose is a field, not a copy**. Control produces [`Pose`] — actuate's
/// own contract type, with no second struct mirroring it — and wraps it with
/// the three values actuate must never see because they are not actuation:
///
/// | field | consumer |
/// |---|---|
/// | [`pose`](Self::pose) | [`crate::actuate::actuate_tick`] (the only input it reads) |
/// | `hip_vel` | telemetry (`cmd_vx`, `tP3vx`) and prediction bookkeeping |
/// | `mode` | diagnostics; [`LocoState::mode`] is the authority |
/// | `debug` | CSV passthrough (plan §3b); `None` outside the gait controller |
///
/// Keeping `Pose` as the actuate layer's own type is deliberate: the bottom
/// layer stays self-contained and knows nothing about commands, modes, or
/// telemetry, while control cannot silently feed it extra fields because the
/// only path is `out.pose`.
///
/// Note the pose has **no torso-tip field**. The old architecture aimed a
/// *position* there (the spine's external position constraint); this one
/// commands the stick's **orientation** as an angle through the leg hip
/// joints (`P40-P3-P2` / `P41-P3-P2`), so a torso point would be write-only.
/// Loop-3's pendulum model still needs a torso length, but that lives in
/// [`walker_math::LowerBodyConfig::torso_len`] — a balance-law parameter, not
/// an actuation target.
/// The **body impulse** a controller asks [`crate::walk`]'s actuator
/// (`actuate_stage`) to apply this tick.
///
/// The controllers differ in what they want to push and in what units, so the
/// request is a small enum rather than a fixed set of optional vectors. A
/// controller that drives the body through its pose/legs only — or is simply
/// holding — emits [`None`](ControlOut::impulse) and no impulse is applied.
/// Exactly one variant is delivered per tick, chosen by the *producing
/// controller*, so `actuate_stage` needs no mode/config heuristics to arbitrate
/// between competing channels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Impulse {
    /// **Planned hip velocity** (px/s): servo every body particle toward this
    /// velocity, `J = (v_plan − v_now)/inv_mass`. x is always matched; y only
    /// when `v_plan.y != 0` (so a flat gait's vertical stays with gravity and
    /// contacts). The pose-score walk's channel.
    PlanVel(Vec2),
    /// **Torso velocity** (px/s): match this velocity on the hip (`P3`) and
    /// waist (`P2`) pair (shared spine particles deduped). Both the upright
    /// couple's base and top receive the same target, so the pair translates
    /// without exciting the upright constraint. Used by the mocap root drive:
    /// the clip is in-place, so its stance-foot sweep is reconstructed into a
    /// world root velocity. x is always matched; y only when nonzero.
    TorsoVel(Vec2),
    /// **Torso acceleration** (px/s²): applied as a per-tick impulse to every
    /// body particle, `J = α·dt/inv_mass` — a pure translation so the upright
    /// couple sees no error. The velocity-servo / launch channel (`SimpleJumpCtrl`).
    TorsoAccel(Vec2),
    /// **One-shot vertical launch speed** (Δv in px/s; vello y-down, so a jump is
    /// negative). Applied to every body particle's y once. The hop/impulse
    /// channel (`SimpleJumpCtrl`'s power stroke, `JumpCtrl`, the residual).
    Launch(f32),
}

impl Impulse {
    /// `Some(TorsoAccel(v))` when `v` is nonzero, else `None`. Convenience for a
    /// controller whose torso servo may be idle this tick.
    #[inline]
    pub fn torso_accel(v: Vec2) -> Option<Self> {
        (v.length_squared() > 0.0).then_some(Self::TorsoAccel(v))
    }

    /// `Some(PlanVel(v))` when `v` is nonzero, else `None`.
    #[inline]
    pub fn plan_vel(v: Vec2) -> Option<Self> {
        (v.length_squared() > 0.0).then_some(Self::PlanVel(v))
    }

    /// `Some(TorsoVel(v))` when `v` is nonzero, else `None`.
    #[inline]
    pub fn torso_vel(v: Vec2) -> Option<Self> {
        (v.length_squared() > 0.0).then_some(Self::TorsoVel(v))
    }

    /// `Some(Launch(dv))` when `dv` is nonzero, else `None`.
    #[inline]
    pub fn launch(dv: f32) -> Option<Self> {
        (dv != 0.0).then_some(Self::Launch(dv))
    }

    /// The launch speed this `Impulse` carries, or `0.0` for other variants.
    #[inline]
    pub fn launch_speed(self) -> f32 {
        match self {
            Self::Launch(dv) => dv,
            _ => 0.0,
        }
    }
}

/// A controller's request to hand the body to another mode after this tick.
///
/// The gait (which has the terrain grid and the travel direction) owns the cliff
/// decision: when the hip has crossed a cliff lip it hands the body to the fall
/// controller. `control_stage` consumes this from `Controller::take_handoff`
/// and puts the mode machine into the requested mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handoff {
    /// The mode to hand over to.
    pub mode: LocoMode,
    /// True when the handover is a **step-off** — feet may still touch the lip,
    /// so the fall must be held until contact is actually lost.
    pub stepping_off: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct ControlOut {
    /// Exactly what actuate consumes this tick.
    pub pose: Pose,
    /// Root velocity target (telemetry + prediction). This is the controller's
    /// *plan*, not its impulse request — see [`Self::impulse`].
    pub hip_vel: Vec2,
    /// The **placement law's own swing target** per foot, as a Vello world
    /// point (same frame as [`Pose::left_foot`]); `NaN` outside `WalkingCtrl`.
    ///
    /// `pose.*_foot.pos` is the *profile* position the actuator is commanded to
    /// (the Hermite output, IK-clamped); this is the plant the law asked for
    /// (`DebugInfo::left/right_target_x`, planted at the config floor) before
    /// the profile and the pose map touched it. Exporting both separates "the
    /// law aimed wrong" from "the leg did not reach the aim", and lets the QA
    /// plot draw the aim on BOTH axes (x target + the plant's floor height).
    pub plan: [Vec2; 2],
    /// The body impulse to apply this tick, if any — exactly one channel, chosen
    /// by this controller. `None` when the controller drives the body only
    /// through its pose/legs (standing, hold, a kinematic gait, a mid-flight
    /// frame with no push). See [`Impulse`].
    pub impulse: Option<Impulse>,
    /// Which controller produced this.
    pub mode: LocoMode,
    /// Walking-internals telemetry; `None` outside the gait controller.
    pub debug: Option<DebugInfo>,
}
