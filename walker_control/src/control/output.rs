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
#[derive(Debug, Clone, Copy)]
pub struct ControlOut {
    /// Exactly what actuate consumes this tick.
    pub pose: Pose,
    /// Root velocity target (telemetry + prediction).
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
    /// Vertical launch impulse for this tick, px/s (`Δv_y` on the hip particle
    /// `P3`). Zero everywhere except the single tick the jump's power stroke
    /// releases; applied by `actuate_stage` as an idempotent velocity write,
    /// exactly like the boost's `boost_hip_accel` on the horizontal axis.
    pub jump_impulse: f32,
    /// **Torso drive** for this tick, px/s² (Vello world x). Zero outside the
    /// force-driven [`WalkingCtrl`].
    ///
    /// This is the simple gait's only horizontal authority. It is applied by
    /// `actuate_stage` as a real per-tick XPBD impulse to **both** torso
    /// particles (`P2` and `P3`) with the *same* `Δv`: `J = Δv / inv_mass`,
    /// because the solver turns an impulse into `Δpos = J·inv_mass·dt`. The
    /// pair is driven together, so the `Upright/P3_P2` couple sees no x error
    /// and does not eat the drive as a lean. Bounded and grounded-gated by the
    /// controller — ground friction is the only reaction.
    pub torso_accel: Vec2,
    /// Which controller produced this.
    pub mode: LocoMode,
    /// Walking-internals telemetry; `None` outside the gait controller.
    pub debug: Option<DebugInfo>,
}
