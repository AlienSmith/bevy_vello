//! The **standalone kinematic walker** — locomotion with no dynamics model.
//!
//! With the upright couple holding the spine vertical, the foot guards welding
//! the stance foot, and stiff legs holding the body up, the inverted-pendulum
//! unstable mode is gone: there is nothing for a capture-point / deadbeat law to
//! catch. Walking reduces to one kinematic identity — the **2× rule**:
//!
//! ```text
//! per step:  body advances L          (step length, feet straddle hip by ±L/2)
//!            swing foot travels 2L     (rear plant -> front plant, ground frame)
//! stance time = swing time = T = L / |v|
//! ```
//!
//! A commanded body speed `v` and a stride knob fully determine the gait:
//! `L = stride/2`, `T = L/v`, swing foot ground travel `2L` in `T` (moves at `2v`).
//!
//! Two feedback closures make it actually track (open loop undershoots because
//! compliant legs lag an idealized target):
//!
//! - **Height**: `pose.hip.y = floor − hip_height` is *commanded*, so the stance
//!   strut's rest length holds the body up instead of tracking its sag.
//! - **Velocity**: the commanded hip leads the *measured* hip by a bounded
//!   integral of the velocity error (`v_cmd − v_meas`). Lag → the lead grows →
//!   the stance leg pushes harder → the body catches up; the lead is capped at
//!   one step so plants stay reachable. Feet are anchored to the commanded hip.
//!
//! Jumping stays with the Raibert loop-2 controllers; this only stands and walks.

use crate::actuate::{FootPose, Pose};
use crate::control::{Command, ControlConfig, ControlOut, LocoMode, Step};
use crate::observe::Fiction;
use glam::Vec2;
use walker_math::LowerBodyConfig;

/// Per-leg gait phase bookkeeping (world positions, Vello y-down).
#[derive(Clone, Copy, Debug)]
struct Leg {
    stance: bool,
    /// Time spent in the current phase, s.
    t: f32,
    /// World position this foot planted at (stance anchor / swing start).
    plant: Vec2,
}

#[derive(Debug, Clone)]
pub struct KinematicWalkCtrl {
    cfg: LowerBodyConfig,
    /// Commanded hip x (world). Leads the measured hip by the velocity integral.
    hip_x_cmd: f32,
    legs: [Leg; 2],
    started: bool,
    /// Integral term of the velocity-error PD → the steady hip lead, px.
    lead_i: f32,
    /// Low-pass of the measured hip velocity: the raw signal carries the
    /// step-frequency ripple (±100 px/s), and feeding that into the lead makes
    /// the hip reference oscillate in sympathy. Filter it out first.
    v_f: f32,
    /// Low-pass of the measured hip x: the body physically jitters ±per step, and
    /// placing feet relative to the raw position injects that jitter into the
    /// targets (the legs then chase a wobbling aim). Ride a smoothed position.
    hip_x_s: f32,
    /// Smoothed floor line (world y, the larger/planted foot y).
    floor_y: f32,
}

/// Velocity-error integral gain (1/s): drives the steady lead so realized speed
/// converges to the command (removes the gain<1 undershoot).
const KI_VEL: f32 = 0.9;
/// Velocity-error proportional gain (px lead per px/s error): immediate damping,
/// kept small so the lead stays smooth (a large P-term turns per-step velocity
/// ripple into lead ripple, i.e. foot-target ripple).
const KP_VEL: f32 = 0.10;
/// Lead clamp as a fraction of one step length. The front plant sits at
/// `hip + lead + L/2`; actual-position anchoring means a slightly unreachable
/// plant no longer desyncs, but a big lead makes each push lurchy, so keep it
/// moderate and let the speed-scaled stride carry the smoothness.
const LEAD_MAX_FRAC: f32 = 0.4;
/// Measured-velocity low-pass time constant, s (well above the step frequency
/// so it passes the slow speed error but rejects the per-step ripple).
const V_FILTER_TAU: f32 = 0.18;
/// Measured-hip-x low-pass time constant, s: feet ride a smoothed body position
/// so per-step position jitter does not propagate into the foot targets.
const HIP_FILTER_TAU: f32 = 0.12;
impl KinematicWalkCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            cfg: cfg.clone(),
            hip_x_cmd: 0.0,
            legs: [
                Leg { stance: true, t: 0.0, plant: Vec2::ZERO },
                Leg { stance: false, t: 0.0, plant: Vec2::ZERO },
            ],
            started: false,
            lead_i: 0.0,
            v_f: 0.0,
            hip_x_s: 0.0,
            floor_y: 0.0,
        }
    }

    /// Step length (body advance per step) from the stride knob.
    fn step_len(&self) -> f32 {
        (self.cfg.kin_stride * 0.5).max(1.0)
    }
}

impl Step for KinematicWalkCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        _cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let v_cmd = cmd.dir.x * cmd.speed * facing;
        let v_meas = fiction.v_hip.x;
        // Fixed cadence, speed-scaled stride: a step every kin_swing_time, and the
        // step length L = |v|*kin_swing_time (capped by the stride knob / reach).
        // Low speed -> short steps -> small per-step lurch (smooth velocity).
        let swing = self.cfg.kin_swing_time;
        let l = (v_cmd.abs() * swing).clamp(8.0, self.cfg.kin_stride * 0.5);

        // Floor line = the lower (planted) foot's world y; smoothed.
        let floor_now = fiction.feet[0].pos.y.max(fiction.feet[1].pos.y);
        if !self.started {
            self.started = true;
            self.floor_y = floor_now;
            self.hip_x_cmd = fiction.hip.x;
            self.hip_x_s = fiction.hip.x;
            self.v_f = v_meas;
            self.legs[0].plant = fiction.feet[0].pos;
            self.legs[1].plant = fiction.feet[1].pos;
        } else {
            self.floor_y += (floor_now - self.floor_y) * (dt / 0.1).min(1.0);
            self.hip_x_s += (fiction.hip.x - self.hip_x_s) * (dt / HIP_FILTER_TAU).min(1.0);
        }

        // --- velocity trim: PD on the FILTERED error -> a smooth bounded lead. ---
        // Filter first so the step-frequency ripple in v_meas does not modulate
        // the hip reference (that was the wobble).
        self.v_f += (v_meas - self.v_f) * (dt / V_FILTER_TAU).min(1.0);
        let e = v_cmd - self.v_f;
        let lead_cap = (l * LEAD_MAX_FRAC).max(6.0);
        self.lead_i = (self.lead_i + e * dt * KI_VEL).clamp(-lead_cap, lead_cap);
        let lead = (e * KP_VEL + self.lead_i).clamp(-lead_cap, lead_cap);
        // Commanded hip leads the SMOOTHED body position by the smooth lead; the
        // gait rides a filtered position so per-step jitter stays out of the aim.
        self.hip_x_cmd = self.hip_x_s + lead + v_cmd * dt;

        // Height is commanded, not tracked: the stance strut holds the body up.
        let hip_y_cmd = self.floor_y - self.cfg.hip_height;

        let moving = v_cmd.abs() > 1e-2;
        let t_stance = swing * self.cfg.kin_stance_ratio;
        let t_swing = swing;

        // Support guard: a foot may lift only while the OTHER foot is in stance, so the
// machine never requests a flight phase. (Measured-contact would stall steps —
// the stance foot legitimately rides up a few px during push-off, and gating on
// that desyncs the gait. The weld keeps it planted; "flight" here is the metric's
// 4 px tolerance catching micro-lifts, not real contact loss.)
        let other_stance = [self.legs[1].stance, self.legs[0].stance];
        let mut lifted_this_tick = false;

        let mut targets = [Vec2::ZERO; 2];
        let mut stances = [false; 2];
        for i in 0..2 {
            let leg = &mut self.legs[i];
            leg.t += dt;
            if leg.stance {
                targets[i] = leg.plant;
                stances[i] = true;
                // Lift only if moving, the stance timer elapsed, the other foot is down to
                // take the load, and no lift yet this tick.
                if moving && !lifted_this_tick && leg.t >= t_stance && other_stance[i] {
                    leg.stance = false;
                    leg.t = 0.0;
                    lifted_this_tick = true;
                    // Lift: the rear anchor is where the foot actually is, not
                    // where we last commanded it (a lagged plant must not compound).
                    leg.plant = Vec2::new(fiction.feet[i].pos.x, self.floor_y);
                }
            } else {
                // Swing: rear plant -> front plant (anchored to the commanded hip),
                // covering 2L of ground with a lift arc. Always completes, even on
                // stop, so a foot is never frozen mid-air.
                let p = (leg.t / t_swing).clamp(0.0, 1.0);
                let s = p * p * (3.0 - 2.0 * p);
                let rear = leg.plant.x;
                let front = self.hip_x_cmd + facing * (l * 0.5);
                let x = rear + (front - rear) * s;
                let y = self.floor_y - self.cfg.step_height * (std::f32::consts::PI * p).sin();
                targets[i] = Vec2::new(x, y);
                stances[i] = false;
                if leg.t >= t_swing {
                    leg.stance = true;
                    leg.t = 0.0;
                    // Plant: anchor to the actual touchdown x (the guard welded it
                    // there), so the stance hold matches reality and reach shortfall
                    // does not accumulate into the next step.
                    leg.plant = Vec2::new(fiction.feet[i].pos.x, self.floor_y);
                }
            }
        }

        ControlOut {
            pose: Pose {
                hip: Vec2::new(self.hip_x_cmd, hip_y_cmd),
                left_foot: FootPose { pos: targets[0], stance: stances[0] },
                right_foot: FootPose { pos: targets[1], stance: stances[1] },
                facing,
                upper_angle: 0.0, // the couple owns uprightness; no leg lean
                stance_split: false,
            },
            hip_vel: Vec2::new(v_cmd, 0.0),
            plan: targets,
            jump_impulse: 0.0,
            mode: LocoMode::Walking,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Walking
    }
}
