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
    /// Integral of the velocity error → the hip lead, px.
    lead: f32,
    /// Smoothed floor line (world y, the larger/planted foot y).
    floor_y: f32,
}

/// Velocity-error gain feeding the lead integral (1/s): how aggressively the
/// commanded hip reaches ahead to pull the body up to speed.
const KI_VEL: f32 = 1.0;
/// Lead clamp as a fraction of one step length. Must stay small: the front plant
/// sits at `hip + lead + L/2`, and a lead near `L` pushes that past leg reach
/// (~55 px), which desyncs the plant from reality and collapses the gait.
const LEAD_MAX_FRAC: f32 = 0.3;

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
            lead: 0.0,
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
        let l = self.step_len();

        // Floor line = the lower (planted) foot's world y; smoothed.
        let floor_now = fiction.feet[0].pos.y.max(fiction.feet[1].pos.y);
        if !self.started {
            self.started = true;
            self.floor_y = floor_now;
            self.hip_x_cmd = fiction.hip.x;
            self.legs[0].plant = fiction.feet[0].pos;
            self.legs[1].plant = fiction.feet[1].pos;
        } else {
            self.floor_y += (floor_now - self.floor_y) * (dt / 0.1).min(1.0);
        }

        // --- velocity trim: integrate the error into a bounded hip lead. ---
        self.lead += (v_cmd - v_meas) * dt * KI_VEL;
        let lead_cap = l * LEAD_MAX_FRAC;
        self.lead = self.lead.clamp(-lead_cap, lead_cap);
        // Commanded hip leads the measured hip by `lead`; also advance it with the
        // command so the gait has a forward reference to plant against.
        self.hip_x_cmd = fiction.hip.x + self.lead + v_cmd * dt;

        // Height is commanded, not tracked: the stance strut holds the body up.
        let hip_y_cmd = self.floor_y - self.cfg.hip_height;

        let moving = v_cmd.abs() > 1e-2;
        let t_phase = (l / v_cmd.abs().max(1e-3)).clamp(0.05, 2.0); // stance == swing

        let mut targets = [Vec2::ZERO; 2];
        let mut stances = [false; 2];
        for i in 0..2 {
            let leg = &mut self.legs[i];
            leg.t += dt;
            if leg.stance {
                targets[i] = leg.plant;
                stances[i] = true;
                // Only start a new step while moving; a stop finishes in place.
                if moving && leg.t >= t_phase {
                    leg.stance = false;
                    leg.t = 0.0;
                    // Lift: the rear anchor is where the foot actually is, not
                    // where we last commanded it (a lagged plant must not compound).
                    leg.plant = Vec2::new(fiction.feet[i].pos.x, self.floor_y);
                }
            } else {
                // Swing: rear plant -> front plant (anchored to the commanded hip),
                // covering 2L of ground with a lift arc. Always completes, even on
                // stop, so a foot is never frozen mid-air.
                let p = (leg.t / t_phase).clamp(0.0, 1.0);
                let s = p * p * (3.0 - 2.0 * p);
                let rear = leg.plant.x;
                let front = self.hip_x_cmd + facing * (l * 0.5);
                let x = rear + (front - rear) * s;
                let y = self.floor_y - self.cfg.step_height * (std::f32::consts::PI * p).sin();
                targets[i] = Vec2::new(x, y);
                stances[i] = false;
                if leg.t >= t_phase {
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
