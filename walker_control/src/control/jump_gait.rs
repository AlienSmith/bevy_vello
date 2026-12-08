//! The **standalone simple jump** controller.
//!
//! This is deliberately decoupled from [`crate::control::WalkingCtrl`]: it
//! shares nothing with the gait except the [`Step`] contract, the
//! [`ControlConfig`], and the measured [`Fiction`]. The machine hands the body
//! to it on a jump intent and takes it back once [`SimpleJumpCtrl::done`] is
//! set (on landing).
//!
//! # Behaviour
//! - **Wait** — command nothing (pass the measured feet through) and wait until
//!   the hip is directly above the current stance foot. Nothing else runs.
//! - **Extend** — extend ONLY the stance leg, linearly, from its measured
//!   hip→foot depth to the full leg reach over
//!   [`ControlConfig::walk_jump_extend_ts`]. Every foot is emitted hip-relative
//!   (`hip + offset`) so the legs track the flying body instead of a world pin.
//!   The other leg is free (`stance = false`).
//! - **Land** — once the extension has played out and the body is back on the
//!   floor, the controller reports `done`. The machine hands back to the gait.

use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::output::ControlOut;
use super::step::Step;

/// A stance foot within this x-distance (px) of the hip counts as "directly
/// above the hip" — the condition [`JumpPhase::Wait`] releases on.
const JUMP_CENTER_TOL: f32 = 6.0;
/// Grace after the extension before a grounded body counts as landed, s. It
/// only matters for a launch that never leaves the floor: a real flight lands
/// on contact regardless.
const JUMP_LAND_MARGIN: f32 = 0.2;

/// Internal phase of the simple jump.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum JumpPhase {
    /// Wait for the hip to pass directly above the current stance foot.
    Wait,
    /// Extend the stance leg to full reach, then hold through the flight.
    Extend,
}

/// The standalone simple jump.
#[derive(Debug, Clone)]
pub struct SimpleJumpCtrl {
    /// Full leg reach (`thigh_len + calf_len`), px.
    reach: f32,
    phase: JumpPhase,
    /// Set on the first tick to pick the stance leg.
    seeded: bool,
    /// Stance leg (`0` = left, `1` = right).
    stance_leg: usize,
    /// Each foot's offset FROM the hip, latched when the extension fires.
    offset: [Vec2; 2],
    /// Seconds into the extension (and, afterwards, the flight).
    t: f32,
    /// Whether the body has left the floor since the extension began.
    airborne: bool,
    /// Set once the jump has landed; the machine hands back to the gait.
    done: bool,
}

impl SimpleJumpCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            phase: JumpPhase::Wait,
            seeded: false,
            stance_leg: 0,
            offset: [Vec2::ZERO; 2],
            t: 0.0,
            airborne: false,
            done: false,
        }
    }

    /// True once the jump has landed and should hand control back.
    pub fn done(&self) -> bool {
        self.done
    }

    fn seed(&mut self, fiction: &Fiction) {
        self.seeded = true;
        // Stance leg: nearest TOUCHING foot to the hip (nearest foot overall if
        // neither is touching).
        let mut best = f32::MAX;
        for i in 0..2 {
            if fiction.feet[i].touching {
                let dx = (fiction.feet[i].pos.x - fiction.hip.x).abs();
                if dx < best {
                    best = dx;
                    self.stance_leg = i;
                }
            }
        }
        if best == f32::MAX {
            self.stance_leg = if (fiction.feet[0].pos.x - fiction.hip.x).abs()
                <= (fiction.feet[1].pos.x - fiction.hip.x).abs()
            {
                0
            } else {
                1
            };
        }
    }
}

impl Step for SimpleJumpCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let dt = dt.max(0.0);
        if !self.seeded {
            self.seed(fiction);
        }

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [false; 2];

        match self.phase {
            JumpPhase::Wait => {
                // Command nothing: pass the measured foot pose straight through
                // (target == current ⇒ inert). Nothing else runs; we only wait
                // for the hip to pass above the stance foot.
                for i in 0..2 {
                    feet[i] = fiction.feet[i].pos;
                    stance[i] = fiction.feet[i].touching;
                }
                let dx = (fiction.feet[self.stance_leg].pos.x - fiction.hip.x).abs();
                if dx <= JUMP_CENTER_TOL {
                    // Hip is above the stance foot: latch both feet's offsets
                    // FROM the hip, so the flight tracks the body.
                    for i in 0..2 {
                        self.offset[i] = fiction.feet[i].pos - fiction.hip;
                    }
                    self.t = 0.0;
                    self.airborne = false;
                    self.phase = JumpPhase::Extend;
                }
            }
            JumpPhase::Extend => {
                // Extend ONLY the stance leg, linearly, to its full reach.
                self.t += dt;
                let ue = (self.t / cfg.walk_jump_extend_ts.max(1e-3)).clamp(0.0, 1.0);
                let from = self.offset[self.stance_leg].y.clamp(20.0, self.reach);
                let depth = from + (self.reach - from) * ue;
                for i in 0..2 {
                    if i == self.stance_leg {
                        // Stance leg: hip-relative and extended below the hip.
                        feet[i] = fiction.hip + Vec2::new(self.offset[i].x, depth);
                        stance[i] = true;
                    } else {
                        // The other leg is FREE: hip-relative, no stance
                        // authority.
                        feet[i] = fiction.hip + self.offset[i];
                        stance[i] = false;
                    }
                }
                // Land: extension played out and the body is back on the floor.
                let extended = self.t >= cfg.walk_jump_extend_ts.max(0.0);
                if extended && !fiction.grounded {
                    self.airborne = true;
                }
                let landed = extended
                    && fiction.grounded
                    && (self.airborne
                        || self.t >= cfg.walk_jump_extend_ts.max(0.0) + JUMP_LAND_MARGIN);
                if landed {
                    self.done = true;
                }
            }
        }

        ControlOut {
            pose: Pose {
                hip: fiction.hip,
                left_foot: FootPose {
                    pos: feet[0],
                    stance: stance[0],
                },
                right_foot: FootPose {
                    pos: feet[1],
                    stance: stance[1],
                },
                facing,
                upper_angle: 0.0,
                stance_split: true,
            },
            // No gait authority during the jump.
            hip_vel: Vec2::ZERO,
            jump_impulse: 0.0,
            torso_accel: Vec2::ZERO,
            plan: feet,
            mode: LocoMode::SimpleJump,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::SimpleJump
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;

    const DT: f32 = 1.0 / 90.0;

    #[test]
    fn waits_while_no_foot_is_under_the_hip() {
        // Feet 36 px from the hip never satisfy JUMP_CENTER_TOL, so it must
        // keep waiting instead of extending.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = SimpleJumpCtrl::new(&low);
        let f = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-36.0, 311.0), Vec2::new(36.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        for _ in 0..50 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            assert_eq!(c.phase, JumpPhase::Wait);
            assert!(!c.done());
        }
    }

    #[test]
    fn extends_to_full_reach_and_finishes_on_landing() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = SimpleJumpCtrl::new(&low);
        let grounded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-5.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        // First tick: the left stance foot is 5 px from the hip ⇒ extending.
        let first = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        assert_eq!(c.phase, JumpPhase::Extend);
        let start = first.pose.left_foot.pos.y - first.pose.hip.y;

        // Airborne: the stance leg must reach full extension.
        let air = fiction(
            Vec2::new(0.0, 150.0),
            [Vec2::new(-5.0, 241.0), Vec2::new(5.0, 241.0)],
            [false, false],
            0.0,
            Vec2::new(120.0, -300.0),
        );
        let mut peak = start;
        for _ in 0..40 {
            let o = c.step(&Command::jump_vertical(120.0), &air, &cfg, DT, 1.0);
            peak = peak.max(o.pose.left_foot.pos.y - o.pose.hip.y);
            assert!(!c.done(), "must hold through the flight");
        }
        assert!(
            peak > start + 5.0,
            "the stance leg must extend past its start depth: {start} → {peak}"
        );

        // Landing: contact after the flight finishes the jump.
        c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        assert!(c.done(), "landing hands control back");
    }
}
