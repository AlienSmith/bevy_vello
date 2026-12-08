//! The **standalone simple jump** controller.
//!
//! This is deliberately decoupled from [`crate::control::WalkingCtrl`]: it
//! shares nothing with the gait except the [`Step`] contract, the
//! [`ControlConfig`], and the measured [`Fiction`]. The machine hands the body
//! to it once the hip is aligned over a stance foot and takes it back once
//! [`SimpleJumpCtrl::done`] is set (on landing).
//!
//! # Behaviour
//! - The controller starts directly in the **extension**: the stance leg is
//!   extended linearly from its measured hip→foot depth to the full leg reach
//!   over [`ControlConfig::walk_jump_extend_ts`].
//! - Every foot is emitted hip-relative (`hip + offset`) so the legs track the
//!   flying body instead of a world pin. Only the stance leg is driven; the
//!   other leg is free (`stance = false`).
//! - Once the extension has played out and the body is back on the floor, the
//!   controller reports `done`. The machine hands back to the gait.
//!
//! The "wait until the hip is directly above the stance foot" is enforced by
//! the mode machine *before* it hands over (the gait keeps stepping until the
//! alignment happens), so this controller never has to wait and can never dead-lock.

use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::output::ControlOut;
use super::step::Step;

/// Grace after the extension before a grounded body counts as landed, s. It
/// only matters for a launch that never leaves the floor: a real flight lands
/// on contact regardless.
const JUMP_LAND_MARGIN: f32 = 0.2;

/// The standalone simple jump.
#[derive(Debug, Clone)]
pub struct SimpleJumpCtrl {
    /// Full leg reach (`thigh_len + calf_len`), px.
    reach: f32,
    /// Set on the first tick to pick the stance leg and latch the offsets.
    seeded: bool,
    /// Stance leg (`0` = left, `1` = right).
    stance_leg: usize,
    /// Each foot's offset FROM the hip, latched on entry.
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

    /// First tick: pick the stance leg (nearest touching foot to the hip) and
    /// latch every foot's offset FROM the hip.
    fn seed(&mut self, fiction: &Fiction) {
        self.seeded = true;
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
        for i in 0..2 {
            self.offset[i] = fiction.feet[i].pos - fiction.hip;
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

        // Extend ONLY the stance leg, linearly, to its full reach.
        self.t += dt;
        let ue = (self.t / cfg.walk_jump_extend_ts.max(1e-3)).clamp(0.0, 1.0);
        let from = self.offset[self.stance_leg].y.clamp(20.0, self.reach);
        let depth = from + (self.reach - from) * ue;

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [false; 2];
        for i in 0..2 {
            if i == self.stance_leg {
                // Stance leg: hip-relative and extended below the hip.
                feet[i] = fiction.hip + Vec2::new(self.offset[i].x, depth);
                stance[i] = true;
            } else {
                // The other leg is FREE: hip-relative, no stance authority.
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
            && (self.airborne || self.t >= cfg.walk_jump_extend_ts.max(0.0) + JUMP_LAND_MARGIN);
        if landed {
            self.done = true;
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
    fn extends_to_full_reach_and_finishes_on_landing() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = SimpleJumpCtrl::new(&low);
        let grounded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-3.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        // First tick: the left stance foot is 3 px from the hip ⇒ extending.
        let first = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        let start = first.pose.left_foot.pos.y - first.pose.hip.y;

        // Airborne: the stance leg must reach full extension.
        let air = fiction(
            Vec2::new(0.0, 150.0),
            [Vec2::new(-3.0, 241.0), Vec2::new(5.0, 241.0)],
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

    #[test]
    fn a_launch_that_never_leaves_the_floor_finishes_after_the_grace() {
        // Grounded the whole time: the grace timer still ends the jump, so it
        // can never dead-lock the machine.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = SimpleJumpCtrl::new(&low);
        let grounded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-3.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        for _ in 0..40 {
            c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        }
        assert!(c.done(), "a no-launch jump must still finish");
    }
}
