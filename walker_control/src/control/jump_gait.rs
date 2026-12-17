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
use walker_math::{apex_to_launch_speed, LowerBodyConfig};

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::smoothstep01;
use super::output::ControlOut;
use super::step::Step;

/// Grace after the extension before a grounded body counts as landed, s. It
/// only matters for a launch that never leaves the floor: a real flight lands
/// on contact regardless.
const JUMP_LAND_MARGIN: f32 = 0.2;
/// Start un-guarding the stance foot once the leg is within this many px of
/// full reach. The collision is a strict line but the body is a soft body; at
/// the exact reach limit the line guard can weld the foot while the soft solver
/// still wants to move, so we release the guard just before the limit.
const GUARD_RELEASE_MARGIN: f32 = 3.0;
/// Hard bound on how long the stance foot may stay un-guarded if no apex is seen
/// (a launch that never really leaves the floor), seconds after the extension.
const GUARD_MAX_OFF_TS: f32 = 0.6;

/// The standalone simple jump.
#[derive(Debug, Clone)]
pub struct SimpleJumpCtrl {
    /// Full leg reach (`thigh_len + calf_len`), px.
    reach: f32,
    /// Target upward torso speed at launch, px/s (`sqrt(2·g·jump_apex)`).
    launch_speed: f32,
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
    /// Stance foot temporarily un-guarded (near full extension → restored
    /// shortly after full extension / apex).
    guard_off: bool,
    /// Set once the jump has landed; the machine hands back to the gait.
    done: bool,
}

impl SimpleJumpCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            launch_speed: apex_to_launch_speed(cfg.jump_apex, cfg.gravity),
            seeded: false,
            stance_leg: 0,
            offset: [Vec2::ZERO; 2],
            t: 0.0,
            airborne: false,
            guard_off: false,
            done: false,
        }
    }

    /// True once the jump has landed and should hand control back.
    pub fn done(&self) -> bool {
        self.done
    }

    /// True while the stance foot should be un-guarded this tick.
    pub fn guard_disabled(&self) -> bool {
        self.guard_off
    }

    /// The stance leg this jump is extending (`0` = left, `1` = right).
    pub fn stance_leg(&self) -> usize {
        self.stance_leg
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

        // Decoration: the FREE (non-stance) leg eases into a forward "leap" —
        // lift the foot toward the hip and swing it forward — in step with the
        // stance-leg extension (`walk_jump_extend_ts`), so there is no second
        // clock to keep consistent.
        let leap = smoothstep01(self.t / cfg.walk_jump_extend_ts.max(1e-3));
        let fwd = if facing < 0.0 { -1.0 } else { 1.0 };

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [false; 2];
        for i in 0..2 {
            if i == self.stance_leg {
                // Stance leg: hip-relative and extended below the hip.
                feet[i] = fiction.hip + Vec2::new(self.offset[i].x, depth);
                stance[i] = true;
            } else {
                // Free leg: leap forward and up relative to the hip.
                let dx = self.offset[i].x + fwd * cfg.jump_swing_forward * leap;
                let dy = (self.offset[i].y - cfg.jump_swing_lift * leap).max(10.0);
                feet[i] = fiction.hip + Vec2::new(dx, dy);
                stance[i] = false;
            }
        }

        // Land: the extension has played out AND the body is descending onto the
        // floor. A single no-contact tick during the launch sets `airborne`, but
        // the contact flicker that can follow is still ASCENDING — it must not
        // be read as a landing (with a very short `extend_ts` that flicker lands
        // right after the extension and used to hand the body back to the gait
        // mid-flight). `v_hip.y >= 0` (y-down) means "past the apex".
        let extended = self.t >= cfg.walk_jump_extend_ts.max(0.0);
        if extended && !fiction.grounded {
            self.airborne = true;
        }
        let descending = fiction.v_hip.y >= 0.0;
        let landed = extended
            && fiction.grounded
            && descending
            && (self.airborne || self.t >= cfg.walk_jump_extend_ts.max(0.0) + JUMP_LAND_MARGIN);
        if landed {
            self.done = true;
        }

        // --- Guard release at full extension ---
        // Collision is a strict line but the body is a soft body: at the exact
        // reach limit the guard can weld the stance foot while the soft solver
        // still disagrees. Un-guard as the leg approaches full reach, then put
        // the guard back shortly after full extension or at/after the apex.
        let stance_len = (fiction.feet[self.stance_leg].pos - fiction.hip).length();
        if depth >= self.reach - GUARD_RELEASE_MARGIN
            || stance_len >= self.reach - GUARD_RELEASE_MARGIN
        {
            self.guard_off = true;
        }
        let apex_passed = self.airborne && fiction.v_hip.y >= 0.0;
        let past_full = self.t >= cfg.walk_jump_extend_ts.max(0.0) + GUARD_MAX_OFF_TS;
        if self.guard_off && (apex_passed || past_full || self.done) {
            self.guard_off = false;
        }

        // --- Torso launch drive: pin the vertical launch SPEED ---
        // A short velocity servo on the torso pair. `torso_accel` is applied as
        // the SAME Δv to P2 and P3 (a pure translation), so the upright couple
        // sees no error and does not eat it. This makes the launch speed
        // independent of the gait-phase spin / arm wobble / foot contact that
        // otherwise made repeated jumps differ in height.
        // A literal `jump_torso_speed` overrides the apex-derived target, so the
        // jump can be made stronger without changing `jump_apex` (which also
        // drives the authored hop).
        let speed = if cfg.jump_torso_speed > 0.0 {
            cfg.jump_torso_speed
        } else {
            self.launch_speed
        };
        let target_vy = -speed;
        let in_window = self.t <= cfg.jump_torso_ts.max(0.0);
        let alpha_y = if in_window && cfg.jump_torso_kp > 0.0 && speed > 0.0 {
            (cfg.jump_torso_kp * (target_vy - fiction.v_hip.y))
                .clamp(-cfg.jump_torso_accel_max, cfg.jump_torso_accel_max)
        } else {
            0.0
        };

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
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            // Horizontal gait authority off; only the vertical launch drive.
            hip_vel: Vec2::ZERO,
            impulse: super::output::Impulse::torso_accel(Vec2::new(0.0, alpha_y)),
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
    fn releases_the_stance_guard_near_full_extension_then_restores() {
        // The line-trace guard must not weld the stance foot at the exact reach
        // limit: it is released as the leg nears full extension and put back
        // once the body is past the apex.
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
        c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        // Ascending (v_hip.y < 0 in y-down). The extension reaches full reach
        // around extend_ts, where the guard must be off.
        let rising = fiction(
            Vec2::new(0.0, 150.0),
            [Vec2::new(-3.0, 241.0), Vec2::new(5.0, 241.0)],
            [false, false],
            0.0,
            Vec2::new(120.0, -300.0),
        );
        let mut saw_off = false;
        for _ in 0..12 {
            c.step(&Command::jump_vertical(120.0), &rising, &cfg, DT, 1.0);
            saw_off |= c.guard_disabled();
        }
        assert!(saw_off, "the guard must release near full extension");

        // Past apex: v_hip.y >= 0 while airborne ⇒ guard back on.
        let descending = fiction(
            Vec2::new(0.0, 150.0),
            [Vec2::new(-3.0, 241.0), Vec2::new(5.0, 241.0)],
            [false, false],
            0.0,
            Vec2::new(120.0, 60.0),
        );
        c.step(&Command::jump_vertical(120.0), &descending, &cfg, DT, 1.0);
        assert!(!c.guard_disabled(), "the guard restores after the apex");
    }

    #[test]
    fn the_free_leg_leaps_forward_and_up_during_the_extension() {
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
        // Run the extension / leap window.
        let mut out = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        for _ in 0..12 {
            out = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        }
        let hip = out.pose.hip;
        let free = if c.stance_leg() == 0 {
            out.pose.right_foot.pos
        } else {
            out.pose.left_foot.pos
        };
        let dx = free.x - hip.x;
        let dy = free.y - hip.y;
        // Initial free offset was (5, 91); after the leap it is forward and lifted.
        assert!(dx > 10.0, "free foot must swing forward, dx={dx}");
        assert!(dy < 80.0, "free foot must lift toward the hip, dy={dy}");
        let stance = if c.stance_leg() == 0 {
            out.pose.left_foot
        } else {
            out.pose.right_foot
        };
        assert!(stance.stance, "the stance leg remains the driven support");
    }

    #[test]
    fn drives_the_torso_upward_at_launch_then_stops_after_the_window() {
        // The vertical torso servo pins the launch speed; it must be active at
        // the start of the extension and stop after its short window.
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
        let first = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        let first_y = match first.impulse {
            Some(super::super::Impulse::TorsoAccel(v)) => v.y,
            other => panic!("the torso must be driven upward at launch, got {other:?}"),
        };
        assert!(
            first_y < 0.0,
            "the torso must be driven upward at launch, got {first_y}"
        );
        let mut last = first;
        for _ in 0..20 {
            last = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        }
        assert_eq!(
            last.impulse, None,
            "the launch drive stops after jump_torso_ts"
        );
    }

    #[test]
    fn an_ascending_contact_flicker_during_launch_is_not_a_landing() {
        // A one-tick loss of contact at takeoff sets `airborne`; the immediate
        // grounded flicker while still ASCENDING must not end the jump (it used
        // to hand back to Walking mid-flight for short `extend_ts`).
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.walk_jump_extend_ts = 0.01;
        let mut c = SimpleJumpCtrl::new(&low);

        let grounded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-3.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);

        // Takeoff: no contact, still ascending (v_hip.y < 0 in y-down).
        let rising = fiction(
            Vec2::new(0.0, 210.0),
            [Vec2::new(-3.0, 301.0), Vec2::new(5.0, 301.0)],
            [false, false],
            0.0,
            Vec2::new(120.0, -400.0),
        );
        c.step(&Command::jump_vertical(120.0), &rising, &cfg, DT, 1.0);

        // One-tick grounded flicker, still ascending: NOT a landing.
        let flicker = fiction(
            Vec2::new(0.0, 205.0),
            [Vec2::new(-3.0, 296.0), Vec2::new(5.0, 296.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, -300.0),
        );
        c.step(&Command::jump_vertical(120.0), &flicker, &cfg, DT, 1.0);
        assert!(!c.done(), "ascending contact flicker must not end the jump");

        // Real landing: descending (v_hip.y >= 0) and grounded.
        let land = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-3.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 40.0),
        );
        c.step(&Command::jump_vertical(120.0), &land, &cfg, DT, 1.0);
        assert!(c.done(), "descending contact lands the jump");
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
