//! The **airborne** controller — the ballistic fall between losing the ground and
//! finding it again.
//!
//! # Why this exists
//!
//! A walk is a sequence of contacts. With no foot touching there is nothing to
//! step *off* and nothing to plan *against*: a gait's stance pins are world
//! **ground** points, and past a ledge there is no ground under them. Holding
//! them pointed both feet at the lip of the step while the body fell 280 px
//! below it, and the height law then actively drove the hip back **up** toward
//! that stale surface, so the struts fought the fall the whole way down. See
//! `plans/walk-2.5s-stall-findings.md`.
//!
//! # The contract
//!
//! - **Enter** from [`LocoMode::Walking`](super::LocoMode::Walking) on the first
//!   tick `fiction.grounded` is false. The controller **inherits whatever pose
//!   the walk was commanding** (it is handed the previous tick's [`ControlOut`])
//!   and eases from there — there is no snap on entry.
//! - **Fly** ballistically: gravity owns the body, so this controller commands
//!   no vertical velocity and no vertical impulse. It keeps the horizontal plan
//!   velocity, so a walk that runs off a ledge keeps its momentum.
//! - **Tuck** both feet under the hip over [`AIRBORNE_TUCK_TS`], so a leg cannot
//!   reach forward onto the ledge it is falling past. Both feet are marked
//!   *swing*, which puts the actuator's strut on its idle compliance and lets
//!   the legs hang free.
//! - **Hand back** on the first grounded tick: [`Self::finished`] latches, and
//!   [`crate::walker::control_stage`] returns the body to the gait, which
//!   re-seeds its pins from the *measured* feet in its own `seed()`.
//!
//! # What this is deliberately not
//!
//! It is **not** the jump's flight phase. [`SimpleJumpCtrl`](super::SimpleJumpCtrl)
//! owns its launch, its extension and its landing, and reusing this would fight
//! it: the jump *extends* a leg to leave the ground, while this deliberately
//! refuses to touch anything. At the moment this is used only for walking off an
//! edge; a jump that hands its flight here would need the landing window moved
//! with it.

use glam::Vec2;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::smootherstep01;
use super::output::ControlOut;
use super::step::Step;

/// Seconds for the tuck to draw both feet under the hip.
///
/// The legs are on idle struts in the air (no ground to push against), so this
/// is a pose ease, not a force: long enough not to snap, short enough that a
/// foot cannot reach the ledge it just left.
pub const AIRBORNE_TUCK_TS: f32 = 0.25;

/// The ballistic fall between two contacts.
#[derive(Debug, Clone)]
pub struct AirborneCtrl {
    /// Time since entry, seconds — the tuck clock.
    t: f32,
    /// Each foot's offset from the hip at entry, latched from the pose the
    /// previous controller was commanding (or from the measured feet when there
    /// is no previous pose). The tuck eases from here to directly under the hip.
    entry: [Vec2; 2],
    /// The hip→foot depth to tuck to, latched at entry: `|entry offset|` per
    /// foot, so the tucked leg keeps the length the gait was already using
    /// instead of snapping to a config default.
    tuck_depth: f32,
    /// Latched once a foot has touched again; the mode machine hands the body
    /// back to the gait.
    landed: bool,
    /// A step-off: the fall began while a foot still touched the lip, so
    /// `grounded` is true for the first ticks and must NOT count as landing.
    /// Cleared once contact has been lost (or [`STEP_OFF_MAX`] passes).
    stepping_off: bool,
    /// Seconds of continuous contact loss (the step-off debounce).
    air_for: f32,
}

impl AirborneCtrl {
    /// Enter a step-off from a cliff lip: like [`Self::from_pose`], but touching
    /// the lip does not end the fall until contact has been lost once.
    pub fn stepping_off_from_pose(pose: &Pose) -> Self {
        let mut c = Self::from_pose(pose);
        c.stepping_off = true;
        c
    }

    /// Enter the fall, inheriting the pose the previous controller commanded.
    pub fn from_pose(pose: &Pose) -> Self {
        let entry = [
            pose.left_foot.pos - pose.hip,
            pose.right_foot.pos - pose.hip,
        ];
        Self::from_offsets(entry)
    }

    /// Enter the fall with no prior pose (a fresh controller, e.g. a test or a
    /// mode entered without a previous tick): latch from the measured feet.
    pub fn from_fiction(fiction: &Fiction) -> Self {
        Self::from_offsets([
            fiction.feet[0].pos - fiction.hip,
            fiction.feet[1].pos - fiction.hip,
        ])
    }

    /// A neutral fall used when the machine builds the mode through
    /// [`super::Controller::for_mode`] instead of from a real pose. The offsets
    /// are the standing spread (a plausible tucked pose); `control_stage`
    /// normally replaces this with [`Self::from_pose`] so the real entry pose is
    /// inherited.
    pub fn default_from_lower() -> Self {
        Self::from_offsets([Vec2::new(-10.0, 90.0), Vec2::new(10.0, 90.0)])
    }

    fn from_offsets(entry: [Vec2; 2]) -> Self {
        // Tuck to the shorter of the two legs: long enough to look like a leg,
        // short enough that neither foot swings out past the hip.
        let tuck_depth = entry[0].length().min(entry[1].length()).clamp(20.0, 100.0);
        Self {
            t: 0.0,
            entry,
            tuck_depth,
            landed: false,
            stepping_off: false,
            air_for: 0.0,
        }
    }

    /// Has a foot touched again? The mode machine reads this to hand the body
    /// back to the gait (`Controller::airborne_finished`).
    pub fn finished(&self) -> bool {
        self.landed
    }

    /// The depth the legs are tucking to (telemetry / tests).
    pub fn tuck_depth(&self) -> f32 {
        self.tuck_depth
    }
}

impl Step for AirborneCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        _cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let dt = dt.max(0.0);
        self.t += dt;
        // Ground contact ends the fall. Latch it here rather than in the machine
        // so the controller and the hand-back can never disagree about whether
        // the fall is over.
        if !fiction.grounded {
            self.air_for += dt;
            if self.air_for >= super::machine::AIRBORNE_ENTER_DELAY {
                self.stepping_off = false;
            }
        } else if self.stepping_off && self.t < super::machine::STEP_OFF_MAX {
            // Still on the lip: the tuck is what lifts the feet off it.
            self.air_for = 0.0;
        } else {
            self.landed = true;
        }
        let e = smootherstep01(self.t / AIRBORNE_TUCK_TS);

        // Horizontal plan only. y is ballistic: there is no ground to push off,
        // and the vertical height servo belongs to the gait, which is not
        // running. Emitting a `PlanVel` with a y component here would put a
        // velocity-matching authority on the fall.
        let plan_v = Vec2::new(cmd.vx(), 0.0);

        // Tuck: ease both feet from the inherited pose to directly UNDER the
        // hip. `target_dx == 0` is the point — a half-stride here would push a
        // foot forward onto the next riser, which is exactly the "kicks the
        // stairs" behaviour we are avoiding.
        let mut feet = [Vec2::ZERO; 2];
        for i in 0..2 {
            let dx = self.entry[i].x * (1.0 - e);
            let dy = self.entry[i].y + (self.tuck_depth - self.entry[i].y) * e;
            feet[i] = fiction.hip + Vec2::new(dx, dy.max(0.0));
        }

        ControlOut {
            pose: Pose {
                hip: Vec2::new(fiction.hip.x + plan_v.x * dt, fiction.hip.y),
                left_foot: FootPose {
                    pos: feet[0],
                    stance: false,
                },
                right_foot: FootPose {
                    pos: feet[1],
                    stance: false,
                },
                facing,
                upper_angle: 0.0,
                stance_split: true,
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            hip_vel: plan_v,
            impulse: super::output::Impulse::plan_vel(plan_v),
            plan: feet,
            mode: LocoMode::Airborne,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Airborne
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 90.0;

    fn falling(hip: Vec2, feet: [Vec2; 2]) -> Fiction {
        let mut f = Fiction {
            dt: DT,
            hip,
            v_hip: Vec2::new(120.0, 0.0),
            feet: [
                crate::observe::FootState {
                    pos: feet[0],
                    vel: Vec2::ZERO,
                    touching: false,
                },
                crate::observe::FootState {
                    pos: feet[1],
                    vel: Vec2::ZERO,
                    touching: false,
                },
            ],
            grounded: false,
            ..Fiction::default()
        };
        f.com = hip;
        f
    }

    #[test]
    fn the_fall_never_marks_a_foot_as_stance() {
        // A stance flag is what makes the actuator hold a world point; in the
        // air there is no world point to hold. This is the whole bug.
        let ctrl_pose = Pose {
            hip: Vec2::new(0.0, 100.0),
            left_foot: FootPose {
                pos: Vec2::new(-30.0, 160.0),
                stance: true,
            },
            right_foot: FootPose {
                pos: Vec2::new(30.0, 160.0),
                stance: true,
            },
            facing: 1.0,
            upper_angle: 0.0,
            stance_split: true,
            left_hand: None,
            right_hand: None,
            torso: None,
        };
        let mut c = AirborneCtrl::from_pose(&ctrl_pose);
        let fic = falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-30.0, 160.0), Vec2::new(30.0, 160.0)],
        );
        let mut out = c.step(
            &Command::walk(120.0),
            &fic,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        for _ in 0..30 {
            out = c.step(
                &Command::walk(120.0),
                &fic,
                &ControlConfig::default(),
                DT,
                1.0,
            );
        }
        assert!(
            !out.pose.left_foot.stance,
            "airborne left foot must not be stance"
        );
        assert!(
            !out.pose.right_foot.stance,
            "airborne right foot must not be stance"
        );
        assert_eq!(out.mode, LocoMode::Airborne);
    }

    #[test]
    fn the_entry_pose_is_inherited_not_snapped() {
        // The first tick must not jump: it starts from the pose the previous
        // controller commanded, so the emit is continuous.
        let ctrl_pose = Pose {
            hip: Vec2::new(10.0, 100.0),
            left_foot: FootPose {
                pos: Vec2::new(-40.0, 150.0),
                stance: false,
            },
            right_foot: FootPose {
                pos: Vec2::new(60.0, 150.0),
                stance: false,
            },
            facing: 1.0,
            upper_angle: 0.0,
            stance_split: true,
            left_hand: None,
            right_hand: None,
            torso: None,
        };
        let mut c = AirborneCtrl::from_pose(&ctrl_pose);
        let fic = falling(
            Vec2::new(10.0, 100.0),
            [Vec2::new(-40.0, 150.0), Vec2::new(60.0, 150.0)],
        );
        let out = c.step(
            &Command::walk(120.0),
            &fic,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        let l = out.pose.left_foot.pos - out.pose.hip;
        assert!(
            (l - Vec2::new(-50.0, 50.0)).length() < 2.0,
            "the first airborne tick must inherit the entry offsets, got {l:?}"
        );
    }

    #[test]
    fn the_tuck_draws_both_feet_under_the_hip() {
        let ctrl_pose = Pose {
            hip: Vec2::new(0.0, 100.0),
            left_foot: FootPose {
                pos: Vec2::new(-60.0, 150.0),
                stance: false,
            },
            right_foot: FootPose {
                pos: Vec2::new(-40.0, 150.0),
                stance: false,
            },
            facing: 1.0,
            upper_angle: 0.0,
            stance_split: true,
            left_hand: None,
            right_hand: None,
            torso: None,
        };
        let mut c = AirborneCtrl::from_pose(&ctrl_pose);
        let fic = falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-60.0, 150.0), Vec2::new(-40.0, 150.0)],
        );
        let mut out = c.step(
            &Command::walk(120.0),
            &fic,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        for _ in 0..40 {
            out = c.step(
                &Command::walk(120.0),
                &fic,
                &ControlConfig::default(),
                DT,
                1.0,
            );
        }
        for (i, fp) in [out.pose.left_foot, out.pose.right_foot].iter().enumerate() {
            let dx = (fp.pos.x - out.pose.hip.x).abs();
            assert!(
                dx < 5.0,
                "airborne foot {i} did not tuck under the hip: dx={dx}"
            );
            assert!(
                fp.pos.y >= out.pose.hip.y,
                "airborne foot {i} points above the hip (at the ledge)"
            );
        }
    }

    #[test]
    fn the_fall_emits_no_vertical_command() {
        let mut c = AirborneCtrl::from_fiction(&falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-30.0, 160.0), Vec2::new(30.0, 160.0)],
        ));
        let fic = falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-30.0, 160.0), Vec2::new(30.0, 160.0)],
        );
        let out = c.step(
            &Command::walk(120.0),
            &fic,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        assert_eq!(
            out.hip_vel.y, 0.0,
            "the fall must not command vertical speed"
        );
        match out.impulse {
            Some(super::super::Impulse::PlanVel(v)) => {
                assert_eq!(v.y, 0.0, "the fall's impulse must be horizontal only");
            }
            other => panic!("expected a PlanVel impulse, got {other:?}"),
        }
    }

    #[test]
    fn a_grounded_tick_finishes_the_fall() {
        let mut c = AirborneCtrl::from_fiction(&falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-30.0, 160.0), Vec2::new(30.0, 160.0)],
        ));
        let fic = falling(
            Vec2::new(0.0, 100.0),
            [Vec2::new(-30.0, 160.0), Vec2::new(30.0, 160.0)],
        );
        let _ = c.step(
            &Command::walk(120.0),
            &fic,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        assert!(!c.finished(), "still falling");
        let mut landed = fic;
        landed.grounded = true;
        landed.feet[0].touching = true;
        let _ = c.step(
            &Command::walk(120.0),
            &landed,
            &ControlConfig::default(),
            DT,
            1.0,
        );
        assert!(c.finished(), "a grounded tick must finish the fall");
    }
}
