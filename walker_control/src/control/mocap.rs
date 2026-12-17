//! The **mocap clip** controller: plays a [`walker_mocap::Anim2d`] through the
//! pose seam.
//!
//! The clip is a visual reference (the body is driven by targets with the upright
//! constraint doing the balancing, so it does not have to be physically
//! accurate). What it commands:
//!
//! - **Legs**: each foot is hip-relative (`hip + offset`), like the standing and
//!   jump controllers. The offset is the foot's offset **at entry** plus the
//!   clip's *change* since its first frame, so entry never snaps. The chord (hip
//!   height) follows the clip fully; the fore-aft part follows it by
//!   [`ControlConfig::mocap_x_follow`] (default `0`: planted feet stay planted).
//! - **Torso**: `upper_angle` is the entry lean plus the clip's lean change.
//! - **Hands**: the clip's hand-from-shoulder keys, scaled by the rig arm length
//!   and mirrored for facing, become the pose's shoulder-relative hands. The
//!   actuator solves the arm IK (elbow bends toward the back of the body) exactly
//!   as it does for the legs; the arm controller stays disabled.
//!
//! The controller reports [`MocapCtrl::done`] once the clip and the end hold have
//! played out; the control stage hands back to standing.

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Frame2d, Rig};

use crate::actuate::{FootPose, HandPose, Pose, TorsoPose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::output::{ControlOut, Impulse};
use super::step::Step;

/// Keep the commanded chord inside the leg's reach: the knee folds against two
/// rigid bones, so asking for the full length collapses the stance.
const CHORD_REACH_FRACTION: f32 = 0.97;
/// Shortest chord the legs are asked for, px.
const CHORD_MIN: f32 = 20.0;
/// Horizontal hold: the hip is servoed back toward where it was on entry with
/// this gain (1/s), capped at [`HOLD_V_MAX`] px/s. The planted-foot squat has no
/// horizontal authority of its own, and the body walks backwards as the legs
/// fold (measured: 165 px over a 0.2-leg squat); the walking gait pays for the
/// same thing with a torso velocity servo.
const HOLD_KP: f32 = 6.0;
const HOLD_V_MAX: f32 = 90.0;

#[derive(Debug, Clone)]
pub struct MocapCtrl {
    clip: Arc<Anim2d>,
    /// Straight hip-to-ankle length, px.
    reach: f32,
    seeded: bool,
    /// Each foot's offset from the hip at entry.
    entry_off: [Vec2; 2],
    /// Each foot's WORLD x at entry. The planted feet are pinned here: a foot
    /// commanded hip-relative travels with the hip, and the body then walks
    /// itself backwards through the floor friction (measured on a synthetic
    /// squat: 170 px of drift and a foot lifted 40 px).
    pin_x: [f32; 2],
    /// The hip's world x at entry, which the horizontal hold servos toward.
    hold_x: f32,
    /// The clip's first frame (the reference the deltas are taken from).
    f0: Frame2d,
    /// The measured lean at entry.
    entry_lean: f32,
    /// Seconds into the clip (playback-speed scaled).
    t: f32,
    done: bool,
}

impl MocapCtrl {
    pub fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig) -> Self {
        let f0 = clip.frames.first().copied().unwrap_or_default();
        Self {
            clip,
            reach: (lower.thigh_len + lower.calf_len).max(1.0),
            seeded: false,
            entry_off: [Vec2::ZERO; 2],
            pin_x: [0.0; 2],
            hold_x: 0.0,
            f0,
            entry_lean: 0.0,
            t: 0.0,
            done: false,
        }
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        self.done
    }

    /// Seconds into the clip (telemetry / tests).
    pub fn time(&self) -> f32 {
        self.t
    }
}

impl Step for MocapCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if !self.seeded {
            self.seeded = true;
            for i in 0..2 {
                self.entry_off[i] = fiction.feet[i].pos - fiction.hip;
                self.pin_x[i] = fiction.feet[i].pos.x;
            }
            self.entry_lean = fiction.lean;
            self.hold_x = fiction.hip.x;
        }
        self.t += dt.max(0.0) * cfg.mocap_speed.max(0.0);
        let dur = self.clip.duration();
        if self.t >= dur + cfg.mocap_hold_end.max(0.0) {
            self.done = true;
        }

        let f = self.clip.sample(self.t.min(dur)).unwrap_or(self.f0);
        let fwd = if facing < 0.0 { -1.0 } else { 1.0 };
        let rig = Rig {
            leg_len: self.reach,
            arm_len: cfg.mocap_arm_len,
        };
        let s = f.scaled(&rig);
        let s0 = self.f0.scaled(&rig);

        // A foot the clip raises well above its lower foot is in the air: free
        // (swing) and hip-relative, not pinned. The lower one stays planted.
        let lowest = s.feet[0][1].max(s.feet[1][1]);
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            let lifted = (lowest - s.feet[i][1]) > cfg.mocap_lift_thresh * self.reach;
            stance[i] = !lifted;
            let dx = (s.feet[i][0] - s0.feet[i][0]) * if lifted { 1.0 } else { cfg.mocap_x_follow } * fwd;
            let dy = s.feet[i][1] - s0.feet[i][1];
            // x: the world pin (plus the clip's fore-aft change, default none)
            // expressed from the CURRENT hip, so the hip drifting restores itself.
            // A lifted foot follows the clip relative to the hip instead.
            let x = if lifted {
                self.entry_off[i].x + dx
            } else {
                self.pin_x[i] + dx - fiction.hip.x
            };
            // The hip may only be commanded so far below its entry height.
            let y = (self.entry_off[i].y + dy).max(self.entry_off[i].y - cfg.mocap_max_drop);
            let mut off = Vec2::new(x, y);
            off.y = off.y.max(CHORD_MIN);
            // Never longer than the leg already was on entry (the rest stance is
            // fully extended, a hair over the safe fraction), so entry cannot snap.
            let max = (self.reach * CHORD_REACH_FRACTION).max(self.entry_off[i].length());
            if off.length() > max {
                off *= max / off.length();
            }
            feet[i] = fiction.hip + off;
        }

        let upper_angle =
            self.entry_lean + (f.lean - self.f0.lean) * cfg.mocap_lean_gain * fwd;

        // Hands: the clip's hand-from-shoulder offset, in px for this rig and
        // mirrored for facing. The actuator adds the live shoulder and does the IK.
        let hand = |i: usize| HandPose {
            offset: Vec2::new(s.hands[i][0] * fwd, s.hands[i][1]),
        };

        // Hold the hip over its entry x (zero vertical: gravity and the legs own y).
        let hold_v = Vec2::new(
            (HOLD_KP * (self.hold_x - fiction.hip.x)).clamp(-HOLD_V_MAX, HOLD_V_MAX),
            0.0,
        );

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
                upper_angle,
                stance_split: false,
                left_hand: Some(hand(0)),
                right_hand: Some(hand(1)),
                torso: Some(TorsoPose { lean: upper_angle, chest_bend: 0.0 }),
            },
            hip_vel: hold_v,
            impulse: Some(Impulse::PlanVel(hold_v)),
            plan: feet,
            mode: LocoMode::Mocap,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;

    fn clip() -> Arc<Anim2d> {
        let mut a = Frame2d::default();
        let mut b = Frame2d::default();
        a.feet = [[0.0, 0.95]; 2];
        b.feet = [[0.0, 0.6]; 2];
        b.lean = 0.5;
        b.hands = [[0.5, 0.5]; 2];
        Arc::new(Anim2d {
            name: "t".into(),
            source: "test".into(),
            fps: 10.0,
            frames: vec![a, b],
        })
    }

    fn ctrl() -> MocapCtrl {
        MocapCtrl::new(clip(), &LowerBodyConfig::default())
    }

    #[test]
    fn entry_does_not_snap_and_the_squat_follows_the_clip() {
        let cfg = ControlConfig::default();
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = ctrl();
        let first = c.step(&Command::mocap_clip(), &f, &cfg, 1e-4, 1.0);
        let entry = f.feet[0].pos - f.hip;
        let got = first.pose.left_foot.pos - first.pose.hip;
        assert!((got - entry).length() < 0.5, "entry must not snap: {got:?} vs {entry:?}");
        // End of the clip: the chord shortened by the clip's change (0.35 leg).
        let mut last = first;
        for _ in 0..30 {
            last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        let end = last.pose.left_foot.pos - last.pose.hip;
        assert!(end.y < entry.y - 20.0, "the legs must fold with the clip: {end:?}");
        assert!(last.pose.upper_angle > 0.4, "lean follows the clip");
        assert!(c.done(), "the clip plus the end hold has played out");
        assert!(last.pose.left_foot.stance && last.pose.right_foot.stance);
    }

    #[test]
    fn feet_x_stays_planted_by_default() {
        let cfg = ControlConfig::default();
        assert_eq!(cfg.mocap_x_follow, 0.0);
        let mut a = Frame2d::default();
        let mut b = Frame2d::default();
        a.feet = [[0.0, 0.9]; 2];
        b.feet = [[0.5, 0.9]; 2];
        let clip = Arc::new(Anim2d {
            name: "x".into(),
            source: "t".into(),
            fps: 10.0,
            frames: vec![a, b],
        });
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = MocapCtrl::new(clip, &LowerBodyConfig::default());
        let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        for _ in 0..10 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        assert!(((out.pose.left_foot.pos.x - out.pose.hip.x) - (-33.0)).abs() < 0.5);
    }

    #[test]
    fn hands_are_shoulder_relative_and_mirrored_by_facing() {
        let cfg = ControlConfig::default();
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = ctrl();
        let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        for _ in 0..30 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        let right_facing = out.pose.left_hand.expect("the clip commands the hands").offset;
        let mut c = ctrl();
        for _ in 0..30 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, -1.0);
        }
        let left_facing = out.pose.left_hand.unwrap().offset;
        // The final key puts the hand 0.5 arm lengths forward and 0.5 down.
        assert!((right_facing.x - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
        assert!((left_facing.x + 0.5 * cfg.mocap_arm_len).abs() < 1.0);
        assert!((right_facing.y - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
    }
}
