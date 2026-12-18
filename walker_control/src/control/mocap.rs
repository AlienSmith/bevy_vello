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
use super::math::smoothstep01;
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
    /// Each foot's WORLD y at entry (the floor under it). A planted foot is pinned
    /// here too: the squat is a lower HIP over fixed feet, never a foot that
    /// chases the live hip up and down (measured: a planted foot commanded 6 px
    /// off the floor, and 11 px off it physically, as the hip rose).
    pin_y: [f32; 2],
    /// Whether each foot was a swing foot on the previous tick.
    prev_lifted: [bool; 2],
    /// Each foot's commanded world position on the previous tick: the continuity
    /// reference for re-pinning on landing and for the switch ramp.
    prev_cmd: [Vec2; 2],
    /// Where the switch ramp starts from, and seconds since the foot last switched.
    ramp_from: [Vec2; 2],
    ramp_t: [f32; 2],
    /// The clip's foot x when the foot was last planted: a planted foot's fore-aft
    /// follow is measured from here, not from the clip's first frame.
    plant_base: [f32; 2],
    /// The hip's world y at entry; the commanded hip height is this plus the drop.
    hip0_y: f32,
    /// The ready pose's hip world y: the planted feet's mean world y minus the
    /// ready height. The in-blend lowers the hip here before the clip plays.
    ready_y: f32,
    /// Real seconds since the controller started (the blends run on this; the
    /// clip time `t` starts after the in-blend and is speed-scaled).
    since: f32,
    /// The hip's world x at entry, which the horizontal hold servos toward.
    hold_x: f32,
    /// The clip's first frame (the reference the deltas are taken from).
    f0: Frame2d,
    /// The measured lean at entry.
    entry_lean: f32,
    /// Seconds into the clip (playback-speed scaled).
    t: f32,
    /// The clip time at the previous tick, so each event fires exactly once.
    prev_t: f32,
    /// Events that fired on the latest tick, taken by [`Self::take_events`].
    fired: Vec<walker_mocap::Event>,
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
            pin_y: [0.0; 2],
            prev_lifted: [false; 2],
            prev_cmd: [Vec2::ZERO; 2],
            ramp_from: [Vec2::ZERO; 2],
            ramp_t: [f32::MAX; 2],
            plant_base: [0.0; 2],
            hip0_y: 0.0,
            ready_y: 0.0,
            since: 0.0,
            hold_x: 0.0,
            f0,
            entry_lean: 0.0,
            t: 0.0,
            prev_t: -1.0,
            fired: Vec::new(),
            done: false,
        }
    }

    /// The clip events that fired since the last call (each marker fires once, on
    /// the tick the clip clock crosses it).
    pub fn take_events(&mut self) -> Vec<walker_mocap::Event> {
        std::mem::take(&mut self.fired)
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
        let first = !self.seeded;
        if first {
            self.seeded = true;
            for i in 0..2 {
                self.entry_off[i] = fiction.feet[i].pos - fiction.hip;
                self.pin_x[i] = fiction.feet[i].pos.x;
                self.pin_y[i] = fiction.feet[i].pos.y;
                self.prev_cmd[i] = fiction.feet[i].pos;
            }
            self.hip0_y = fiction.hip.y;
            self.ready_y = if cfg.mocap_ready_height > 0.0 {
                (self.pin_y[0] + self.pin_y[1]) * 0.5 - cfg.mocap_ready_height
            } else {
                fiction.hip.y
            };
            self.entry_lean = fiction.lean;
            self.hold_x = fiction.hip.x;
        }
        // Timeline (real seconds): ease in to the ready pose and the clip's first
        // frame, play the clip, hold its last frame, ease back out to the ready
        // pose, then hand back. The blends are targets the physics follows, so the
        // body moves between them dynamically rather than being keyed.
        self.since += dt.max(0.0);
        let dur = self.clip.duration();
        let t_in = cfg.mocap_blend_in.max(0.0);
        let t_out = cfg.mocap_blend_out.max(0.0);
        let speed = cfg.mocap_speed.max(1e-3);
        self.t = ((self.since - t_in).max(0.0) * speed).min(dur);
        self.fired.extend(self.clip.events_between(self.prev_t, self.t).copied());
        self.prev_t = self.t;
        let t_end = t_in + dur / speed + cfg.mocap_hold_end.max(0.0);
        if self.since >= t_end + t_out {
            self.done = true;
        }
        let ramp = |x: f32, len: f32| if len <= 1e-6 { (x >= 0.0) as u8 as f32 } else { smoothstep01((x / len).clamp(0.0, 1.0)) };
        let w_in = ramp(self.since, t_in);
        let w_out = ramp(self.since - t_end, t_out);

        let f = self.clip.sample(self.t.min(dur)).unwrap_or(self.f0);
        let fwd = if facing < 0.0 { -1.0 } else { 1.0 };
        let rig = Rig {
            leg_len: self.reach,
            arm_len: cfg.mocap_arm_len,
        };
        let s = f.scaled(&rig);
        let s0 = self.f0.scaled(&rig);
        if first {
            self.plant_base = [s0.feet[0][0], s0.feet[1][0]];
        }

        // A foot the clip raises well above its lower foot is in the air: free
        // (swing) and hip-relative, not pinned. The lower one stays planted.
        let lowest = s.feet[0][1].max(s.feet[1][1]);
        let lifted = [0, 1].map(|i| (lowest - s.feet[i][1]) > cfg.mocap_lift_thresh * self.reach);
        let dy = [0, 1].map(|i| s.feet[i][1] - s0.feet[i][1]);

        // The squat is the HIP going down over feet that stay put: the commanded
        // hip height is its entry height plus the clip's mean foot-to-hip change
        // of the planted feet (never above entry — the entry leg is fully
        // extended — and never more than `mocap_max_drop` below it). The leg IK
        // and the strut then read their chord from this hip and the pinned foot.
        let planted: Vec<usize> = (0..2).filter(|&i| !lifted[i]).collect();
        let mean_dy = if planted.is_empty() {
            (dy[0] + dy[1]) * 0.5
        } else {
            planted.iter().map(|&i| dy[i]).sum::<f32>() / planted.len() as f32
        };
        // With a ready pose the squat is capped by the lowest hip height allowed
        // above the feet, not by a distance from the entry stance (the ready pose is
        // itself below the entry stance); without one, by `mocap_max_drop`.
        let max_drop = if cfg.mocap_ready_height > 0.0 {
            (cfg.mocap_ready_height - cfg.mocap_min_height).max(0.0)
        } else {
            cfg.mocap_max_drop.max(0.0)
        };
        let drop = (-mean_dy).clamp(0.0, max_drop);
        // With `mocap_pin` off the hip target is the live hip and planted feet are
        // hip-relative (the older behaviour, kept for A/B QA).
        let hip_t = if cfg.mocap_pin {
            Vec2::new(
                fiction.hip.x,
                self.hip0_y + (self.ready_y - self.hip0_y) * w_in + drop * (1.0 - w_out),
            )
        } else {
            fiction.hip
        };

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            stance[i] = !lifted[i];
            // A foot changing state must not step its target. Landing re-pins it
            // where it was commanded (not at its entry spot, which can be a whole
            // stride away); either switch then ramps from the last command.
            if lifted[i] != self.prev_lifted[i] {
                if !lifted[i] {
                    self.pin_x[i] = self.prev_cmd[i].x;
                    self.plant_base[i] = s.feet[i][0];
                }
                self.ramp_from[i] = self.prev_cmd[i];
                self.ramp_t[i] = 0.0;
                self.prev_lifted[i] = lifted[i];
            }
            let dx = if lifted[i] {
                s.feet[i][0] - s0.feet[i][0]
            } else {
                (s.feet[i][0] - self.plant_base[i]) * cfg.mocap_x_follow
            } * fwd;
            let cap = if lifted[i] { cfg.mocap_max_lift } else { cfg.mocap_max_drop };
            let rel_y = (self.entry_off[i].y + dy[i]).max(self.entry_off[i].y - cap);
            let mut off = if lifted[i] {
                // A swing foot follows the clip relative to the hip.
                Vec2::new(self.entry_off[i].x + dx, rel_y)
            } else if cfg.mocap_pin {
                // A planted foot is a fixed world point (x: plus the clip's
                // fore-aft change, default none), seen from the commanded hip.
                Vec2::new(self.pin_x[i] + dx, self.pin_y[i]) - hip_t
            } else {
                // Older behaviour: x pinned in the world, y hip-relative from the live hip.
                Vec2::new(self.pin_x[i] + dx - hip_t.x, rel_y)
            };
            off.y = off.y.max(CHORD_MIN);
            // Never longer than the leg already was on entry (the rest stance is
            // fully extended, a hair over the safe fraction), so entry cannot snap.
            let max = (self.reach * CHORD_REACH_FRACTION).max(self.entry_off[i].length());
            if off.length() > max {
                off *= max / off.length();
            }
            self.ramp_t[i] += dt.max(0.0);
            let w = ramp(self.ramp_t[i], cfg.mocap_foot_ramp);
            feet[i] = self.ramp_from[i].lerp(hip_t + off, w);
        }
        self.prev_cmd = feet;

        let upper_angle = self.entry_lean * (1.0 - w_in)
            + (f.lean - self.f0.lean) * cfg.mocap_lean_gain * fwd * (1.0 - w_out);

        // Hands: the clip's hand-from-shoulder offset, in px for this rig and
        // mirrored for facing. The actuator adds the live shoulder and does the IK.
        // The hands are commanded only while the clip plays (the in-blend, the clip
        // and its held last frame). Before and after, the pose leaves them `None`
        // and the actuator holds its idle arm pose, so the controller provides
        // just the target and the joints, IK and physics carry the arm between
        // the idle pose and the clip.
        let hands_on = cfg.mocap_hands && self.since >= t_in && self.since < t_end;
        // The throw steer: the releasing hand's clip offset is rotated about the
        // shoulder, weighted 0 -> 1 over `mocap_throw_in` before the release and
        // back to 0 over `mocap_throw_out` after it.
        let steer = |i: usize| -> f32 {
            let Some(ev) = self
                .clip
                .events
                .iter()
                .find(|e| e.kind == walker_mocap::EventKind::Release && e.limb == Some(i as u8))
            else {
                return 0.0;
            };
            let (tin, tout) = (cfg.mocap_throw_in.max(1e-3), cfg.mocap_throw_out.max(1e-3));
            let w = if self.t <= ev.t {
                smoothstep01(((self.t - (ev.t - tin)) / tin).clamp(0.0, 1.0))
            } else {
                1.0 - smoothstep01(((self.t - ev.t) / tout).clamp(0.0, 1.0))
            };
            cfg.mocap_throw_rot * w
        };
        let hand = |i: usize| {
            let a = steer(i);
            let (sa, ca) = a.sin_cos();
            let (x, y) = (s.hands[i][0], s.hands[i][1]);
            HandPose { offset: Vec2::new((x * ca - y * sa) * fwd, x * sa + y * ca) }
        };

        // Hold the hip over its entry x (zero vertical: gravity and the legs own y).
        let hold_v = Vec2::new(
            (HOLD_KP * (self.hold_x - fiction.hip.x)).clamp(-HOLD_V_MAX, HOLD_V_MAX),
            0.0,
        );

        ControlOut {
            pose: Pose {
                hip: hip_t,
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
                left_hand: hands_on.then(|| hand(0)),
                right_hand: hands_on.then(|| hand(1)),
                torso: Some(TorsoPose { lean: upper_angle, chest_bend: 0.0 }),
            },
            hip_vel: hold_v,
            impulse: cfg.mocap_hold.then_some(Impulse::PlanVel(hold_v)),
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
            events: Vec::new(),
        })
    }

    /// The pure-clip config: no ready pose and no blends, so the tests read the
    /// clip's own motion. The blend and ready behaviour has its own tests below.
    fn cfg0() -> ControlConfig {
        let mut c = ControlConfig::default();
        c.mocap_ready_height = 0.0;
        c.mocap_blend_in = 0.0;
        c.mocap_blend_out = 0.0;
        c.mocap_foot_ramp = 0.0;
        c
    }

    fn ctrl() -> MocapCtrl {
        MocapCtrl::new(clip(), &LowerBodyConfig::default())
    }

    #[test]
    fn entry_does_not_snap_and_the_squat_follows_the_clip() {
        let cfg = cfg0();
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
        for _ in 0..4 {
            last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        let end = last.pose.left_foot.pos - last.pose.hip;
        assert!(end.y < entry.y - 20.0, "the legs must fold with the clip: {end:?}");
        assert!(last.pose.upper_angle > 0.4, "lean follows the clip");
        for _ in 0..30 {
            last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        assert!(c.done(), "the clip plus the end hold has played out");
        assert!(last.pose.left_foot.stance && last.pose.right_foot.stance);
    }

    #[test]
    fn planted_feet_are_fixed_world_points_and_the_squat_lowers_the_hip() {
        let cfg = cfg0();
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = ctrl();
        let first = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        let mut last = first;
        for _ in 0..4 {
            // The live hip does not move here; only the commands are under test.
            last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        assert_eq!(last.pose.left_foot.pos, f.feet[0].pos, "planted foot stays at its world point");
        assert_eq!(last.pose.right_foot.pos, f.feet[1].pos);
        assert!(last.pose.hip.y > first.pose.hip.y + 20.0, "the commanded hip goes down (y-down)");
        assert!(last.pose.hip.y - first.pose.hip.y <= cfg.mocap_max_drop + 1e-3);
    }

    #[test]
    fn feet_x_stays_planted_by_default() {
        let cfg = cfg0();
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
            events: Vec::new(),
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
        let cfg = cfg0();
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = ctrl();
        let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        for _ in 0..4 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        let right_facing = out.pose.left_hand.expect("the clip commands the hands").offset;
        let mut c = ctrl();
        for _ in 0..4 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, -1.0);
        }
        let left_facing = out.pose.left_hand.unwrap().offset;
        // The final key puts the hand 0.5 arm lengths forward and 0.5 down.
        assert!((right_facing.x - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
        assert!((left_facing.x + 0.5 * cfg.mocap_arm_len).abs() < 1.0);
        assert!((right_facing.y - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
    }

    fn standing_fiction() -> Fiction {
        fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        )
    }

    #[test]
    fn the_in_blend_lowers_the_hip_to_the_ready_height_before_the_clip_moves() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_blend_in = 0.2;
        cfg.mocap_ready_height = 88.0;
        let f = standing_fiction();
        let mut c = ctrl();
        let first = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        let mut mid = first;
        for _ in 0..4 {
            mid = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
        }
        // Foot world y is pinned at entry (hip y + 34 / 37 below it); the ready hip
        // sits `mocap_ready_height` above the mean of those.
        let feet_y = (f.feet[0].pos.y + f.feet[1].pos.y) * 0.5;
        assert!(
            (mid.pose.hip.y - (feet_y - 88.0)).abs() < 1.0,
            "ready hip {} vs {}",
            mid.pose.hip.y,
            feet_y - 88.0
        );
        assert!(mid.pose.hip.y > first.pose.hip.y + 10.0, "it moved down from the entry stance");
        assert!(mid.pose.upper_angle.abs() < 1e-3, "spine vertical in the ready pose");
        // Before the clip plays the hands are left `None`: the actuator holds its idle
        // arm pose, so the controller commands no hand during the in-blend.
        assert!(first.pose.left_hand.is_none() && first.pose.right_hand.is_none());
    }

    #[test]
    fn the_out_blend_returns_to_the_ready_pose_then_finishes() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_blend_in = 0.1;
        cfg.mocap_blend_out = 0.3;
        cfg.mocap_ready_height = 88.0;
        let f = standing_fiction();
        let mut c = ctrl();
        let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
        let mut deepest: f32 = out.pose.hip.y;
        let mut steps = 0;
        while !c.done() && steps < 200 {
            out = c.step(&Command::mocap_clip(), &f, &cfg, 0.02, 1.0);
            deepest = deepest.max(out.pose.hip.y);
            steps += 1;
        }
        assert!(c.done(), "the blends end the controller");
        let feet_y = (f.feet[0].pos.y + f.feet[1].pos.y) * 0.5;
        // The squat is capped at `ready_height - min_height` below the ready pose.
        let cap = cfg.mocap_ready_height - cfg.mocap_min_height;
        assert!(deepest > feet_y - 88.0 + cap - 1.0, "the clip squatted to the cap below the ready pose");
        assert!(deepest <= feet_y - 88.0 + cap + 1.0, "and not past it");
        assert!((out.pose.hip.y - (feet_y - 88.0)).abs() < 1.0, "back at the ready hip height");
        assert!(out.pose.upper_angle.abs() < 1e-3, "spine vertical again");
        assert!(out.pose.right_hand.is_none(), "hands handed back to the idle pose");
    }

    /// The left foot lifts, swings a stride forward and lands; the right stays put.
    fn stride_clip() -> Arc<Anim2d> {
        let f = |lx: f32, ly: f32| {
            let mut a = Frame2d::default();
            a.feet = [[lx, ly], [0.0, 0.9]];
            a
        };
        Arc::new(Anim2d {
            name: "stride".into(),
            source: "test".into(),
            fps: 10.0,
            frames: vec![f(0.0, 0.9), f(0.9, 0.2), f(0.9, 0.2), f(0.9, 0.9)],
            events: Vec::new(),
        })
    }

    fn run_stride(cfg: &ControlConfig) -> Vec<ControlOut> {
        let f = standing_fiction();
        let mut c = MocapCtrl::new(stride_clip(), &LowerBodyConfig::default());
        (0..40)
            .map(|_| c.step(&Command::mocap_clip(), &f, cfg, 1.0 / 90.0, 1.0))
            .collect()
    }

    #[test]
    fn a_landing_re_pins_the_foot_where_it_was_commanded_not_at_its_entry_spot() {
        let cfg = cfg0();
        let outs = run_stride(&cfg);
        let entry_x = standing_fiction().feet[0].pos.x;
        let swing_x = outs
            .iter()
            .filter(|o| !o.pose.left_foot.stance)
            .map(|o| o.pose.left_foot.pos.x)
            .fold(f32::MIN, f32::max);
        assert!(swing_x > entry_x + 60.0, "the swing foot must stride forward: {swing_x}");
        let landed = outs.iter().position(|o| o.pose.left_foot.stance && o.pose.left_foot.pos.x > entry_x + 60.0);
        let last = outs.last().unwrap().pose.left_foot;
        assert!(last.stance && landed.is_some(), "the foot lands and is planted");
        assert!(
            (last.pos.x - swing_x).abs() < 25.0,
            "the planted foot stays where it landed ({}), not back at its entry x ({entry_x}); swing reached {swing_x}",
            last.pos.x
        );
    }

    #[test]
    fn the_foot_target_ramps_instead_of_stepping_at_a_state_switch() {
        let max_step = |cfg: &ControlConfig| {
            let outs = run_stride(cfg);
            outs.windows(2)
                .map(|w| (w[1].pose.left_foot.pos - w[0].pose.left_foot.pos).length())
                .fold(0.0f32, f32::max)
        };
        let mut stepped = cfg0();
        stepped.mocap_foot_ramp = 0.0;
        let mut ramped = cfg0();
        ramped.mocap_foot_ramp = 0.10;
        let (a, b) = (max_step(&stepped), max_step(&ramped));
        assert!(b < a, "the ramp must smooth the switch: ramped {b} vs stepped {a}");
    }

    #[test]
    fn a_swing_foot_has_its_own_lift_cap_apart_from_the_squat_depth_cap() {
        let mut cfg = cfg0();
        cfg.mocap_max_drop = 5.0; // a tiny squat cap must not flatten the stride
        cfg.mocap_max_lift = 90.0;
        let entry_y = standing_fiction().feet[0].pos.y - standing_fiction().hip.y;
        let outs = run_stride(&cfg);
        let min_rel = outs
            .iter()
            .filter(|o| !o.pose.left_foot.stance)
            .map(|o| o.pose.left_foot.pos.y - o.pose.hip.y)
            .fold(f32::MAX, f32::min);
        assert!(min_rel < entry_y - 30.0, "the swing foot lifts well above the entry offset: {min_rel} vs {entry_y}");
        let mut capped = cfg.clone();
        capped.mocap_max_lift = 5.0;
        let c_min = run_stride(&capped)
            .iter()
            .filter(|o| !o.pose.left_foot.stance)
            .map(|o| o.pose.left_foot.pos.y - o.pose.hip.y)
            .fold(f32::MAX, f32::min);
        assert!(c_min > min_rel + 20.0, "a small mocap_max_lift limits the lift: {c_min} vs {min_rel}");
    }

    #[test]
    fn a_clip_event_fires_once_when_the_clip_clock_crosses_it() {
        // The stride clip is 0.3 s long; put a release at 0.15 s.
        let mut clip = (*stride_clip()).clone();
        clip.events.push(walker_mocap::Event {
            t: 0.15,
            kind: walker_mocap::EventKind::Release,
            limb: Some(1),
            speed: 9.0,
        });
        let cfg = cfg0();
        let f = standing_fiction();
        let mut c = MocapCtrl::new(Arc::new(clip), &LowerBodyConfig::default());
        let mut fired = Vec::new();
        let mut at = Vec::new();
        for k in 0..60 {
            c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
            for e in c.take_events() {
                fired.push(e);
                at.push(k);
            }
        }
        assert_eq!(fired.len(), 1, "exactly once over the whole clip and its hold");
        assert_eq!(fired[0].limb, Some(1));
        // 0.15 s at 90 Hz is tick ~13; allow a tick of slack either way.
        assert!((12..=15).contains(&at[0]), "fires as the clock reaches 0.15 s, got tick {}", at[0]);
        assert!(c.take_events().is_empty(), "taken events are not returned again");
    }

    #[test]
    fn the_throw_steer_rotates_only_the_releasing_hand_and_only_around_the_release() {
        let mut clip = (*stride_clip()).clone();
        clip.events.push(walker_mocap::Event {
            t: 0.15,
            kind: walker_mocap::EventKind::Release,
            limb: Some(1),
            speed: 9.0,
        });
        for fr in clip.frames.iter_mut() {
            fr.hands = [[0.5, 0.2]; 2];
        }
        let clip = Arc::new(clip);
        let f = standing_fiction();
        let run = |rot_deg: f32| -> Vec<(Vec2, Vec2)> {
            let mut cfg = cfg0();
            cfg.mocap_throw_rot = rot_deg.to_radians();
            cfg.mocap_throw_in = 0.1;
            cfg.mocap_throw_out = 0.1;
            let mut c = MocapCtrl::new(clip.clone(), &LowerBodyConfig::default());
            (0..40)
                .filter_map(|_| {
                    let o = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
                    Some((o.pose.left_hand?.offset, o.pose.right_hand?.offset))
                })
                .collect()
        };
        let (plain, steered) = (run(0.0), run(20.0));
        let ang = |v: Vec2| v.y.atan2(v.x).to_degrees();
        let mut max_turn = 0.0f32;
        for (p, s) in plain.iter().zip(&steered) {
            assert!((p.0 - s.0).length() < 1e-3, "the left hand has no release: untouched");
            assert!((p.1.length() - s.1.length()).abs() < 1e-2, "a rotation keeps the length");
            max_turn = max_turn.max(ang(s.1) - ang(p.1));
        }
        assert!((max_turn - 20.0).abs() < 0.5, "the full rotation is reached at the release: {max_turn}");
        // Rotated toward the floor (y down): a positive angle change.
        assert!(steered.iter().zip(&plain).all(|(s, p)| ang(s.1) - ang(p.1) > -1e-3));
        // Well before the ramp-in the hand is the clip's.
        assert!((plain[0].1 - steered[0].1).length() < 1e-3);
    }

    #[test]
    fn playback_speed_moves_the_firing_time_but_not_the_event() {
        let mut clip = (*stride_clip()).clone();
        clip.events.push(walker_mocap::Event {
            t: 0.15,
            kind: walker_mocap::EventKind::Release,
            limb: Some(1),
            speed: 9.0,
        });
        let mut cfg = cfg0();
        cfg.mocap_speed = 2.0;
        let f = standing_fiction();
        let mut c = MocapCtrl::new(Arc::new(clip), &LowerBodyConfig::default());
        let mut tick = None;
        for k in 0..60 {
            c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
            if !c.take_events().is_empty() {
                tick = Some(k);
                break;
            }
        }
        // Twice as fast: the marker is reached in about half the real time.
        assert!((5..=8).contains(&tick.unwrap()), "got {tick:?}");
    }
}
