use glam::Vec2;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::smoothstep01;
use super::output::ControlOut;
use super::step::Step;

/// Balanced quiet stance: the **v10 rest pose**, hardcoded.
///
/// # The pose is translation-invariant, so only offsets matter
/// The actuate layer never reads a world position: it consumes only the
/// hip→foot chord (IK knee), the hip→knee→foot angle (knee joint), and the
/// `P3→P2` axis rotated by `upper_angle` (hip joint). The hip particle is free
/// (no position constraint). So `pose.hip` can be anything — moving it in world
/// space changes *nothing*. What actuates the legs is the **shape**: the two
/// hip→foot offset vectors and the lean.
///
/// That is why this controller feeds **no physics feedback**: every value it
/// emits is a constant offset from the blueprint's rest pose. Reading the
/// measured hip or feet here would close a loop and let a sag walk away.
///
/// # The constants
/// Taken from `v10.character.json` (SVG units, then × 0.5 spawn scale), all
/// measured from `P3` (the hip):
///
/// | particle | SVG offset from `P3` | scale-0.5 px |
/// |---|---|---|
/// | `P2` (waist ref) | `( 0.0, −70.0)` | `( 0.0, −35.0)` |
/// | `P40` (L knee) | `(−33.0, 106.0)` | `(−16.5, 53.0)` |
/// | `P41` (R knee) | `( 39.0, 103.0)` | `( 19.5, 51.5)` |
/// | `PLLL` (L foot) | `(−66.0, 212.0)` | `(−33.0, 106.0)` |
/// | `PRLL` (R foot) | `( 79.0, 206.0)` | `( 39.5, 103.0)` |
///
/// Note the rest leg is **fully extended** (hip→foot ≈ 111 px ≈
/// `thigh + calf`), not a bent-knee drop pose: that is what the rig stands on
/// with no actuation at all. Commanding any shorter chord asks the knee to fold
/// against two rigid distance bones, which is what collapsed the stance.
///
/// # Handoff
/// [`StandingCtrl::new`] emits that rest shape immediately (spawn). A walk→stand
/// handoff uses [`StandingCtrl::settling_from`], which eases the previous mode's
/// last commanded offsets into the rest shape over [`STAND_SETTLE_TS`]: the walk
/// hands off a squat with the feet close together, and snapping to the long,
/// wide rest stance in one tick is a body velocity spike (see the constant).
#[derive(Debug, Clone, Copy)]
pub struct StandingCtrl {
    /// Seconds spent standing (telemetry; also lets later hysteresis gates read
    /// a settle time).
    pub since: f32,
    /// Leg pose the previous mode was commanding when Standing took over.
    /// `None` = emit the rest stance immediately (spawn / already settled).
    entry: Option<[Vec2; 2]>,
    /// Seconds spent easing [`Self::entry`] into the rest stance.
    settle_t: f32,
}

/// v10 rest offsets under `P3`, px at spawn scale 0.5 (y-down: +y is below).
pub(super) const REST_LEFT_FOOT: Vec2 = Vec2::new(-33.0, 106.0);
pub(super) const REST_RIGHT_FOOT: Vec2 = Vec2::new(39.5, 103.0);

/// Seconds a walk→stand handoff takes to ease the commanded leg pose into the
/// rest stance.
///
/// The walk hands off its squat: feet ~26 px apart at ~88 px below the hip. The
/// rest stance is ~72 px apart at ~104 px. Asking the strut servo for ~18 px of
/// extension **and** ~45 px of splay in one tick delivers both as a velocity
/// spike on the body (measured `P3vy −859 px/s`, a 50 px pop right after every
/// stop). Easing it over this window *is* the stand-up, and keeps the servo
/// inside its rate envelope.
const STAND_SETTLE_TS: f32 = 0.30;

impl StandingCtrl {
    pub fn new(_lower: &walker_math::LowerBodyConfig) -> Self {
        Self {
            since: 0.0,
            entry: None,
            settle_t: 0.0,
        }
    }

    /// A standing controller that starts from the leg pose the previous mode was
    /// commanding and eases it into the rest stance over [`STAND_SETTLE_TS`].
    ///
    /// `entry` is the previous controller's last emitted `hip → foot` offsets —
    /// the pose the actuator was already following — so the handoff is
    /// continuous in the servo's target and the stand-up becomes a gradual
    /// extension/splay instead of a one-tick step.
    pub fn settling_from(entry: [Vec2; 2]) -> Self {
        Self {
            since: 0.0,
            entry: Some(entry),
            settle_t: 0.0,
        }
    }
}

impl Step for StandingCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        _cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if dt > 0.0 {
            self.since += dt;
        }
        // Anchor the frame at the measured hip so the *world* pose is right, but
        // emit only offsets: the shape is the v10 rest pose (or eases into it
        // for a handoff settle), so the emitted joint rests coincide with the
        // rest pose and land in actuate's dead zone. The body then stands on its
        // own rigid bones, exactly as it does with no actuation at all.
        //
        // A handoff starts at the previous mode's last commanded offsets and
        // eases to the rest shape over `STAND_SETTLE_TS`. The entry is captured
        // ONCE, so this is a scheduled stand-up, not a feedback loop: after the
        // settle the controller is the constant rest pose again.
        let (left_off, right_off) = match self.entry {
            None => (REST_LEFT_FOOT, REST_RIGHT_FOOT),
            Some(entry) => {
                let e = smoothstep01(self.settle_t / STAND_SETTLE_TS);
                self.settle_t += dt.max(0.0);
                if e >= 1.0 {
                    self.entry = None;
                }
                (
                    entry[0].lerp(REST_LEFT_FOOT, e),
                    entry[1].lerp(REST_RIGHT_FOOT, e),
                )
            }
        };
        let hip = fiction.hip;
        let left_foot = hip + left_off;
        let right_foot = hip + right_off;

        ControlOut {
            pose: Pose {
                hip,
                left_foot: FootPose {
                    pos: left_foot,
                    stance: fiction.feet[0].touching,
                },
                right_foot: FootPose {
                    pos: right_foot,
                    stance: fiction.feet[1].touching,
                },
                facing,
                // The rest pose's `P3→P2` axis is straight up (offset
                // `(0, −35)`), so the attitude command is upright.
                upper_angle: 0.0,
                stance_split: false,
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            hip_vel: Vec2::ZERO,
            impulse: None,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Standing,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Standing
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;
    #[test]
    fn standing_emits_the_hardcoded_v10_rest_offsets() {
        // The frame is the v10 rest pose: constant offsets under the measured
        // `P3`, identical whatever the measured feet do and whether grounded.
        // This is what makes the emitted joint rests land in actuate's dead
        // zone — no feedback, no sag walk-away.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        for touching in [[true, true], [false, false]] {
            let f = fiction(
                Vec2::new(3.0, -120.0),
                [Vec2::new(-45.0, -11.0), Vec2::new(12.0, -80.0)],
                touching,
                0.0,
                Vec2::new(11.0, -7.0),
            );
            let mut c = StandingCtrl::new(&walker_math::LowerBodyConfig::default());
            let out = c.step(&Command::default(), &f, &cfg, dt, 1.0);
            assert_eq!(out.mode, LocoMode::Standing);
            assert_eq!(
                out.pose.hip, f.hip,
                "anchor: measured hip (world placement)"
            );
            assert_eq!(
                out.pose.left_foot.pos,
                f.hip + REST_LEFT_FOOT,
                "left foot is the hardcoded P3→PLLL offset"
            );
            assert_eq!(
                out.pose.right_foot.pos,
                f.hip + REST_RIGHT_FOOT,
                "right foot is the hardcoded P3→PRLL offset"
            );
            assert_eq!(out.pose.left_foot.stance, touching[0]);
            assert_eq!(out.pose.right_foot.stance, touching[1]);
            assert_eq!(out.pose.upper_angle, 0.0, "the rest P3→P2 axis is upright");
            assert_eq!(out.pose.facing, 1.0);
            assert!(out.debug.is_none(), "no gait internals in standing");
        }
    }

    #[test]
    fn a_handoff_settles_into_the_rest_pose_instead_of_snapping() {
        // QA: the walk hands off a squat (feet ~26 px apart at an 88 px depth)
        // and the rest stance is ~72 px apart at ~104 px. Emitting that in one
        // tick spikes the body (P3vy −859 px/s). The settle must be gradual.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let entry = [Vec2::new(10.0, 88.0), Vec2::new(-10.0, 88.0)];
        let rest = [REST_LEFT_FOOT, REST_RIGHT_FOOT];
        let mut c = StandingCtrl::settling_from(entry);
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-10.0, -52.0), Vec2::new(10.0, -52.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let offs = |out: &ControlOut| {
            [
                out.pose.left_foot.pos - out.pose.hip,
                out.pose.right_foot.pos - out.pose.hip,
            ]
        };

        // Tick 0 continues the handoff pose exactly — no step.
        let first = c.step(&Command::default(), &f, &cfg, dt, 1.0);
        assert_eq!(offs(&first), entry, "the handoff is continuous");

        // Every tick approaches the rest shape and never overshoots; after the
        // settle window the emitted offsets ARE the rest stance.
        let mut prev = entry;
        let ticks = (STAND_SETTLE_TS / dt).ceil() as usize + 1;
        for _ in 0..ticks {
            let cur = offs(&c.step(&Command::default(), &f, &cfg, dt, 1.0));
            for i in 0..2 {
                assert!(
                    (cur[i] - rest[i]).length() <= (prev[i] - rest[i]).length() + 1e-4,
                    "the ease must approach the rest offset"
                );
            }
            prev = cur;
        }
        assert_eq!(prev, rest, "the settle lands on the v10 rest stance");
        let after = c.step(&Command::default(), &f, &cfg, dt, 1.0);
        assert_eq!(offs(&after), rest, "and stays there");
    }

    #[test]
    fn the_rest_offsets_match_the_v10_blueprint_at_scale_half() {
        // Regression guard on the hardcoded numbers: blueprint SVG offsets
        // scaled by the 0.5 spawn factor.
        assert_eq!(REST_LEFT_FOOT, Vec2::new(-33.0, 106.0));
        assert_eq!(REST_RIGHT_FOOT, Vec2::new(39.5, 103.0));
    }

    #[test]
    fn control_out_carries_the_pose_and_the_actuator_never_sees_the_rest() {
        // `pose` is a field, not a copy: the ControlOut IS what actuate reads,
        // and hip_vel/mode/debug sit beside it where actuate cannot reach them.
        let out = ControlOut {
            pose: Pose {
                hip: Vec2::new(4.0, -140.0),
                left_foot: FootPose {
                    pos: Vec2::new(-10.0, -90.0),
                    stance: true,
                },
                right_foot: FootPose {
                    pos: Vec2::new(10.0, -90.0),
                    stance: false,
                },
                facing: 1.0,
                upper_angle: 0.1,
                stance_split: true,
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            hip_vel: Vec2::new(50.0, 0.0),
            impulse: None,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Standing,
            debug: None,
        };
        assert_eq!(out.pose.hip, Vec2::new(4.0, -140.0));
        assert_eq!(out.pose.left_foot.pos, Vec2::new(-10.0, -90.0));
        assert!(out.pose.left_foot.stance);
        assert!(!out.pose.right_foot.stance);
        assert_eq!(out.pose.facing, 1.0);
        assert_eq!(out.pose.upper_angle, 0.1);
        assert_eq!(
            out.hip_vel.x, 50.0,
            "velocity is beside the pose, not in it"
        );
    }
}
