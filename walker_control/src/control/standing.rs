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
/// last commanded offsets into the rest shape over the settle window
/// [`ControlConfig::stand_settle_ts`](super::config::ControlConfig::stand_settle_ts)
/// (fallback [`STAND_SETTLE_TS`]): the walk hands off a squat with the feet close
/// together, and applying the rest splay in one tick is a body velocity spike
/// (see the constant).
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
    /// Whether the spawn entry was captured. The quiet rest ([`rest_offsets`]
    /// at the gait's walk depth) is shorter than the fully-extended spawn
    /// stance, so `new()` must ease into it from the measured feet rather than
    /// command a 14 px fold on the first tick (which unloads the feet: measured
    /// grounded 0.95 → 0.79 while the body drops). With the hardcoded rest this
    /// stays `true` from construction and the pose is bit-identical.
    seeded: bool,
    /// Persistent leg offsets to hold instead of the rest stance
    /// ([`StandingCtrl::holding_from`]). Used for a mocap → standing handoff so
    /// the clip's exit stance is preserved instead of easing to the hardcoded
    /// right-ahead rest.
    hold: Option<[Vec2; 2]>,
}

/// v10 rest offsets under `P3`, px at spawn scale 0.5 (y-down: +y is below).
pub(super) const REST_LEFT_FOOT: Vec2 = Vec2::new(-33.0, 106.0);
pub(super) const REST_RIGHT_FOOT: Vec2 = Vec2::new(39.5, 103.0);

/// The rest stance this controller should hold, given the config.
///
/// Quiet standing holds the **same squat the gait walks at**
/// (`ControlConfig::walk_hip_height`), keeping the blueprint's x spread. The
/// hardcoded v10 offsets ([`REST_LEFT_FOOT`] / `REST_RIGHT_FOOT`) stood at full
/// leg extension (hip ≈ 103 px over the feet, chord ≈ reach); the walk and every
/// mocap clip's ready pose (`mocap_ready_height`, 88) are squashed, so standing
/// at extension made the body fold down on the first step and unfold on a
/// stop/clip hand-back — a height pop at every transition, and the unstable
/// entry a re-pressed clip inherited. Asking for the walk depth instead makes
/// standing the squashed neutral: legs slightly bent, a real fold the strut
/// pushes against, and no height change entering or leaving a clip.
///
/// `walk_hip_height <= 0` falls back to the hardcoded v10 rest (a safety net for
/// a host that zeroes the gait depth). Shortening the chord is done by raising
/// the commanded foot y toward the hip along its own axis, so the x spread is
/// untouched.
pub(super) fn rest_offsets(cfg: &ControlConfig) -> [Vec2; 2] {
    if cfg.walk_hip_height > 0.0 {
        [
            Vec2::new(REST_LEFT_FOOT.x, cfg.walk_hip_height),
            Vec2::new(REST_RIGHT_FOOT.x, cfg.walk_hip_height),
        ]
    } else {
        [REST_LEFT_FOOT, REST_RIGHT_FOOT]
    }
}

/// Seconds a walk→stand handoff takes to ease the commanded leg pose into the
/// rest stance.
///
/// The walk hands off its squat with the feet close together; asking the strut
/// servo for the rest splay in one tick delivers it as a velocity spike on the
/// body (measured `P3vy −859 px/s`, a 50 px pop right after every stop). Easing
/// it over this window *is* the stand-up, and keeps the servo inside its rate
/// envelope. Since the rest sits at `walk_hip_height` this is an x-splay only;
/// the default is 0.15 s (see [`ControlConfig::stand_settle_ts`](super::config::ControlConfig::stand_settle_ts)),
/// the measured floor that keeps the stop spike under ~40 px/s while halving
/// the wait before a re-pressed clip repeats. This constant is only the fallback
/// when the config field is `<= 0`.
const STAND_SETTLE_TS: f32 = 0.15;

impl StandingCtrl {
    pub fn new(_lower: &walker_math::LowerBodyConfig) -> Self {
        Self {
            since: 0.0,
            entry: None,
            settle_t: 0.0,
            seeded: false,
            hold: None,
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
            seeded: true,
            hold: None,
        }
    }

    /// A standing controller that holds the previous mode's last commanded leg
    /// offsets instead of easing into the rest stance. Used after a mocap clip:
    /// the clip can end in a lunge or staggered stance, and easing both feet to
    /// the hardcoded right-ahead rest while they are loaded produces a hop.
    pub fn holding_from(offsets: [Vec2; 2]) -> Self {
        Self {
            since: 0.0,
            entry: None,
            settle_t: 0.0,
            seeded: true,
            hold: Some(offsets),
        }
    }
}

impl Step for StandingCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if dt > 0.0 {
            self.since += dt;
        }
        // The rest stance is the hardcoded v10 pose, or the squashed neutral the
        // config asks for (see `rest_offsets`), unless a previous mode handed off
        // an explicit stance to hold (`holding_from`).
        let [rest_left, rest_right] = self.hold.unwrap_or_else(|| rest_offsets(cfg));
        // On the first tick of a squashed rest, start from the measured feet so
        // the spawn eases into the shorter stance instead of commanding the fold
        // in one step (`StandingCtrl::new` is also reached on a mode fallback, so
        // a `settling_from` entry is not the only continuous start).
        if !self.seeded {
            self.seeded = true;
            let eps = 1e-3;
            let squashed = (rest_left != REST_LEFT_FOOT) || (rest_right != REST_RIGHT_FOOT);
            if squashed && self.entry.is_none() {
                let entry = [
                    fiction.feet[0].pos - fiction.hip,
                    fiction.feet[1].pos - fiction.hip,
                ];
                // Only if the measured stance actually differs from the target;
                // an already-squashed body (a second clip falling back to Standing
                // through `new`) should not schedule a no-op settle.
                if (entry[0] - rest_left).length() > eps || (entry[1] - rest_right).length() > eps {
                    self.entry = Some(entry);
                }
            }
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
        // The settle window: the config's `stand_settle_ts` when set, else the
        // measured `STAND_SETTLE_TS`. `<= 0` steps instantly (the old pop).
        let settle_ts = if cfg.stand_settle_ts > 0.0 {
            cfg.stand_settle_ts
        } else {
            STAND_SETTLE_TS
        };
        let (left_off, right_off) = match self.entry {
            None => (rest_left, rest_right),
            Some(entry) => {
                let e = smoothstep01(self.settle_t / settle_ts);
                self.settle_t += dt.max(0.0);
                if e >= 1.0 {
                    self.entry = None;
                }
                (entry[0].lerp(rest_left, e), entry[1].lerp(rest_right, e))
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
        // zone — no feedback, no sag walk-away. Exercised with the v10 rest
        // (zero gait depth), which `rest_offsets` falls back to.
        let cfg = ControlConfig {
            walk_hip_height: 0.0,
            ..ControlConfig::default()
        };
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
        // and the rest stance keeps the gait depth but the wide x spread.
        // Emitting the splay in one tick spikes the body (P3vy -859 px/s). The
        // settle must be gradual.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let entry = [Vec2::new(10.0, 88.0), Vec2::new(-10.0, 88.0)];
        let rest = rest_offsets(&cfg);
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
        // The rest stance holds the gait's walk depth and keeps the x spread.
        let off = rest_offsets(&ControlConfig::default());
        let depth = ControlConfig::default().walk_hip_height;
        assert_eq!(
            off,
            [Vec2::new(-33.0, depth), Vec2::new(39.5, depth)],
            "the quiet stance holds the walk depth"
        );
        // A zero gait depth falls back to the hardcoded v10 rest.
        let zeroed = ControlConfig {
            walk_hip_height: 0.0,
            ..ControlConfig::default()
        };
        assert_eq!(rest_offsets(&zeroed), [REST_LEFT_FOOT, REST_RIGHT_FOOT]);
    }

    #[test]
    fn a_squashed_stand_eases_in_from_the_measured_feet() {
        // `new()` with a squashed rest must not command the shorter stance in
        // one tick: it seeds from the measured feet and settles like a handoff.
        let cfg = ControlConfig::default();
        let rest = rest_offsets(&cfg);
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = StandingCtrl::new(&walker_math::LowerBodyConfig::default());
        let first = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        let off = |o: &ControlOut| {
            [
                o.pose.left_foot.pos - o.pose.hip,
                o.pose.right_foot.pos - o.pose.hip,
            ]
        };
        // The measured feet are the fully-extended stance (≈106/103 below the hip),
        // so the first tick continues from there instead of jumping to 88.
        let o0 = off(&first);
        assert!(
            o0[0].y > 100.0 && o0[1].y > 97.0,
            "the first tick starts at the measured stance, not the squashed rest: {o0:?}"
        );
        // Over the settle it reaches the squashed rest and stays.
        let mut last = o0;
        for _ in 0..((STAND_SETTLE_TS / (1.0 / 90.0)).ceil() as usize + 2) {
            last = off(&c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0));
        }
        assert!(
            (last[0] - rest[0]).length() < 1e-3,
            "settles to the squashed rest: {last:?} vs {rest:?}"
        );
        assert!((last[1] - rest[1]).length() < 1e-3);
    }

    #[test]
    fn holding_from_preserves_the_exit_stance_instead_of_splaying_to_rest() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let entry = [Vec2::new(52.0, 88.0), Vec2::new(-18.0, 88.0)];
        assert_ne!(
            entry,
            rest_offsets(&cfg),
            "the fixture must differ from the hardcoded rest"
        );
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(52.0, -52.0), Vec2::new(-18.0, -52.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = StandingCtrl::holding_from(entry);
        for _ in 0..30 {
            let out = c.step(&Command::default(), &f, &cfg, dt, 1.0);
            let offs = [
                out.pose.left_foot.pos - out.pose.hip,
                out.pose.right_foot.pos - out.pose.hip,
            ];
            assert_eq!(
                offs, entry,
                "the handed-off stance is held, not splayed to rest"
            );
            assert!(out.pose.left_foot.stance && out.pose.right_foot.stance);
        }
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
