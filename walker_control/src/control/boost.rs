use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::{chord_extend, clamp_len, smoothstep01, stance_press};
use super::output::ControlOut;
use super::standing::{REST_LEFT_FOOT, REST_RIGHT_FOOT};
use super::step::Step;

/// The launch (plan §5) — the stand→walk bridge: **tilt forward and gather
/// the feet under the hip.** Two jobs, in parallel, inside the boost cell.
///
/// # Why lean instead of push
/// The deadbeat DCM cannot bootstrap from a dead stop with an upright body:
/// ξ ≈ x_CoM sits under the hip, its first steps merely re-place the feet
/// under the CoM, and nothing falls. The old boost tried to create speed with
/// a skate push (sliding one foot toward under-hip), and the boost stopped
/// pushing entirely once it became a static leaned stance. But the measured
/// handover (`evt104.csv`) exposed the rest-pose geometry: the v10 blueprint
/// stands asymmetric (left foot 33 px BEHIND the hip, right foot 39.5 px
/// AHEAD of it). At handover ξ ≈ hip, so the DCM event lifts the *left*
/// (behind-ξ) foot — and the remaining support is the right foot, 39.5 px
/// AHEAD of ξ: a foot ahead of the capture point tips the body BACKWARD. The
/// first step was committed the wrong way, and the gait fell before it ever
/// had forward velocity.
///
/// # The gather
/// So the boost cell does two things: it tilts the stick AND slides the
/// FRONT foot — the one ahead of the hip in travel, right at +39.5 for an
/// eastward boost — inward to directly under the hip (`boost_gather_ts`
/// seconds, then holds). The back foot never moves (it is already behind the
/// hip, zero drag). At handover the lean has put ξ ahead of BOTH plants, and
/// the gathered front foot is the one ξ crossed most recently — so the DCM
/// event lifts *it* first, a step-in-place, and the remaining support is the
/// back foot 33 px BEHIND ξ: the body is planted to fall FORWARD. Gathering
/// both feet instead would leave ξ near-center on lift, inviting the
/// backward-tip / negative-velocity window the `evt104` trace showed; with
/// the back foot held, a foot is always strictly behind ξ while walking.
///
/// Handover is **command-driven**: the pose holds while the command carries
/// the `boost` flag, so for a script the `boost` cell's duration *is* the
/// gather+lean window (it must exceed `boost_gather_ts`), and a plain `move`
/// cell (or a released keyboard modifier) ends it.
#[derive(Debug, Clone, Copy)]
pub struct BoostStartCtrl {
    pub since: f32,
    /// Front-foot gather progress 0..1: 0 = rest offset, 1 = directly under
    /// the hip (x offset 0, rest depth). Ramps over `boost_gather_ts`. The
    /// back foot holds its rest offset throughout.
    pub gather: f32,
    /// Rig standing hip height (`LowerBodyConfig::hip_height`, vello y-down
    /// px). The support (right) plant is placed this depth below the hip
    /// instead of the blueprint's hardcoded 103 px, so `HIP_HEIGHT` crouches
    /// the launch exactly as it crouches the gait. `<= 0` / non-finite falls
    /// back to the rest depth.
    pub hip_height: f32,
    /// Bone reach (`thigh_len + calf_len`, px). The push-off is clamped to
    /// `reach − chord`, so it can never command a leg past full extension.
    pub reach: f32,
}

impl BoostStartCtrl {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        Self {
            since: 0.0,
            gather: 0.0,
            hip_height: lower.hip_height,
            reach: lower.thigh_len + lower.calf_len,
        }
    }
}

impl Default for BoostStartCtrl {
    fn default() -> Self {
        Self::new(&LowerBodyConfig::default())
    }
}

impl Step for BoostStartCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        self.since += dt.max(0.0);
        // Travel sign: command direction if moving, else facing (a boost
        // always carries a nonzero vx through the machine's entry gate).
        let s = if cmd.vx() != 0.0 {
            cmd.vx().signum()
        } else if facing < 0.0 {
            -1.0
        } else {
            1.0
        };
        // Gather only the FRONT foot (offset pointing along travel) to under
        // the hip — x offset 0, rest depth, chord 103-106 of a 110 leg, a
        // slight fold off the full-extension singularity — then hold. The
        // back foot stays planted at its rest offset; the tilt is unchanged.
        self.gather = (self.since / cfg.boost_gather_ts.max(1e-3)).clamp(0.0, 1.0);
        let gather = |off: Vec2| {
            if off.x * s > 0.0 {
                Vec2::new(off.x * (1.0 - self.gather), off.y)
            } else {
                off
            }
        };
        //
        // The RIGHT foot is the support (stance) foot: it is the v10 FRONT
        // foot for an eastward boost and the one the gather pulls under the
        // hip, so it carries the launch. Flagged stance, its strut is active
        // and it also takes the stance press (`STANCE_DEPTH`) — the same
        // chord-aligned extension `WalkingCtrl` applies — so the launch loads
        // the support leg into the floor instead of standing on a relaxed
        // chord that lets the leaned CoM keep rolling forward.
        //
        // The LEFT foot is the swing foot: it holds its rest offset behind the
        // hip and is placed by the angular joints only. Keeping one foot
        // strictly BEHIND the hip is what makes the handover commit the fall
        // forward, so the back foot stays put — unless the push-off is armed,
        // in which case the back leg is the one that pushes (see below).
        let hip = fiction.hip;
        // Rig hip height: the support plant sits at the commanded standing
        // height below the hip, not the blueprint's hardcoded 103 px, so
        // `HIP_HEIGHT` crouches the launch like it crouches the gait. The
        // whole rest pose shifts by the same amount, which keeps the v10
        // asymmetry (left foot 3 px lower than the right) intact.
        let hip_h = if self.hip_height.is_finite() && self.hip_height > 0.0 {
            self.hip_height
        } else {
            REST_RIGHT_FOOT.y
        };
        // The crouch is EASED, never stepped: the plants are holding the whole
        // body, so a depth step is a chord-velocity kick straight through the
        // struts (see `boost_crouch_ts`). At `since = 0` the pose is the
        // blueprint rest pose, i.e. what the body already has.
        let crouch = smoothstep01(self.since / cfg.boost_crouch_ts.max(1e-3));
        let rest_shift = Vec2::new(0.0, (hip_h - REST_RIGHT_FOOT.y) * crouch);
        let ts = cfg.boost_gather_ts.max(1e-3);
        // --- STEP 1: SQUASH (vertical only) -------------------------------
        // `rest_shift` eases both plant targets toward the hip over
        // `boost_crouch_ts`; nothing moves in x yet, and both feet are support
        // so the crouch pulls the HIP down onto planted feet.
        let left_off = gather(REST_LEFT_FOOT + rest_shift);
        let right_off = gather(REST_RIGHT_FOOT + rest_shift);
        // --- STEP 2: MOVE BOTH FEET BACKWARDS -----------------------------
        // Only after the squash has landed. BOTH plant targets translate
        // backwards along travel by the same amount, so the hips are pushed
        // forward whichever foot carries the load — a single back-foot kick
        // only pushes if that one foot grips (measured: it slid 6 px for 0.6 px
        // of hip travel). Each foot is limited by ITS OWN horizontal reach room
        // `sqrt(reach² − y²) − |x|`: the gathered front foot has ~50 px, the
        // back one only ~15 px at 96 and none at the v10 rest depth, which is
        // why the squash comes first.
        let step2_age = (self.since - cfg.boost_crouch_ts.max(1e-3)).max(0.0);
        let step2 = smoothstep01(step2_age / cfg.boost_kick_ts.max(1e-3));
        let reach = self.reach;
        // The BACK leg is the pusher (`boost_kick`); the FRONT foot is the
        // support and stays put (`boost_kick_front`, default 0). Dragging the
        // support backwards removes what the body is standing on.
        let left_back = REST_LEFT_FOOT.x * s <= 0.0;
        let kick_of = |back: bool| {
            let base = if back {
                cfg.boost_kick
            } else {
                cfg.boost_kick_front
            };
            base * step2
        };
        let push_age = step2_age;
        let push_off = |off: Vec2, kick: f32| {
            let room = (reach * reach - off.y * off.y).max(0.0).sqrt() - off.x.abs();
            let kicked = off + Vec2::new(-s * kick.min(room.max(0.0)), 0.0);
            // `BOOST_PUSH` (default 0) rides on top: extend the kicked chord
            // along itself, which reacts on the hip up-and-forward and lifts the
            // body out of the crouch. Clamped to the reach left too.
            let push = cfg.boost_push.min((reach - kicked.length()).max(0.0))
                * smoothstep01(push_age / cfg.boost_push_ts.max(1e-3));
            chord_extend(kicked, push)
        };
        let left_off = push_off(left_off, kick_of(left_back));
        let right_off = push_off(right_off, kick_of(!left_back));
        // BOTH feet are SUPPORT for the whole launch. A swing-flagged foot
        // rides the idle 1e-2 tether, so the crouch ramp merely lifts it off
        // the floor and the kick then drags it through the air — the back leg
        // must be a stance leg from the entry tick for its strut to carry load.
        let left_stance = true;
        let right_stance = true;
        // Press envelope: `stance_press` peaks at `age = t_stance / 2`, so the
        // launch ramps in over the first half of the gather window and then
        // holds at full depth (`self.since` is clamped, pinning `age`).
        let press_timer = ts - self.since.min(ts * 0.5);
        let depth = cfg.stance_press_depth;
        // Never command a chord past the bone reach: the back leg is already at
        // 111 px of a 110 px leg at the v10 rest depth, and the press adds to it.
        let left_off = clamp_len(
            stance_press(depth, ts, left_stance, press_timer, left_off),
            self.reach,
        );
        let right_off = clamp_len(
            stance_press(depth, ts, right_stance, press_timer, right_off),
            self.reach,
        );
        ControlOut {
            pose: Pose {
                hip,
                left_foot: FootPose {
                    pos: hip + left_off,
                    stance: left_stance,
                },
                right_foot: FootPose {
                    pos: hip + right_off,
                    stance: right_stance,
                },
                facing,
                // No pre-lean: the launch is upright and the KICK supplies the
                // forward drive (`boost_kick`). The old 0.05 rad tilt only
                // bought ~1.8 px of CoM offset and, because the torso target is
                // referenced to the live thigh, it also had to be paid for in
                // pitch. Upright keeps the attitude loop's reference vertical
                // for the whole cell.
                upper_angle: 0.0,
                stance_split: false,
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            // The boost commands no velocity: it is a held pose. Telemetry
            // reads the real forward creep only after the walking handover.
            hip_vel: Vec2::ZERO,
            impulse: None,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::BoostStart,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::BoostStart
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::standing::{REST_LEFT_FOOT, REST_RIGHT_FOOT};
    use crate::control::test_support::*;
    /// The boost's blueprint assertions assume the rig stands at the v10 rest
    /// depth (support foot 103 px below the hip): `HIP_HEIGHT` replaces that
    /// hardcoded depth, and `LowerBodyConfig::default()` is the sandbox's
    /// crouched 90. Pinning the height to the blueprint keeps the geometry
    /// tests on the unmodified rest pose.
    fn boost_lower() -> LowerBodyConfig {
        LowerBodyConfig {
            hip_height: REST_RIGHT_FOOT.y,
            ..LowerBodyConfig::default()
        }
    }

    #[test]
    fn boost_stays_upright_and_gathers_the_feet_under_the_hip() {
        // Kick off: this test is about the gather + the upright torso only.
        // The launch is UPRIGHT (the kick supplies the forward drive) and the
        // FRONT foot slides from its rest offset to directly under the hip over
        // `boost_gather_ts`, then holds. Both feet are support; a held pose
        // commands no hip velocity.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0; // step two has its own test
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        assert_eq!(out.mode, LocoMode::BoostStart);
        assert_eq!(out.pose.hip, f.hip, "frame anchored at measured hip");
        assert_eq!(
            out.pose.upper_angle, 0.0,
            "the launch is upright — the kick is the drive"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true),
            "both feet are support: the back leg must be loaded before it kicks"
        );
        assert_eq!(out.hip_vel, Vec2::ZERO, "a held pose commands no velocity");
        // Tick 1 starts from the rest offsets and the FRONT foot (right, +x
        // travel) creeps inward; one more tick moves it <1 px toward hip x,
        // depth unchanged. The BACK foot (left) never moves.
        let o1 = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let r0 = out.pose.right_foot.pos.x - f.hip.x;
        let r1 = o1.pose.right_foot.pos.x - f.hip.x;
        assert!(r0 < 40.0 && r0 > 38.0, "starts near the rest offset: {r0}");
        assert!(
            r1 < r0 && r0 - r1 < 1.5,
            "front foot gathering inward ~1 px/tick: {r0} -> {r1}"
        );
        assert_eq!(
            o1.pose.right_foot.pos.y,
            f.hip.y + REST_RIGHT_FOOT.y,
            "depth held at the rest depth"
        );
        assert!(
            (o1.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "back foot stays at its rest offset (chord clamped to the reach): {:?}",
            o1.pose.left_foot.pos - f.hip
        );

        // Hold for the gather window + slack: the FRONT foot (right, +x travel)
        // converges UNDER the hip (x offset 0, rest depth), the BACK foot stays
        // at its rest offset, and the pose then never changes.
        let mut last = out;
        for _ in 0..300 {
            last = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        assert!(
            (last.pose.right_foot.pos.x - f.hip.x).abs() < 0.01,
            "front foot directly under the hip: {:?}",
            last.pose.right_foot.pos.x
        );
        assert_eq!(
            last.pose.right_foot.pos.y,
            f.hip.y + REST_RIGHT_FOOT.y,
            "gathered at the rest depth (chord 103 of 110: a fold, off the singularity)"
        );
        assert!(
            (last.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "back foot stays at its rest offset (chord clamped to the reach)"
        );
        let settled = last;
        for _ in 0..60 {
            let o = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
            assert_eq!(o.pose.left_foot.pos, settled.pose.left_foot.pos);
            assert_eq!(o.pose.right_foot.pos, settled.pose.right_foot.pos);
            assert_eq!(o.pose.upper_angle, settled.pose.upper_angle);
        }
    }

    #[test]
    fn boost_gathers_the_front_foot_toward_the_command_travel_sign() {
        // A -x launch gathers the other foot: the FRONT foot (the offset
        // pointing along travel) moves under the hip, the back foot never does.
        // The torso stays upright either way; the step-two translation is off
        // here so the gather is what is measured.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0;
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let west = Command {
            dir: Vec2::new(-1.0, 0.0),
            speed: 120.0,
            boost: true,
            jump: false,
            mocap: false,
        };
        let mut out = c.step(&west, &f, &cfg, dt, 1.0);
        assert_eq!(
            out.pose.upper_angle, 0.0,
            "upright in both travel directions"
        );
        for _ in 0..300 {
            out = c.step(&west, &f, &cfg, dt, 1.0);
        }
        assert!(
            (out.pose.left_foot.pos.x - f.hip.x).abs() < 0.01,
            "westward: the left foot is the front foot, it gathers: {:?}",
            out.pose.left_foot.pos.x
        );
        let back = out.pose.right_foot.pos - f.hip;
        assert!(
            (back - REST_RIGHT_FOOT).length() < 0.5,
            "the back foot (right) stays at its rest offset (chord clamped to \
             the reach): {back:?}"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true),
            "both feet are support, independent of travel"
        );
    }

    #[test]
    fn boost_applies_the_stance_press_to_the_right_foot_only() {
        // `STANCE_DEPTH` in the launch: the support (right) foot's chord is
        // extended along its own hip->foot direction, exactly like a walking
        // stance, while the swing (left) foot is left untouched and the press
        // ramps in (no step) over the first half of the gather window.
        let mut cfg = ControlConfig::default();
        cfg.stance_press_depth = 4.0;
        cfg.boost_kick = 0.0; // the press alone (no step-two translation)
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let first_r = first.pose.right_foot.pos - f.hip;
        let gathered_first = Vec2::new(
            REST_RIGHT_FOOT.x * (1.0 - dt / cfg.boost_gather_ts),
            REST_RIGHT_FOOT.y,
        );
        assert!(
            (first_r.length() - gathered_first.length()).abs() < 1.0,
            "the press ramps in rather than stepping: {first_r:?}"
        );

        // Hold through the full gather window: the gather lands under the hip
        // at rest depth, and the press adds exactly `depth` px along the chord.
        let mut out = first;
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip;
        assert!(right.x.abs() < 0.01, "gathered under the hip: {right:?}");
        assert!(
            (right.length() - (REST_RIGHT_FOOT.y.abs() + 4.0)).abs() < 0.01,
            "support chord pressed by STANCE_DEPTH: {right:?}"
        );
        assert!(right.y > 0.0, "the press extends away from the hip");
        // The back foot is a support foot too, so it takes the press — and its
        // chord is clamped to the reach (111 px + press would be 115 of 110).
        assert!(out.pose.left_foot.stance);
        assert!(
            (out.pose.left_foot.pos - f.hip).length()
                <= boost_lower().thigh_len + boost_lower().calf_len + 1e-3,
            "the back chord is pressed only up to the reach"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true)
        );

        // Depth 0 (the default) keeps the gathered chord bit-identical.
        let mut plain = ControlConfig::default();
        plain.boost_kick = 0.0;
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        }
        let gathered = g.pose.right_foot.pos - f.hip;
        assert!(
            (gathered.length() - REST_RIGHT_FOOT.y.abs()).abs() < 0.01,
            "depth 0 keeps the gathered chord: {gathered:?}"
        );
    }

    #[test]
    fn boost_crouches_the_support_plant_to_the_configured_hip_height() {
        // `HIP_HEIGHT` reaches the launch: a lower standing height deepens the
        // gather (feet closer to the hip) while the v10 x offsets and the 3 px
        // left/right depth skew are preserved. An unseeded (zero) height falls
        // back to the blueprint depth. The kick is off here so this test sees
        // the crouch alone.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0;
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let mut c = BoostStartCtrl::new(&low);
        let mut out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip;
        let left = out.pose.left_foot.pos - f.hip;
        assert!(right.x.abs() < 0.01, "gathered under the hip: {right:?}");
        assert!(
            (right.y - 96.0).abs() < 1e-3,
            "the support plant depth IS the hip height: {right:?}"
        );
        assert!(
            (left.y - 99.0).abs() < 1e-3,
            "the 3 px blueprint skew is kept: {left:?}"
        );
        assert!(
            (left.x - REST_LEFT_FOOT.x).abs() < 1e-3,
            "the back foot's x offset never changes: {left:?}"
        );

        // Zero / unseeded height: the rest depth, exactly as before.
        let mut zero = boost_lower();
        zero.hip_height = 0.0;
        let mut c0 = BoostStartCtrl::new(&zero);
        let mut g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        assert!(
            (g.pose.right_foot.pos.y - (f.hip.y + REST_RIGHT_FOOT.y)).abs() < 1e-3,
            "an unseeded height falls back to the blueprint depth"
        );
    }

    #[test]
    fn boost_eases_into_the_crouch_instead_of_stepping_it() {
        // A squash applied as a step yanks a planted chord (measured: a 5 px
        // step at HIP_HEIGHT=98 moved the hip 7→31 px/s down and −11→−61 px/s
        // BACKWARD in ONE tick, and the launch then never released). The depth
        // must ramp out of the rest pose the body already has.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 98.0;
        let mut c = BoostStartCtrl::new(&low);
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let d0 = first.pose.right_foot.pos.y - f.hip.y;
        assert!(
            (d0 - REST_RIGHT_FOOT.y).abs() < 0.5,
            "no depth step on the entry tick: {d0}"
        );
        let mut out = first;
        let ticks = ((cfg.boost_crouch_ts * 1.5) / dt) as usize;
        for _ in 0..ticks {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let d1 = out.pose.right_foot.pos.y - f.hip.y;
        assert!(
            (d1 - 98.0).abs() < 0.02,
            "the crouch arrives at the rig hip height: {d1}"
        );
    }

    #[test]
    fn boost_push_extends_the_back_chord_up_to_the_reach_left() {
        // `BOOST_PUSH` extends the BACK (left, −x travel) leg along its own
        // hip→foot chord and flags it stance so its strut can push. The
        // extension is clamped to `thigh + calf − chord`: at the v10 rest
        // depth the back leg already sits at 111 px of a 110 px leg, so there
        // is no room to push until the crouch has bought some.
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0; // this test is about the chord extension alone
        cfg.boost_push = 20.0; // deliberately more than the headroom
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&low);
        let mut out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let left = out.pose.left_foot.pos - f.hip;
        let reach = low.thigh_len + low.calf_len;
        assert!(
            (left.length() - reach).abs() < 0.01,
            "clamped to the reach left: {} of {reach}",
            left.length()
        );
        let crouched = REST_LEFT_FOOT.y + 96.0 - REST_RIGHT_FOOT.y;
        assert!(
            (left.y / left.x - crouched / REST_LEFT_FOOT.x).abs() < 1e-4,
            "the push keeps the chord's own direction: {left:?}"
        );
        assert!(out.pose.left_foot.stance, "the pushing leg must be stance");
        // `BOOST_PUSH` extends BOTH chords along themselves (it is applied after
        // the step-two translation), so both land on the reach here.
        let right = out.pose.right_foot.pos - f.hip;
        assert!(
            (right.length() - reach).abs() < 0.01,
            "the front chord is extended to the reach too: {right:?}"
        );
        // Off (the default): both feet stay at their rest offsets.
        let plain = ControlConfig::default();
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        }
        assert!(
            g.pose.left_foot.stance,
            "both feet are support in the launch"
        );
        assert!(
            (g.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "no push ⇒ the back foot is the rest offset (chord clamped to reach)"
        );
    }

    #[test]
    fn boost_squashes_first_then_pushes_the_back_foot() {
        // Two steps, in this order: (1) squash vertically — both depths ease
        // toward `hip_height`, nothing moves in x; (2) the BACK foot translates
        // backwards along travel, so its leg extends behind the body and the
        // reaction pushes the hips forward (100 % of that displacement is
        // forward travel). The FRONT foot is the support and does not move:
        // dragging it backwards removes what the body is standing on.
        let cfg = ControlConfig::default(); // kick 15 px, ramp 0.04 s
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let reach = low.thigh_len + low.calf_len;
        // Step 1 only: one tick after entry, before the squash has landed, the
        // plants have not moved in x at all.
        let mut c = BoostStartCtrl::new(&low);
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let r0 = first.pose.right_foot.pos - f.hip;
        let l0 = first.pose.left_foot.pos - f.hip;
        assert!(
            r0.x > 38.0 && (l0.x - REST_LEFT_FOOT.x).abs() < 1.0,
            "step 1 is vertical only: no plant has been translated backwards \
             yet (only the gather has started): {r0:?} {l0:?}"
        );

        // Both steps settled.
        let mut out = first;
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip; // front foot (gathered)
        let left = out.pose.left_foot.pos - f.hip; // back foot
        assert!(
            right.x.abs() < 0.02,
            "the front foot is the support and stays under the hip: {right:?}"
        );
        assert!(
            left.x < REST_LEFT_FOOT.x - 14.0,
            "the back foot is driven well behind its rest offset (clamped to its \
             own ~15 px of room): {left:?}"
        );
        assert!(
            left.length() <= reach + 1e-3 && right.length() <= reach + 1e-3,
            "neither chord is commanded past the reach: {} {}",
            left.length(),
            right.length()
        );
        assert!(
            (right.y - 96.0).abs() < 0.02 && (left.y - 99.0).abs() < 0.02,
            "the squash depths survive step 2: {right:?} {left:?}"
        );
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "both legs are support through both steps"
        );

        // No squash, no reach room: step 2 cannot move the back foot at all.
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let back = g.pose.left_foot.pos - f.hip;
        assert!(
            (back - REST_LEFT_FOOT).length() < 1.5,
            "no room ⇒ the back foot cannot translate: {back:?}"
        );
        // …and the front (support) foot never moves in x, squash or not.
        let front = g.pose.right_foot.pos - f.hip;
        assert!(
            front.x.abs() < 1.0,
            "the front foot is support: it does not translate: {front:?}"
        );
    }
}
