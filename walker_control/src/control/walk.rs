use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::{smootherstep01, smoothstep01};
use super::output::ControlOut;
use super::step::Step;

/// Simple gait phase. Only the feet are scheduled; the body is driven by
/// [`ControlOut::torso_accel`], and the stance legs hold it up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WalkPhase {
    /// Both feet pinned to their world x. The next swing starts after
    /// [`ControlConfig::walk_double_ts`] (plus the squat ramp on the first one).
    DoubleSupport,
    /// One foot is in the air, moving to its next plant.
    Swing,
}

/// Jump-during-walk sub-state. The hop runs **inside** the walk — the torso
/// servo and the foot schedule resume after landing — instead of being handed
/// to the scripted stroke, so horizontal speed is never given up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WalkHop {
    /// Intent latched. The normal gait keeps running until both feet are
    /// planted (double support): then the stance chords are vertical enough
    /// that lengthening them pushes the hip straight up.
    Wait,
    /// Both feet stance-pinned, chords lengthening from the walking squat
    /// toward full reach — the power stroke.
    Push,
    /// Stance off; the feet ride the measured hip at the launch offsets.
    Fly,
}

/// Power-stroke duration, s. Short on purpose — the launch is the chord
/// lengthening speed (`Δdepth / this`) handed to the body at release, and that
/// is nearly the whole hop (see `2.csv`: the walking squat is already ~16 px
/// below standing, so extending it back is a real push).
const HOP_PUSH_TS: f32 = 0.08;
/// Leave this much chord unused at full reach so the knee IK never asks for
/// ≥ full extension (the `acos` singularity).
const HOP_REACH_MARGIN: f32 = 2.0;
/// Safety cap on flight, s, so a push that never leaves the ground still lands.
const HOP_FLY_CAP: f32 = 0.6;

/// The **simple force-driven walk**.
///
/// The architecture is deliberately split:
///
/// - **Torso**: a horizontal velocity servo (`walk_force_kp`) emits
///   [`ControlOut::torso_accel`], applied by `actuate_stage` as an impulse to
///   `P2` and `P3` together. The upright couple therefore never sees a spine
///   error and does not eat the drive as a lean.
/// - **Legs**: only two jobs — hold the body up (the hip↔foot strut + knee
///   triangle) and place feet. A stance foot is pinned in **world x**; the
///   swing foot arcs to a lead computed from the measured speed. There is no
///   DCM/capture-point law: the torso servo regulates speed, the feet keep the
///   support under it.
/// - **Squat**: the commanded depth eases from the entry depth to
///   [`ControlConfig::walk_hip_height`] so the stance leg has horizontal reach.
///   At full extension a pinned foot + rigid strut leaves the hip no horizontal
///   travel at all, so the squat is a precondition, not a style choice.
///
/// The controller integrates only schedule state (phase clock, pins, swing
/// endpoints) and reads the body through [`Fiction`] — Law 2.
#[derive(Debug, Clone)]
pub struct WalkingCtrl {
    /// Swing duration, seconds (from [`LowerBodyConfig::swing_duration_ts`]).
    swing_ts: f32,
    /// Swing foot lift, px (from [`LowerBodyConfig::step_height`]).
    step_height: f32,
    /// Full leg reach `thigh_len + calf_len`, px.
    reach: f32,

    seeded: bool,
    /// Seconds since the gait began (squat + force ramp clock).
    since: f32,
    /// Measured hip→foot depth at entry, evaluated into the squat.
    entry_depth: f32,

    phase: WalkPhase,
    timer: f32,
    /// Foot that swings at the next lift-off.
    swing_leg: usize,
    /// World x of each stance pin.
    pin_x: [f32; 2],
    swing_from_x: f32,
    swing_to_x: f32,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,

    /// Jump-during-walk sub-state (`None` = plain gait).
    hop: Option<WalkHop>,
    /// Seconds inside the current hop phase.
    hop_t: f32,
    /// Squat depth the power stroke starts from (the walking depth at the
    /// moment both feet were planted).
    hop_from_depth: f32,
    /// Chord length the power stroke ramps to (full reach, less a margin).
    hop_target_len: f32,
    /// Foot offsets relative to the measured hip, captured at release so the
    /// feet ride the body rigidly in flight.
    hop_offsets: [Vec2; 2],
    /// Latched once the body has actually left the ground this hop, so the
    /// landing test cannot fire on the release tick.
    hop_airborne: bool,
    /// Previous tick's jump intent (`cmd.jump || cmd.is_jump()`).
    ///
    /// The hop is armed on the **rising edge** only: holding the key inserts
    /// one hop and then resumes the gait, instead of re-arming on the landing
    /// tick and bunny-hopping forever. Releasing the key clears the latch, so
    /// the next press inserts the next hop.
    jump_held: bool,
}

impl WalkingCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            swing_ts: cfg.swing_duration_ts.max(0.05),
            step_height: cfg.step_height.max(0.0),
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            seeded: false,
            since: 0.0,
            entry_depth: 0.0,
            phase: WalkPhase::DoubleSupport,
            timer: 0.0,
            swing_leg: 0,
            pin_x: [0.0; 2],
            swing_from_x: 0.0,
            swing_to_x: 0.0,
            steps: 0,
            hop: None,
            hop_t: 0.0,
            hop_from_depth: 0.0,
            hop_target_len: 0.0,
            hop_offsets: [Vec2::ZERO; 2],
            hop_airborne: false,
            jump_held: false,
        }
    }

    /// Travel sign from the command, falling back to facing.
    fn travel_sign(cmd: &Command, facing: f32) -> f32 {
        let vx = cmd.vx();
        if vx.abs() > 1e-3 {
            vx.signum()
        } else if facing < 0.0 {
            -1.0
        } else {
            1.0
        }
    }

    /// First tick: latch the measured plants and pick the trailing foot to
    /// swing first (the front foot supports the first step).
    fn seed(&mut self, cmd: &Command, fiction: &Fiction, facing: f32) {
        self.seeded = true;
        self.since = 0.0;
        self.phase = WalkPhase::DoubleSupport;
        self.timer = 0.0;
        self.steps = 0;

        let mut depth = 0.0;
        for i in 0..2 {
            self.pin_x[i] = fiction.feet[i].pos.x;
            depth += (fiction.feet[i].pos.y - fiction.hip.y) * 0.5;
        }
        self.entry_depth = depth.clamp(20.0, self.reach);

        let s = Self::travel_sign(cmd, facing);
        let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
        self.swing_leg = if behind(0) <= behind(1) { 0 } else { 1 };
        self.swing_from_x = self.pin_x[self.swing_leg];
        self.swing_to_x = self.swing_from_x;
    }
}

impl Step for WalkingCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if !self.seeded {
            self.seed(cmd, fiction, facing);
        }
        let dt = dt.max(0.0);
        self.since += dt;
        let crouch_t = cfg.walk_crouch_ts.max(1e-3);

        // ---- Squat: ease the commanded hip→foot depth down ----
        let ramp = smoothstep01(self.since / crouch_t);
        let depth = (self.entry_depth + (cfg.walk_hip_height - self.entry_depth) * ramp)
            .clamp(20.0, (self.reach - 4.0).max(20.0));
        // Horizontal room the stance leg has at this depth (90 % of the
        // geometric maximum, so the pose never asks for full extension).
        let max_dx = (self.reach * self.reach - depth * depth).max(1.0).sqrt() * 0.9;

        let v_cmd = cmd.vx();
        let s = Self::travel_sign(cmd, facing);

        // ---- Jump intent: latch the integrated hop on a rising edge ----
        // A jump during the walk is part of the gait: the legs deliver it,
        // the torso servo keeps the horizontal speed, and the schedule resumes
        // after landing. Both the in-place flag (`cmd.jump`, a held key with a
        // direction) and the PPO vertical intent (`cmd.is_jump`, `dir.y <
        // −0.5`, the script cell) arm the same hop.
        //
        // Only the EDGE arms it. An input source holds its command for as long
        // as the key/cell is active; without the latch the hop would re-arm on
        // the very tick it resolved and the walker would bounce continuously
        // while the key stayed down. One press = one hop.
        let jump_intent = cmd.jump || cmd.is_jump();
        if self.hop.is_none() && jump_intent && !self.jump_held {
            self.hop = Some(WalkHop::Wait);
        }
        self.jump_held = jump_intent;

        // ---- Gait clock: double support → swing → double support ----
        // Frozen while the hop owns the legs; `Wait` keeps walking until both
        // feet are planted.
        if !matches!(self.hop, Some(WalkHop::Push) | Some(WalkHop::Fly)) {
            match self.phase {
                WalkPhase::DoubleSupport => {
                    self.timer += dt;
                    let wait = if self.steps == 0 {
                        crouch_t + cfg.walk_double_ts.max(0.0)
                    } else {
                        cfg.walk_double_ts.max(0.0)
                    };
                    if self.timer >= wait {
                        // The feet FOLLOW the body: place the plant from the hip's
                        // REAL horizontal speed, never from the command. The legs
                        // are decorative horizontally — the torso drive is the only
                        // thing that moves the hip, so the stride must be sized by
                        // what the hip is actually doing. Sizing by `v_cmd` (or a
                        // blend) places each foot for a speed the body has not
                        // reached, and the plants ratchet ahead of the hip.
                        let v_along = (fiction.v_hip.x * s).max(0.0);
                        let stance_est = self.swing_ts + 2.0 * cfg.walk_double_ts.max(0.0);
                        let lead = v_along * (self.swing_ts + 0.5 * stance_est);
                        self.swing_from_x = self.pin_x[self.swing_leg];
                        self.swing_to_x = fiction.hip.x + s * lead.clamp(0.0, max_dx);
                        self.phase = WalkPhase::Swing;
                        self.timer = 0.0;
                    }
                }
                WalkPhase::Swing => {
                    self.timer += dt;
                    if self.timer >= self.swing_ts {
                        // Touchdown: freeze the pin at where the foot ACTUALLY
                        // landed, not the predicted command. `swing_to_x` is a
                        // lookahead guess and the foot can plant a few px off it;
                        // using the command as the pin makes the leg servo drag the
                        // planted foot toward a point it is not on — a source of
                        // stance slide. Pinning the measured x gives the servo
                        // zero horizontal pull once loaded.
                        self.pin_x[self.swing_leg] = fiction.feet[self.swing_leg].pos.x;
                        self.swing_leg = 1 - self.swing_leg;
                        self.phase = WalkPhase::DoubleSupport;
                        self.timer = 0.0;
                        self.steps += 1;
                    }
                }
            }
        }

        // ---- Hop: start the power stroke once both feet are planted ----
        // "Wait for the hip to be right above the stance feet": the normal gait
        // just reached double support, so both chords are near-vertical and the
        // extension pushes straight up instead of lurching sideways.
        if let Some(WalkHop::Wait) = self.hop {
            if self.phase == WalkPhase::DoubleSupport {
                self.hop = Some(WalkHop::Push);
                self.hop_t = 0.0;
                self.hop_from_depth = depth;
                self.hop_target_len = (self.reach - HOP_REACH_MARGIN).max(20.0);
            }
        }

        // ---- Foot targets (plain gait, or the hop's phases) ----
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        let mut release_impulse = false;
        match self.hop {
            Some(WalkHop::Push) => {
                self.hop_t += dt;
                // Linear ramp on purpose: the chord speed IS the launch, so do
                // not ease the slope to zero at the end. The ramp is in **chord
                // length**, then resolved back to a foot y-offset against the
                // planted x, so no foot ever asks for more than `reach` (the
                // stance feet are not under the hip — the front/rear pins have
                // real horizontal lever arms at double support).
                let p = (self.hop_t / HOP_PUSH_TS.max(1e-3)).clamp(0.0, 1.0);
                for i in 0..2 {
                    let dx = self.pin_x[i] - fiction.hip.x;
                    let len0 = (dx * dx + self.hop_from_depth * self.hop_from_depth).sqrt();
                    let len = len0 + (self.hop_target_len - len0).max(0.0) * p;
                    let d = (len * len - dx * dx).max(0.0).sqrt();
                    feet[i] = Vec2::new(self.pin_x[i], fiction.hip.y + d);
                    stance[i] = true;
                }
                // Release at full extension, or the instant the feet quit the
                // floor — past that the strut can add no more height, so hand
                // the body the vertical speed it built.
                if p >= 1.0 || !fiction.grounded {
                    self.hop_offsets = [feet[0] - fiction.hip, feet[1] - fiction.hip];
                    self.hop = Some(WalkHop::Fly);
                    self.hop_t = 0.0;
                    self.hop_airborne = false;
                    release_impulse = true;
                }
            }
            Some(WalkHop::Fly) => {
                self.hop_t += dt;
                for i in 0..2 {
                    feet[i] = fiction.hip + self.hop_offsets[i];
                    stance[i] = false;
                }
                if !fiction.grounded {
                    self.hop_airborne = true;
                }
                let landed = (self.hop_airborne || self.hop_t > 0.20) && fiction.grounded;
                if landed || self.hop_t > HOP_FLY_CAP {
                    // Land: re-seed the gait from the ACTUAL foot plants, like
                    // the swing touchdown does — the servo then has zero pull
                    // once the foot is loaded.
                    for i in 0..2 {
                        self.pin_x[i] = fiction.feet[i].pos.x;
                    }
                    self.phase = WalkPhase::DoubleSupport;
                    self.timer = 0.0;
                    self.hop = None;
                }
            }
            _ => {
                let swing = self.phase == WalkPhase::Swing;
                let u = if swing {
                    (self.timer / self.swing_ts.max(1e-3)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                for i in 0..2 {
                    if swing && i == self.swing_leg {
                        // Quintic ease for x: zero velocity AND zero acceleration
                        // at both ends, so the foot does not jerk sideways at
                        // lift-off or plant.
                        let e = smootherstep01(u);
                        let x = self.swing_from_x + (self.swing_to_x - self.swing_from_x) * e;
                        // `sin²` bell for the lift: zero slope at u=0 and u=1,
                        // unlike `sin`, which leaves/arrives with
                        // `π·step_height` of vertical speed. Measured with `sin`,
                        // the target dropped ~230 px/s into touchdown, the foot
                        // lagged ~12 px above it, then snapped down one tick
                        // later (855 px/s). The bell lets the foot settle.
                        let s = (std::f32::consts::PI * u).sin();
                        let lift = self.step_height * s * s;
                        feet[i] = Vec2::new(x, fiction.hip.y + depth - lift);
                        stance[i] = false;
                    } else {
                        feet[i] = Vec2::new(self.pin_x[i], fiction.hip.y + depth);
                    }
                }
            }
        }

        // ---- Launch impulse (optional) ----
        // Pure leg extension is tried first (`jump_launch_impulse == 0`), which
        // is all `2.csv` needed: the walking squat is ~16 px below standing, so
        // extending it back in 80 ms is a real push. A positive value adds a
        // literal upward Δv on the release tick (vello y-down ⇒ negative).
        let jump_impulse = if release_impulse {
            -cfg.jump_launch_impulse.max(0.0)
        } else {
            0.0
        };

        // ---- Torso drive: the gait's only horizontal authority ----
        // Ground friction is the reaction, so the drive is grounded-gated and
        // ramped in with the squat. `v_cmd` is 0 during the FSM's braking hold,
        // which makes this decelerate the body to a stop.
        let alpha = if cfg.walk_force_kp != 0.0 && fiction.grounded {
            let err = v_cmd - fiction.v_hip.x;
            (cfg.walk_force_kp * err).clamp(-cfg.walk_force_accel_max, cfg.walk_force_accel_max)
                * ramp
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
                // Reference the hip joints to the MEASURED stick, not to zero:
                // the `Upright/P3_P2` couple owns torso attitude, and the hip
                // servos are ~10,000x stiffer — commanding "upright" here turns
                // them into a competing attitude loop.
                upper_angle: fiction.lean,
                stance_split: true,
            },
            hip_vel: Vec2::new(v_cmd, 0.0),
            jump_impulse,
            torso_accel: Vec2::new(alpha, 0.0),
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Walking,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Walking
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;

    const DT: f32 = 1.0 / 90.0;

    /// A walking body: hip at `hip_y`, both feet on the floor at y = 311,
    /// travelling at `vx` px/s.
    fn walker_fic(hip_y: f32, touching: bool, vx: f32) -> Fiction {
        fiction(
            Vec2::new(0.0, hip_y),
            [Vec2::new(-33.0, 311.0), Vec2::new(39.5, 311.0)],
            [touching, touching],
            0.0,
            Vec2::new(vx, 0.0),
        )
    }

    #[test]
    fn a_jump_intent_starts_the_power_stroke_from_double_support() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);

        // Seed and settle (still in the first double support).
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, None, "no intent ⇒ plain gait");

        // Jump intent: both feet are planted, so the stroke starts at once.
        let out = c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, Some(WalkHop::Push), "double support arms the push");
        assert_eq!(out.mode, LocoMode::Walking, "the hop is still the gait");
        let chord = out.pose.left_foot.pos.y - out.pose.hip.y;
        assert!(
            chord > cfg.walk_hip_height,
            "the power stroke lengthens the stance chord: {chord}"
        );
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "both feet stay stance-pinned through the push"
        );
    }

    #[test]
    fn the_power_stroke_releases_to_flight_and_the_gait_resumes() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        // Push until release (a few ticks at 90 Hz for an 80 ms stroke).
        let mut guard = 0;
        while !matches!(c.hop, Some(WalkHop::Fly)) && guard < 40 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            guard += 1;
        }
        assert!(
            matches!(c.hop, Some(WalkHop::Fly)),
            "must release to flight"
        );

        // First flight tick: stance is off and the feet ride the hip.
        let out = c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(
            !out.pose.left_foot.stance && !out.pose.right_foot.stance,
            "airborne ⇒ stance off"
        );
        assert_eq!(out.jump_impulse, 0.0, "pure leg extension by default");

        // A couple of airborne ticks, then touch down.
        for _ in 0..2 {
            c.step(
                &Command::jump_vertical(120.0),
                &walker_fic(210.0, false, 120.0),
                &cfg,
                DT,
                1.0,
            );
        }
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, None, "grounded ⇒ the hop resolves");

        // The next gait tick has both feet stance-pinned again.
        let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(out.mode, LocoMode::Walking);
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "the normal gait resumes after landing"
        );
    }

    #[test]
    fn an_optional_vertical_impulse_fires_on_release() {
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.jump_launch_impulse = 200.0;
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        let mut release = None;
        let mut guard = 0;
        while !matches!(c.hop, Some(WalkHop::Fly)) && guard < 40 {
            release = Some(c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0));
            guard += 1;
        }
        let out = release.expect("a release tick");
        assert!(
            (out.jump_impulse + 200.0).abs() < 1e-3,
            "the upward impulse is negative (vello y-down): {}",
            out.jump_impulse
        );
    }

    #[test]
    fn a_held_jump_intent_inserts_exactly_one_hop() {
        // The input source holds its command for as long as the key is down.
        // The hop must arm on the PRESS only; otherwise the walker bunny-hops
        // continuously while the key stays held.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        // The press (rising edge) arms the hop.
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(c.hop.is_some(), "a press arms the hop");

        // Hold the key: the hop plays out and resolves …
        let mut resolved = false;
        for _ in 0..400 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            if c.hop.is_none() {
                resolved = true;
                break;
            }
        }
        assert!(resolved, "the hop must resolve while the key is held");

        // … and must NOT re-arm on the held intent.
        for _ in 0..200 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            assert!(c.hop.is_none(), "a held key must not re-arm a second hop");
        }

        // Release, then press again: a fresh hop.
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(c.hop.is_some(), "a fresh press arms the next hop");
    }
}
