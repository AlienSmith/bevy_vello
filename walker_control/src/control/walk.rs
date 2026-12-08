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

/// One-shot **jump reproduction** sub-state. Deliberately minimal: the goal is
/// to isolate a known jump bug, not to walk gracefully through it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WalkJump {
    /// Jump intent latched. The normal gait keeps stepping until a touching
    /// stance foot sits directly under the hip.
    Wait,
    /// Extending the stance leg linearly over
    /// [`ControlConfig::walk_jump_extend_ts`], then holding the extension while
    /// the body is airborne. The controller stays in the walking state the
    /// whole time; once the feet land again (after the extension plus
    /// [`JUMP_LAND_MARGIN`]) it resumes the gait.
    Extend,
}

/// A stance foot within this x-distance (px) of the hip counts as "directly
/// under the hip" — the clean launch base the probe waits for.
const JUMP_CENTER_TOL: f32 = 6.0;
/// Leave this much chord unused at full reach so the knee IK never asks for the
/// `acos` singularity at the end of the extension.
const JUMP_REACH_MARGIN: f32 = 2.0;
/// Grace after the extension before a floor contact counts as the landing, s.
/// It keeps the launch tick itself (feet still near the floor) from ending the
/// hop.
const JUMP_LAND_MARGIN: f32 = 0.2;

/// World-pinned stance foot: `x` is the world latch, `y` rides the measured hip
/// `depth` below it. This is the only world-anchored foot primitive — a planted
/// foot gives the torso drive its friction reaction and carries the weight.
#[inline]
fn stance_foot(pin_x: f32, hip_y: f32, depth: f32) -> Vec2 {
    Vec2::new(pin_x, hip_y + depth)
}

/// Hip-relative free foot: `dx` is the offset from the travelling hip, `depth_y`
/// the hip→foot depth (callers subtract the swing lift). Used by the plain
/// swing — "the foot relocates, the hip keeps moving".
#[inline]
fn free_foot(hip: Vec2, dx: f32, depth_y: f32) -> Vec2 {
    Vec2::new(hip.x + dx, hip.y + depth_y)
}

/// The **simple force-driven walk**.
///
/// The architecture is deliberately split:
///
/// - **Torso**: a horizontal velocity servo (`walk_force_kp`) emits
///   [`ControlOut::torso_accel`], applied by `actuate_stage` as an impulse to
///   `P2` and `P3` together. The upright couple therefore never sees a spine
///   error and does not eat the drive as a lean.
/// - **Legs**: only two jobs — hold the body up (the hip↔foot strut + knee
///   triangle) and place feet. The feet are decorative horizontally: the torso
///   servo is the only horizontal authority. A stance foot is pinned in
///   **world x**; the swing foot plants at the neutral point for the hip's
///   actual travel (`hip + ½·travel`), starting from its measured lift-off
///   offset. There is no DCM/capture-point law and no velocity sample: the
///   support point just stays ±½·travel around the hip, at any speed.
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
    /// Foot x **offset from the hip** at swing lift-off, latched from the
    /// MEASURED foot (not from the stance pin: the actuator holds the real foot
    /// a few px ahead of the commanded pin, so starting from the pin would
    /// command a backward first tick).
    swing_from_dx: f32,
    /// Hip x latched at swing lift-off. The plant goes to
    /// `hip + ½·(hip_now − hip_lift)`: the neutral point for the body's ACTUAL
    /// travel during this swing. The stance then sweeps the foot symmetrically
    /// around the hip at any speed, and the plan needs only a position — no
    /// velocity sample, no stride-to-stride filter.
    swing_hip_x: f32,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,

    /// Jump-reproduction sub-state (`None` = plain gait).
    jump: Option<WalkJump>,
    /// Previous tick's jump intent, so the probe arms on a rising edge only.
    jump_held: bool,
    /// Leg being extended (`0` = left, `1` = right).
    jump_stance: usize,
    /// Hip→foot depth (px) the extension starts from, latched at the wait's end.
    jump_from_depth: f32,
    /// Seconds into the linear extension (and, afterwards, the airborne wait).
    jump_t: f32,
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
            swing_from_dx: 0.0,
            swing_hip_x: 0.0,
            steps: 0,
            jump: None,
            jump_held: false,
            jump_stance: 0,
            jump_from_depth: 0.0,
            jump_t: 0.0,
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
        self.swing_from_dx = 0.0;
        self.swing_hip_x = 0.0;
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
        // geometric maximum, so the pose never asks for full extension). Used
        // only to guard the plant OFFSET below — never to truncate a lookahead.
        let max_dx = (self.reach * self.reach - depth * depth).max(1.0).sqrt() * 0.9;

        let v_cmd = cmd.vx();
        let s = Self::travel_sign(cmd, facing);

        // ---- Jump reproduction: wait for a stance foot under the hip ----
        // One-shot probe: on a jump command the gait keeps stepping until a
        // touching stance foot is directly under the hip, then the stance leg is
        // extended linearly over `walk_jump_extend_ts`. The controller then
        // holds the extension, staying in the walking state, until the feet land
        // (after the extension + `JUMP_LAND_MARGIN`) and resumes the gait.
        let jump_intent = cmd.jump || cmd.is_jump();
        if self.jump.is_none() && jump_intent && !self.jump_held {
            self.jump = Some(WalkJump::Wait);
        }
        self.jump_held = jump_intent;

        if let Some(WalkJump::Wait) = self.jump {
            // Nearest TOUCHING foot to the hip; the probe fires when it sits
            // directly under the hip (|dx| ≤ JUMP_CENTER_TOL).
            let mut best: Option<(usize, f32)> = None;
            for i in 0..2 {
                if fiction.feet[i].touching {
                    let dx = (fiction.feet[i].pos.x - fiction.hip.x).abs();
                    if best.map_or(true, |(_, b)| dx < b) {
                        best = Some((i, dx));
                    }
                }
            }
            if let Some((i, dx)) = best {
                if dx <= JUMP_CENTER_TOL {
                    // Latch the extension: pin the foot's world x and start from
                    // the MEASURED hip→foot depth.
                    self.jump_stance = i;
                    self.pin_x[i] = fiction.feet[i].pos.x;
                    self.jump_from_depth = (fiction.feet[i].pos.y - fiction.hip.y)
                        .clamp(20.0, (self.reach - JUMP_REACH_MARGIN).max(20.0));
                    self.jump_t = 0.0;
                    self.jump = Some(WalkJump::Extend);
                }
            }
        }

        // ---- Gait clock: double support → swing → double support ----
        // Frozen while the jump probe extends the stance leg.
        let extending = matches!(self.jump, Some(WalkJump::Extend));
        if !extending {
            match self.phase {
                WalkPhase::DoubleSupport => {
                    self.timer += dt;
                    let wait = if self.steps == 0 {
                        crouch_t + cfg.walk_double_ts.max(0.0)
                    } else {
                        cfg.walk_double_ts.max(0.0)
                    };
                    if self.timer >= wait {
                        // The feet are decorative horizontally: the torso drive
                        // is the only horizontal authority, so the swing only
                        // relocates the support point. Keep the plan purely
                        // geometric and hip-relative:
                        //
                        // - start at the foot's MEASURED offset (the stance pin
                        //   trails the real foot by the actuator's steady-state
                        //   offset, so starting from the pin commands a backward
                        //   first tick), and
                        // - latch the hip x so the arc can plant at the NEUTRAL
                        //   point for this swing's actual hip travel:
                        //   `hip + ½·travel`. The stance then sweeps the foot
                        //   ±½·travel around the hip, so the gait is neutral at
                        //   whatever speed the torso drive produces. Using the
                        //   command speed here instead is a brake whenever the
                        //   body is slower than commanded (measured: 71 → 34
                        //   px/s over the same script).
                        self.swing_from_dx = fiction.feet[self.swing_leg].pos.x - fiction.hip.x;
                        self.swing_hip_x = fiction.hip.x;
                        self.phase = WalkPhase::Swing;
                        self.timer = 0.0;
                    }
                }
                WalkPhase::Swing => {
                    self.timer += dt;
                    if self.timer >= self.swing_ts {
                        // Touchdown: freeze the pin at where the foot ACTUALLY
                        // landed, not the commanded offset. The swing target is a
                        // hip-relative prediction and the foot can plant a few px
                        // off it; using the target as the pin makes the leg servo
                        // drag the planted foot toward a point it is not on — a
                        // source of stance slide. Pinning the measured x gives the
                        // servo zero horizontal pull once loaded.
                        self.pin_x[self.swing_leg] = fiction.feet[self.swing_leg].pos.x;
                        self.swing_leg = 1 - self.swing_leg;
                        self.phase = WalkPhase::DoubleSupport;
                        self.timer = 0.0;
                        self.steps += 1;
                    }
                }
            }
        }

        // ---- Foot targets: the jump extension, or the plain gait ----
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        let plan;
        if extending {
            // Linear extension of the stance leg: the foot stays pinned at its
            // stance world x while the commanded hip→foot depth ramps from the
            // measured start depth to just inside full reach. The strut then
            // pushes the hip up — this is the launch the probe is measuring.
            self.jump_t += dt;
            let ue = (self.jump_t / cfg.walk_jump_extend_ts.max(1e-3)).clamp(0.0, 1.0);
            let target = (self.reach - JUMP_REACH_MARGIN).max(20.0);
            let depth_ext = self.jump_from_depth + (target - self.jump_from_depth) * ue;
            for i in 0..2 {
                let d = if i == self.jump_stance {
                    depth_ext
                } else {
                    depth
                };
                feet[i] = stance_foot(self.pin_x[i], fiction.hip.y, d);
                stance[i] = true;
            }
            plan = feet;
            // Landing: once the extension has played out plus the margin, and
            // the feet are back on the floor, resume the gait from a settled
            // double support. Until then the controller stays in the walking
            // state holding the extension (the body is airborne).
            let landed = self.jump_t >= cfg.walk_jump_extend_ts.max(0.0) + JUMP_LAND_MARGIN
                && fiction.grounded;
            if landed {
                self.jump = None;
                for i in 0..2 {
                    self.pin_x[i] = fiction.feet[i].pos.x;
                }
                let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
                self.swing_leg = if behind(0) <= behind(1) { 0 } else { 1 };
                self.swing_from_dx = 0.0;
                self.swing_hip_x = 0.0;
                self.phase = WalkPhase::DoubleSupport;
                self.timer = 0.0;
                // Re-ease the squat from the landing depth so the gait does not
                // step the chord in a single tick.
                let mut d = 0.0;
                for i in 0..2 {
                    d += (fiction.feet[i].pos.y - fiction.hip.y) * 0.5;
                }
                self.entry_depth = d.clamp(20.0, self.reach);
                self.since = 0.0;
            }
        } else {
            let swing = self.phase == WalkPhase::Swing;
            let u = if swing {
                (self.timer / self.swing_ts.max(1e-3)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            for i in 0..2 {
                if swing && i == self.swing_leg {
                    // Quintic ease for the hip-relative x offset: zero
                    // velocity AND zero acceleration at both ends, so the
                    // foot does not jerk sideways at lift-off or plant.
                    let e = smootherstep01(u);
                    // Neutral plant: the foot lands at half the hip's ACTUAL
                    // travel over this swing, so the stance sweeps it
                    // ±½·travel around the hip at any speed. A displacement
                    // over the swing is already a swing-length average, so it
                    // cannot alias the gait-frequency velocity ripple the way
                    // a single `v_hip` sample did. `max_dx` is a real
                    // over-speed/reach guard only.
                    let travelled =
                        ((fiction.hip.x - self.swing_hip_x) * s).clamp(0.0, 2.0 * max_dx);
                    let plant_dx = s * 0.5 * travelled;
                    let dx = self.swing_from_dx + (plant_dx - self.swing_from_dx) * e;
                    // `sin²` bell for the lift: zero slope at u=0 and u=1,
                    // unlike `sin`, which leaves/arrives with
                    // `π·step_height` of vertical speed. Measured with `sin`,
                    // the target dropped ~230 px/s into touchdown, the foot
                    // lagged ~12 px above it, then snapped down one tick
                    // later (855 px/s). The bell lets the foot settle.
                    let bell = (std::f32::consts::PI * u).sin();
                    let lift = self.step_height * bell * bell;
                    feet[i] = free_foot(fiction.hip, dx, depth - lift);
                    stance[i] = false;
                } else {
                    feet[i] = stance_foot(self.pin_x[i], fiction.hip.y, depth);
                }
            }
            // Export the plain-gait foot TARGETS (the plant the law asked for)
            // so QA can compare the commanded swing target against the foot.
            plan = feet;
        }

        // ---- Torso drive: the gait's only horizontal authority ----
        // Ground friction is the reaction, so the drive is grounded-gated.
        // `v_cmd` is 0 during the FSM's braking hold, which decelerates to a
        // stop as before.
        let alpha = if !extending && cfg.walk_force_kp != 0.0 && fiction.grounded {
            let err = v_cmd - fiction.v_hip.x;
            (cfg.walk_force_kp * err).clamp(-cfg.walk_force_accel_max, cfg.walk_force_accel_max)
                * ramp
        } else {
            0.0
        };

        // The hip JOINT REFERENCE is ALWAYS the measured hip ("ride reality").
        // The strut is a rest-length servo on `|pose.hip − pose.foot|`, so a
        // reference above the measured hip would be an over-extension demand.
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
                // Command the hip joints UPRIGHT (world), NOT the measured lean.
                // Echoing `fiction.lean` looked harmless, but the hip servos are
                // ~10,000x stiffer than the attitude couple: when the torso
                // pitched forward, following that lean drove the hip BACKWARD.
                // Holding the hip reference upright keeps the torso level and
                // the hip moving forward.
                upper_angle: 0.0,
                stance_split: true,
            },
            hip_vel: Vec2::new(v_cmd, 0.0),
            jump_impulse: 0.0,
            torso_accel: Vec2::new(alpha, 0.0),
            plan,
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

    // ---- plain swing placement: hip-relative, velocity-independent ----

    fn foot_pos(out: &ControlOut, leg: usize) -> Vec2 {
        if leg == 0 {
            out.pose.left_foot.pos
        } else {
            out.pose.right_foot.pos
        }
    }

    fn foot_is_stance(out: &ControlOut, leg: usize) -> bool {
        if leg == 0 {
            out.pose.left_foot.stance
        } else {
            out.pose.right_foot.stance
        }
    }

    /// Seed the plain gait and step until the controller's swing leg is in the
    /// air, returning that first swing tick's output.
    fn run_to_first_swing(c: &mut WalkingCtrl, fic: &Fiction, cfg: &ControlConfig) -> ControlOut {
        let mut out = c.step(&Command::walk(120.0), fic, cfg, DT, 1.0);
        for _ in 0..400 {
            if !foot_is_stance(&out, c.swing_leg) {
                return out;
            }
            out = c.step(&Command::walk(120.0), fic, cfg, DT, 1.0);
        }
        panic!("the gait never entered a swing");
    }

    /// A walking body whose hip is at `hip_x` and whose feet stay at the
    /// seeded world plants `±a` (the stance is world-pinned). `v` is the
    /// measured hip velocity handed to the controller.
    fn moving_fic(hip_x: f32, a: f32, v: f32) -> Fiction {
        fiction(
            Vec2::new(hip_x, 220.0),
            [Vec2::new(-a, 311.0), Vec2::new(a, 311.0)],
            [true, true],
            0.0,
            Vec2::new(v, 0.0),
        )
    }

    #[test]
    fn the_swing_plants_at_the_neutral_offset_for_the_measured_advance() {
        // The plan is geometric: the swing starts at the measured foot and
        // plants at `hip + ½·(hip_now − hip_lift)`, so the stance sweeps the
        // foot ±½·travel around the hip at whatever speed the body has.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c = WalkingCtrl::new(&low);

        // Seed, then walk the hip forward at 120 px/s while the stance stays.
        let mut hip_x = 0.0;
        let mut out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        for _ in 0..400 {
            hip_x += 120.0 * DT;
            out = c.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 120.0),
                &cfg,
                DT,
                1.0,
            );
            if !foot_is_stance(&out, c.swing_leg) {
                break;
            }
        }
        let leg = c.swing_leg;
        let hip_lift = out.pose.hip.x;
        // u = 0: the arc starts exactly at the measured foot.
        assert!(
            (foot_pos(&out, leg).x - (-a)).abs() < 1e-3,
            "the swing must start at the measured foot: {} vs {}",
            foot_pos(&out, leg).x,
            -a
        );

        // Last swing tick: the target sits at half the swing's hip travel.
        let mut last = out;
        for _ in 0..400 {
            hip_x += 120.0 * DT;
            let next = c.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 120.0),
                &cfg,
                DT,
                1.0,
            );
            if foot_is_stance(&next, leg) {
                break;
            }
            last = next;
        }
        let travel = last.pose.hip.x - hip_lift;
        let offset = foot_pos(&last, leg).x - last.pose.hip.x;
        assert!(
            (offset - 0.5 * travel).abs() < 1.5,
            "neutral plant: offset {offset} vs half-travel {}",
            0.5 * travel
        );
        assert!(
            travel > 10.0,
            "the hip actually advanced in the test: {travel}"
        );
    }

    #[test]
    fn the_swing_plan_reads_position_not_measured_velocity() {
        // The plant is sized by the hip's displacement over the swing, never by
        // the measured velocity sample. The gait-frequency velocity ripple must
        // not change a single commanded foot x.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c_slow = WalkingCtrl::new(&low);
        let mut c_fast = WalkingCtrl::new(&low);

        let mut hip_x = 0.0;
        let mut o_slow = c_slow.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 0.0),
            &cfg,
            DT,
            1.0,
        );
        let mut o_fast = c_fast.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 400.0),
            &cfg,
            DT,
            1.0,
        );
        for _ in 0..400 {
            if !foot_is_stance(&o_slow, c_slow.swing_leg) {
                break;
            }
            hip_x += 120.0 * DT;
            o_slow = c_slow.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 0.0),
                &cfg,
                DT,
                1.0,
            );
            o_fast = c_fast.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 400.0),
                &cfg,
                DT,
                1.0,
            );
        }
        assert_eq!(c_slow.swing_leg, c_fast.swing_leg);
        let leg = c_slow.swing_leg;
        assert!(
            !foot_is_stance(&o_fast, leg),
            "the fast twin must be in the same swing"
        );
        assert!(
            (foot_pos(&o_slow, leg).x - foot_pos(&o_fast, leg).x).abs() < 1e-4,
            "the foot target must not depend on the measured hip velocity: {} vs {}",
            foot_pos(&o_slow, leg).x,
            foot_pos(&o_fast, leg).x
        );
    }

    #[test]
    fn the_swing_starts_from_the_measured_foot_not_the_stale_pin() {
        // The actuator holds the real foot a few px ahead of the stance pin.
        // The swing arc must start at the MEASURED foot, or the first ticks
        // command a step backwards (the observed 7 s swing).
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let seeded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-a, 311.0), Vec2::new(a, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        // From now on the real feet sit 5 px ahead of the seeded pins.
        let drifted = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-a + 5.0, 311.0), Vec2::new(a + 5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );

        let mut c = WalkingCtrl::new(&low);
        let _ = c.step(&Command::walk(120.0), &seeded, &cfg, DT, 1.0);
        let first = run_to_first_swing(&mut c, &drifted, &cfg);
        let leg = c.swing_leg;
        let start = foot_pos(&first, leg).x;
        assert!(
            (start - drifted.feet[leg].pos.x).abs() < 1e-3,
            "the arc must start at the measured foot ({start}), not the pin ({})",
            seeded.feet[leg].pos.x
        );
    }

    #[test]
    fn the_probe_waits_while_no_foot_is_under_the_hip() {
        // Feet 36 px from the hip never satisfy JUMP_CENTER_TOL, so the probe
        // must keep waiting instead of extending.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-36.0, 311.0), Vec2::new(36.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        for _ in 0..50 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            assert!(
                matches!(c.jump, Some(WalkJump::Wait)),
                "the probe must wait for a foot directly under the hip"
            );
        }
    }

    #[test]
    fn a_jump_command_extends_then_resumes_walking_on_landing() {
        // With the left stance foot 5 px from the hip (inside JUMP_CENTER_TOL),
        // the stance leg extends linearly, the controller stays in the walking
        // state while airborne past extend_ts + JUMP_LAND_MARGIN, then resumes
        // the gait on the next floor contact.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let grounded = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-5.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        c.step(&Command::walk(120.0), &grounded, &cfg, DT, 1.0);
        assert!(c.jump.is_none(), "a plain walk does not arm the probe");

        // Jump: the foot is under the hip, so it starts extending this tick.
        let first = c.step(&Command::jump_vertical(120.0), &grounded, &cfg, DT, 1.0);
        assert!(matches!(c.jump, Some(WalkJump::Extend)));
        let start = first.pose.left_foot.pos.y - first.pose.hip.y;

        // Airborne: hold the extension for well past extend + margin.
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
        }
        assert!(
            peak > start + 5.0,
            "the stance leg must extend past its start depth: {start} → {peak}"
        );
        assert!(
            matches!(c.jump, Some(WalkJump::Extend)),
            "the controller retains the walk state while airborne"
        );

        // Landing: floor contact after the margin resumes the gait.
        let landed = fiction(
            Vec2::new(0.0, 220.0),
            [Vec2::new(-5.0, 311.0), Vec2::new(5.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        c.step(&Command::jump_vertical(120.0), &landed, &cfg, DT, 1.0);
        assert!(c.jump.is_none(), "landing resumes the walking gait");
    }
}
