use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;
use crate::pose_score::{self, ScoreInput};

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::{smootherstep01, smoothstep01};
use super::output::ControlOut;
use super::step::Step;

/// Fraction of the leg's horizontal reach (`max_dx`) the commanded half-stride
/// `v·T/2` is allowed to use. The remainder is margin for the swing-servo lag
/// and the measured-hip prediction error. See [`WalkingCtrl::swing_ts_for`].
const SWING_STRIDE_SAFE: f32 = 0.85;

/// Never schedule a swing shorter than this (90 Hz: ~11 ticks). Protects the
/// reach clamp at very high commands from collapsing the cadence.
const MIN_SWING_TS: f32 = 0.12;

/// Settling time of the hip-height approach, seconds. The height target is a
/// slow ground-referenced quantity (pin surfaces − depth), NOT a swing
/// deadline: dividing its error by the swing's `T_remaining` is a deadbeat
/// that demands ±`climb_v_max` every tick near touchdown and pumps the body
/// vertically (the measured stall: the vector cap then starved the horizontal
/// drive and the feet were hammered into the floor). A fixed first-order
/// approach keeps the vertical plan calm at every phase boundary.
const HEIGHT_TAU: f32 = 0.25;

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
    /// Configured maximum swing duration, seconds (from
    /// [`LowerBodyConfig::swing_duration_ts`]).
    swing_ts: f32,
    /// Duration of the swing currently in progress. Chosen at lift-off by
    /// [`Self::swing_ts_for`] so the half-stride the command implies
    /// (`v_cmd·T/2`) stays inside the leg's horizontal reach. Equal to
    /// [`Self::swing_ts`] whenever the command is slow enough that the
    /// configured swing already fits.
    swing_ts_eff: f32,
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
    /// World y of each stance pin — the traced surface the foot landed on
    /// (measured foot y only as the untraced fallback). A stance foot is a
    /// property of the GROUND it planted on, never of the live hip: emitting
    /// `hip.y + depth` commanded the foot off its surface on every bump (54 %
    /// of stance ticks on the fbm map) and drove it into the floor whenever
    /// the hip sagged.
    pin_y: [f32; 2],
    /// Foot x **offset from the hip** at swing lift-off, latched from the
    /// MEASURED foot (not from the stance pin: the actuator holds the real foot
    /// a few px ahead of the commanded pin, so starting from the pin would
    /// command a backward first tick).
    swing_from_dx: f32,
    /// World x of the plant the pose score chose, re-read every swing tick
    /// ([`pose_score::choose`]). Latched only as the fallback for a tick whose
    /// columns are all unmeasured, so the arc never loses its target.
    swing_aim_x: f32,
    /// World y of that chosen column's traced surface. The climb pose target
    /// lands the swing foot here instead of at `hip.y + depth`.
    swing_aim_y: f32,
    /// `true` once a swing tick has produced a finite `(x, y)` aim. Gates the
    /// terrain path so a seed tick with no measurement keeps flat behaviour.
    swing_has_aim: bool,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,
}

impl WalkingCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            swing_ts: cfg.swing_duration_ts.max(0.05),
            swing_ts_eff: cfg.swing_duration_ts.max(0.05),
            step_height: cfg.step_height.max(0.0),
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            seeded: false,
            since: 0.0,
            entry_depth: 0.0,
            phase: WalkPhase::DoubleSupport,
            timer: 0.0,
            swing_leg: 0,
            pin_x: [0.0; 2],
            pin_y: [0.0; 2],
            swing_from_dx: 0.0,
            swing_aim_x: 0.0,
            swing_aim_y: 0.0,
            swing_has_aim: false,
            steps: 0,
        }
    }

    /// The swing duration to use for a swing starting now.
    ///
    /// A swing of `T` at commanded speed `v` implies a half-stride `v·T/2`
    /// (the hip sits midway between the two feet at touchdown). That must fit
    /// the leg's horizontal reach `max_dx`; otherwise the pose score has no
    /// reach-feasible plant and the stride is capped at `2·max_dx/T` — with a
    /// long fixed `T` this is *below* the command (measured: `SWING_TS=0.5`,
    /// hip height ≈90 px ⇒ `max_dx ≈ 55 px` ⇒ ceiling ≈ 220 px/s, and the
    /// 240 px/s test simply could not be reached). Shortening the swing is the
    /// one lever that raises that ceiling without deepening the squat:
    /// `T_max = 2·SAFE·max_dx / v`. Never lengthens the configured swing.
    fn swing_ts_for(&self, v_cmd: f32, max_dx: f32) -> f32 {
        let v = v_cmd.abs().max(1.0);
        let t_reach = 2.0 * SWING_STRIDE_SAFE * max_dx / v;
        t_reach.clamp(MIN_SWING_TS, self.swing_ts)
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
            // Latch the ground, not the (possibly lagging) foot particle.
            self.pin_y[i] = fiction
                .terrain
                .surface_near(fiction.feet[i].pos.x)
                .unwrap_or(fiction.feet[i].pos.y);
            depth += (fiction.feet[i].pos.y - fiction.hip.y) * 0.5;
        }
        self.entry_depth = depth.clamp(20.0, self.reach);

        let s = Self::travel_sign(cmd, facing);
        let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
        self.swing_leg = if behind(0) <= behind(1) { 0 } else { 1 };
        self.swing_from_dx = 0.0;
        self.swing_aim_x = fiction.feet[self.swing_leg].pos.x;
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

        // ---- Gait clock: double support → swing → double support ----
        match self.phase {
            WalkPhase::DoubleSupport => {
                self.timer += dt;
                let wait = if self.steps == 0 {
                    crouch_t + cfg.walk_double_ts.max(0.0)
                } else {
                    cfg.walk_double_ts.max(0.0)
                };
                if self.timer >= wait {
                    // Reach-budget this swing: a long swing at a high command
                    // would ask for a half-stride the leg cannot span, so the
                    // duration is shortened until `v_cmd·T/2` fits `max_dx`.
                    self.swing_ts_eff = self.swing_ts_for(v_cmd, max_dx);
                    // Ask the pose score where the swing foot should land.
                    // Only the traced columns are candidates, so a window that
                    // has not been measured yet yields no plant and the gait
                    // holds in double support instead of inventing an x. There
                    // is no fallback law: an unmeasured plant is precisely the
                    // failure the grid exists to prevent.
                    let aim = pose_score::choose(
                        &fiction.terrain,
                        &ScoreInput {
                            pin_x: self.pin_x[1 - self.swing_leg],
                            hip_x: fiction.hip.x,
                            hip_y: fiction.hip.y,
                            v_hip_x: fiction.v_hip.x,
                            // Lift-off tick is `u = 0`: most of the swing is
                            // ahead, so weight the command (`v_cmd`) more than
                            // the instantaneous measurement.
                            v_ref_x: v_cmd,
                            v_blend_w: cfg.swing_v_blend_start,
                            t_remaining: self.swing_ts_eff,
                            max_dx,
                            reach: self.reach,
                            travel_sign: s,
                            swing_ts: self.swing_ts_eff,
                        },
                    );
                    if let Some(aim) = aim {
                        // Start at the foot's MEASURED offset: the actuator
                        // holds the real foot a few px off the stance pin, so
                        // starting from the pin commands a backward first tick.
                        self.swing_from_dx = fiction.feet[self.swing_leg].pos.x - fiction.hip.x;
                        self.swing_aim_x = aim.x;
                        self.swing_aim_y = aim.y;
                        self.swing_has_aim = true;
                        self.phase = WalkPhase::Swing;
                        self.timer = 0.0;
                    }
                }
            }
            WalkPhase::Swing => {
                self.timer += dt;
                // Touchdown is a CONTACT event, not a clock event: the pin is
                // latched when the swing foot actually collides with the floor
                // (`FootState::touching`, the observer's raw contact flag). The
                // swing clock only schedules the intent — the foot's height
                // servo lags the arc by up to ~25 px, and latching on the clock
                // alone froze a mid-air plant: the body free-fell ~36 px until
                // the foot finally touched (the t≈3.4 s "step on air" dip).
                // The stance leg keeps supporting while the swing finishes.
                // Overtime backstop: a foot that never reports contact (missed
                // trace, flicker) must not hang the gait — after a grace window
                // latch anyway, at the TRACED surface (ground truth), never at
                // the hovering measured y.
                let foot = &fiction.feet[self.swing_leg];
                // `touching` alone is not enough: a descending foot can brush
                // the surface for one tick (the raw flag is un-debounced) while
                // still ~7 px above it, and the latch then freezes that hover
                // (measured at t≈8.3: pin y 304.6 vs floor 312, an 8 px mid-air
                // stance). Require the foot to also be AT its tread — contact
                // AND arrival — before the pin is frozen.
                let at_tread = self.swing_has_aim
                    && self.swing_aim_y.is_finite()
                    && foot.pos.y >= self.swing_aim_y - 3.0;
                let landed = foot.touching && at_tread;
                let overtime = self.timer >= self.swing_ts_eff + 0.25;
                if self.timer >= self.swing_ts_eff && (landed || overtime) {
                    // Touchdown: freeze the pin at where the foot ACTUALLY
                    // landed, not the commanded offset. The swing target is a
                    // hip-relative prediction and the foot can plant a few px
                    // off it; using the target as the pin makes the leg servo
                    // drag the planted foot toward a point it is not on — a
                    // source of stance slide. Pinning the measured x gives the
                    // servo zero horizontal pull once loaded. The y latch
                    // reads the TRACED surface at that x (the measured foot y
                    // can hover a dozen px above it under servo lag — freezing
                    // that would pin the foot in the air for the whole stance).
                    self.pin_x[self.swing_leg] = fiction.feet[self.swing_leg].pos.x;
                    self.pin_y[self.swing_leg] = fiction
                        .terrain
                        .surface_near(fiction.feet[self.swing_leg].pos.x)
                        .unwrap_or(fiction.feet[self.swing_leg].pos.y);
                    // On the overtime path the foot may still be descending;
                    // the pin stays on the traced surface it is falling toward.
                    self.swing_leg = 1 - self.swing_leg;
                    self.phase = WalkPhase::DoubleSupport;
                    self.timer = 0.0;
                    self.steps += 1;
                }
            }
        }

        // The swing duration budgeted at lift-off for THIS swing.
        let swing_ts = self.swing_ts_eff;

        // ---- Foot targets (scored gait) ----
        let swing = self.phase == WalkPhase::Swing;
        let u = if swing {
            (self.timer / swing_ts.max(1e-3)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        // Re-score the plant EVERY swing tick — never freeze it. The required
        // hip is the midpoint of the two feet; `h_ach = hip + v·T_remaining` is
        // where the hip is predicted to be when the swing time runs out, so
        // under constant velocity the chosen target is stationary, and under
        // acceleration or braking it follows the body. The last tick is special
        // only because `T = 0` makes the prediction the measurement itself.
        if swing {
            // Blend weight on the MEASURED velocity: lean on the command early
            // (`u→0`, time to change speed) and on the measurement late
            // (`u→1`, the landing must be honest). Linear in `u`.
            let v_blend_w =
                cfg.swing_v_blend_start + (cfg.swing_v_blend_end - cfg.swing_v_blend_start) * u;
            if let Some(aim) = pose_score::choose(
                &fiction.terrain,
                &ScoreInput {
                    pin_x: self.pin_x[1 - self.swing_leg],
                    hip_x: fiction.hip.x,
                    hip_y: fiction.hip.y,
                    v_hip_x: fiction.v_hip.x,
                    v_ref_x: v_cmd,
                    v_blend_w,
                    t_remaining: (swing_ts - self.timer).max(0.0),
                    max_dx,
                    reach: self.reach,
                    travel_sign: s,
                    swing_ts: self.swing_ts_eff,
                },
            ) {
                self.swing_aim_x = aim.x;
                self.swing_aim_y = aim.y;
                self.swing_has_aim = true;
                if std::env::var("AIM_TRACE").is_ok() {
                    eprintln!(
                        "AIM t={:.2} swing={} leg={} pin={:.1} hip={:.1},{:.1} v={:.1} -> x={:.1} y={:.1} col={}",
                        self.since, self.timer, self.swing_leg,
                        self.pin_x[1 - self.swing_leg],
                        fiction.hip.x, fiction.hip.y, fiction.v_hip.x,
                        aim.x, aim.y, aim.column
                    );
                }
            }
        }
        // ---- Landing height: the scored plant's traced tread, flat included ----
        // The swing foot lands on the surface the scorer chose — never on
        // `hip.y + depth`, which dips below the floor whenever the hip sags.
        // On flat the tread equals the stance line, so this reduces to the
        // constant-height landing by consequence, not by a deadband gate.
        let plant_y: Option<f32> = if swing && self.swing_has_aim && self.swing_aim_y.is_finite() {
            Some(self.swing_aim_y)
        } else {
            None
        };

        // ---- Hip vertical target: `depth` above the LOWER of the stance pin
        // and the landing target (y-down: larger y = lower ground). ----
        // Unconditional — no climb gate, no measured-foot filter. Both inputs
        // are stored PLAN values (the world pin's latched surface, the scored
        // aim's tread), so the height servo anticipates a step-up a full swing
        // early and never chases foot-particle lag. Using the lower surface
        // keeps the higher foot's chord shorter, so it can never be the
        // binding reach constraint. Outside a swing both pins are stance.
        let stance_line = self.pin_y[1 - self.swing_leg];
        let low_y = if swing {
            stance_line.max(plant_y.unwrap_or(stance_line))
        } else {
            self.pin_y[0].max(self.pin_y[1])
        };
        let hip_target_y = low_y - depth;

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            if swing && i == self.swing_leg {
                // Quintic ease for the hip-relative x offset: zero velocity
                // AND zero acceleration at both ends, so the foot does not jerk
                // sideways at lift-off or plant.
                let e = smootherstep01(u);
                // The scored plant, expressed hip-relative so the existing ease
                // and the measured-offset start still apply: the foot travels
                // from where it actually lifted off to the chosen traced column.
                let plant_dx = self.swing_aim_x - fiction.hip.x;
                let dx = self.swing_from_dx + (plant_dx - self.swing_from_dx) * e;
                // `sin²` bell for the lift: zero slope at u=0 and u=1, unlike
                // `sin`, which leaves/arrives with `π·step_height` of vertical
                // speed. Measured with `sin`, the target dropped ~230 px/s into
                // touchdown, the foot lagged ~12 px above it, then snapped down
                // one tick later (855 px/s). The bell lets the foot settle.
                let bell = (std::f32::consts::PI * u).sin();
                let lift = self.step_height * bell * bell;
                match plant_y {
                    // Terrain: land on the traced tread. The lift arc rides
                    // above the straight line from the current foot to `y_p`, so
                    // the boot clears the riser on the way.
                    Some(y_p) => {
                        let start_y = fiction.feet[i].pos.y;
                        let y = start_y + (y_p - start_y) * e - lift;
                        feet[i] = Vec2::new(fiction.hip.x + dx, y);
                    }
                    // No scored aim (cannot happen once a swing has started):
                    // fall back to the stance surface line, still ground-anchored.
                    None => feet[i] = Vec2::new(fiction.hip.x + dx, stance_line - lift),
                }
                stance[i] = false;
            } else {
                // Stance: the world pin, verbatim. The foot is an anchor the
                // body pivots over — its position was authored within reach
                // when the pose was stored and must not ride the live hip.
                feet[i] = Vec2::new(self.pin_x[i], self.pin_y[i]);
            }
        }
        let plan = feet;

        // ---- Torso drive: the gait's only horizontal authority ----
        // Ground friction is the reaction, so the drive is grounded-gated.
        // `v_cmd` is 0 during the FSM's braking hold, which decelerates to a
        // stop as before.
        //
        // With `swing_target_drive` on, the drive is fed the committed TARGET
        // POSE, not the speed command: the target hip is the swing pose's
        // midpoint `½(pin + aim.x)`, and the velocity that lands the measured
        // hip there in `T_remaining` replaces `v_cmd`. This is the "the best
        // scored pose drives the torso" contract and it applies to FLAT ground
        // too: a pure speed servo lets the pose plant ahead while the torso
        // keeps its own speed, so the two fight and the body stalls at the
        // stride-neutral (~45 px/s against a 240 command was the measured
        // symptom). It used to be gated on `plant_y.is_some()` (terrain only),
        // which left flat using `v_cmd` alone.
        // ---- The hip's planned velocity: ONE horizontal authority ----
        // A velocity servo on the COMMAND, every tick, swing and handover
        // alike. The pose contract is delivered by the placement law
        // (command-anchored stride) plus the planned hip REFERENCE below —
        // not by a competing position-arrival servo on the midpoint.
        // Measured: midpoint deadbeat/front-load drives either brake the
        // body into the (98, 0) one-footed cycle or pin the plan at the cap
        // while the body oscillates 60↔72 px/s against a 120 command. A
        // pure speed servo with the impulse delivery tracks the command
        // directly (handoff: 232.8 vs 240, no slow start).
        let t_eff = (swing_ts - self.timer).max(1e-3);
        // Ramp the horizontal plan with the squat clock so a step command
        // accelerates the body over the crouch window instead of asking for
        // an instantaneous velocity write at the command edge.
        let v_ref_x = v_cmd * ramp;
        let v_ref_y = if fiction.grounded {
            ((hip_target_y - fiction.hip.y) / HEIGHT_TAU).clamp(-cfg.climb_v_max, cfg.climb_v_max)
        } else {
            0.0
        };
        // Axis-independent caps: the horizontal plan is already bounded (the
        // command, or `swing_target_v_max` on the pose drive) and the vertical
        // by `climb_v_max`. A shared vector cap let a vertical spike shrink the
        // horizontal component — the body stopped walking whenever the height
        // servo was busy.
        let plan_v = Vec2::new(v_ref_x, v_ref_y);
        // Grounded-gated horizontal servo (ground friction is the reaction),
        // climb-gated vertical servo (ballistic in the air). Both read `plan_v`.
        let alpha_x = if cfg.walk_force_kp != 0.0 && fiction.grounded {
            (cfg.walk_force_kp * (plan_v.x - fiction.v_hip.x))
                .clamp(-cfg.walk_force_accel_max, cfg.walk_force_accel_max)
                * ramp
        } else {
            0.0
        };
        let alpha_y = if fiction.grounded {
            (cfg.climb_kp * (plan_v.y - fiction.v_hip.y))
                .clamp(-cfg.climb_accel_max, cfg.climb_accel_max)
        } else {
            0.0
        };

        // The hip JOINT REFERENCE fed to the actuator. By default it is the
        // measured hip ("ride reality"): the strut is a rest-length servo on
        // `|pose.hip − pose.foot|`, so the measured hip makes the rest length
        // equal the live geometry and commands NO hip motion — the torso
        // impulse is then the only hip authority, and physics eats it at each
        // touchdown (the over-reach plant brakes the body), so the observed hip
        // never follows the plan and the plan's reach frame diverges from
        // reality. `walk_hip_drive` closes the loop: the reference is offset
        // forward by one tick of the reference velocity, so the stance
        // strut/knee pull the body toward the planned position and the observed
        // hip tracks the plan. `0` keeps the committed measured-hip behaviour.
        //
        // Command the hip joints UPRIGHT (world), NOT the measured lean: the
        // hip servos are ~10,000x stiffer than the attitude couple, so
        // following a pitch drove the hip BACKWARD.
        // The reference is the PLANNED pose hip: one tick of the planned velocity
        // ahead of the measured hip, in BOTH axes. On flat `plan_v.y == 0`, so
        // this is exactly the old horizontal offset; on a climb the vertical lead
        // lets the stance strut EXTEND toward the higher tread instead of holding
        // the hip down against the horizontal push.
        // The hip JOINT REFERENCE: the PLANNED hip position, not the measured
        // one. With the stance foot world-pinned and the height law ground-
        // anchored, the plan's hip point (midpoint of the two feet at the
        // planned height, advanced by the command over the remaining swing)
        // is a contract the strut can pull toward. Feeding the measured hip
        // made the strut rest length equal the live geometry and commanded no
        // motion; feeding `measured + one tick` chased reality. The planned
        // point gives the stance leg a real target to extend toward.
        // The reference is BOUNDED to one tick of planned travel from the
        // measured hip. An absolute planned point (`mid − v_cmd·T_rem`) can
        // sit 25+ px away when the stride runs short, and the near-rigid hip
        // servo (compliance 1e-9) projects that whole error in one frame —
        // the measured ±700 px/s vibration. A bounded lead steers without
        // ever handing the stiff servo a large error.
        let hip_ref = if cfg.walk_hip_drive != 0.0 {
            fiction.hip + plan_v * dt * cfg.walk_hip_drive
        } else {
            fiction.hip
        };
        ControlOut {
            pose: Pose {
                hip: hip_ref,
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
            // The full planned root velocity (speed-controlled toward the picked
            // pose target). y is 0 on flat, so the flat plan is unchanged; on a
            // climb the vector points up the stairs instead of straight into the
            // riser.
            hip_vel: plan_v,
            jump_impulse: 0.0,
            torso_accel: Vec2::new(alpha_x, alpha_y),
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
    fn the_swing_plants_on_a_traced_column_ahead_of_the_stance_foot() {
        // The plant is now scored: it is one of the 14 traced columns, ahead of
        // the pin in the travel direction and inside the leg's half-stride.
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
        // u = 0: the arc starts exactly at the measured foot.
        assert!(
            (foot_pos(&out, leg).x - (-a)).abs() < 1e-3,
            "the swing must start at the measured foot: {} vs {}",
            foot_pos(&out, leg).x,
            -a
        );

        let pin = c.pin_x[1 - leg];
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
        let plant = foot_pos(&last, leg).x;
        const G: f32 = crate::terrain_grid::GRID_SPACING;
        assert!(
            (plant / G - (plant / G).round()).abs() < 0.05,
            "the plant must be a traced column, got {plant}"
        );
        assert!(plant > pin, "plant {plant} must be ahead of the pin {pin}");
        let depth = cfg.walk_hip_height;
        let reach = low.thigh_len + low.calf_len;
        let max_dx = (reach * reach - depth * depth).max(1.0).sqrt() * 0.9;
        assert!(
            0.5 * (plant - pin) <= max_dx + 1.5,
            "half-stride {} exceeds the reach {max_dx}",
            0.5 * (plant - pin)
        );
    }

    #[test]
    fn the_swing_plan_is_command_led_not_measurement_led() {
        // The stride is the controller's INTENT (v_cmd·T), never a consequence
        // of the body's current speed: a fast-measured twin and a slow-measured
        // twin under the SAME command must aim at the same plant. Any measured
        // weight lets an over-speed body order a longer stride, which feeds the
        // (98, 0) one-footed limit cycle measured on the 120 flat track.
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
        // Early in the swing the ease keeps both feet near the lift-off point;
        // step on to mid-swing, where the aims have actually diverged.
        for _ in 0..10 {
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
        let slow = foot_pos(&o_slow, leg).x;
        let fast = foot_pos(&o_fast, leg).x;
        assert!(
            (fast - slow).abs() < 1.0,
            "the command, not the measured speed, must set the aim: fast {fast} vs slow {slow}"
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

    /// `moving_fic` with the terrain grid raised to a higher tread ahead of the
    /// hip: all columns at `tread_y` (y-down, so smaller = higher).
    fn raised_fic(hip_x: f32, a: f32, v: f32, tread_y: f32) -> Fiction {
        let mut f = moving_fic(hip_x, a, v);
        f.terrain = flat_terrain(hip_x, tread_y);
        f
    }

    #[test]
    fn flat_ground_swing_rides_the_stance_line() {
        // Flat: the scored tread equals the stance pin's surface, so the swing
        // foot lands on the stance line (311 here) minus the lift bell — a
        // ground-anchored constant, NOT `hip.y + depth`, which would dip with
        // every hip sag. The flat case is the general law with equal surfaces.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        let mut out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        // Walk into mid-swing.
        for _ in 0..400 {
            hip_x += 120.0 * DT;
            out = c.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 120.0),
                &cfg,
                DT,
                1.0,
            );
            if !foot_is_stance(&out, c.swing_leg) && c.timer > 0.5 * c.swing_ts {
                break;
            }
        }
        let leg = c.swing_leg;
        let foot = &out.pose.left_foot.pos;
        let foot = if leg == 0 {
            foot
        } else {
            &out.pose.right_foot.pos
        };
        let u = c.timer / c.swing_ts;
        let lift = low.step_height * (std::f32::consts::PI * u).sin().powi(2);
        let stance_line = 311.0; // the fixture's traced surface / seeded plant
        let expected_y = stance_line - lift;
        assert!(
            (foot.y - expected_y).abs() < 1e-2,
            "flat swing must ride the stance line: {} vs {}",
            foot.y,
            expected_y
        );
    }

    #[test]
    fn the_stance_foot_is_world_pinned_in_both_axes() {
        // The stance target must not move when the hip sags or the terrain
        // under the OTHER foot changes: it is the latched ground, verbatim.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c = WalkingCtrl::new(&low);
        let mut fic = moving_fic(0.0, a, 120.0);
        let out0 = c.step(&Command::walk(120.0), &fic, &cfg, DT, 1.0);
        let stance_leg = 1 - c.swing_leg;
        let pinned = foot_pos(&out0, stance_leg);
        // Sag the hip 15 px and step many ticks (through swings of the OTHER
        // leg): the stance foot of the pinned leg must stay exactly put while
        // it remains in stance.
        for k in 0..60 {
            fic.hip.y += 15.0;
            fic.hip.x += 120.0 * DT;
            let out = c.step(&Command::walk(120.0), &fic, &cfg, DT, 1.0);
            if foot_is_stance(&out, stance_leg) {
                let p = foot_pos(&out, stance_leg);
                assert!(
                    (p - pinned).length() < 1e-3,
                    "stance foot moved at tick {k}: {p:?} vs {pinned:?}"
                );
            } else {
                break; // it became the swing leg — the pin was released by schedule
            }
        }
    }

    #[test]
    fn a_higher_tread_pulls_the_swing_foot_to_the_tread_y() {
        // A tread 30 px above the flat floor. The swing foot's y must tend
        // toward the tread (smaller y) instead of `hip.y + depth`.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let flat_y = 311.0;
        let tread_y = 281.0; // 30 px higher
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        let _ = c.step(
            &Command::walk(120.0),
            &raised_fic(hip_x, a, 120.0, flat_y),
            &cfg,
            DT,
            1.0,
        );
        // Wait until a swing starts and its aim is latched from the raised grid.
        let mut out = None;
        for _ in 0..600 {
            hip_x += 120.0 * DT;
            let o = c.step(
                &Command::walk(120.0),
                &raised_fic(hip_x, a, 120.0, tread_y),
                &cfg,
                DT,
                1.0,
            );
            if !foot_is_stance(&o, c.swing_leg) && c.timer > 0.6 * c.swing_ts {
                out = Some(o);
                break;
            }
        }
        let out = out.expect("never reached a terrain swing");
        let leg = c.swing_leg;
        let foot_y = if leg == 0 {
            out.pose.left_foot.pos.y
        } else {
            out.pose.right_foot.pos.y
        };
        // It must be clearly above the flat plant line and heading to the tread.
        let flat_line = out.pose.hip.y + cfg.walk_hip_height;
        assert!(
            foot_y < flat_line - 5.0,
            "the climb swing must lift toward the tread ({tread_y}), got {foot_y} vs flat {flat_line}"
        );
    }

    #[test]
    fn a_climb_commands_a_nonzero_vertical_torso_accel() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        let _ = c.step(
            &Command::walk(120.0),
            &raised_fic(hip_x, a, 120.0, 311.0),
            &cfg,
            DT,
            1.0,
        );
        let mut saw_vertical = false;
        for _ in 0..600 {
            hip_x += 120.0 * DT;
            let o = c.step(
                &Command::walk(120.0),
                &raised_fic(hip_x, a, 120.0, 281.0),
                &cfg,
                DT,
                1.0,
            );
            if o.torso_accel.y.abs() > 1e-3 {
                saw_vertical = true;
                break;
            }
        }
        assert!(saw_vertical, "climbing must emit a vertical torso drive");
    }

    #[test]
    fn a_high_command_shortens_the_swing_to_fit_the_reach() {
        // The 240 px/s / 0.5 s case: a 60 px half-stride does not fit a ~55 px
        // horizontal reach, so the swing must be shortened, not the command
        // silently capped by the pose score.
        let mut low = LowerBodyConfig::default();
        low.swing_duration_ts = 0.5;
        let c = WalkingCtrl::new(&low);
        let max_dx = 55.0;
        let t = c.swing_ts_for(240.0, max_dx);
        assert!(t < 0.5, "a high command must shorten the configured swing");
        assert!(
            240.0 * t * 0.5 <= SWING_STRIDE_SAFE * max_dx + 1e-3,
            "budgeted half-stride exceeds reach: t={t}"
        );
        // A slow command keeps the configured swing.
        assert!((c.swing_ts_for(30.0, max_dx) - 0.5).abs() < 1e-6);
        // Hold / reverse-free stop keeps it too (division guard).
        assert!((c.swing_ts_for(0.0, max_dx) - 0.5).abs() < 1e-6);
    }

    #[test]
    fn the_effective_swing_time_stays_in_bounds() {
        let mut low = LowerBodyConfig::default();
        low.swing_duration_ts = 0.5;
        let c = WalkingCtrl::new(&low);
        for v in [1.0, 60.0, 120.0, 240.0, 400.0] {
            let t = c.swing_ts_for(v, 55.0);
            assert!(
                t <= 0.5 + 1e-6 && t >= MIN_SWING_TS - 1e-6,
                "v={v} t={t} out of bounds"
            );
        }
    }
}
