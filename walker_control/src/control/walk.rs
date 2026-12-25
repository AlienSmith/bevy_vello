use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::smoothstep01;
use super::output::{ControlOut, Handoff};
use super::step::Step;

/// The swing foot's path from lift-off to plant.
mod arc;
/// The two exits (cliff → fall, jump → standalone jump).
pub(super) mod exit;
/// The walk law: stride (rule 1), hip height (rule 2) and the pose grade.
mod law;

/// Settling time of the height servo's vertical velocity target, seconds. The
/// target is a slow ground-referenced quantity (plant surfaces − depth), so a
/// fixed first-order approach keeps the vertical command calm at every phase
/// boundary. NOTE: this only shapes the *velocity request*; the authoritative
/// pose height is `pose_y` (the swing-aligned ease below).
const HEIGHT_TAU: f32 = 0.25;

/// Fraction of the reach envelope (`reach_dx`) the half-stride `stride/2` is
/// allowed to use: `stride <= 2·SWING_STRIDE_SAFE·reach_dx`. The remainder is
/// margin for the swing-servo lag and the measured-hip prediction error. See
/// `WalkingCtrl::stride_law` in [`law`].
const SWING_STRIDE_SAFE: f32 = 0.85;

/// Never schedule a swing shorter than this (90 Hz: ~11 ticks). It is also the
/// cadence floor that caps the plan speed: `|v_plan| <= stride / MIN_SWING_TS`,
/// so the hip is never asked to advance faster than the legs can replant.
const MIN_SWING_TS: f32 = 0.12;

/// Fraction of a swing over which the vertical ease completes. The foot must
/// already be at the landing height when its x crosses a riser face, or the
/// ground clamp has to lift it a whole riser in one tick. `1.0` = the same clock
/// as the horizontal ease (the old behaviour); `0.6` reaches the tread at 60 %
/// of the swing and holds it. Inert on flat (`start_y == y_p`).
const VERT_LEAD: f32 = 0.6;

/// How far the landing must be ABOVE the lift-off foot (smaller y in this
/// y-down frame) before the swing counts as a CLIMB and the vertical ease earns
/// its [`VERT_LEAD`]. Below this the arc is flat or descending: there is no
/// riser face to clear, so completing the height early would only flatten the
/// step (see the descent measurement in the swing block).
const CLIMB_EPS: f32 = 1.0;

/// Minimum |hip − commanded swing foot| chord as a fraction of `depth`, px.
///
/// The foot-height cap keeps the boot from being commanded above the pelvis, and
/// a foot 6 px under the hip is a chord of 6 px: the strut's `rest_length`
/// collapses, the leg folds to almost nothing, and the *physical* particle is
/// flung well above the hip (measured 43 px above the command). A foot may not be
/// commanded closer to the hip than this — the arc must stay a leg, not a fold.
///
/// The arc's lowest legal point IS a short chord by nature, but the hip is what
/// should come down to meet it, not the foot up to the hip.
const MIN_SWING_CHORD_FRAC: f32 = 0.55;

/// How far above the pose hip the swing foot may be lifted, px. A lift arc is
/// allowed to clear a riser, but a boot that reads *higher than the pelvis* is
/// not a step, it is a kick — and with a fixed `step_height` bell it happens
/// whenever the riser is tall enough to eat the standing depth (70 px riser vs
/// an 88 px hip: only 18 px of tread sits below the hip, then the bell is
/// subtracted on top). Flat never trips it (measured: 0 ticks); terrain does.
const FOOT_ABOVE_HIP_MAX: f32 = 6.0;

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

/// The **simple force-driven walk** — the walking gait controller.
///
/// The logic is three pieces around one tick:
///
/// - [`law`] — **the walk law**: rule 1 (a stride: `v_cmd·T` on continuous
///   ground, one measured tread on a staircase) and rule 2 (the hip sits
///   `depth` above the LOWER of the stance pin and the landing tread), plus the
///   swing clock and the per-frame pose grade.
/// - [`arc`] — the swing foot's path from its measured lift-off point to the
///   scored plant.
/// - [`exit`] — the two exits: the walk-off-cliff hand-over to the fall
///   controller, and the jump-intent latch that hands the body to the standalone
///   jump. Neither reads the stride plan or the grade.
///
/// This file is the orchestration and the bookkeeping: the world pins, the
/// swing-leg choice, the direction flip. The torso is driven by the planned hip
/// velocity (`Impulse::plan_vel`); the stance leg holds the body up through the
/// hip↔foot strut + knee triangle, and a stance foot is a world pin. The
/// controller integrates only schedule state (phase clock, pins, swing
/// endpoints) and reads the body through [`Fiction`] — Law 2.
#[derive(Debug, Clone)]
pub struct WalkingCtrl {
    /// Nominal swing duration, seconds (from
    /// [`LowerBodyConfig::swing_duration_ts`]): the slow-walk default that turns
    /// the command speed into a stride length (`|v_plan| · swing_ts`).
    swing_ts: f32,
    /// Clock of the swing currently in progress, seconds. Derived at lift-off
    /// from the stride the law chose: `T = stride / |v_plan|`, floored at
    /// [`MIN_SWING_TS`]. It is the schedule the swing plays out on — the pin
    /// latches at the scored plan when it expires.
    swing_ts_eff: f32,
    /// Stride length latched for the swing in progress, px (signed): the path
    /// advance the law chose at lift-off, clamped to
    /// `2·SWING_STRIDE_SAFE·reach_dx` so the whole step stays inside the reach
    /// envelope. `|v_plan| · swing_ts_eff == |swing_stride|` by construction.
    swing_stride: f32,
    /// The grader's rule-1 mode for the swing in progress: `Some(length)` when
    /// the terrain measured a tread at lift-off (the stride-length law), `None`
    /// on continuous ground (the velocity law). Latched at lift-off so the grade
    /// cannot change mode mid-swing as a step scrolls out of the grid.
    swing_stride_len: Option<f32>,
    /// Peak lift of the swing foot for the swing in progress, px. **Derived from
    /// the terrain at lift-off**, floored by `swing_clearance`: the arc must
    /// clear the highest surface between where the foot left and where it is
    /// going, and must still be a visible step when there is nothing to clear.
    ///
    /// It is NOT floored by the rig's stair `step_height`: lifting a flat swing
    /// 60 px in a 0.28 s arc demanded ~800 px/s of foot vertical travel and the
    /// compliant leg could not settle back to the tread before the swing clock
    /// expired (measured: foot still ~20 px above the flat floor at u = 1).
    ///
    /// A single fixed height was wrong on tall risers: with an 88 px hip and a
    /// 70 px riser the tread is only 18 px below the pelvis, and subtracting a
    /// fixed 60 px bell then put the boot 37 px ABOVE the hip. The
    /// [`FOOT_ABOVE_HIP_MAX`] clamp below bounds that; the terrain term is what
    /// makes the arc honest.
    swing_lift: f32,
    /// Full leg reach `thigh_len + calf_len`, px.
    reach: f32,

    seeded: bool,
    /// Seconds since the gait began (squat + force ramp clock).
    since: f32,
    /// Measured hip→foot depth at entry, evaluated into the squat.
    entry_depth: f32,

    /// The hip y the POSE carries — the height law's target, slewed across the
    /// swing. This is the only place the commanded height lives: the actuator
    /// reads it as `pose.hip.y` and the stance strut folds the leg to it. It is
    /// NOT the measured hip y (doing that made the strut hold the live chord,
    /// so the leg never squatted and the hip rode the passive vault to full
    /// reach). See `plans/walk-2.5s-stall-findings.md`.
    pose_y: f32,
    /// `pose_y` at the moment of the last lift-off — the start of the swing's
    /// height ease.
    pose_y_from: f32,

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
    /// Foot **world x** at swing lift-off, latched from the MEASURED foot. The
    /// swing eases in WORLD x, not in the hip-relative offset: the offset's
    /// endpoint (`aim_x − hip.x`) shrinks as the hip advances, so easing it made
    /// the commanded foot step BACKWARDS mid-swing (measured on the stairs: 24
    /// backsteps ≥1 px in 12 swings, e.g. `610 → 600`). World x is monotone by
    /// construction once the aim is locked.
    swing_from_x: f32,
    /// World x of the plant the pose score chose, re-read every swing tick
    /// ([`pose_score::choose`]). Latched only as the fallback for a tick whose
    /// columns are all unmeasured, so the arc never loses its target.
    swing_aim_x: f32,
    /// World y of that chosen column's traced surface. The climb pose target
    /// lands the swing foot here instead of at `hip.y + depth`.
    swing_aim_y: f32,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,
    /// Travel sign the current step / stride was planned with. A command
    /// direction flip (forward step interrupted by a backward walk, or the
    /// reverse) is detected against this and the gait re-seeds its pins/step
    /// for the new direction (see [`Self::reseed_direction`]).
    step_dir: f32,
    /// Set once the walk has crossed a cliff lip and wants the body handed to the
    /// fall controller; consumed by `Controller::take_handoff`.
    handoff: Option<Handoff>,
}

impl WalkingCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            swing_ts: cfg.swing_duration_ts.max(0.05),
            swing_ts_eff: cfg.swing_duration_ts.max(0.05),
            swing_stride: 0.0,
            swing_stride_len: None,
            swing_lift: 0.0,
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            seeded: false,
            since: 0.0,
            entry_depth: 0.0,
            pose_y: 0.0,
            pose_y_from: 0.0,
            phase: WalkPhase::DoubleSupport,
            timer: 0.0,
            swing_leg: 0,
            pin_x: [0.0; 2],
            pin_y: [0.0; 2],
            swing_from_x: 0.0,
            swing_aim_x: 0.0,
            swing_aim_y: 0.0,
            steps: 0,
            step_dir: 1.0,
            handoff: None,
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

    /// Latch the world pins and pick the swing leg from the measured feet,
    /// aware of which feet are actually TOUCHING.
    ///
    /// A still-airborne foot — the jump's leap leg at the landing handover —
    /// must NOT become a floor stance pin: latching `pin_y` from the terrain
    /// for it commanded it ~60 px down in one tick and kicked it forward, then
    /// the pin yanked it back. Instead a non-touching foot becomes the swing
    /// leg, and while it is still in the double-support tick its pin keeps its
    /// MEASURED y so the stance target does not drag it to the floor.
    ///
    /// With both feet grounded (or neither) the swing leg stays the trailing
    /// foot in the travel direction, as before. Returns the entry hip→foot depth
    /// from the grounded foot when there is one.
    fn latch_feet(&mut self, s: f32, fiction: &Fiction) -> f32 {
        let touching = [fiction.feet[0].touching, fiction.feet[1].touching];
        for i in 0..2 {
            self.pin_x[i] = fiction.feet[i].pos.x;
            self.pin_y[i] = if touching[i] {
                // Latch the ground, not the (possibly lagging) foot particle.
                fiction
                    .terrain
                    .surface_near(fiction.feet[i].pos.x)
                    .unwrap_or(fiction.feet[i].pos.y)
            } else {
                // Not on the ground: never invent a floor surface under it.
                fiction.feet[i].pos.y
            };
        }
        self.swing_leg = match touching {
            [true, false] => 1,
            [false, true] => 0,
            _ => {
                let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
                if behind(0) <= behind(1) {
                    0
                } else {
                    1
                }
            }
        };
        self.swing_from_x = fiction.feet[self.swing_leg].pos.x;
        self.swing_aim_x = fiction.feet[self.swing_leg].pos.x;
        self.swing_aim_y = self.pin_y[self.swing_leg];
        self.step_dir = s;

        // Entry depth from the grounded foot if there is one (an airborne foot's
        // height is not a hip→support depth); both feet when neither touches.
        let any_touch = touching[0] || touching[1];
        let mut depth = 0.0;
        let mut n = 0u32;
        for i in 0..2 {
            if any_touch && !touching[i] {
                continue;
            }
            depth += fiction.feet[i].pos.y - fiction.hip.y;
            n += 1;
        }
        if n == 0 {
            depth = fiction.feet[0].pos.y - fiction.hip.y;
            n = 1;
        }
        depth / n as f32
    }

    /// First tick: latch the measured plants and pick the foot to swing first
    /// (contact-aware; see [`Self::latch_feet`]).
    fn seed(&mut self, cmd: &Command, fiction: &Fiction, facing: f32) {
        self.seeded = true;
        self.since = 0.0;
        self.phase = WalkPhase::DoubleSupport;
        self.timer = 0.0;
        self.steps = 0;

        let s = Self::travel_sign(cmd, facing);
        let depth = self.latch_feet(s, fiction);
        self.entry_depth = depth.clamp(20.0, self.reach);
        // The height ease starts from the MEASURED hip, not the standing rig:
        // the entry pose is wherever the body actually is, and the first swing
        // eases to the law's `low_y − depth` from here.
        self.pose_y = fiction.hip.y;
        self.pose_y_from = fiction.hip.y;
    }

    /// Re-latch the world pins and the step from the MEASURED feet when the
    /// commanded travel direction flips mid-walk (a forward step interrupted by
    /// a backward walk, or the reverse). This is `seed()`'s pin/step part
    /// WITHOUT the entry squat/pose reset, so the squat depth and the `since`
    /// clock carry on and the next swing waits only the normal double support.
    ///
    /// Erasing the old pins is the point: a stance pin is a world anchor, and
    /// after a reversal the old anchor sits on the wrong side of the body — the
    /// reach gate then rejects every candidate and the gait would otherwise
    /// freeze in double support re-submitting that stale world position.
    /// Re-latching on the measured feet makes the first plant in the new
    /// direction reachable again.
    fn reseed_direction(&mut self, s: f32, fiction: &Fiction) {
        self.latch_feet(s, fiction);
        self.phase = WalkPhase::DoubleSupport;
        self.timer = 0.0;
    }

    /// Take the cliff handoff the last `step` requested, if any.
    pub fn take_handoff(&mut self) -> Option<Handoff> {
        self.handoff.take()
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

        // ---- Squat: ease the commanded hip→foot depth down ----
        let crouch_t = cfg.walk_crouch_ts.max(1e-3);
        let ramp = smoothstep01(self.since / crouch_t);
        let depth = self.depth_now(cfg, ramp);
        // The ONE reach envelope: the horizontal leg of the reach grader's own
        // chord (`FeetReach`: |foot − end hip| ≤ REACH_SAFE_FRACTION·reach, with
        // the vertical leg = depth). The swing clock and the ideal clamp use
        // the same number the grader accepts, so they cannot disagree about
        // where the leg can plant.
        let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * self.reach;
        let reach_dx = (reach_safe * reach_safe - depth * depth).max(0.0).sqrt();

        let v_cmd = cmd.vx();
        let s = Self::travel_sign(cmd, facing);

        // ---- Direction flip: interrupt the step and re-latch the pins ----
        // Only a commanded direction counts (a released/zero command braking
        // to a stop must not flip the step). A forward step interrupted by a
        // backward walk (or the reverse) drops the step in progress and
        // re-seeds the pins from the measured feet for the new direction, so
        // the next plant is reachable instead of freezing in double support.
        let cmd_dir = if v_cmd.abs() > 1e-3 {
            v_cmd.signum()
        } else {
            self.step_dir
        };
        if self.seeded && fiction.grounded && cmd_dir != self.step_dir {
            self.reseed_direction(cmd_dir, fiction);
        }

        // ---- Exit: the cliff lip limit and the walk-off handover (walk/exit.rs) ----
        // One threshold (`airborne_min_drop`) decides walkable step vs cliff for
        // both the placement and the handover. While approaching, the plan may
        // not plant past the lip; once the hip is past it the walk hands the
        // body to the fall controller, which tucks both feet under the hip.
        let exit = exit::cliff_exit(
            &fiction.terrain,
            fiction.hip.x,
            s,
            fiction.grounded,
            cfg.airborne_min_drop,
        );
        let cliff_lip = exit.lip;
        if let Some(h) = exit.handoff {
            self.handoff = Some(h);
        }

        // ---- Leaving the ground is NOT this controller's problem ----
        // The gait's stance pins are world GROUND points; past a ledge there is
        // no ground under them, so a ballistic fall is a different job. The mode
        // machine hands the body to [`AirborneCtrl`](super::AirborneCtrl) the
        // tick `fiction.grounded` goes false, and hands it back here once a foot
        // touches again. This controller therefore always has ground: if it is
        // stepped while ungrounded that is a wiring bug, and starting a swing
        // from a stale pin is exactly the failure that controller exists to
        // prevent.

        // ---- Rule 1: the stride law for this tick (walk/law.rs) ----
        // The stride is a LENGTH — one measured tread on a staircase, `|v_plan| ·
        // swing_ts` on continuous ground — clamped to
        // `2·SWING_STRIDE_SAFE·reach_dx` so the whole step stays inside the reach
        // envelope. The clock is DERIVED from it (`T = stride / |v_plan|`), so a
        // fast command shortens the swing instead of outrunning a fixed timer.
        let tread = fiction
            .terrain
            .nose_spacing(crate::pose_score::CORNER_STEP_THRESHOLD);
        let law = self.stride_law(v_cmd, reach_dx, tread);

        // ---- Gait clock: double support → swing → double support (walk/law.rs) ----
        self.advance_phase(&law, tread, depth, s, cliff_lip, fiction, cfg, dt);

        // The clock and stride latched at lift-off for THIS swing.
        let swing_ts = self.swing_ts_eff;
        let swing = self.phase == WalkPhase::Swing;
        let u = if swing {
            (self.timer / swing_ts.max(1e-3)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        // Rule 1's plan speed: while swinging, the speed latched at lift-off —
        // the command may slow the hip, never outrun the step; in double support
        // (or a swing latched at a standstill), the command capped at the cadence
        // the stride can be played at.
        let v_plan = if swing {
            let v_latch = self.swing_stride / swing_ts.max(1e-3);
            if v_latch.abs() > 1e-3 {
                v_cmd.clamp(-v_latch.abs(), v_latch.abs())
            } else {
                law.v_plan
            }
        } else {
            law.v_plan
        };

        // ---- Landing height: the scored plant's traced tread, flat included ----
        // The swing foot lands on the surface the scorer chose — never on
        // `hip.y + depth`, which dips below the floor whenever the hip sags.
        // A swing only starts with a scored aim, so `swing_aim_y` is the
        // landing tread throughout the swing.
        let plant_y = self.swing_aim_y;

        // ---- Rule 2: the hip sits `depth` above the LOWER of the stance pin
        // and the landing tread (walk/law.rs) ----
        let height = self.height_law(swing, plant_y, depth);
        let hip_target_y = height.hip_target_y;

        // ---- Rule 1, PROJECTED ONTO THE GROUND ----
        // `v_cmd` is a PATH speed: it says how fast the hip travels, not how
        // fast it travels *horizontally*. The stride band in [`pose_score`] is
        // however a statement about how far ahead of the stance pin a foot may
        // land, i.e. a HORIZONTAL ground distance. So the band has to be sized on
        // the horizontal share of one swing's travel:
        //
        //     dx = sign(v_cmd) · sqrt(max(0, (v_cmd·T)² − dy²))
        //
        // with `dy` the hip rise this swing is planned to make — the height law's
        // own start (`pose_y_from`, latched at lift-off) and target
        // (`hip_target_y`) above.
        //
        // The first step of a staircase correctly reports `dy ≈ 0`: the height
        // law takes the LOWER of the two plants, and on the step that reaches a
        // riser the lower plant is still the current stance foot. So the climb
        // begins on the SECOND step, once the stance pin is the upper tread —
        // by the law, not by a special case here.
        let path_len = (v_plan * swing_ts).abs();
        let dy_climb = if swing {
            hip_target_y - self.pose_y_from
        } else {
            0.0
        };
        let dx_ground = (path_len * path_len - dy_climb * dy_climb).max(0.0).sqrt()
            * if v_plan < 0.0 { -1.0 } else { 1.0 };
        let hip_advance = Vec2::new(dx_ground, dy_climb);

        // ---- Re-grade the landing pose every swing tick (walk/law.rs) ----
        self.rescore_aim(
            swing,
            swing_ts,
            dx_ground,
            hip_advance,
            s,
            depth,
            cliff_lip,
            fiction,
        );

        // ---- Foot targets: the stance pins and the swing arc (walk/arc.rs) ----
        let (feet, stance) = self.emit_feet(swing, u, plant_y, depth, fiction, cfg);
        let plan = feet;

        // ---- Rule 2's reach corridor: the world pins stay inside reach ----
        // The anchors the hip must stay within reach of: the stance pin while
        // swinging (the plant only has to be in reach at touchdown, where the
        // hip is its midpoint — the `FeetReach` gate keeps that legal), and both
        // pins in double support. At `depth = 100` the chord leaves only
        // `sqrt(105.6² − 100²) = 33.9 px` of horizontal room, so a hip that
        // outruns the step or leans too high would stretch a stance pin. A legal
        // plan (`stride <= 2·SWING_STRIDE_SAFE·reach_dx`) never trips the floor.
        let stance_anchor = Vec2::new(
            self.pin_x[1 - self.swing_leg],
            self.pin_y[1 - self.swing_leg],
        );
        let double_anchor = [
            Vec2::new(self.pin_x[0], self.pin_y[0]),
            Vec2::new(self.pin_x[1], self.pin_y[1]),
        ];
        let anchors: &[Vec2] = if swing {
            std::slice::from_ref(&stance_anchor)
        } else {
            &double_anchor
        };

        // ---- Torso drive: the gait's only horizontal authority ----
        // The command is the HIP speed along its path, not the horizontal
        // component. Project it onto the ground with the swing's planned rise
        // (`dx_ground` already carries the sign); flat keeps `v_plan` exactly.
        // Ramp the horizontal plan with the squat clock so a step command
        // accelerates the body over the crouch window instead of asking for
        // an instantaneous velocity write at the command edge.
        let v_ref_x = (dx_ground / swing_ts.max(1e-3)) * ramp;

        // ---- Vertical: the height law is the POSE, with the reach floor ----
        // Rule 2's target goes into the POSE and the strut performs it. It is
        // eased across the whole swing — the same `u`/`smootherstep` clock the
        // swing foot uses — so that at touchdown the emitted pose is exactly the
        // pose `choose()` judged feasible (no pose/gate disagreement from a
        // lagging height), and a stair boundary (the lower surface changing
        // ~40 px at touchdown, when `pin_y` is latched) is interpolated over a
        // full step instead of stepped in one frame.
        //
        // The target is floored by the reach discs of both plants: the hip sits
        // `depth` above the lower plant, but never so high that either plant
        // leaves the leg's reach (y-down: a larger y is lower).
        let hip_target_y = hip_target_y.max(law::reach_floor_y(
            anchors,
            reach_safe,
            fiction.hip.x + v_ref_x * dt,
        ));
        self.pose_y_step(swing, u, hip_target_y, dt, cfg);

        // Vertical velocity REQUEST toward the same target the pose eases to.
        // The pose alone is not enough: a shortened stance chord can resolve by
        // pulling the FOOT up off its surface. Driving the body down at the same
        // time makes both effects agree — the leg folds AND the mass follows it
        // into the squat.
        let v_ref_y = if fiction.grounded {
            ((hip_target_y - fiction.hip.y) / HEIGHT_TAU).clamp(-cfg.climb_v_max, cfg.climb_v_max)
        } else {
            0.0
        };

        // The hip JOINT REFERENCE fed to the actuator. x is a bounded lead
        // (one tick of planned travel) so a stride that runs short never hands
        // the stiff hip servo a large error; y is the ease above, which IS the
        // height law. Both the strut rest length and the IK knee target are
        // derived from this one point, so they can never disagree.
        //
        // Command the hip joints UPRIGHT (world), NOT the measured lean: the
        // hip servos are ~10,000x stiffer than the attitude couple, so
        // following a pitch drove the hip BACKWARD.
        let mut hip_ref = Vec2::new(fiction.hip.x + v_ref_x * dt, self.pose_y);
        // Clamp it into the reach corridor of the two plants: the pose hip may
        // not leave the discs, so the strut can never be told to stretch past
        // the leg. The carried pose height is the clamped one.
        hip_ref = law::clamp_hip_corridor(hip_ref, anchors, reach_safe);
        self.pose_y = hip_ref.y;
        // The horizontal request that carries the hip to that point: the plan's
        // speed while the corridor is not binding, and the pull back inside
        // reach when it is — the controller owns the external force, so it can
        // clamp the hip's advance.
        let v_ref_x = if dt > 1e-6 {
            (hip_ref.x - fiction.hip.x) / dt
        } else {
            v_ref_x
        };
        let plan_v = Vec2::new(v_ref_x, v_ref_y);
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
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            // The planned root velocity (telemetry; y is the measured motion).
            hip_vel: plan_v,
            // The impulse carries BOTH axes: x is the drive, y is the height
            // servo working WITH the pose fold. Letting the pose fold the leg
            // alone let the stance foot resolve the shortening by lifting off;
            // the vertical impulse is what makes the MASS follow the fold.
            impulse: super::output::Impulse::plan_vel(plan_v),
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
mod tests;
