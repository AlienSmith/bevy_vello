//! **The walk law** — rule 1 (a stride for the floor), rule 2 (the hip height)
//! and the per-frame pose grade.
//!
//! - **Rule 1 — stride.** Two modes, chosen by whether the terrain measures a
//!   repeatable *tread* ([`TerrainGrid::nose_spacing`](crate::terrain_grid::TerrainGrid::nose_spacing)):
//!   on continuous ground the stride is `v_cmd · T` (the swing clock times the
//!   command speed); on a staircase it is one tread, so both feet land on the
//!   noses. The swing clock follows the same choice: the configured `swing_ts`
//!   on continuous ground, `tread / v_cmd` on stairs.
//! - **Rule 2 — hip height.** The hip sits `depth` above the LOWER of the
//!   stance pin and the candidate's tread (`max` in this y-down frame), so both
//!   feet stay inside the reach envelope. The grader's imagined end pose uses
//!   the same expression, and the swing foot's own `y` is part of the reach
//!   chord test.
//! - **Grade.** [`pose_score::choose`] scores the traced columns ahead of the
//!   pin: the midpoint-hip law on continuous ground, the stride-length law on a
//!   staircase, with the reach chord as the hard gate.

use glam::Vec2;

use crate::observe::Fiction;
use crate::pose_score::{self, ScoreInput};

use super::super::config::ControlConfig;
use super::super::math::smootherstep01;
use super::{WalkPhase, WalkingCtrl, MIN_SWING_TS, SWING_STRIDE_SAFE};

/// Rule 2's two outputs for one tick: the stance pin's surface and the hip
/// height the law wants (`depth` above the lower of the two plants).
pub(super) struct HeightLaw {
    /// Traced surface of the stance pin, y-down.
    pub stance_line: f32,
    /// The height law's target for the pose hip.
    pub hip_target_y: f32,
}

impl WalkingCtrl {
    /// The swing duration to use for a swing starting now.
    ///
    /// A swing of `T` at commanded speed `v` implies a half-stride `v·T/2`
    /// (the hip sits midway between the two feet at touchdown). That must fit
    /// `reach_dx` — the horizontal leg of the reach grader's own chord,
    /// `√((0.96·reach)² − depth²)` — or the pose score has no reach-feasible
    /// plant. With a long fixed `T` at high speed the implied stride is longer
    /// than that, so the duration is shortened to `T_max = 2·SAFE·reach_dx / v`.
    /// Never lengthens the configured swing.
    pub(super) fn swing_ts_for(&self, v_cmd: f32, reach_dx: f32) -> f32 {
        let v = v_cmd.abs().max(1.0);
        let t_reach = 2.0 * SWING_STRIDE_SAFE * reach_dx / v;
        t_reach.clamp(MIN_SWING_TS, self.swing_ts)
    }

    /// Swing duration that makes the body advance **one tread** per swing, or
    /// `None` when the terrain shows no repeatable tread.
    ///
    /// # The law
    ///
    /// A swing advances the body by `v · T` (path speed × swing time). To put the
    /// next foot on the next nose, that advance must equal the tread:
    ///
    /// ```text
    /// T = tread / v
    /// ```
    ///
    /// With a tread of `40 px` at `v = 120 px/s` that is `T = 0.333 s`; on flat
    /// ground a stride of `67 px` would ask for `0.56 s`, which is why the law is
    /// gated on a *measured* tread and never applied there.
    ///
    /// # Why this is a correction, not a preference
    ///
    /// Measured on the 40 px flight with a fixed `T = 0.28` (`v·T = 33.6 px`), the
    /// per-plant advance was `30.7 px` and each leg's own stride `60 px` — i.e.
    /// **1.5 treads per swing**. A half tread cannot be split between two legs,
    /// so the gait alternates "two treads, then one": the foot lands `nose + δ`,
    /// `δ` accumulates, and when it reaches a tread the leg skips one. That is the
    /// pattern this law removes — not by tuning the staircase, but by letting the
    /// swing clock read the staircase it is walking on.
    ///
    /// # Bounds
    ///
    /// The duration is the law's own `tread / v` — it is NOT clamped to the
    /// configured `swing_ts`, because that value is only a default for terrain
    /// with no tread to read. Capping it there would make the law fire only when
    /// the staircase happened to be short enough to fit a constant, which is the
    /// original "staircase must fit the swing time" coupling in disguise.
    ///
    /// The real bound is physical: the step must still be within the leg's
    /// half-stride, `0.5 · v · T · SWING_STRIDE_SAFE <= reach_dx`. A tread that
    /// fails that is simply too long for the leg at this speed, so `None` is
    /// returned and the caller keeps the reach-budgeted clock.
    pub(super) fn tread_swing_ts(&self, v_cmd: f32, reach_dx: f32, tread: f32) -> Option<f32> {
        let v = v_cmd.abs();
        if v < 1.0 || !tread.is_finite() || tread <= 0.0 {
            return None;
        }
        let t = tread / v;
        // Half the advance must fit the leg.
        if 0.5 * tread * SWING_STRIDE_SAFE > reach_dx {
            return None;
        }
        Some(t.max(MIN_SWING_TS))
    }

    /// Rule 2 — the hip's target height: `depth` above the LOWER of the stance
    /// pin and the landing tread.
    ///
    /// Unconditional — no climb gate, no measured-foot filter. Both inputs are
    /// stored PLAN values (the world pin's latched surface, the scored aim's
    /// tread), so the height servo anticipates a step-up a full swing early and
    /// never chases foot-particle lag.
    ///
    /// The `max` (the LOWER surface) is what keeps the HIP from running ahead of
    /// the support leg: while the swing is still airborne the body is held by the
    /// stance pin, so raising the hip to the landing tread during the swing
    /// would leave the stance foot behind it. On flat this is exact, and that is
    /// why the flat walk depends on it. `plans/vertical-stabilizer.md` and the
    /// 2.5 s-stall work both lean on it.
    ///
    /// On a CLIMB it has a side effect that is not a height-law problem but a
    /// reach one: the hip only rises at touchdown, so the freshly-planted upper
    /// tread sits just `depth − riser` under the pelvis (18 px for a 70 px
    /// riser). Any swing foot that then has to reach *forward and up* to the NEXT
    /// tread starts from a very short chord. See the chord floor in
    /// [`walk::arc`](super::arc).
    pub(super) fn height_law(&self, swing: bool, plant_y: f32, depth: f32) -> HeightLaw {
        let stance_line = self.pin_y[1 - self.swing_leg];
        let low_y = if swing {
            stance_line.max(plant_y)
        } else {
            self.pin_y[0].max(self.pin_y[1])
        };
        HeightLaw {
            stance_line,
            hip_target_y: low_y - depth,
        }
    }

    /// The commanded hip→foot depth this tick, eased from the entry depth to
    /// [`ControlConfig::walk_hip_height`] over the squat clock.
    pub(super) fn depth_now(&self, cfg: &ControlConfig, ramp: f32) -> f32 {
        (self.entry_depth + (cfg.walk_hip_height - self.entry_depth) * ramp)
            .clamp(20.0, (self.reach - 4.0).max(20.0))
    }

    /// Advance the gait clock one tick: double support → swing (the lift-off
    /// plan) or swing → double support (the pin latch).
    pub(super) fn advance_phase(
        &mut self,
        v_cmd: f32,
        reach_dx: f32,
        depth: f32,
        s: f32,
        cliff_lip: Option<f32>,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
    ) {
        let crouch_t = cfg.walk_crouch_ts.max(1e-3);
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
                    // duration is shortened until `v_cmd·T/2` fits `reach_dx`.
                    self.swing_ts_eff = self.swing_ts_for(v_cmd, reach_dx);
                    // TERRAIN-FIRST CLOCK: if the ground in view has a repeatable
                    // tread, the swing lasts exactly long enough for the body to
                    // advance one tread (`T = tread / v`). This is what keeps the
                    // plants on the noses; see [`Self::tread_swing_ts`]. On flat,
                    // ramp and FBM there is no tread measured, so the configured
                    // clock above stands unchanged.
                    if let Some(tread) = fiction
                        .terrain
                        .nose_spacing(pose_score::CORNER_STEP_THRESHOLD)
                    {
                        // Fitted to the COMMANDED speed, deliberately. The
                        // landing prediction in `pose_score` is
                        // `2·(hip + v_cmd·T) − pin`, so the clock has to be the
                        // inverse of that same `v` or the two disagree and the
                        // plant is scored against a hip position the stride never
                        // delivers. (Fitting the measured `v_hip` instead was
                        // tried and measurably worse: per-plant 33.8 → 35.8 px,
                        // shin-inside-solid 0 → 25 ticks. The terrain's speed loss
                        // is real, but it belongs in the prediction, not here.)
                        if let Some(t) = self.tread_swing_ts(v_cmd, reach_dx, tread) {
                            self.swing_ts_eff = t;
                        }
                    }
                    // Lift-off stride budget, projected on the ground. There is
                    // no chosen plant yet, so the height law's `low_y` at this
                    // instant is the lower of the two STANCE pins (both feet are
                    // still down): that is the rise this swing is actually about
                    // to ask for. It is `0` unless the two pins differ, which is
                    // exactly the "first step is level, the climb starts on the
                    // second" behaviour — see the projected-stride block below.
                    let stance_low = self.pin_y[0].max(self.pin_y[1]);
                    let dy_liftoff = (stance_low - depth) - self.pose_y;
                    let path_len = (v_cmd * self.swing_ts_eff).abs();
                    let dx_liftoff = (path_len * path_len - dy_liftoff * dy_liftoff)
                        .max(0.0)
                        .sqrt()
                        * if v_cmd < 0.0 { -1.0 } else { 1.0 };
                    // Ask the pose score where the swing foot should land.
                    // Only the traced columns are candidates, so a window that
                    // has not been measured yet yields no plant and the gait
                    // holds in double support instead of inventing an x. There
                    // is no fallback law: an unmeasured plant is precisely the
                    // failure the grid exists to prevent.
                    // The command is a HIP speed (path speed), so the landing
                    // prediction needs its HORIZONTAL component: project the
                    // swing's path length onto the ground exactly like the
                    // stride does. On flat this is `v_cmd` identically.
                    let v_cmd_x = dx_liftoff / self.swing_ts_eff.max(1e-3);
                    let pin_x = self.pin_x[1 - self.swing_leg];
                    let pred_x = fiction.hip.x + v_cmd_x * self.swing_ts_eff;
                    let base = ScoreInput {
                        pin_x,
                        pin_y: self.pin_y[1 - self.swing_leg],
                        hip_x: fiction.hip.x,
                        depth,
                        v_ref_x: v_cmd_x,
                        t_remaining: self.swing_ts_eff,
                        reach: self.reach,
                        travel_sign: s,
                        hip_advance: Vec2::new(dx_liftoff, dy_liftoff),
                        // STRIDE-LENGTH LAW — used whenever the terrain has a
                        // measurable tread. The step is then a LENGTH from the pin,
                        // so a stair step is exactly one stair and `T` never sizes
                        // it.
                        //
                        // Continuous ground keeps the time law, and that is a
                        // measured decision, not a shortcut. Forcing a stride
                        // target with `dx` as the fallback regressed every metric
                        // there (flat step 66.9 → 71.4 px; stair double support
                        // 16.6 % → 39.5 %) because open ground has no discrete
                        // plant to aim at — `v·T` is already the honest stride
                        // there, and the velocity law is what keeps it tracking.
                        // Where the geometry IS discrete, the length law is
                        // dramatically better: every step exactly 40 px, 0 px shin
                        // penetration.
                        //
                        // Time-based scoring is retained for reactive recovery (a
                        // hit must find a support step NOW, not a stride ahead).
                        stride_len: fiction
                            .terrain
                            .nose_spacing(pose_score::CORNER_STEP_THRESHOLD),
                    };
                    // Score once: the reach rule is the only hard gate (`∞` above
                    // the chord); the cost terms rank what is left.
                    let aim = pose_score::choose_before(&fiction.terrain, &base, cliff_lip);
                    if let Some(aim) = aim {
                        // Start at the foot's MEASURED offset: the actuator
                        // holds the real foot a few px off the stance pin, so
                        // starting from the pin commands a backward first tick.
                        self.swing_from_x = fiction.feet[self.swing_leg].pos.x;
                        self.swing_aim_x = aim.x;
                        self.swing_aim_y = aim.y;
                        // Anchor the height ease at the pose y we are leaving,
                        // so `u = 0` is continuous and `u = 1` lands exactly on
                        // the new target (which may be a whole stair above).
                        self.pose_y_from = self.pose_y;
                        // How high this arc must rise, derived from the TERRAIN:
                        // clear the tallest surface between the foot's current x
                        // and the chosen plant, plus the clearance margin. The
                        // flat floor has nothing to clear, so its arc is just
                        // the clearance — a tall stair `step_height` must not be
                        // paid on flat swings (the foot cannot settle it in T).
                        let from_x = fiction.feet[self.swing_leg].pos.x;
                        let clearance = cfg.swing_clearance.max(0.0);
                        let need = match fiction.terrain.max_ground_between(from_x, aim.x) {
                            // y-down: `aim.y − top` is positive when the highest
                            // thing in the span sits ABOVE the landing tread,
                            // i.e. there is a riser to clear.
                            Some(top) => (aim.y - top).max(0.0) + clearance,
                            None => clearance,
                        };
                        self.swing_lift = need.max(clearance);
                        self.phase = WalkPhase::Swing;
                        self.timer = 0.0;
                    }
                }
            }
            WalkPhase::Swing => {
                self.timer += dt;
                // The swing ends on the CLOCK (`swing_ts_eff`): the swing is a
                // schedule, not a contact test. The pin latches at the SCORED
                // PLAN (`swing_aim_*`), never at the lagging foot particle — the
                // clock decides when, the scorer decides where.
                if self.timer >= self.swing_ts_eff {
                    let leg = self.swing_leg;
                    self.pin_x[leg] = self.swing_aim_x;
                    self.pin_y[leg] = self.swing_aim_y;
                    self.swing_leg = 1 - self.swing_leg;
                    self.phase = WalkPhase::DoubleSupport;
                    self.timer = 0.0;
                    self.steps += 1;
                }
            }
        }
    }

    /// Re-score the landing pose on a swing tick (rule 1 + the grade).
    ///
    /// The candidate's midpoint hip is scored against the predicted landing hip
    /// `hip + v_cmd·t_remaining`: with the commanded velocity the plant is
    /// stationary under the clock, and as the swing runs out the prediction
    /// becomes the measurement itself.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn rescore_aim(
        &mut self,
        swing: bool,
        swing_ts: f32,
        dx_ground: f32,
        hip_advance: Vec2,
        s: f32,
        depth: f32,
        cliff_lip: Option<f32>,
        fiction: &Fiction,
    ) {
        if !swing {
            return;
        }
        let v_cmd_x = dx_ground / self.swing_ts_eff.max(1e-3);
        let rescore = ScoreInput {
            pin_x: self.pin_x[1 - self.swing_leg],
            pin_y: self.pin_y[1 - self.swing_leg],
            hip_x: fiction.hip.x,
            depth,
            v_ref_x: v_cmd_x,
            t_remaining: (swing_ts - self.timer).max(0.0),
            reach: self.reach,
            travel_sign: s,
            hip_advance,
            // Same contract as liftoff: a measured tread makes the plant a
            // length; continuous ground keeps the time law.
            stride_len: fiction
                .terrain
                .nose_spacing(pose_score::CORNER_STEP_THRESHOLD),
        };
        if let Some(aim) = pose_score::choose_before(&fiction.terrain, &rescore, cliff_lip) {
            self.swing_aim_x = aim.x;
            self.swing_aim_y = aim.y;
        }
    }

    /// Rule 2 delivered to the actuator: ease the pose height from the
    /// lift-off value to `hip_target_y` over the swing, rate-limited by
    /// [`ControlConfig::climb_v_max`].
    pub(super) fn pose_y_step(
        &mut self,
        swing: bool,
        u: f32,
        hip_target_y: f32,
        dt: f32,
        cfg: &ControlConfig,
    ) {
        let y_target = if swing {
            let e = smootherstep01(u);
            self.pose_y_from + (hip_target_y - self.pose_y_from) * e
        } else {
            hip_target_y
        };
        // `climb_v_max` is the belt on the schedule: a short swing (down to
        // `MIN_SWING_TS`) over a 40 px stair would ask ~330 px/s, more than the
        // near-rigid hip servo (compliance 1e-9) should be handed in one tick.
        // Rate-limit against the PREVIOUS EMITTED pose y — an absolute rate on
        // the pose axis, so it bounds what the strut/knee are actually told to
        // absorb, and it never fights the position (no steady-state error).
        self.pose_y += (y_target - self.pose_y).clamp(-cfg.climb_v_max * dt, cfg.climb_v_max * dt);
    }
}
