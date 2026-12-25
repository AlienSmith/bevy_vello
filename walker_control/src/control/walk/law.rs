//! **The walk law** — rule 1 (a stride for the floor), rule 2 (the hip height)
//! and the per-frame pose grade.
//!
//! - **Rule 1 — stride.** The stride is a LENGTH in both modes, chosen by whether
//!   the terrain measures a repeatable *tread*
//!   ([`TerrainGrid::nose_spacing`](crate::terrain_grid::TerrainGrid::nose_spacing)):
//!   on continuous ground it is the configured `walk_stride_length`
//!   (`STRIDE_LENGTH`); on a staircase it is one tread, so both feet land on the
//!   noses. Both are clamped to the reach bound `2 · SWING_STRIDE_SAFE ·
//!   reach_dx`, and the CLOCK is derived from the length:
//!   `T = stride / |v_plan|`.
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

/// Rule 2's output for one tick: the hip height the law wants (`depth` above
/// the lower of the two plants).
pub(super) struct HeightLaw {
    /// The height law's target for the pose hip.
    pub hip_target_y: f32,
}

/// Rule 1's answer for a swing starting now: the stride length, the plan speed
/// that carries it, and the clock derived from it.
pub(super) struct StrideLaw {
    /// Plan speed, px/s (signed): the command, capped at what the cadence can
    /// play (`stride / MIN_SWING_TS`).
    pub v_plan: f32,
    /// Stride length, px (signed): the path advance of one swing, clamped to
    /// `2 * SWING_STRIDE_SAFE * reach_dx`.
    pub stride: f32,
    /// Clock that plays the stride out, seconds: `stride / |v_plan|`, floored at
    /// [`MIN_SWING_TS`].
    pub t: f32,
}

impl WalkingCtrl {
    /// Rule 1 — the stride LENGTH for a swing starting now, the plan speed that
    /// carries it, and the clock derived from it.
    ///
    /// # The length is the law
    ///
    /// A step runs from a both-feet-down pose to the next one, and the hip
    /// travels from the midpoint of the old pair to the midpoint of the new
    /// one. So the stance pin sits `stride/2` horizontally from the hip at both
    /// ends of the step, and the worst chord to it is
    /// `sqrt((stride/2)^2 + depth^2)`. Staying inside the grader's reach chord
    /// (`0.96 * reach`) is therefore the LENGTH bound
    ///
    /// ```text
    /// stride <= 2 * SWING_STRIDE_SAFE * reach_dx,
    /// reach_dx = sqrt((0.96 * reach)^2 - depth^2)
    /// ```
    ///
    /// Time does not appear in it, so a plan inside the bound is legal at any
    /// speed. The stride comes from rule 1's two modes:
    ///
    /// - a measured tread on a staircase — one tread, so both feet land on the
    ///   noses;
    /// - continuous ground — the configured `walk_stride_length`
    ///   (`STRIDE_LENGTH`).
    ///
    /// Both are clamped to the length bound above. A stopped command has no
    /// stride to spend.
    ///
    /// # The clock is derived
    ///
    /// `T = stride / |v_plan|`. A fast command therefore shortens the swing
    /// (same stride, faster cadence) instead of outrunning a fixed timer, so
    /// the feet walk as fast as the command needs. The plan speed is capped at
    /// `stride / MIN_SWING_TS` (the cadence floor), which keeps
    /// `|v_plan| * T == stride` exactly and stops the hip being asked to
    /// advance faster than the legs can replant.
    pub(super) fn stride_law(
        &self,
        stride_len: f32,
        v_cmd: f32,
        reach_dx: f32,
        tread: Option<f32>,
    ) -> StrideLaw {
        let stride_max = 2.0 * SWING_STRIDE_SAFE * reach_dx;
        let stride = if v_cmd.abs() <= 1e-3 {
            // A stopped command has no stride to spend (the division guard).
            0.0
        } else {
            match tread {
                Some(tread) if tread.is_finite() && tread > 0.0 => tread.min(stride_max),
                _ => stride_len.max(0.0).min(stride_max),
            }
        };
        // The cadence floor (`T >= MIN_SWING_TS`) is what caps the plan speed:
        // the command is a request, the plan is what the legs can play.
        let v_cap = (stride / MIN_SWING_TS).max(0.0);
        let v_plan = v_cmd.clamp(-v_cap, v_cap);
        let v = v_plan.abs();
        let t = if v > 1e-3 {
            (stride / v).max(MIN_SWING_TS)
        } else {
            MIN_SWING_TS
        };
        StrideLaw {
            v_plan,
            stride: if v_plan < 0.0 { -stride } else { stride },
            t,
        }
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
        law: &StrideLaw,
        tread: Option<f32>,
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
                    // Rule 1: latch the swing's clock, the stride it plays out
                    // and the grader's mode (the length law when the terrain
                    // measured a tread, the velocity law on continuous ground).
                    self.swing_ts_eff = law.t;
                    self.swing_stride = law.stride;
                    self.swing_stride_len = tread.map(|_| law.stride.abs());
                    // Lift-off stride budget, projected on the ground. There is
                    // no chosen plant yet, so the height law's `low_y` at this
                    // instant is the lower of the two STANCE pins (both feet are
                    // still down): that is the rise this swing is actually about
                    // to ask for. It is `0` unless the two pins differ, which is
                    // exactly the "first step is level, the climb starts on the
                    // second" behaviour — see the projected-stride block below.
                    let stance_low = self.pin_y[0].max(self.pin_y[1]);
                    let dy_liftoff = (stance_low - depth) - self.pose_y;
                    let path_len = law.stride.abs();
                    let dx_liftoff = (path_len * path_len - dy_liftoff * dy_liftoff)
                        .max(0.0)
                        .sqrt()
                        * if law.v_plan < 0.0 { -1.0 } else { 1.0 };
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
                        stride_len: self.swing_stride_len,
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
            stride_len: self.swing_stride_len,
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

/// The lowest pose-hip height (largest y, y-down) that still keeps `hip_x`
/// inside the reach discs of both anchors:
/// `a.y - sqrt(reach_safe^2 - (hip_x - a.x)^2)`.
///
/// Rule 2's reach law made explicit: the hip sits `depth` above the lower
/// plant, but never so high (small y) that either plant leaves the leg's reach.
/// The `FeetReach` gate already keeps the *planned* end pose legal; this is the
/// mid-step version for the hip the body actually has.
pub(super) fn reach_floor_y(anchors: &[Vec2], reach_safe: f32, hip_x: f32) -> f32 {
    let mut y = f32::NEG_INFINITY;
    for &a in anchors {
        let dx = hip_x - a.x;
        let room = (reach_safe * reach_safe - dx * dx).max(0.0).sqrt();
        y = y.max(a.y - room);
    }
    y
}

/// Clamp a hip point into the intersection of the reach discs around the
/// anchors: lower it until the vertical room is there, then pull its x inside
/// the horizontal room that height leaves.
pub(super) fn clamp_hip_corridor(mut hip: Vec2, anchors: &[Vec2], reach_safe: f32) -> Vec2 {
    for &a in anchors {
        let dx = hip.x - a.x;
        let room_y = (reach_safe * reach_safe - dx * dx).max(0.0).sqrt();
        hip.y = hip.y.max(a.y - room_y);
    }
    for &a in anchors {
        let dy = hip.y - a.y;
        let room_x = (reach_safe * reach_safe - dy * dy).max(0.0).sqrt();
        hip.x = hip.x.clamp(a.x - room_x, a.x + room_x);
    }
    hip
}
