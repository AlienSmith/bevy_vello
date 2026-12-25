use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;
use crate::pose_score::{self, ScoreInput};

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::{smootherstep01, smoothstep01};
use super::output::{ControlOut, Handoff};
use super::step::Step;

/// Settling time of the height servo's vertical velocity target, seconds. The
/// target is a slow ground-referenced quantity (plant surfaces − depth), so a
/// fixed first-order approach keeps the vertical command calm at every phase
/// boundary. NOTE: this only shapes the *velocity request*; the authoritative
/// pose height is `pose_y` (the swing-aligned ease below).
const HEIGHT_TAU: f32 = 0.25;

/// Fraction of the leg's horizontal reach (`max_dx`) the commanded half-stride
/// `v·T/2` is allowed to use. The remainder is margin for the swing-servo lag
/// and the measured-hip prediction error. See [`WalkingCtrl::swing_ts_for`].
const SWING_STRIDE_SAFE: f32 = 0.85;

/// Never schedule a swing shorter than this (90 Hz: ~11 ticks). Protects the
/// reach clamp at very high commands from collapsing the cadence.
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

/// The vertical-ease parameter for swing progress `u ∈ [0, 1]`.
///
/// A climb runs the ease AHEAD of the clock ([`VERT_LEAD`]) so the foot is on
/// the upper tread before its x reaches the riser face. A descent must NOT:
/// running it early drags the foot down toward the lower tread while the lift
/// bell pulls it up, and the two cancel — measured on the up-then-down hill, the
/// descent's commanded arc bulged only 8.6 px against the ascent's 23.6 px and
/// the live foot sagged 3.4 px BELOW its own chord. Gating on direction restores
/// a 19.8 px bulge with every plant still exactly one tread.
fn vertical_ease_u(u: f32, start_y: f32, plant_y: Option<f32>) -> f32 {
    let climbing = plant_y.is_some_and(|y_p| y_p < start_y - CLIMB_EPS);
    if climbing {
        (u / VERT_LEAD).min(1.0)
    } else {
        u
    }
}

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

/// How fast the swing foot may still be moving **vertically** when the pose gate
/// is allowed to end the swing, px/s — disabled.
///
/// `f32::INFINITY` means "position only", which is the validated behaviour.
/// A finite limit was measured and made things WORSE, so it is recorded here so
/// the idea is not retried blind:
///
/// - `MAP=slope_stairs` `grounded == 0` went from 4.8 % of walking ticks to
///   **17.6 %** (descent 16.0 % -> 38.7 %), and the plant cadence broke
///   (`80, 80, 80, …` became `79.9, 78.5, 62.0, 129.7, …`).
/// - The reason is that the foot barely passes through the position box with
///   `|v_y| ≤ 40`: the commanded arc is bent up by the lift bell and then eased
///   down to the tread, and the physical particle lags that, so nearly every
///   swing sat in the box still moving and ran to the `1.6x` safety valve.
///   Holding the swing open longer made the body leave without support.
///
/// The white gaps are real (`grounded` flickering during stance on a descent is
/// a physical settle problem, not a gate problem) but this is not the lever.
const ARRIVAL_VY: f32 = f32::INFINITY;

/// How far past its deadline a swing may run while waiting for the physical foot
/// to converge, as a multiple of `swing_ts_eff`.
///
/// The swing clock is a *schedule*, not a fact: on stairs the body moves ~15 %
/// slower than commanded, so a rigid `T` ends the swing while the foot is still
/// short of its plant. This lets the swing over-run until the foot actually
/// arrives (see [`WalkingCtrl::swing_ready_to_land`]). The cap keeps a bad plan
/// from stalling the gait forever — at `1.6` a nominal `0.28 s` swing may run to
/// `0.45 s`.
const SWING_OVERDRAFT_MAX: f32 = 1.6;

/// The physical foot must be within this distance of its planned plant (in x)
/// before the swing may land, px.
///
/// # Stride length IS the plan
///
/// The scorer builds its target as `plant = 2·hip_land − pin`: the swing foot
/// travels **twice** the distance the hip does, so that after the step the hip
/// sits exactly midway between the two feet. That relationship, not a clock, is
/// what defines how far a step goes — which means the foot must actually ARRIVE
/// at that plant, not merely approach it.
///
/// A loose tolerance (a full grid column, `10 px`) therefore shortens every
/// stride by up to 10 px: the swing lands, the pin latches short, and the next
/// plant is built off the short pin. Measured on flat with a 10 px tolerance:
/// `67.3 → 59.4 px per step`, a 12 % loss. So the tolerance is a fraction of a
/// cell — tight enough that arriving means arriving, loose enough that the
/// servo's own jitter (measured ~1–2 px) cannot deadlock the swing.
const LAND_X_TOLERANCE: f32 = 0.35 * crate::terrain_grid::GRID_SPACING;

/// And within this vertical distance of the planned tread, px. The foot particle
/// naturally hovers a few px above the surface, so the band must exceed that
/// hover (measured 3–7 px) without accepting a foot still a riser above.
const LAND_Y_TOLERANCE: f32 = 8.0;

/// How far the chosen plant may sit from this tick's predicted midpoint plant
/// before the aim is treated as a terrain-grid gap artifact instead of a plan.
///
/// The grid ages samples and re-traces them with one tick of latency, so a
/// swing tick can see all its near columns temporarily missing while a far,
/// freshly-probed column is still solid. The scorer then returns whichever far
/// column is left, which with a monotone forward aim becomes a permanent
/// 50–100 px forward jump ("feet ahead of the hips for a while"). Two grid
/// cells (20 px) accepts every real column nearest to the prediction and
/// rejects those gap jumps.
const AIM_MAX_PRED_ERR: f32 = 2.0 * crate::terrain_grid::GRID_SPACING;

/// How far past a cliff lip (in the travel direction) the hip must travel
/// before the walk hands the body to the fall controller, px. The margin keeps
/// the body committed to the drop before the tuck takes over and gives the
/// handover one tick of slack (~7 ticks at 120 px/s).
const CLIFF_HANDOFF_MARGIN: f32 = 10.0;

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
    /// Foot x **offset from the hip** at swing lift-off, latched from the
    /// MEASURED foot (not from the stance pin: the actuator holds the real foot
    /// a few px ahead of the commanded pin, so starting from the pin would
    /// command a backward first tick).
    swing_from_dx: f32,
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
    /// `true` once a swing tick has produced a finite `(x, y)` aim. Gates the
    /// terrain path so a seed tick with no measurement keeps flat behaviour.
    swing_has_aim: bool,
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
            swing_from_dx: 0.0,
            swing_from_x: 0.0,
            swing_aim_x: 0.0,
            swing_aim_y: 0.0,
            swing_has_aim: false,
            steps: 0,
            step_dir: 1.0,
            handoff: None,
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
    /// half-stride, `0.5 · v · T · SWING_STRIDE_SAFE <= max_dx`. A tread that
    /// fails that is simply too long for the leg at this speed, so `None` is
    /// returned and the caller keeps the reach-budgeted clock.
    /// Has the swing achieved the pose it was scored against?
    ///
    /// # The clock is an estimate, not a deadline
    ///
    /// The controller scores a pose and then drives the body at it. `swing_ts` is
    /// only the *estimate* used to size that drive — the velocity it divides by,
    /// the ease it parameterises. It was never a fact about how long a step takes:
    /// the physics decides that, and on stairs it takes longer than the estimate
    /// says (measured body speed 102 px/s against a 120 px/s command).
    ///
    /// So the swing ends when the **pose is reached**, not when the clock runs out:
    ///
    /// - the physical foot is within [`LAND_X_TOLERANCE`] of the planned plant, and
    /// - within [`LAND_Y_TOLERANCE`] of the planned tread.
    ///
    /// Earlier or later than the estimate are both fine. That is the point: better
    /// control of the trajectory, and the clock degrades to a guide.
    ///
    /// # The safety valve
    ///
    /// A plan that cannot be achieved must not stall the gait forever, so a
    /// timeout at [`SWING_OVERDRAFT_MAX`] × the estimate lands the swing wherever
    /// the foot is. It is a safety net for a bad plan, not the normal path.
    ///
    /// `None` plan (no aim scored): there is no pose to achieve, so the estimate
    /// stands alone, exactly as before.
    fn swing_pose_reached(&self, fiction: &Fiction, timer: f32) -> bool {
        if !self.swing_has_aim {
            return timer >= self.swing_ts_eff;
        }
        // Safety valve: never wait on an unreachable plan indefinitely.
        if timer >= self.swing_ts_eff * SWING_OVERDRAFT_MAX {
            return true;
        }
        let foot = fiction.feet[self.swing_leg];
        // ARRIVED is judged on POSITION only.
        //
        // Two velocity terms have been tried and both rejected:
        //
        // - HORIZONTAL (`|v_x − v_body.x|`): inverted. A foot that has really
        //   landed is stationary in the WORLD while the body keeps moving, so
        //   the quantity is ~`v_cmd` at a GOOD landing and ~0 only while the foot
        //   still sweeps with the hip.
        // - VERTICAL (`|v_y| ≤ 40`): made contact loss worse, 4.8 % -> 17.6 % of
        //   ticks ungrounded, because the foot rarely crosses the position box
        //   already slowed to 40 px/s and every swing then ran to the safety
        //   valve. See [`ARRIVAL_VY`].
        //
        // The real signal would be "the physics has settled this foot", which is
        // a contact fact, not a kinematic one — the actuator does not expose it
        // here.
        (foot.pos.x - self.swing_aim_x).abs() <= LAND_X_TOLERANCE
            && (foot.pos.y - self.swing_aim_y).abs() <= LAND_Y_TOLERANCE
            && foot.vel.y.abs() <= ARRIVAL_VY
    }

    fn tread_swing_ts(&self, v_cmd: f32, max_dx: f32, tread: f32) -> Option<f32> {
        let v = v_cmd.abs();
        if v < 1.0 || !tread.is_finite() || tread <= 0.0 {
            return None;
        }
        let t = tread / v;
        // Half the advance must fit the leg.
        if 0.5 * tread * SWING_STRIDE_SAFE > max_dx {
            return None;
        }
        Some(t.max(MIN_SWING_TS))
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

    /// Clamp the predicted plant `2·pred − pin` into the leg's reachable band
    /// ahead of the stance pin, onto the near side of a cliff lip (if any), AND
    /// into the terrain columns the grid can see this tick. The gap guard
    /// (`within`) then measures from a plant the leg can make and the grid
    /// actually holds; without this a body displaced from the pin predicts a
    /// plant beyond reach / beyond the visible window / past a cliff, and the
    /// guard rejects every column — the gait holds in double support.
    fn clamp_ideal_x(
        ideal_x: f32,
        pin_x: f32,
        s: f32,
        max_dx: f32,
        win_lo: f32,
        win_hi: f32,
        lip_x: Option<f32>,
    ) -> f32 {
        let span = 2.0 * max_dx.max(0.0);
        let reach = if s >= 0.0 {
            ideal_x.clamp(pin_x, pin_x + span)
        } else {
            ideal_x.clamp(pin_x - span, pin_x)
        };
        let near_side = match lip_x {
            Some(lip) if s >= 0.0 => reach.min(lip),
            Some(lip) => reach.max(lip),
            None => reach,
        };
        near_side.clamp(win_lo, win_hi)
    }

    /// The world x span of the terrain columns visible in the grid window.
    fn visible_span(terrain: &crate::terrain_grid::TerrainGrid) -> (f32, f32) {
        use crate::terrain_grid::{TerrainGrid, GRID_TRACES};
        let lo = TerrainGrid::column_x(terrain.trace_index(0));
        let hi = TerrainGrid::column_x(terrain.trace_index(GRID_TRACES - 1));
        (lo.min(hi), lo.max(hi))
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
        self.swing_from_dx = 0.0;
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
        self.swing_has_aim = false;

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
    /// reach gate and the gap guard then reject every candidate and the gait
    /// would otherwise freeze in double support re-submitting that stale world
    /// position. Re-latching on the measured feet makes the first plant in the
    /// new direction reachable again.
    fn reseed_direction(&mut self, s: f32, fiction: &Fiction) {
        self.latch_feet(s, fiction);
        self.phase = WalkPhase::DoubleSupport;
        self.timer = 0.0;
        self.swing_has_aim = false;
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

        // ---- Cliff lip in the travel direction: limit the plant, hand over ----
        // One threshold (`airborne_min_drop`) decides walkable step vs cliff for
        // both the placement and the handover. While approaching, the plan may
        // not plant past the lip; once the hip is `CLIFF_HANDOFF_MARGIN` past it
        // the walk hands the body to the fall controller, which tucks both feet
        // under the hip.
        let cliff_lip = fiction.terrain.cliff_lip_ahead(
            fiction.hip.x,
            s,
            cfg.airborne_min_drop,
            CLIFF_HANDOFF_MARGIN + crate::terrain_grid::GRID_SPACING,
        );
        if let Some(lip) = cliff_lip {
            if (fiction.hip.x - lip) * s >= CLIFF_HANDOFF_MARGIN {
                self.handoff = Some(Handoff {
                    mode: LocoMode::Airborne,
                    stepping_off: fiction.grounded,
                });
            }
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
                        if let Some(t) = self.tread_swing_ts(v_cmd, max_dx, tread) {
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
                        hip_y: fiction.hip.y,
                        depth,
                        v_hip_x: fiction.v_hip.x,
                        // Lift-off tick is `u = 0`: most of the swing is ahead,
                        // so weight the command more than the measurement.
                        v_ref_x: v_cmd_x,
                        v_blend_w: cfg.swing_v_blend_start,
                        t_remaining: self.swing_ts_eff,
                        max_dx,
                        reach: self.reach,
                        travel_sign: s,
                        swing_ts: self.swing_ts_eff,
                        hip_advance: Vec2::new(dx_liftoff, dy_liftoff),
                        // Prefer the points that stick OUT of the terrain (the
                        // convex tread corners): that is the geometry that keeps
                        // the shin out of the steps. Inert on flat/ramp, which
                        // classify `Neutral` everywhere.
                        prefer_corners: true,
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
                    // Score once. On discontinuous terrain the scorer now
                    // INVALIDATES the wrong places outright (`Blocked` costs `∞`,
                    // a mid-tread `Neutral` pays a large penalty, only a nose is
                    // free), so the winner is already a corner when one is
                    // reachable — no post-filter on `plant_class` is needed. On
                    // continuous ground `has_steps` is false, nothing is
                    // penalised, and this is bit-identical to the old law.
                    //
                    // The prediction window is a GAP-ARTIFACT guard: it rejects a
                    // column far from where `2·(hip + v·T) − pin` says the plant
                    // should be, which happens when grid samples age out and only
                    // a distant freshly-probed column survives.
                    //
                    // It is, however, itself a TIME-based test (`pred_x` contains
                    // `v·T`), so it must not veto a stride-length plan — the whole
                    // point of the stride law is that the plant is one *length*
                    // ahead, which need not be where `v·T` lands. With `v = 120`,
                    // `T = 0.28` and `stride = 80` the two differ by ~23 px, i.e.
                    // the window rejected every legitimate stride plant and the
                    // gait never lifted a foot (7 tests: "never observed a swing
                    // tick").
                    //
                    // So the window is widened to accept anything a stride plan
                    // could produce, and the gap guard is kept at its original
                    // strictness only when there is no stride target.
                    let (win_lo, win_hi) = Self::visible_span(&fiction.terrain);
                    let ideal_x = Self::clamp_ideal_x(
                        2.0 * pred_x - pin_x,
                        pin_x,
                        s,
                        max_dx,
                        win_lo,
                        win_hi,
                        cliff_lip,
                    );
                    let window = match base.stride_len {
                        Some(s) => AIM_MAX_PRED_ERR + s,
                        None => AIM_MAX_PRED_ERR,
                    };
                    let within = |a: &pose_score::PoseScore| (a.x - ideal_x).abs() <= window;
                    let aim = pose_score::choose_before(&fiction.terrain, &base, cliff_lip)
                        .filter(&within)
                        .or_else(|| {
                            pose_score::choose_before(
                                &fiction.terrain,
                                &ScoreInput {
                                    prefer_corners: false,
                                    ..base
                                },
                                cliff_lip,
                            )
                            .filter(&within)
                        });
                    self.swing_has_aim = false;
                    if let Some(aim) = aim {
                        // Start at the foot's MEASURED offset: the actuator
                        // holds the real foot a few px off the stance pin, so
                        // starting from the pin commands a backward first tick.
                        self.swing_from_dx = fiction.feet[self.swing_leg].pos.x - fiction.hip.x;
                        self.swing_from_x = fiction.feet[self.swing_leg].pos.x;
                        self.swing_aim_x = aim.x;
                        self.swing_aim_y = aim.y;
                        self.swing_has_aim = true;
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
                // Touchdown is the PLANNED deadline: the swing clock ends this
                // swing at `swing_ts_eff`, and the pin is latched at the SCORED
                // POSE's plant (the candidate `choose()` judged and the swing
                // foot was eased to), never at the lagging/dragged particle.
                //
                // The old contact+height gate (`foot.pos.y >= aim_y − 3`) could
                // not fire on flat ground: the foot particle naturally hovers
                // ~3–7 px above the traced surface, so the gate was inside the
                // noise floor; every swing ran 0.13–0.25 s past its clock, the
                // torso walked past the frozen aim, and latching the dragged
                // particle put the stance pin ~50 px behind the hip.
                //
                // That is why the clock, not contact, ended the swing. But the
                // clock is an ESTIMATE, not a deadline: `swing_pose_reached` ends
                // the swing when the foot has actually arrived at the plant the
                // swing was scored against, earlier or later than the estimate.
                // The estimate only sizes the drive.
                //
                // The pin is still latched from the PLAN (`swing_aim_*`), never
                // from the particle — the pose decides WHEN, never WHERE.
                if self.swing_pose_reached(fiction, self.timer) {
                    let leg = self.swing_leg;
                    if self.swing_has_aim {
                        self.pin_x[leg] = self.swing_aim_x;
                        self.pin_y[leg] = self.swing_aim_y;
                    } else {
                        self.pin_x[leg] = fiction.feet[leg].pos.x;
                        self.pin_y[leg] = fiction
                            .terrain
                            .surface_near(fiction.feet[leg].pos.x)
                            .unwrap_or(fiction.feet[leg].pos.y);
                    }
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
        // early and never chases foot-particle lag.
        //
        // The `max` (the LOWER surface) is what keeps the HIP from running ahead
        // of the support leg: while the swing is still airborne the body is held
        // by the stance pin, so raising the hip to the landing tread during the
        // swing would leave the stance foot behind it. On flat this is exact, and
        // that is why the flat walk depends on it. `plans/vertical-stabilizer.md`
        // and the 2.5 s-stall work both lean on it.
        //
        // On a CLIMB it has a side effect that is not a height-law problem but a
        // reach one: the hip only rises at touchdown, so the freshly-planted
        // upper tread sits just `depth − riser` under the pelvis (18 px for a 70 px
        // riser). Any swing foot that then has to reach *forward and up* to the
        // NEXT tread starts from a very short chord. See the chord floor below.
        let stance_line = self.pin_y[1 - self.swing_leg];
        let low_y = if swing {
            stance_line.max(plant_y.unwrap_or(stance_line))
        } else {
            self.pin_y[0].max(self.pin_y[1])
        };
        let hip_target_y = low_y - depth;

        // ---- The stride, PROJECTED ONTO THE GROUND ----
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
        // (`hip_target_y`) above. That is the user's "project the stride onto the
        // floor, so it stays consistent with moving slower horizontally when
        // climbing or descending".
        //
        // On flat `dy = 0`, so `dx = |v_cmd·T|` exactly and the band is
        // bit-identical to the old one. On a climb `dx` shrinks, which is the
        // whole point: the old band demanded 33.6 px of ground per swing while
        // the body could only pay for ~65 px/s of horizontal progress, and no
        // candidate column survived — the 1.86 s plateau freeze.
        //
        // The first step of a staircase correctly reports `dy ≈ 0`: the height
        // law takes the LOWER of the two plants, and on the step that reaches a
        // riser the lower plant is still the current stance foot. So the climb
        // begins on the SECOND step, once the stance pin is the upper tread —
        // by the law, not by a special case here.
        let path_len = (v_cmd * self.swing_ts_eff).abs();
        let dy_climb = if swing {
            hip_target_y - self.pose_y_from
        } else {
            0.0
        };
        let dx_ground = (path_len * path_len - dy_climb * dy_climb).max(0.0).sqrt()
            * if v_cmd < 0.0 { -1.0 } else { 1.0 };
        let hip_advance = Vec2::new(dx_ground, dy_climb);
        // Re-score the landing pose EVERY swing tick. The required hip is the
        // midpoint of the stance pin and the candidate plant; `h_ach = hip +
        // v·t_remaining` is where the hip is predicted to be when the swing
        // clock runs out, so under the commanded velocity the plant is
        // stationary and under acceleration/braking it follows the body. The
        // velocity blend goes from command (early, time to change speed) to
        // measured (late, the landing must match the real hip). The aim may
        // only move FORWARD in the travel direction, which keeps the emitted
        // foot path monotone even when the measured velocity ripples.
        let v_cmd_x = dx_ground / self.swing_ts_eff.max(1e-3);
        // Re-score only while the swing is still on schedule. Once the clock has
        // expired the rest of the swing is an OVERDRAFT: the plan is committed and
        // we are merely waiting for the foot to arrive
        // (`swing_ready_to_land`). Continuing to re-score there would let the
        // landed plan creep forward after the body has stopped aiming for it,
        // which is exactly the "feet ahead of the hips" drift.
        let need_rescore = swing && self.timer < self.swing_ts_eff;
        if need_rescore {
            let v_blend_w =
                cfg.swing_v_blend_start + (cfg.swing_v_blend_end - cfg.swing_v_blend_start) * u;
            let pin_x = self.pin_x[1 - self.swing_leg];
            let t_rem = (swing_ts - self.timer).max(0.0);
            let pred_x =
                fiction.hip.x + (fiction.v_hip.x * v_blend_w + v_cmd_x * (1.0 - v_blend_w)) * t_rem;
            let (win_lo, win_hi) = Self::visible_span(&fiction.terrain);
            let ideal_x = Self::clamp_ideal_x(
                2.0 * pred_x - pin_x,
                pin_x,
                s,
                max_dx,
                win_lo,
                win_hi,
                cliff_lip,
            );
            let rescore = ScoreInput {
                pin_x,
                pin_y: self.pin_y[1 - self.swing_leg],
                hip_x: fiction.hip.x,
                hip_y: fiction.hip.y,
                depth,
                v_hip_x: fiction.v_hip.x,
                v_ref_x: v_cmd_x,
                v_blend_w,
                t_remaining: t_rem,
                max_dx,
                reach: self.reach,
                travel_sign: s,
                swing_ts: self.swing_ts_eff,
                hip_advance,
                prefer_corners: true,
                // Same contract as liftoff: a measured tread makes the plant a
                // length; continuous ground keeps the time law.
                stride_len: fiction
                    .terrain
                    .nose_spacing(pose_score::CORNER_STEP_THRESHOLD),
            };
            // Same two-pass contract as liftoff: the corner rule invalidates
            // everything that is not a nose, so if no nose is inside the window
            // this tick, retry without it rather than freeze the aim. A gap
            // artifact (a candidate far from this tick's predicted plant) is
            // rejected in both passes — hold the previous aim, do not jump.
            // Widened exactly like liftoff: the gap guard is time-based
            // (`pred_x` holds `v·T`) and must not veto a stride-length plan.
            let window = match rescore.stride_len {
                Some(s) => AIM_MAX_PRED_ERR + s,
                None => AIM_MAX_PRED_ERR,
            };
            let chosen = pose_score::choose_before(&fiction.terrain, &rescore, cliff_lip)
                .filter(|a| (a.x - ideal_x).abs() <= window)
                .or_else(|| {
                    pose_score::choose_before(
                        &fiction.terrain,
                        &ScoreInput {
                            prefer_corners: false,
                            ..rescore
                        },
                        cliff_lip,
                    )
                    .filter(|a| (a.x - ideal_x).abs() <= window)
                });
            if let Some(aim) = chosen {
                let forward = (aim.x - self.swing_aim_x) * s;
                if !self.swing_has_aim || forward >= -1e-3 {
                    self.swing_aim_x = aim.x;
                    self.swing_aim_y = aim.y;
                    self.swing_has_aim = true;
                }
                if std::env::var("AIM_TRACE").is_ok() {
                    let solid = (0..crate::terrain_grid::GRID_TRACES)
                        .filter(|&i| {
                            fiction
                                .terrain
                                .surface(fiction.terrain.trace_index(i))
                                .is_some()
                        })
                        .count();
                    eprintln!(
                        "AIM t={:.2} swing={:.3} leg={} pin={:.1},{:.1} hip={:.1},{:.1} v={:.1} vcmd={:.1} dx={:.1} dy={:.1} w={:.2} trem={:.3} solid={} -> x={:.1} y={:.1} col={} cost={:.2}",
                        self.since, self.timer, self.swing_leg,
                        self.pin_x[1 - self.swing_leg], self.pin_y[1 - self.swing_leg],
                        fiction.hip.x, fiction.hip.y, fiction.v_hip.x,
                        v_cmd_x, dx_ground, dy_climb, v_blend_w,
                        (swing_ts - self.timer).max(0.0), solid,
                        aim.x, aim.y, aim.column, aim.cost
                    );
                }
            }
        }
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            if swing && i == self.swing_leg {
                // Quintic ease in WORLD x: zero velocity AND zero acceleration
                // at both ends, so the foot does not jerk sideways at lift-off
                // or plant. Eased in world space (not the hip-relative offset)
                // so the sweep is monotone: the offset's endpoint shrinks as the
                // hip advances, which made the foot step backwards mid-swing.
                let e = smootherstep01(u);
                let foot_x = self.swing_from_x + (self.swing_aim_x - self.swing_from_x) * e;
                // Vertical ease with a LEAD, but ONLY when the swing CLIMBS:
                // `y` must reach the landing tread BEFORE `x` reaches the riser,
                // otherwise the foot crosses the face while still at the lower
                // tread and the ground clamp below has to lift it a full riser in
                // one tick (the kick). Finishing the height at 60 % of the swing
                // does that while keeping the same smooth profile and the same
                // endpoint. On flat `start_y == y_p`, so the lead changes nothing.
                //
                // On a DESCENT the lead is actively wrong. A lead is an
                // *upward* device: it completes the height early so the foot is
                // already on the higher tread. Going down, "early" means pulling
                // the foot DOWN toward the lower tread while the lift bell pulls
                // it UP — the two cancel, and the arc goes flat. Measured on the
                // up-then-down hill (descent swing, deviation above its chord):
                // commanded +8.6 px of bulge vs +23.6 px on the ascent, and the
                // live foot SAGGING 3.4 px BELOW the chord mid-swing — a drag,
                // not a step. So the lead is gated on the direction of travel:
                // there is no face to clear on the way down.
                let start_y = fiction.feet[i].pos.y;
                let e_y = smootherstep01(vertical_ease_u(u, start_y, plant_y));
                // `sin²` bell for the lift: zero slope at u=0 and u=1, unlike
                // `sin`, which leaves/arrives with `π·step_height` of vertical
                // speed. Measured with `sin`, the target dropped ~230 px/s into
                // touchdown, the foot lagged ~12 px above it, then snapped down
                // one tick later (855 px/s). The bell lets the foot settle.
                let bell = (std::f32::consts::PI * u).sin();
                // The lift is a FIXED height (`step_height`), but the room it has
                // is not: on a tall riser the hip has already risen to within
                // `depth − riser` of the new tread, so subtracting the full bell
                // there lifts the boot ABOVE the hip. Measured on the 70 px
                // riser at t=7.13–7.24: hip 16.5, target tread 18.6 below it,
                // then −60 px of bell ⇒ the commanded foot sat 37 px ABOVE the
                // hip. On flat this never happens (0 such ticks), so it is purely
                // the terrain path that needs the bound.
                //
                // Cap the lift so the foot stays at most `FOOT_ABOVE_HIP_MAX`
                // above the hip. The bell shrinks proportionally, which keeps the
                // arc shape and both zero-slope ends.
                let room_to_hip = self.pose_y - FOOT_ABOVE_HIP_MAX;
                let lift_cap = match plant_y {
                    // Terrain: `start_y` and the tread move the foot up as well,
                    // so only the part of the ease that sits below the hip may be
                    // spent on the bell.
                    Some(y_p) => {
                        let eased = start_y + (y_p - start_y) * e_y;
                        (eased - room_to_hip).max(0.0)
                    }
                    // Flat fallback: the whole bell hangs off the stance line.
                    None => (stance_line - room_to_hip).max(0.0),
                };
                let lift = (self.swing_lift * bell * bell).min(lift_cap);
                match plant_y {
                    // Terrain: land on the traced tread. The straight line from
                    // the lift-off foot to `y_p` is only a first guess — on a
                    // climb it runs THROUGH the riser face, because the foot is
                    // still on the lower tread while its x has already reached
                    // the wall (measured: 10 ticks resting on `y=232` at `x=570`,
                    // then `(580, 192)` in one frame — a 40 px vertical write in
                    // 11 ms, which is the "kicks the step then slides off").
                    //
                    // So the height ease `e_y` runs AHEAD of the horizontal one
                    // (`VERT_LEAD`), and the result is clamped to the ground under
                    // the foot. `surface_near` — the column beneath the foot — not
                    // `max_ground_between`: the swept-span query returns the
                    // TALLEST surface anywhere between lift-off and now, so it
                    // yanked the foot 40 px up the tick the sweep first touched
                    // the upper tread. That hyper-extended the leg (`FeetReach`
                    // began rejecting every column and the gait stalled at
                    // `pin=611 hip=516`). The foot may only be kept off the
                    // ground it is actually over; the lead is what gets it above
                    // the next tread before its x arrives. The margin fades to
                    // zero at touchdown (`∝ sin²(πu)`) so it can still land.
                    Some(y_p) => {
                        let mut y = start_y + (y_p - start_y) * e_y - lift;
                        // The vertical ease runs AHEAD of the hip (see
                        // `VERT_LEAD`), so on a tall riser the foot can reach the
                        // upper tread while the pelvis is still on the lower one —
                        // measured up to 31 px above the hip. Bound the emitted
                        // point, not just the bell: a boot may lead a riser, but it
                        // may not lead the pelvis.
                        //
                        // Bound against the LOWER of the pose hip and the measured
                        // hip: the pose is what the strut is told, the measured hip
                        // is what the plot shows, and it sags a few px behind at
                        // touchdown. Clamping only to the pose left the measured
                        // foot above the measured hip by that sag.
                        let hip_floor = self.pose_y.min(fiction.hip.y);
                        // CHORD FLOOR — the fix for the boot reading above the hip.
                        // Capping the commanded `y` alone was not enough: a foot
                        // 6 px under the hip is a 6 px chord, the strut's
                        // `rest_length` collapses, the leg folds, and the PHYSICAL
                        // particle is flung far above the command (measured 43 px).
                        // So the commanded point must keep a usable chord: raise
                        // `y` until `|hip − foot|` is at least the chord floor.
                        // The arc's low point is exactly that short chord, which is
                        // why the bound has to be a *chord*, not a height.
                        let min_chord = MIN_SWING_CHORD_FRAC * depth;
                        let chord_x = foot_x - fiction.hip.x;
                        let need_dy = (min_chord * min_chord - chord_x * chord_x).max(0.0).sqrt();
                        y = y.max(hip_floor + need_dy);
                        if let Some(ground) = fiction.terrain.surface_near(foot_x) {
                            let margin = cfg.swing_clearance.max(0.0) * bell * bell;
                            // y-down: clearing the surface means going ABOVE it,
                            // i.e. to a SMALLER y.
                            y = y.min(ground - margin);
                        }
                        feet[i] = Vec2::new(foot_x, y);
                    }
                    // No scored aim (cannot happen once a swing has started):
                    // fall back to the stance surface line, still ground-anchored.
                    None => feet[i] = Vec2::new(foot_x, stance_line - lift),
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
        // Ramp the horizontal plan with the squat clock so a step command
        // accelerates the body over the crouch window instead of asking for
        // an instantaneous velocity write at the command edge.
        // The command is the HIP speed along its path, not the horizontal
        // component. Project it onto the ground with the swing's planned rise
        // (`dx_ground` already carries the sign); flat keeps `v_cmd` exactly.
        let v_ref_x = (dx_ground / self.swing_ts_eff.max(1e-3)) * ramp;

        // ---- Vertical: the height law is the POSE, not an impulse ----
        // `hip_target_y` (the lower of the two plant surfaces, `−depth`) used to
        // be an intermediate that only fed a vertical velocity servo, and that
        // servo was never delivered — `WalkingCtrl` emits `PlanVel`, which
        // carries no vertical authority, so the pose's hip y stayed the measured
        // hip and the stance strut simply held the live chord at full reach.
        // The hip then rode the passive vault up to `reach` and `choose()` could
        // not find a plant inside `0.96·reach` — the t≈2.5 s double-support
        // freeze (`plans/walk-2.5s-stall-findings.md`).
        //
        // So the target height now goes into the POSE and the strut performs it.
        // It is eased across the WHOLE swing — the same `u`/`smootherstep` clock
        // the swing foot uses — so that:
        //   * at touchdown the emitted pose is exactly the pose `choose()`
        //     judged feasible (no pose/gate disagreement from a lagging height);
        //   * a stair boundary (the lower surface changing ~40 px at touchdown,
        //     when `pin_y` is latched) is interpolated over a full step instead
        //     of stepped in one frame;
        //   * the peak rate is the profile's `1.875/T`, the gentlest a given
        //     span allows.
        // Double support keeps the current target (there is no swing to ease
        // over); the target can only move at a touchdown, which is exactly when
        // a swing begins.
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

        // Vertical velocity REQUEST toward the same target the pose eases to.
        // The pose alone is not enough: a shortened stance chord can resolve by
        // pulling the FOOT up off its surface (measured: stance-foot hover
        // 2.6 → 9.5 px and grounded 0.94 → 0.59 when the pose was the only
        // authority). Driving the body down at the same time makes both effects
        // agree — the leg folds AND the mass follows it into the squat.
        let v_ref_y = if fiction.grounded {
            ((hip_target_y - fiction.hip.y) / HEIGHT_TAU).clamp(-cfg.climb_v_max, cfg.climb_v_max)
        } else {
            0.0
        };
        let plan_v = Vec2::new(v_ref_x, v_ref_y);

        // The hip JOINT REFERENCE fed to the actuator. x is a bounded lead
        // (one tick of planned travel) so a stride that runs short never hands
        // the stiff hip servo a large error; y is the ease above, which IS the
        // height law. Both the strut rest length and the IK knee target are
        // derived from this one point, so they can never disagree.
        //
        // Command the hip joints UPRIGHT (world), NOT the measured lean: the
        // hip servos are ~10,000x stiffer than the attitude couple, so
        // following a pitch drove the hip BACKWARD.
        let hip_ref = Vec2::new(fiction.hip.x + plan_v.x * dt, self.pose_y);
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
            // alone let the stance foot resolve the shortening by lifting off
            // (hover 2.6 → 9.5 px, grounded 0.94 → 0.59); the vertical impulse
            // is what makes the MASS follow the fold into the squat.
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
    fn a_command_reversal_reseeds_the_pins_and_steps_backward() {
        // The QA reversal: walk forward, then flip the command backward. The
        // old world pins sit on the wrong side of the body, so without the
        // re-seed the reach gate and gap guard reject every candidate and the
        // gait freezes in double support re-submitting the stale world targets.
        // The flip must erase the pins (re-latch on the measured feet) and
        // start a step in the new (negative) direction.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);

        // Measured stance from the reversal frame: left (on the stair) ahead,
        // right behind, hip between them.
        let measured = [Vec2::new(502.0, 311.0), Vec2::new(443.0, 311.0)];
        let hip = Vec2::new(463.0, 220.0);
        let back = Command::Walk {
            dir: -1.0,
            speed: 120.0,
        };

        // Seed as a forward walker.
        let f_fwd = fiction(hip, measured, [true, true], 0.0, Vec2::new(120.0, 0.0));
        let _ = c.step(&Command::walk(120.0), &f_fwd, &cfg, DT, 1.0);
        assert_eq!(c.step_dir, 1.0, "seeded forward");

        // The reversal: the step direction flips, the old pins are erased and
        // re-latched from the measured feet, and the swing leg is re-picked
        // for the new travel direction.
        let f_back = fiction(hip, measured, [true, true], 0.0, Vec2::new(-120.0, 0.0));
        let mut out = c.step(&back, &f_back, &cfg, DT, 1.0);
        assert_eq!(
            c.step_dir, -1.0,
            "the step direction flipped with the command"
        );
        assert_eq!(
            c.pin_x[0], measured[0].x,
            "left pin re-latched on the measured foot"
        );
        assert_eq!(
            c.pin_x[1], measured[1].x,
            "right pin re-latched on the measured foot"
        );

        // Keep walking backward: the gait must leave double support (a swing
        // starts) with its aim BEHIND the stance pin in the new direction.
        let mut hip_x = hip.x;
        let mut swung = !foot_is_stance(&out, c.swing_leg);
        for _ in 0..300 {
            if swung {
                break;
            }
            hip_x -= 120.0 * DT;
            let fi = fiction(
                Vec2::new(hip_x, hip.y),
                measured,
                [true, true],
                0.0,
                Vec2::new(-120.0, 0.0),
            );
            out = c.step(&back, &fi, &cfg, DT, 1.0);
            if !foot_is_stance(&out, c.swing_leg) {
                swung = true;
            }
        }
        assert!(
            swung,
            "the gait must leave double support and step after the flip"
        );
        let stance_pin = c.pin_x[1 - c.swing_leg];
        assert!(
            (c.swing_aim_x - stance_pin) < 0.0,
            "the backward aim must be behind the stance pin: aim {} pin {}",
            c.swing_aim_x,
            stance_pin
        );
    }

    #[test]
    fn the_second_step_back_takes_a_visible_column_not_an_out_of_window_hold() {
        // The QA reversal's second step: the left foot has landed back at 410
        // and the body walked on to ~398 while the right stance pin is still at
        // 448. Travelling backward, the predicted plant (`2·pred − pin`) lands
        // more than GRID_BEHIND cells (60 px) behind the hip — the visible grid
        // window on hip 398 only reaches x = 330 — so the gap guard rejected
        // every visible column and the gait held in double support while the
        // stance pin stretched past the leg's reach (measured 131 px against a
        // 110 px reach). The liftoff must take the nearest visible reachable
        // column instead of holding.
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.walk_hip_height = 88.0;
        let mut c = WalkingCtrl::new(&low);
        c.seeded = true;
        c.step_dir = -1.0;
        c.since = 10.0;
        c.entry_depth = 88.0;
        c.pose_y = 220.0;
        c.pose_y_from = 220.0;
        c.phase = WalkPhase::DoubleSupport;
        c.timer = 0.0;
        c.steps = 5;
        c.swing_leg = 1;
        c.pin_x = [410.0, 448.0];
        c.pin_y = [308.0, 308.0];
        c.swing_has_aim = false;
        c.swing_from_dx = 0.0;
        c.swing_from_x = 448.0;
        c.swing_aim_x = 448.0;
        c.swing_aim_y = 308.0;
        c.swing_ts = low.swing_duration_ts.max(0.05);
        c.swing_ts_eff = c.swing_ts;
        c.reach = low.thigh_len + low.calf_len;

        let hip = Vec2::new(398.0, 220.0);
        let mut f = fiction(
            hip,
            [Vec2::new(401.0, 308.0), Vec2::new(448.0, 307.0)],
            [true, true],
            0.0,
            Vec2::new(-120.0, 0.0),
        );
        f.terrain = flat_terrain(hip.x, 308.0);
        let back_edge = crate::terrain_grid::TerrainGrid::column_x(f.terrain.trace_index(0));
        assert_eq!(back_edge, 330.0, "the grid's visible back edge");

        let back = Command::Walk {
            dir: -1.0,
            speed: 120.0,
        };
        let out = c.step(&back, &f, &cfg, DT, 1.0);
        assert!(
            !foot_is_stance(&out, 1),
            "the right leg must lift instead of holding in double support"
        );
        assert!(
            c.swing_aim_x >= back_edge,
            "the plant must be a column the grid can see: aim {} back edge {back_edge}",
            c.swing_aim_x
        );
    }

    /// A terrain grid with a step at `step_x`: `lower_y` on the `lower_right`
    /// side of the step, `upper_y` on the other side.
    fn drop_terrain(
        hip_x: f32,
        step_x: f32,
        upper_y: f32,
        lower_y: f32,
        lower_right: bool,
    ) -> crate::terrain_grid::TerrainGrid {
        use crate::terrain_grid::{TerrainGrid, GRID_TRACES};
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            let lower = if lower_right {
                x >= step_x
            } else {
                x <= step_x
            };
            g.sample(x, Some(if lower { lower_y } else { upper_y }));
        }
        g
    }

    /// A `WalkingCtrl` placed in a cruising double-support state (cliff tests).
    fn cruise_ctrl(
        low: &LowerBodyConfig,
        cfg: &ControlConfig,
        hip: Vec2,
        pins: [Vec2; 2],
        swing_leg: usize,
        dir: f32,
    ) -> WalkingCtrl {
        let mut c = WalkingCtrl::new(low);
        c.seeded = true;
        c.step_dir = dir;
        c.since = 10.0;
        c.entry_depth = cfg.walk_hip_height;
        c.pose_y = hip.y;
        c.pose_y_from = hip.y;
        c.phase = WalkPhase::DoubleSupport;
        c.timer = 0.0;
        c.steps = 5;
        c.swing_leg = swing_leg;
        c.pin_x = [pins[0].x, pins[1].x];
        c.pin_y = [pins[0].y, pins[1].y];
        c.swing_has_aim = false;
        c.swing_from_dx = 0.0;
        c.swing_from_x = pins[swing_leg].x;
        c.swing_aim_x = pins[swing_leg].x;
        c.swing_aim_y = pins[swing_leg].y;
        c.swing_ts = low.swing_duration_ts.max(0.05);
        c.swing_ts_eff = c.swing_ts;
        c.reach = low.thigh_len + low.calf_len;
        c
    }

    #[test]
    fn a_cliff_ahead_is_not_planted_past_and_hands_off_at_the_margin() {
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.walk_hip_height = 88.0;
        let (upper, lower) = (300.0, 360.0); // drop 60 > airborne_min_drop (48)
        let step_x = 100.0; // lower flat starts at 100 -> lip at column 90
        let depth = cfg.walk_hip_height;
        let pins = [Vec2::new(10.0, upper), Vec2::new(50.0, upper)];
        let hip = Vec2::new(40.0, upper - depth);
        let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, 1.0);
        let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(120.0, 0.0));
        f.terrain = drop_terrain(hip.x, step_x, upper, lower, true);

        let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert!(
            c.take_handoff().is_none(),
            "far from the lip: no handoff yet"
        );
        assert!(
            !foot_is_stance(&out, 1),
            "the gait keeps stepping toward the cliff"
        );
        assert!(
            c.swing_aim_x <= 90.0,
            "the plant must stay on the near side of the lip (90), got {}",
            c.swing_aim_x
        );

        // The hip is now 10 px past the lip (x = 100): hand over to the fall.
        let hip2 = Vec2::new(100.0, upper - depth);
        let mut f2 = fiction(
            hip2,
            [Vec2::new(70.0, upper), Vec2::new(110.0, lower)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        f2.terrain = drop_terrain(hip2.x, step_x, upper, lower, true);
        let _ = c.step(&Command::walk(120.0), &f2, &cfg, DT, 1.0);
        assert_eq!(
            c.take_handoff(),
            Some(Handoff {
                mode: LocoMode::Airborne,
                stepping_off: true,
            }),
            "the hip 10 px past the lip hands over to the fall"
        );
    }

    #[test]
    fn a_cliff_behind_is_not_planted_past_and_hands_off_symmetrically() {
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.walk_hip_height = 88.0;
        let (upper, lower) = (300.0, 360.0);
        let step_x = 0.0; // lower flat on the -x side -> lip at column 10
        let depth = cfg.walk_hip_height;
        let pins = [Vec2::new(90.0, upper), Vec2::new(70.0, upper)];
        let hip = Vec2::new(60.0, upper - depth);
        let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, -1.0);
        let back = Command::Walk {
            dir: -1.0,
            speed: 120.0,
        };
        let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(-120.0, 0.0));
        f.terrain = drop_terrain(hip.x, step_x, upper, lower, false);

        let out = c.step(&back, &f, &cfg, DT, 1.0);
        assert!(c.take_handoff().is_none());
        assert!(!foot_is_stance(&out, 1));
        assert!(
            c.swing_aim_x >= 10.0 - 1e-3,
            "the backward plant must stay on the near side of the lip (10), got {}",
            c.swing_aim_x
        );

        // Hip 10 px past the lip going -x (x = 0): hand over.
        let hip2 = Vec2::new(0.0, upper - depth);
        let mut f2 = fiction(
            hip2,
            [Vec2::new(10.0, upper), Vec2::new(-10.0, lower)],
            [true, true],
            0.0,
            Vec2::new(-120.0, 0.0),
        );
        f2.terrain = drop_terrain(hip2.x, step_x, upper, lower, false);
        let _ = c.step(&back, &f2, &cfg, DT, 1.0);
        assert_eq!(
            c.take_handoff(),
            Some(Handoff {
                mode: LocoMode::Airborne,
                stepping_off: true,
            }),
            "the backward hip 10 px past the lip hands over to the fall"
        );
    }

    #[test]
    fn a_walkable_step_down_still_plants_on_the_lower_tread() {
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.walk_hip_height = 88.0;
        let (upper, lower) = (300.0, 330.0); // drop 30 <= 48: walkable
        let step_x = 100.0;
        let depth = cfg.walk_hip_height;
        let pins = [Vec2::new(10.0, upper), Vec2::new(50.0, upper)];
        let hip = Vec2::new(40.0, upper - depth);
        let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, 1.0);
        let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(120.0, 0.0));
        f.terrain = drop_terrain(hip.x, step_x, upper, lower, true);

        let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert!(c.take_handoff().is_none(), "a walkable step is not a cliff");
        assert!(!foot_is_stance(&out, 1));
        assert!(
            c.swing_aim_x > step_x,
            "the aim may land on the lower tread past the step, got {}",
            c.swing_aim_x
        );
        assert_eq!(
            c.swing_aim_y, lower,
            "the lower tread is the landing surface"
        );
    }

    #[test]
    fn a_landing_handover_swings_the_airborne_foot_instead_of_pinning_it_to_the_floor() {
        // The jump landing handover (jump.csv): the left foot is grounded
        // (y 306) and the right foot is the jump's leap leg still ~56 px above
        // the floor (y 252, ahead of the hip). The old seed pinned BOTH feet to
        // the floor and swung the grounded left, commanding the airborne right
        // foot ~60 px down in one tick (the forward kick, then the pin yanked it
        // back). The airborne foot must become the swing leg and never be
        // commanded to a floor surface.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let hip = Vec2::new(619.0, 196.0);
        let feet = [Vec2::new(604.0, 306.0), Vec2::new(665.0, 252.0)];
        let mut f = fiction(hip, feet, [true, false], 0.0, Vec2::new(120.0, 0.0));
        f.terrain = flat_terrain(hip.x, 308.0);
        let mut c = WalkingCtrl::new(&low);
        let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        assert_eq!(
            c.swing_leg, 1,
            "the airborne right foot must be the swing leg"
        );
        assert_eq!(
            c.pin_y[1], feet[1].y,
            "the airborne foot's pin keeps its measured y, not the floor"
        );
        assert_eq!(
            c.pin_y[0], 308.0,
            "the grounded left foot pins on the floor"
        );
        assert!(
            (out.pose.right_foot.pos.y - feet[1].y).abs() < 1e-3,
            "the airborne foot is not commanded to the floor: got {}",
            out.pose.right_foot.pos.y
        );
    }

    #[test]
    fn the_swing_plan_blends_command_early_to_measurement_late() {
        // Early in the swing the command (the moving status we are steering
        // to) must dominate the landing prediction; the fast-measured twin
        // and the slow-measured twin under the SAME command therefore start
        // on the same plant. As the swing runs out the blend shifts to the
        // measured hip velocity so the landing matches the real body.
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
        // At u = 0 the blend weight is `swing_v_blend_start = 0`: both twins
        // score the same plant from the command, regardless of measurement.
        assert!(
            (c_slow.swing_aim_x - c_fast.swing_aim_x).abs() < 1e-3,
            "early swing must be command-led: slow {} vs fast {}",
            c_slow.swing_aim_x,
            c_fast.swing_aim_x
        );
        // Late in the swing the measured velocity takes over, so the
        // over-speed twin must aim further ahead.
        for _ in 0..200 {
            hip_x += 120.0 * DT;
            // Only the driven state matters for the assertion below (the aim),
            // so the outputs are not bound.
            c_slow.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 0.0),
                &cfg,
                DT,
                1.0,
            );
            c_fast.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 400.0),
                &cfg,
                DT,
                1.0,
            );
            if c_slow.timer >= 0.85 * c_slow.swing_ts {
                break;
            }
        }
        let slow = c_slow.swing_aim_x;
        let fast = c_fast.swing_aim_x;
        // This fixture is FLAT ground: `nose_spacing` finds no tread, so
        // `stride_len` is `None` and the time law (with its velocity blend) is
        // still the active rule here. The blend must therefore keep working —
        // which is exactly the behaviour that is preserved on continuous terrain.
        assert!(
            fast > slow + 0.5,
            "late swing must follow the measurement: fast {fast} vs slow {slow}"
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
        let stance_line = 311.0; // the fixture's traced surface / seeded plant
                                 // The lift is terrain-DERIVED: flat has nothing to clear, so the
                                 // arc is the swing clearance only (NOT the stair step_height, which
                                 // the compliant foot cannot settle inside a 0.28 s swing).
        let bell = (std::f32::consts::PI * u).sin().powi(2);
        let expected_y = stance_line - cfg.swing_clearance * bell;
        assert!(
            (foot.y - expected_y).abs() < 1e-2,
            "flat swing must lift the clearance bell: {} vs {}",
            foot.y,
            expected_y
        );
    }

    #[test]
    fn the_vertical_ease_leads_a_climb_and_not_a_descent() {
        // Climb (tread 30 px above the foot, y-down): the ease must run AHEAD
        // of the clock, so the foot is on the upper tread before its x reaches
        // the face. At u = 0.6 it has already finished.
        let climb = vertical_ease_u(0.6, 300.0, Some(270.0));
        assert!(climb >= 1.0 - 1e-6, "climb ease at u=0.6: {climb}");
        // Descent: no face to clear, so the ease rides the clock exactly.
        let descent = vertical_ease_u(0.6, 270.0, Some(300.0));
        assert!((descent - 0.6).abs() < 1e-6, "descent ease: {descent}");
        // Flat / untraced: same as descent (the lead would change nothing on
        // flat because `start_y == y_p`, but the ease is documented by u).
        assert!((vertical_ease_u(0.6, 300.0, Some(300.0)) - 0.6).abs() < 1e-6);
        assert!((vertical_ease_u(0.6, 300.0, None) - 0.6).abs() < 1e-6);
        // Endpoints are untouched either way.
        assert!((vertical_ease_u(0.0, 300.0, Some(270.0))).abs() < 1e-6);
        assert!((vertical_ease_u(1.0, 300.0, Some(270.0)) - 1.0).abs() < 1e-6);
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

    /// A walking body whose hip starts LOW (`hip_y`) with both feet planted on a
    /// tread at `tread_y` (y-down): the height law must pull the hip DOWN to
    /// depth below that tread. Used for the stair/climb ease.
    fn clambering_fic(hip_x: f32, a: f32, v: f32, hip_y: f32, tread_y: f32) -> Fiction {
        fiction(
            Vec2::new(hip_x, hip_y),
            [Vec2::new(-a, tread_y), Vec2::new(a, tread_y)],
            [true, true],
            0.0,
            Vec2::new(v, 0.0),
        )
    }

    #[test]
    fn a_climb_lifts_the_pose_hip_instead_of_pushing_it() {
        // The height law is the POSE now: up a tread the emitted hip must move
        // toward `tread − depth`, and the impulse must carry NO vertical part
        // (a `PlanVel` y was a second authority fighting the strut).
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let tread = 281.0; // 30 px above the 311 flat floor
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        // Start the hip at the FLAT depth while both feet already stand on the
        // higher tread — the 30 px error the ease has to close.
        let mut out = c.step(
            &Command::walk(120.0),
            &clambering_fic(hip_x, a, 120.0, tread - 60.0, tread),
            &cfg,
            DT,
            1.0,
        );
        let start_y = out.pose.hip.y;
        let mut max_tick_dy = 0.0_f32;
        let mut last_y = start_y;
        let mut saw_impulse_y = false;
        for _ in 0..900 {
            hip_x += 120.0 * DT;
            out = c.step(
                &Command::walk(120.0),
                &clambering_fic(hip_x, a, 120.0, tread - 60.0, tread),
                &cfg,
                DT,
                1.0,
            );
            let y = out.pose.hip.y;
            max_tick_dy = max_tick_dy.max((y - last_y).abs());
            last_y = y;
            if let Some(super::super::Impulse::PlanVel(v)) = out.impulse {
                if v.y.abs() > 1e-3 {
                    saw_impulse_y = true;
                }
            }
        }
        let want = tread - cfg.walk_hip_height;
        // The pose hip drops to the commanded depth below the tread (y-down).
        assert!(
            (last_y - want).abs() < 2.0,
            "the pose hip must follow the tread depth: got {last_y} want {want}"
        );
        // ... and it is eased, not stepped: no single tick moves a stair.
        assert!(
            max_tick_dy <= cfg.climb_v_max * DT + 1e-3,
            "the height ease must respect the per-tick limit: {max_tick_dy} px/tick"
        );
        // The vertical servo rides ALONG with the pose fold: if height were
        // pose-only the stance foot would resolve the shorter chord by lifting
        // off the ground. It is only meaningful while grounded.
        assert!(
            saw_impulse_y,
            "the height servo must reach the body, not just the pose"
        );
    }

    // Stepping off a ledge is no longer this controller's job: it is
    // `AirborneCtrl` (see `airborne.rs` for the pose tests) plus the mode
    // machine's `Walking -> Airborne -> Walking` handoff (see
    // `machine.rs::losing_the_ground_hands_over_to_the_fall`).

    #[test]
    fn a_flat_swing_holds_the_commanded_depth() {
        // Flat: the lower plant surface never moves, so the height law asks for
        // a constant `surface − walk_hip_height`. The pose hip must converge to
        // it (the old bug: the pose hip was the MEASURED hip, so the law had no
        // authority and the body vaulted to full reach).
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        let floor = 311.0;
        let mut out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        for _ in 0..900 {
            hip_x += 120.0 * DT;
            out = c.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 120.0),
                &cfg,
                DT,
                1.0,
            );
        }
        let want = floor - cfg.walk_hip_height;
        assert!(
            (out.pose.hip.y - want).abs() < 2.0,
            "the pose hip must sit at the commanded depth: got {} want {want}",
            out.pose.hip.y
        );
    }

    #[test]
    fn the_first_step_of_a_staircase_is_still_a_horizontal_stride() {
        // The user's point, encoded: the height law takes the LOWER of the two
        // plants. On the step that FIRST reaches a riser both stance pins are
        // still on the old tread, so `low_y` is that tread, `hip_target_y` is
        // level with the pose hip, and the stride budget must stay fully
        // horizontal — the climb starts on the SECOND step, when one pin has
        // moved up. Nothing special-cases it; it falls out of the law.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let tread = 311.0;
        let mut c = WalkingCtrl::new(&low);
        // Both feet on `tread`, hip already at the commanded depth below it.
        let hip_y = tread - cfg.walk_hip_height;
        c.step(
            &Command::walk(120.0),
            &clambering_fic(0.0, 20.0, 120.0, hip_y, tread),
            &cfg,
            DT,
            1.0,
        );
        // The liftoff stride budget is recomputed internally; assert via the
        // observable consequence: `pose_y_from` and the target agree, so the
        // projected `dx` must be the full path length. The cleanest observable
        // is that the pose hip does NOT move vertically over the swing.
        let mut hip_x = 0.0;
        let mut ys = Vec::new();
        for _ in 0..120 {
            hip_x += 120.0 * DT;
            let o = c.step(
                &Command::walk(120.0),
                &clambering_fic(hip_x, 20.0, 120.0, hip_y, tread),
                &cfg,
                DT,
                1.0,
            );
            ys.push(o.pose.hip.y);
        }
        let span = ys.iter().cloned().fold(f32::MIN, f32::max)
            - ys.iter().cloned().fold(f32::MAX, f32::min);
        assert!(
            span < 2.0,
            "a level first step must not change the hip height, span {span}"
        );
    }

    #[test]
    fn the_swing_foot_clears_the_riser_it_crosses() {
        // The kicking bug: the foot target used to be a straight line from tread
        // to tread, so on a climb it rested ON the lower tread right up to the
        // riser face and then wrote a whole riser in one tick. The commanded
        // foot must instead be lifted over the highest surface between where it
        // lifted off and where it is now.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        // Riser at x = 40: floor `311` to the left, tread `271` to the right.
        let mut g = crate::terrain_grid::TerrainGrid::new(0.0);
        for i in 0..crate::terrain_grid::GRID_TRACES {
            let x = crate::terrain_grid::TerrainGrid::column_x(g.trace_index(i));
            let y = if x >= 40.0 { 271.0 } else { 311.0 };
            g.sample(x, Some(y));
        }
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let make = |hip_x: f32| {
            let mut fic = moving_fic(hip_x, a, 120.0);
            fic.terrain = g.clone();
            fic
        };
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
        // Run one whole swing and record the commanded swing foot each tick.
        let mut worst_penetration = f32::MIN;
        let mut saw_swing = false;
        for _ in 0..200 {
            hip_x += 120.0 * DT;
            let o = c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
            let leg = c.swing_leg;
            if foot_is_stance(&o, leg) || c.timer <= 0.05 {
                continue;
            }
            saw_swing = true;
            let foot = foot_pos(&o, leg);
            // Ground under the commanded foot x.
            let ground = if foot.x >= 40.0 { 271.0 } else { 311.0 };
            // y-down: penetration = commanded y BELOW the surface (larger y).
            worst_penetration = worst_penetration.max(foot.y - ground);
        }
        assert!(saw_swing, "never observed a swing tick");
        // A few px of tolerance: the clamp's margin fades to 0 at touchdown.
        assert!(
            worst_penetration <= 3.0,
            "the swing foot was commanded {worst_penetration} px into the ground"
        );
    }

    #[test]
    fn the_swing_plan_is_locked_at_lift_off_and_sweeps_forward() {
        // Two coupled guarantees the stairs need:
        //
        // 1. The chosen plan does not change inside a swing. Re-scoring every
        //    tick made the column flip cell-to-cell (measured: aim x oscillated
        //    570↔580 and 610↔600 within one swing), so the foot parked at
        //    whichever tread was last chosen and then wrote a whole riser in a
        //    single tick — the kick.
        // 2. The commanded foot x is MONOTONE. The ease used to run on the
        //    hip-relative offset, whose endpoint shrinks as the hip advances, so
        //    the foot stepped backwards mid-swing (measured: 24 backsteps in 12
        //    swings).
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut g = crate::terrain_grid::TerrainGrid::new(0.0);
        for i in 0..crate::terrain_grid::GRID_TRACES {
            let x = crate::terrain_grid::TerrainGrid::column_x(g.trace_index(i));
            let y = if x >= 40.0 { 271.0 } else { 311.0 };
            g.sample(x, Some(y));
        }
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let make = |hip_x: f32| {
            let mut fic = moving_fic(hip_x, a, 120.0);
            fic.terrain = g.clone();
            fic
        };
        let mut c = WalkingCtrl::new(&low);
        let mut hip_x = 0.0;
        c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
        let mut aim: Option<f32> = None;
        let mut xs = Vec::new();
        let mut observed = 0;
        for _ in 0..240 {
            hip_x += 120.0 * DT;
            let o = c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
            let leg = c.swing_leg;
            if foot_is_stance(&o, leg) || c.timer <= 0.05 {
                // A new swing scores its own plan and lifts the other foot:
                // only compare within one swing.
                if xs.len() > 5 {
                    let back = xs.windows(2).filter(|w| w[1] - w[0] < -1.0).count();
                    assert_eq!(back, 0, "the commanded foot stepped backwards: {xs:?}");
                    observed += 1;
                }
                aim = None;
                xs.clear();
                continue;
            }
            match aim {
                Some(x0) => assert!(
                    (c.swing_aim_x - x0).abs() < 1e-3,
                    "the plan moved mid-swing: {x0} -> {}",
                    c.swing_aim_x
                ),
                None => aim = Some(c.swing_aim_x),
            }
            xs.push(foot_pos(&o, leg).x);
        }
        assert!(observed > 0, "never observed a full swing");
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

    /// The swing ends on the POSE, not the clock: earlier and later than the
    /// estimate are both legal, and only an unreachable plan hits the timeout.
    #[test]
    fn the_swing_ends_when_the_pose_is_reached_not_when_the_clock_expires() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let mut fic = moving_fic(0.0, 0.0, 120.0);
        c.step(&Command::walk(120.0), &fic, &cfg, DT, 1.0);
        c.swing_ts_eff = 0.28;

        // With a plan, a foot already at the plant lands BEFORE the estimate.
        c.swing_has_aim = true;
        c.swing_aim_x = 100.0;
        c.swing_aim_y = 311.0;
        c.swing_leg = 0;
        fic.feet[0].pos = Vec2::new(100.0, 311.0);
        assert!(
            c.swing_pose_reached(&fic, 0.10),
            "an achieved pose must land early"
        );

        // A foot still short of the plant keeps swinging PAST the estimate.
        fic.feet[0].pos = Vec2::new(60.0, 311.0);
        assert!(
            !c.swing_pose_reached(&fic, 0.28),
            "the estimate is a guide, not a deadline"
        );
        assert!(!c.swing_pose_reached(&fic, 0.30));

        // ...but the safety valve still fires, so a bad plan cannot stall.
        assert!(
            c.swing_pose_reached(&fic, 0.28 * SWING_OVERDRAFT_MAX),
            "an unreachable plan must time out"
        );
    }

    /// The terrain-first clock: `T = tread / v`, gated so it never fires on a
    /// terrain with no measurable tread and never books a lunge.
    #[test]
    fn the_swing_clock_fits_the_measured_tread() {
        let c = WalkingCtrl::new(&LowerBodyConfig::default());
        let max_dx = 55.0;

        // A 40 px tread at 120 px/s ⇒ 0.333 s per swing, which is what puts the
        // next foot on the next nose.
        let t = c
            .tread_swing_ts(120.0, max_dx, 40.0)
            .expect("a 40 px tread fits");
        assert!((t - 40.0 / 120.0).abs() < 1e-5, "T {t}");

        // Direction does not matter — the law is on the path speed.
        assert_eq!(c.tread_swing_ts(-120.0, max_dx, 40.0), Some(t));

        // The law is not capped by the configured swing time: a 60 px tread needs
        // 0.5 s and that IS the correct answer at 120 px/s.
        let long = c
            .tread_swing_ts(120.0, max_dx, 60.0)
            .expect("60 px fits at 120");
        assert!((long - 0.5).abs() < 1e-5, "T {long}");

        // A tread too long for the leg's half-stride is refused outright.
        assert_eq!(c.tread_swing_ts(120.0, max_dx, 200.0), None);

        // Nothing measured / no motion ⇒ no override.
        assert_eq!(c.tread_swing_ts(0.0, max_dx, 40.0), None);
        assert_eq!(c.tread_swing_ts(120.0, max_dx, 0.0), None);
        assert_eq!(c.tread_swing_ts(120.0, max_dx, f32::NAN), None);

        // The floor still applies.
        assert!(c.tread_swing_ts(120.0, max_dx, 0.5).unwrap() >= MIN_SWING_TS);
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
