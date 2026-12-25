//! **Pose feasibility scoring** — the flat-floor cut of the walk law
//! ([`plans/terrain-foot-placement-scoring.md`](../../plans/terrain-foot-placement-scoring.md)).
//!
//! # The rule
//!
//! The stance foot is pinned at a world x (`pin`). The swing foot will land on
//! one of the **traced columns** of the terrain grid
//! ([`crate::terrain_grid`]) — those are the only x's the walk has measured, and
//! the only plant positions it is allowed to ask for. For each candidate `x_p`,
//! "the hip is midway between the two feet at touchdown" implies one required
//! hip position:
//!
//! ```text
//! h(x_p) = (pin + x_p) / 2
//! ```
//!
//! and the cost of that candidate is how far `h(x_p)` is from where the hip is
//! *predicted* to be when the swing time runs out:
//!
//! ```text
//! h_ach = hip.x + v_hip.x · T_remaining
//! cost  = ((h(x_p) − h_ach) / GRID_SPACING)²
//! ```
//!
//! `GRID_SPACING = 10` makes each grid cell of mismatch cost `1.0`, so the score
//! is directly legible: "this plant asks the hip to be one cell off where it is
//! heading."
//!
//! # Flat floor: reach and velocity are the whole system
//!
//! On a flat floor every column has the same `y`, so the vertical terms of the
//! full design (`climb`, `clearance`, footprint flatness) are all zero or
//! trivially satisfied. What remains is exactly what the flat gait needs:
//!
//! - **reach** — the imagined pose's hip→foot chord must fit `0.96·reach`
//!   ([`FeetReach`]); its horizontal leg at the stance depth is
//!   `√((0.96·reach)² − depth²)`, which is also the half-stride ceiling. This
//!   is the ONLY reach test — the walk's clock and ideal clamp use the same
//!   envelope;
//! - **velocity** — the prediction `h_ach` above is the only thing that makes
//!   the plant lead a moving body.
//!
//! The full design adds the per-candidate `y` (`climb`, `clear` over bumped
//! columns, footprint flatness, occupancy) on top of this same skeleton. Do not
//! add those here until a map exercises them: on flat ground they are the
//! identity, and a term that never fires is a term nobody has tested.
//!
//! # What is deliberately *not* here
//!
//! - No fallback law. If no column is a feasible candidate the caller holds in
//!   double support and reports `blocked`; it does not silently revert to
//!   `hip + ½·travelled`.
//! - No sub-cell interpolation yet. The chosen x is one of the measured
//!   columns; the parabolic vertex refinement
//!   ([`plans/terrain-foot-placement-scoring.md`](../../plans/terrain-foot-placement-scoring.md)
//!   §3.1) is gated on the flat A/B showing the 5 px lattice in the stride.
//! - No hysteresis. The aim is re-scored every tick by construction, and the
//!   target is stationary under constant velocity (`hip + v·T_remaining` is
//!   invariant when `v` is), so the cheap candidate does not flicker in cruise.

use glam::Vec2;

use crate::scoring::{FeetReach, PoseScorer, PoseState, Scorer};
use crate::terrain_grid::TerrainGrid;

/// Fraction of the full leg reach `thigh + calf` the imagined pose's hip→foot
/// chords are allowed to use ([`FeetReach`]'s limit). Mirrors the swing's own
/// `LIFT_REACH_SAFE_FRACTION` so the knee never approaches the 2-bone IK
/// singularity.
pub const REACH_SAFE_FRACTION: f32 = 0.96;

/// One candidate pose's score.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseScore {
    /// World x of the chosen traced column.
    pub x: f32,
    /// The chosen column's traced surface y (world, y-down). The climb pose
    /// target places the swing foot here.
    pub y: f32,
    /// Grid index of that column, for telemetry.
    pub column: i32,
    /// Normalised cost; `0` = the hip's predicted landing position is exactly
    /// the midpoint of the two feet.
    pub cost: f32,
}

/// The per-tick inputs the flat-floor score reads.
///
/// Borrowed by value (it is 6 floats): the controller builds it from
/// [`crate::observe::Fiction`] plus its own schedule state, so this module stays
/// pure and unit-testable without ECS.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScoreInput {
    /// World x of the planted (stance) foot — the OTHER foot.
    pub pin_x: f32,
    /// World y of the planted (stance) foot's traced surface (y-down). The
    /// scored end pose puts the stance foot on this tread and derives the hip
    /// height from the same lowest-surface height law the controller runs.
    pub pin_y: f32,
    /// Measured hip x this tick.
    pub hip_x: f32,
    /// Commanded hip→foot depth, px (y-down). The scored end pose's hip height
    /// is `max(pin_y, y_p) − depth`, exactly the controller's height law.
    pub depth: f32,
    /// Commanded hip velocity (the "moving status we are steering to"), px/s.
    /// The landing prediction `hip + v_ref_x·t_remaining` uses this; under a
    /// constant command the plant is stationary under the clock.
    pub v_ref_x: f32,
    /// Seconds left in the swing: `swing_ts − timer`, in `[0, swing_ts]`.
    /// Zero on the landing tick, which is the only tick where the prediction
    /// `hip + v·T` is the measurement itself.
    pub t_remaining: f32,
    /// The hip displacement the swing is TRYING to make — `target hip − hip at
    /// lift-off`, i.e. the height law's own start and end points. This is the
    /// one honest statement of intent on terrain:
    ///
    /// - Its **x** is the horizontal budget for the swing, so the stride band
    ///   below is `[0.5, 1.5]·|x|` rather than `[0.5, 1.5]·|v_cmd|·T`. On flat
    ///   the two agree exactly (`|x| = v_cmd·T`). On a climb the body makes less
    ///   horizontal progress than its path speed, and taking `v_cmd·T` demands a
    ///   half-step the terrain cannot pay for — the plateau freeze.
    /// - Its **y** is how much the hip is rising, which the first climbing step
    ///   correctly reports as `0`: the height law picks the LOWER of the two
    ///   plants, and on the step that reaches the riser the lower plant is still
    ///   the current stance foot. So the first step stays fully horizontal and
    ///   only the second step's target actually rises.
    pub hip_advance: Vec2,
    /// Full leg reach `thigh + calf`, px. The reach rule's limit is
    /// [`REACH_SAFE_FRACTION`]·`reach`.
    pub reach: f32,
    /// `+1` / `−1`: travel direction. Candidates must be on this side of the
    /// pin (you do not plant a foot behind your planted foot).
    pub travel_sign: f32,
    /// The step length this gait is trying to take, px — **one tread** when the
    /// terrain measures one, `None` otherwise.
    ///
    /// When `Some`, the caller uses [`crate::scoring::StrideLength`] instead of
    /// [`crate::scoring::HipVelocityDivergence`] and the time-based stride band
    /// below is not applied. The step is then a *length*, chosen so the plant is
    /// one tread from the pin, with no reference to `v·T`.
    ///
    /// Why that matters: `v·T` was `33.6 px` against a `40 px` tread, so every
    /// plant was a rounding of 33.6 onto the 10 px lattice — sometimes a nose
    /// (`+40`), sometimes mid-tread (`+20`). See [`crate::scoring::StrideLength`].
    pub stride_len: Option<f32>,
}

/// A height difference larger than this between a column and any column within
/// [`crate::terrain_grid::PLANT_WINDOW`] of it counts as a **step** — the tread
/// detector's threshold (`TerrainGrid::nose_spacing`): a column with a lower
/// neighbour and no higher one is a nose, and the spacing of the noses is the
/// staircase's tread for the stride law.
///
/// The value is bracketed from both sides by the terrain this repo actually has:
///
/// - **must be above the ramp's drift** across one window — `0.375 · 20 = 7.5 px`
///   — or a ramp column would read as a nose and the gait would take the
///   staircase mode on the one terrain it already climbs. (At `0.375` the QA
///   ramp drifts `7.5 px`; the steepest believable ramp drift we accept is
///   `~9 px`.)
/// - **must be below the staircase's riser** — `tread · 0.375`. With the tread
///   set to the measured per-plant advance (`40 px`) the riser is `15 px`.
///
/// `10.0` splits those bounds with `2.5 px` of margin on each side. The earlier
/// `20.0` required a `53 px` tread before any riser was visible, which forced the
/// tread up to `60` and produced a staircase whose cadence no two-legged gait
/// could match (1.6 plants per tread) — the map was un-climbable for that reason,
/// not because of the plant law.
pub const CORNER_STEP_THRESHOLD: f32 = 10.0;

/// Score every traced column and return the cheapest feasible one, or `None`
/// when no column is a feasible plant.
///
/// Feasibility is:
///
/// - the column has a measured surface ([`TerrainGrid::surface`] is `Some`);
/// - it lies ahead of the pin in the travel direction;
/// - the imagined pose passes every active [`PoseScorer`] (the reach rule
///   rejects a pose whose hip→foot chord exceeds `0.96·reach`).
///
/// The active set is [`FeetReach`] followed by
/// [`crate::scoring::HipVelocityDivergence`]: the reach rule is a hard gate
/// (`∞`), the velocity rule is the soft effort. Costs are summed, so a valid
/// candidate's cost is exactly the velocity divergence the old inline
/// expression produced.
pub fn choose(grid: &TerrainGrid, input: &ScoreInput) -> Option<PoseScore> {
    choose_impl(grid, input, &default_scorers(input), None)
}

/// As [`choose`], but never plants past a cliff lip at `lip_x` (in the travel
/// direction). A column beyond the lip is the drop, not a foothold for this
/// gait: the walk may keep stepping up to the lip, but the plan cannot reach
/// across it. `None` = no lip seen, identical to [`choose`].
pub fn choose_before(
    grid: &TerrainGrid,
    input: &ScoreInput,
    lip_x: Option<f32>,
) -> Option<PoseScore> {
    choose_impl(grid, input, &default_scorers(input), lip_x)
}

fn default_scorers(input: &ScoreInput) -> [Scorer; 2] {
    [
        Scorer::FeetReach(FeetReach {
            limit: input.reach * REACH_SAFE_FRACTION,
        }),
        Scorer::HipVelocityDivergence,
    ]
}

/// As [`choose`], but with a single explicit scoring rule. Candidate
/// generation, the imagined midpoint pose and the tie-break (strict `<`, so the
/// incumbent wins ties) are shared; the rule only returns a cost per candidate.
pub fn choose_with(grid: &TerrainGrid, input: &ScoreInput, scorer: Scorer) -> Option<PoseScore> {
    choose_impl(grid, input, std::slice::from_ref(&scorer), None)
}

fn choose_impl(
    grid: &TerrainGrid,
    input: &ScoreInput,
    scorers: &[Scorer],
    lip_x: Option<f32>,
) -> Option<PoseScore> {
    let s = if input.travel_sign < 0.0 { -1.0 } else { 1.0 };

    // The prediction velocity is the COMMAND: the stride is what the player
    // asked for, and the clock is `v_cmd`'s own inverse, so the plant is
    // stationary under the clock.
    let v_pred_x = input.v_ref_x;

    // The measured motion now. The committed velocity law reads `hip.x`.
    let now = PoseState {
        hip: Vec2::new(input.hip_x, 0.0),
        v_hip: Vec2::new(v_pred_x, 0.0),
        feet: [Vec2::ZERO; 2],
    };

    let mut best: Option<PoseScore> = None;
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let k = grid.trace_index(i);
        // A column with no measurement is not a candidate: we never place a
        // foot on ground we have not traced.
        let Some(y_p) = grid.surface(k) else {
            continue;
        };
        let x_p = TerrainGrid::column_x(k);

        // Never plant past a cliff lip in the travel direction: the ground
        // beyond the lip is the drop, not a foothold for this gait.
        if let Some(lip) = lip_x {
            if (x_p - lip) * s > 0.0 {
                continue;
            }
        }

        // Ahead of the planted foot, in the direction of travel. `0` would land
        // both feet in the same place.
        let ahead = (x_p - input.pin_x) * s;
        if ahead <= 0.0 {
            continue;
        }
        // STRIDE ANCHOR: the step advances the support base by one command
        // stride, not by whatever the hip-to-pin geometry mirrors. Without this
        // the touchdown-midpoint contract is stride-degenerate — any (S₁, S₂)
        // with S₁+S₂ = 2·hip-advance satisfies it, including the measured
        // (98, 0) one-footed limit cycle. The band [0.5, 1.5]× the stride makes
        // that pair infeasible while leaving terrain and reach room to pick the
        // nearest traced column.
        //
        // PROJECTED ONTO THE GROUND, not `|v_cmd|·T`: the anchor is the
        // HORIZONTAL component of the hip advance the height law is aiming for.
        // On flat that is exactly `v_cmd·T` (bit-identical to the old law); on a
        // climb it is smaller, because the same path speed buys less ground. The
        // band is a statement about where the foot may land *relative to the
        // pin*, so it has to be measured in ground distance — using the path
        // speed made it demand a half-step the terrain could not pay for, which
        // is what held the gait in double support on the plateau (measured: no
        // feasible column ahead for 1.86 s).
        // STRIDE BAND — only on terrain with no measured tread.
        //
        // With `stride_len` set the step is a LENGTH the stride law scores, so a
        // time-derived floor here would fight it: a `0.5·(v·T) = 16.8 px` floor
        // makes a mid-tread `+20` plant legal on a `40 px` tread, which is exactly
        // the single-stair step. So when the tread is known, the only lower bound
        // is physical: the plant must be far enough ahead not to overlap the pin.
        match input.stride_len {
            Some(stride) => {
                // No time-derived floor; just do not stack the feet.
                if ahead < 0.5 * crate::terrain_grid::GRID_SPACING {
                    continue;
                }
                let _ = stride;
            }
            None => {
                let cmd_stride = input.hip_advance.x.abs();
                if cmd_stride > 1.0 && ahead < 0.5 * cmd_stride {
                    continue;
                }
            }
        }

        // The imagined end-of-swing pose THIS CANDIDATE represents: the hip
        // midway between the stance pin and the candidate plant, at the height
        // law's own landing height, with each foot on its own traced tread.
        // The controller's job is to land the body on exactly this pose.
        let end_hip_y = input.pin_y.max(y_p) - input.depth;
        let end = PoseState {
            hip: Vec2::new(0.5 * (input.pin_x + x_p), end_hip_y),
            v_hip: Vec2::new(input.v_ref_x, 0.0),
            feet: [Vec2::new(x_p, y_p), Vec2::new(input.pin_x, input.pin_y)],
        };
        // STRIDE LAW REPLACES THE VELOCITY LAW when the terrain measures a tread.
        //
        // The two are alternatives, not a sum: `HipVelocityDivergence` asks "is
        // the hip where `v·T` says it will be" — a time question — while
        // `StrideLength` asks "is this plant one tread from the pin" — a length
        // question. Adding them would re-introduce the time term the stride law
        // exists to remove. `FeetReach` is orthogonal (a physical reject) and is
        // kept from the caller's list in both cases.
        let mut cost = 0.0_f32;
        let mut feasible = true;
        if let Some(stride) = input.stride_len {
            let law = crate::scoring::StrideLength {
                stride,
                pin_x: input.pin_x,
                travel_sign: s,
            };
            let c = law.score(now, input.t_remaining, end);
            if !c.is_finite() {
                feasible = false;
            } else {
                cost += c;
            }
        }
        if feasible {
            for scorer in scorers {
                // Skip the time-based law when the stride law is active.
                if input.stride_len.is_some() && matches!(scorer, Scorer::HipVelocityDivergence) {
                    continue;
                }
                let c = scorer.score(now, input.t_remaining, end);
                if !c.is_finite() {
                    feasible = false;
                    break;
                }
                cost += c;
            }
        }
        // A non-finite total is an INVALIDATION, not a bad score: skip it even if
        // it is the first candidate seen (without this, `Blocked`'s `∞` could win
        // an empty field simply by being first — `is_none_or` accepts anything).
        if !feasible || !cost.is_finite() {
            continue;
        }
        let better = best.is_none_or(|b| cost < b.cost);
        if better {
            best = Some(PoseScore {
                x: x_p,
                y: y_p,
                column: k,
                cost,
            });
        }
    }
    best
}

#[cfg(test)]
mod tests;
