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
//! - **reach** — the half-stride `L = |x_p − pin| / 2` is also the landing
//!   hip→foot offset, so `L > max_dx` is out of the leg's workspace. This is a
//!   hard gate, not a penalty;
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
    /// Measured hip y this tick.
    pub hip_y: f32,
    /// Commanded hip→foot depth, px (y-down). The scored end pose's hip height
    /// is `max(pin_y, y_p) − depth`, exactly the controller's height law.
    pub depth: f32,
    /// Measured hip velocity this tick, px/s (EMA-filtered by the observer).
    pub v_hip_x: f32,
    /// Commanded/target hip velocity (the "moving status we are steering to"),
    /// px/s. Blended with [`Self::v_hip_x`] by [`Self::v_blend_w`].
    pub v_ref_x: f32,
    /// Weight on the MEASURED velocity in the landing prediction, `0..1`
    /// (`1.0` = the old `v_hip`-only law, `0.0` = trust the command entirely).
    /// The caller schedules this over the swing (`ControlConfig::
    /// swing_v_blend_start`/`_end`): early swing leans on the command, late
    /// swing on the measurement.
    pub v_blend_w: f32,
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
    /// Horizontal half-stride the leg can still span at the commanded depth,
    /// `≈ 0.9·√(reach² − depth²)` — the gait's existing `max_dx`.
    pub max_dx: f32,
    /// Full leg reach `thigh + calf`, px. The reach rule's limit is
    /// [`REACH_SAFE_FRACTION`]·`reach`.
    pub reach: f32,
    /// `+1` / `−1`: travel direction. Candidates must be on this side of the
    /// pin (you do not plant a foot behind your planted foot).
    pub travel_sign: f32,
    /// Full swing duration, seconds — the stride anchor's clock
    /// (`cmd_stride = |v_ref_x|·swing_ts`). The band is independent of
    /// `t_remaining` so the anchor does not shrink as the swing runs out.
    pub swing_ts: f32,
    /// Invalidates plants that do **not point out** of the terrain, when the
    /// window actually contains steps ([`TerrainGrid::has_steps`] +
    /// [`TerrainGrid::plant_class`]).
    ///
    /// On stairs the convex corners are the tread corners at the top of each
    /// riser. Landing there is the geometry that keeps the lower leg out of the
    /// steps: a corner is the most exposed point of the profile, so a shin that
    /// stays clear of a corner-placed foot also stays clear of the tread behind
    /// it (the tread is a cave under the corner line). Landing mid-tread instead
    /// buries the shin in the riser face — measured 33.5 px deep on the 45°
    /// stairs, and still 14.4 px on the slope-matched flight.
    ///
    /// The test is deliberately *shape*-based, not a rise threshold: flat and
    /// ramp profiles never turn over, so `has_steps` is false there and this flag
    /// changes nothing at all.
    pub prefer_corners: bool,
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
/// [`crate::terrain_grid::PLANT_WINDOW`] of it counts as a **step** — the map
/// author's knob for what "much higher / much lower" means.
///
/// The value is bracketed from both sides by the terrain this repo actually has:
///
/// - **must be above the ramp's drift** across one window — `0.375 · 20 = 7.5 px`
///   — or the corner rule would fire on the ramp and spoil the one terrain the
///   gait already climbs. (At `0.375` the QA ramp drifts `7.5 px`; the steepest
///   believable ramp drift we accept is `~9 px`.)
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
/// - its half-stride is inside `max_dx` (the cheap horizontal reject);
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

/// As [`choose`], but with an explicit list of scoring rules. Costs are summed;
/// any rule returning a non-finite cost rejects the candidate outright.
pub fn choose_with_scorers(
    grid: &TerrainGrid,
    input: &ScoreInput,
    scorers: &[Scorer],
) -> Option<PoseScore> {
    choose_impl(grid, input, scorers, None)
}

fn choose_impl(
    grid: &TerrainGrid,
    input: &ScoreInput,
    scorers: &[Scorer],
    lip_x: Option<f32>,
) -> Option<PoseScore> {
    let s = if input.travel_sign < 0.0 { -1.0 } else { 1.0 };

    // The prediction velocity: the caller schedules a blend between the
    // command (early swing — plenty of time to change speed) and the measured
    // hip velocity (late swing — the landing must be honest). `w = 1.0` is the
    // old measured-only law, bit-identical on flat.
    let w = input.v_blend_w.clamp(0.0, 1.0);
    let v_pred_x = input.v_hip_x * w + input.v_ref_x * (1.0 - w);

    // The measured motion now. The committed velocity law reads `hip`; the feet
    // are filled so a rule that wants them needs no signature change.
    let now = PoseState {
        hip: Vec2::new(input.hip_x, input.hip_y),
        v_hip: Vec2::new(v_pred_x, 0.0),
        feet: [Vec2::ZERO; 2],
        v_feet: [Vec2::ZERO; 2],
    };

    // Gate the corner rule ONCE per pass: whether the visible window contains a
    // step at all. Hoisted out of the loop because `plant_class` is a 4-neighbour
    // query per column, and the answer cannot change between candidates.
    let cornering = input.prefer_corners && grid.has_steps(CORNER_STEP_THRESHOLD);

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
        // Stairs: plants should sit on the columns that STICK OUT (the convex
        // tread corners), because that is the geometry that keeps the shin out
        // of the steps.
        //
        // This is an ABSOLUTE invalidation on discontinuous terrain, exactly the
        // same shape as the reach rule's `∞`: when the window shows a step at all,
        // a column that is not a nose is not a compromise, it is the wrong place
        // to put a foot. No penalty tier, no ranking — one verdict.
        //
        // The gate is `has_steps`, so on flat/ramp/FBM (which classify `Neutral`
        // everywhere) `cornering` is false, nothing is invalidated, and the chosen
        // column is bit-identical to the pre-corner law. That gate is the whole
        // reason a hard reject is safe here: it is only ever applied on terrain
        // that genuinely has steps.
        let corner_penalty = if cornering
            && grid.plant_class(k, CORNER_STEP_THRESHOLD)
                != crate::terrain_grid::PlantClass::Protruding
        {
            f32::INFINITY
        } else {
            0.0
        };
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
        let half_stride = 0.5 * ahead;
        if half_stride > input.max_dx {
            continue;
        }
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
            v_hip: Vec2::new(input.v_hip_x, 0.0),
            feet: [Vec2::new(x_p, y_p), Vec2::new(input.pin_x, input.pin_y)],
            v_feet: [Vec2::ZERO; 2],
        };
        // STRIDE LAW REPLACES THE VELOCITY LAW when the terrain measures a tread.
        //
        // The two are alternatives, not a sum: `HipVelocityDivergence` asks "is
        // the hip where `v·T` says it will be" — a time question — while
        // `StrideLength` asks "is this plant one tread from the pin" — a length
        // question. Adding them would re-introduce the time term the stride law
        // exists to remove. `FeetReach` is orthogonal (a physical reject) and is
        // kept from the caller's list in both cases.
        let mut cost = corner_penalty;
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
mod tests {
    use super::*;
    use crate::terrain_grid::{GRID_SPACING, GRID_TRACES};

    /// A fully-measured flat floor at `y`, windowed on `hip_x`.
    fn flat_grid(hip_x: f32, y: f32) -> TerrainGrid {
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(y));
        }
        g
    }

    fn input(pin_x: f32, hip_x: f32, v: f32, t: f32) -> ScoreInput {
        ScoreInput {
            pin_x,
            pin_y: 311.0,
            hip_x,
            // Flat floor `y = 311`, hip `y = 220` (depth 91), reach 110.
            hip_y: 220.0,
            depth: 91.0,
            v_hip_x: v,
            // `w = 1.0` ⇒ measured-only, the old law.
            v_ref_x: v,
            v_blend_w: 1.0,
            t_remaining: t,
            max_dx: 33.9,
            reach: 110.0,
            travel_sign: 1.0,
            // Stride anchor clock: the fixture's swing duration.
            swing_ts: 0.28,
            // Flat: no corners, so the corner rule is inert here by design.
            prefer_corners: false,
            // On flat the hip advance is purely horizontal and exactly one
            // command stride (`v·T`), which is what the old band used.
            hip_advance: Vec2::new(v * t.max(0.01), 0.0),
            // These fixtures exercise the TIME law (flat floor / single step),
            // so no measured tread and no stride override.
            stride_len: None,
        }
    }

    #[test]
    fn picks_the_column_nearest_the_midpoint_hip() {
        // Steady state: pin is half a step ahead of the hip, and the predicted
        // landing hip is one full step ahead of `hip_x`.
        let hip = 100.0;
        let v = 40.0;
        let t = 0.28;
        let pin = hip + 0.5 * v * t; // 105.6
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, v, t)).expect("flat floor is feasible");

        // h_ach = hip + v·T = 111.2 ⇒ the ideal plant is 2·h_ach − pin = 116.8.
        let ideal = 2.0 * (hip + v * t) - pin;
        assert!(
            (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
            "chosen {} vs ideal {ideal}",
            chosen.x
        );
        // And it is on the lattice: a traced column, not an interpolated x.
        assert_eq!(chosen.x, TerrainGrid::column_x(chosen.column));
        // Its midpoint hip is within half a cell of the prediction.
        let h = 0.5 * (pin + chosen.x);
        assert!((h - (hip + v * t)).abs() <= 0.5 * GRID_SPACING + 1e-4);
    }

    #[test]
    fn the_cost_is_zero_when_the_midpoint_lands_on_the_prediction() {
        // Pin behind the hip so the midpoint plant (2·hip − pin) is exactly a
        // traced column: hip 110, pin 100 ⇒ plant 120.
        let hip = 110.0;
        let pin = 100.0;
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, 0.0, 0.0)).expect("in reach");
        assert_eq!(chosen.x, 120.0);
        assert!(chosen.cost < 1e-6, "cost {}", chosen.cost);
    }

    #[test]
    fn rejects_columns_beyond_the_leg_reach() {
        // Pin far behind the hip: every column ahead of the pin is more than
        // 2·max_dx away, so nothing is a feasible plant.
        let g = flat_grid(0.0, 311.0);
        let far = ScoreInput {
            max_dx: 33.9,
            ..input(-200.0, 0.0, 0.0, 0.0)
        };
        assert!(choose(&g, &far).is_none());
    }

    #[test]
    fn never_plans_behind_the_pin() {
        let hip = 100.0;
        let pin = 120.0; // planted ahead of the hip
        let g = flat_grid(hip, 311.0);
        // v = 120 ⇒ command stride 33.6, band [16.8, 50.4]: columns 140/150/160
        // are feasible, all ahead of the pin.
        let chosen = choose(&g, &input(pin, hip, 120.0, 0.1)).expect("some column ahead");
        assert!(
            chosen.x > pin,
            "plant {} must be ahead of the pin {pin}",
            chosen.x
        );
    }

    #[test]
    fn ignores_unknown_columns() {
        // Only three in-window columns ahead of the pin are measured; the chosen
        // one must be one of them. With `GRID_SPACING = 10`, `hip = 100` and
        // `pin = 110`, the window is columns 4..=17 and candidates must be > 11.
        let hip = 100.0;
        let mut g = TerrainGrid::new(hip);
        for k in [13, 14, 15] {
            g.sample(TerrainGrid::column_x(k), Some(311.0));
        }
        let chosen = choose(&g, &input(hip + 10.0, hip, 0.0, 0.0)).expect("measured columns");
        assert!([13, 14, 15].contains(&chosen.column), "{chosen:?}");
    }

    #[test]
    fn holds_when_nothing_is_measured() {
        // The all-unknown grid: no plant exists, and the caller must hold.
        let g = TerrainGrid::new(100.0);
        assert!(choose(&g, &input(110.0, 100.0, 0.0, 0.1)).is_none());
    }

    #[test]
    fn backward_travel_is_the_mirror() {
        let hip = -100.0;
        let v = -40.0;
        let t = 0.28;
        let pin = hip + 0.5 * v * t;
        let g = flat_grid(hip, 311.0);
        let chosen = choose(
            &g,
            &ScoreInput {
                travel_sign: -1.0,
                ..input(pin, hip, v, t)
            },
        )
        .expect("flat floor is feasible");
        let ideal = 2.0 * (hip + v * t) - pin;
        assert!(
            (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
            "chosen {} vs ideal {ideal}",
            chosen.x
        );
        assert!(chosen.x < pin);
    }

    #[test]
    fn a_faster_command_aims_further_ahead() {
        // The stride anchor is command-led: a faster COMMAND orders a longer
        // stride (band [0.5, 1.5]·v_cmd·T), monotonically. The measured speed
        // no longer moves the aim — that self-reference was the (98, 0)
        // one-footed limit cycle.
        let hip = 0.0;
        let pin = 10.0;
        let g = flat_grid(hip, 311.0);
        let slow = choose(&g, &input(pin, hip, 60.0, 0.2)).unwrap();
        let fast = choose(&g, &input(pin, hip, 200.0, 0.2)).unwrap();
        assert!(
            fast.x >= slow.x,
            "fast {} must not aim behind slow {}",
            fast.x,
            slow.x
        );
        assert!(fast.x > slow.x, "some forward difference is expected");
    }

    #[test]
    fn the_stride_anchor_rejects_the_one_footed_cycle() {
        // The degenerate (S₁, S₂) = (2·v·T, 0) pair satisfies the midpoint
        // contract but not the stride anchor: a zero-stride plant (the first
        // column ahead of the pin) is below the 0.5·v_cmd·T floor whenever the
        // command is moving, so the scorer must pick a real stride instead.
        let hip = 100.0;
        let pin = 100.0; // hip at the pin — the gap-0 branch's lift-off state
        let g = flat_grid(hip, 311.0);
        let chosen = choose(&g, &input(pin, hip, 120.0, 0.28)).expect("a strided plant");
        let ahead = chosen.x - pin;
        assert!(
            ahead >= 0.5 * 120.0 * 0.28,
            "plant {ahead} px ahead is below the stride floor — the one-footed branch"
        );
    }

    #[test]
    fn the_velocity_cost_is_unchanged_by_the_reach_gate() {
        // The committed velocity law is the only soft term, so on poses the
        // reach gate accepts the summed cost equals the divergence alone.
        // This is the "identical to current code" guarantee.
        let hip = 100.0;
        let v = 40.0;
        let t = 0.28;
        let pin = hip + 0.5 * v * t;
        let g = flat_grid(hip, 311.0);
        let with_gate = choose(&g, &input(pin, hip, v, t)).expect("feasible");
        let divergence_only =
            choose_with(&g, &input(pin, hip, v, t), Scorer::HipVelocityDivergence)
                .expect("feasible");
        assert_eq!(with_gate.x, divergence_only.x);
        assert!((with_gate.cost - divergence_only.cost).abs() < 1e-6);
    }

    #[test]
    fn the_blend_weight_picks_command_early_and_measurement_late() {
        // Same hip, same pin, same remaining time; only the measured speed
        // differs. With `w = 0` (trust the command) the plant lands where the
        // COMMAND predicts; with `w = 1` (trust the measurement) it lands where
        // the measured speed predicts. The two chosen columns must therefore
        // bracket the truth, and both differ.
        let hip = 100.0;
        let pin = 110.0; // ahead of the hip, so a forward plant exists
        let v_meas = 0.0; // the body is momentarily stalled
        let v_cmd = 200.0; // but the command wants 200 px/s
        let t = 0.28;
        let g = flat_grid(hip, 311.0);
        let base = input(pin, hip, v_meas, t);
        let cmd_w0 = choose(
            &g,
            &ScoreInput {
                v_ref_x: v_cmd,
                v_blend_w: 0.0,
                ..base
            },
        )
        .expect("feasible");
        let meas_w1 = choose(
            &g,
            &ScoreInput {
                v_ref_x: v_cmd,
                v_blend_w: 1.0,
                ..base
            },
        )
        .expect("feasible");
        assert!(
            cmd_w0.x > meas_w1.x,
            "the command plan must lead the measured plan: cmd {} vs meas {}",
            cmd_w0.x,
            meas_w1.x
        );
    }

    #[test]
    fn the_reach_gate_rejects_an_over_stretched_pose() {
        // A short reach limit makes every midpoint pose's chord exceed
        // `0.96·reach`, so the reach rule rejects all candidates and the score
        // returns None — the reach gate is live, not a no-op.
        let hip = 100.0;
        let pin = 100.0 - 5.0;
        let g = flat_grid(hip, 311.0);
        let tight = ScoreInput {
            reach: 60.0, // 0.96·60 = 57.6 < the ~92 px chord at this depth
            ..input(pin, hip, 0.0, 0.0)
        };
        assert!(choose(&g, &tight).is_none());
        // The divergence-only path does not look at reach, so it still plants.
        assert!(choose_with(&g, &tight, Scorer::HipVelocityDivergence).is_some());
    }

    #[test]
    fn a_generous_reach_gate_does_not_change_the_chosen_column() {
        // With a real-size reach the gate passes and the choice matches the
        // divergence law exactly (the flat gate).
        let hip = 100.0;
        let pin = 105.6;
        let g = flat_grid(hip, 311.0);
        let both = choose(&g, &input(pin, hip, 40.0, 0.28)).expect("feasible");
        let div = choose_with(
            &g,
            &input(pin, hip, 40.0, 0.28),
            Scorer::HipVelocityDivergence,
        )
        .expect("feasible");
        assert_eq!(both.x, div.x);
    }

    /// A staircase with a riser at `riser_x`: `lower` on the left, `upper` on
    /// the right, fully measured, windowed on `hip_x`.
    fn stepped_grid(hip_x: f32, riser_x: f32, lower: f32, upper: f32) -> TerrainGrid {
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(if x >= riser_x { upper } else { lower }));
        }
        g
    }

    #[test]
    fn a_step_invalidates_every_column_that_is_not_a_nose() {
        // Riser at 400: inside the measured window (so `has_steps` is true) but
        // far outside the reachable stride band from pin 240 (max_dx 33.9 allows
        // plants up to 240 + 2·33.9 = 307.8). Every feasible column is therefore
        // a mid-tread `Neutral` — the exact case the invalidation must refuse.
        let hip = 249.0;
        let pin = 240.0;
        let g = stepped_grid(hip, 400.0, 312.0, 272.0);
        let mut si = input(pin, hip, 0.0, 0.5);
        si.pin_y = 312.0;
        si.hip_advance = Vec2::ZERO;

        assert!(
            g.has_steps(CORNER_STEP_THRESHOLD),
            "the riser is in the window"
        );

        // With the corner rule armed, EVERY reachable candidate is invalidated
        // (`∞`), so nothing is chosen. This is the "hold, do not plant mid-tread
        // while a riser is in view" behaviour; the caller's `prefer_corners:
        // false` retry is what moves the gait on when the whole band is unusable.
        si.prefer_corners = true;
        assert!(
            choose(&g, &si).is_none(),
            "a band with no nose must yield no legal plant"
        );

        // Without the rule the old law still finds a column — proof the
        // invalidation is what changed, not the reach or the stride band.
        si.prefer_corners = false;
        assert!(
            choose(&g, &si).is_some(),
            "the pre-corner law must still plant"
        );
    }

    #[test]
    fn a_nose_beats_every_mid_tread_column() {
        // Riser at 280 with the nose reachable: the corner rule must pick 280
        // even though the velocity law would prefer a column nearer the
        // midpoint hip.
        let hip = 249.0;
        let pin = 240.0;
        let g = stepped_grid(hip, 280.0, 312.0, 272.0);
        let mut si = input(pin, hip, 0.0, 0.5);
        si.pin_y = 312.0;
        si.hip_advance = Vec2::ZERO;
        si.prefer_corners = false;
        let plain = choose(&g, &si).expect("pre-corner law plants");
        assert_ne!(plain.x, 280.0, "fixture must not already pick the nose");

        si.prefer_corners = true;
        let cornered = choose(&g, &si).expect("the nose is reachable from here");
        assert_eq!(cornered.x, 280.0);
        assert_eq!(cornered.y, 272.0);
    }
}
#[test]
fn diag_stairs_choice() {
    use crate::terrain_grid::{TerrainGrid, GRID_TRACES};
    let hip = 249.0;
    let pin = 240.0;
    let mut g = TerrainGrid::new(hip);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        // riser at 290: floor (312) below, tread-1 (272) at/above 290
        let y = if x >= 290.0 { 272.0 } else { 312.0 };
        g.sample(x, Some(y));
    }
    let input = ScoreInput {
        pin_x: pin,
        pin_y: 312.0,
        hip_x: hip,
        hip_y: 215.0,
        depth: 97.0,
        v_hip_x: 0.0,
        v_ref_x: 0.0,
        v_blend_w: 1.0,
        t_remaining: 0.5,
        max_dx: 33.9,
        reach: 110.0,
        travel_sign: 1.0,
        swing_ts: 0.5,
        // Purely horizontal here: this fixture is a single step onto a riser,
        // whose height law still reports the LOWER plant (no rise yet).
        hip_advance: Vec2::ZERO,
        // This fixture already models a single riser, so keep the historic
        // candidate set (the corner rule has its own tests).
        prefer_corners: false,
        stride_len: None,
    };
    for (label, s) in [
        (
            "both",
            Scorer::FeetReach(FeetReach {
                limit: 110.0 * 0.96,
            }),
        ),
        ("div", Scorer::HipVelocityDivergence),
    ] {
        let r = choose_with(&g, &input, s);
        eprintln!("{label}: {:?}", r);
    }
    let both = [
        Scorer::FeetReach(FeetReach {
            limit: 110.0 * 0.96,
        }),
        Scorer::HipVelocityDivergence,
    ];
    eprintln!("full: {:?}", choose_with_scorers(&g, &input, &both));
}
