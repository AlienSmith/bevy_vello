//! **Pose-based scoring** — one trait, pluggable rules.
//!
//! Every scoring rule answers the same question: *given the measured motion now,
//! the remaining swing time `t`, and an imagined pose `end` at the end of that
//! swing, how hard is it to get there?* Lower is better; `f32::INFINITY` marks a
//! pose that must be rejected outright.
//!
//! The only state any rule may read is the position and velocity of the hip and
//! the two feet ([`PoseState`]) plus `t`. Candidate generation, the imagined
//! pose itself, the argmin and the tie-break all live in the caller
//! ([`crate::pose_score`]) — a rule only *judges*.
//!
//! Two rules ship today:
//!
//! - [`HipVelocityDivergence`] — the committed law: the imagined hip's distance
//!   from where the current hip velocity predicts the hip will be when the swing
//!   ends (bit-identical to the old inline expression in `pose_score`).
//! - [`FeetReach`] — rejects a pose in which either leg would be over-extended
//!   (`|foot − hip| > limit`). Not hooked yet; it is the "feet too far from the
//!   hip" rule.
//!
//! [`Scorer`] is the stored selector: a `Copy` enum so a controller can carry a
//! chosen rule without generics, and so a later swap needs no signature change.

use glam::Vec2;

use crate::terrain_grid::GRID_SPACING;

/// Position and velocity of the five points the gait tracks, at one instant.
///
/// The same type is used for the measured state (`now`) and for the imagined
/// end-of-swing pose (`end`). `v_feet` is carried so a future rule ("the foot
/// must be descending at touchdown") needs no signature change; the scoring
/// rules shipped today ignore it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PoseState {
    /// Hip (`P3`) position.
    pub hip: Vec2,
    /// Hip velocity.
    pub v_hip: Vec2,
    /// Foot positions `[left, right]`.
    pub feet: [Vec2; 2],
    /// Foot velocities `[left, right]`.
    pub v_feet: [Vec2; 2],
}

/// A scoring rule: judge one imagined pose against the current motion.
///
/// `now` — the measured state this tick.
/// `t` — seconds left in the swing.
/// `end` — the imagined state when the swing time runs out.
///
/// Returns a cost where lower is better; `f32::INFINITY` rejects the pose.
pub trait PoseScorer {
    fn score(&self, now: PoseState, t: f32, end: PoseState) -> f32;
}

/// The committed law: how far the imagined hip is from where the current hip
/// velocity predicts it will be when the swing ends.
///
/// This is exactly the expression the walk law used inline
/// ([`crate::pose_score`]): `((end.hip.x − (now.hip.x + now.v_hip.x·t)) /
/// GRID_SPACING)²`, with `t` floored at zero. At `t = 0` the prediction is the
/// measurement itself, so the cost is pure position error.
#[derive(Debug, Clone, Copy, Default)]
pub struct HipVelocityDivergence;

impl PoseScorer for HipVelocityDivergence {
    fn score(&self, now: PoseState, t: f32, end: PoseState) -> f32 {
        let predicted = now.hip.x + now.v_hip.x * t.max(0.0);
        ((end.hip.x - predicted) / GRID_SPACING).powi(2)
    }
}

/// Reject a pose in which either leg would be over-extended.
///
/// `limit` is the maximum hip→foot chord (e.g. `0.96·(thigh + calf)`, the same
/// `LIFT_REACH_SAFE_FRACTION` the swing uses). On flat ground this reproduces
/// the "half-stride inside `max_dx`" gate; on terrain it is the two-chord reach
/// test, because `end.feet` already carries each foot's real x *and* y.
#[derive(Debug, Clone, Copy)]
pub struct FeetReach {
    pub limit: f32,
}

impl PoseScorer for FeetReach {
    fn score(&self, _now: PoseState, _t: f32, end: PoseState) -> f32 {
        let worst = end
            .feet
            .iter()
            .map(|f| (*f - end.hip).length())
            .fold(0.0_f32, f32::max);
        if worst > self.limit {
            f32::INFINITY
        } else {
            0.0
        }
    }
}

/// The **stride-length law**: the imagined step must be one stride, measured on
/// the ground between the stance foot and the imagined plant.
///
/// # Why this replaces a velocity law on terrain
///
/// [`HipVelocityDivergence`] asks "will the hip be where the velocity says it will
/// be *when the swing clock expires*". That makes the step a function of `v · T`:
/// with `v = 120` and `T = 0.28` the allowed step is `33.6 px`, so on a `40 px`
/// tread the plant is a *rounding of 33.6* onto the 10 px lattice — sometimes
/// `+20` (mid-tread), sometimes `+40` (the next nose). That is why the gait
/// alternates between one-stair and two-stair steps, and no amount of tuning `T`
/// fixes it: `33.6` is not a multiple of `40`.
///
/// A stride law removes the clock from the *plan*. The step is a length, so the
/// scorer can ask the only question that matters on stairs: **is this plant one
/// tread ahead?** The clock is then a derived quantity — how fast the foot must
/// travel to reach that plant before the body outruns it — not an input.
///
/// # The cost
///
/// ```text
/// error = (ahead − stride) / stride
/// cost  = error²
/// ```
///
/// where `ahead = |plant.x − pin.x|` on the ground and `stride` is one tread
/// (measured) or one commanded stride (fallback). `error` is *relative*, so the
/// same formula reads sensibly for a `40 px` stair tread and a `67 px` flat
/// stride.
///
/// It deliberately does **not** read `t`: ignoring time is the point. Turning the
/// current state into the target pose is no longer scored, only whether the
/// target pose is the right *distance* away.
#[derive(Debug, Clone, Copy)]
pub struct StrideLength {
    /// The step length this gait is trying to take, px — one tread on stairs, one
    /// commanded stride otherwise.
    pub stride: f32,
    /// World x of the planted (stance) foot. The step is measured FROM here,
    /// because a stride is a distance between two plants.
    pub pin_x: f32,
    /// `+1` / `−1`. The step must be ahead of the pin in this direction; a plant
    /// behind it is rejected.
    pub travel_sign: f32,
}

impl PoseScorer for StrideLength {
    fn score(&self, _now: PoseState, _t: f32, end: PoseState) -> f32 {
        // The imagined plant: the foot of the swing leg in `end`. `pose_score`
        // puts the candidate plant in both feet slots together with the pin, so
        // take the one that is not the pin.
        let plant_x = {
            let a = end.feet[0].x;
            let b = end.feet[1].x;
            if (a - self.pin_x).abs() >= (b - self.pin_x).abs() {
                a
            } else {
                b
            }
        };
        let s = if self.travel_sign < 0.0 { -1.0 } else { 1.0 };
        let ahead = (plant_x - self.pin_x) * s;
        if ahead <= 0.0 {
            return f32::INFINITY;
        }
        let stride = self.stride.max(crate::terrain_grid::GRID_SPACING);
        let err = (ahead - stride) / stride;
        err * err
    }
}

/// Stored selector for the active scoring rule(s).
///
/// `Copy` and allocation-free, so a controller can hold one without generics
/// and the mode machine is untouched. Add a variant to add a rule; the
/// [`PoseScorer`] impl below just delegates.
#[derive(Debug, Clone, Copy, Default)]
pub enum Scorer {
    /// The committed velocity-divergence law.
    #[default]
    HipVelocityDivergence,
    /// The over-extension reject.
    FeetReach(FeetReach),
    /// The stride-length law — time-free; see [`StrideLength`].
    StrideLength(StrideLength),
}

impl PoseScorer for Scorer {
    fn score(&self, now: PoseState, t: f32, end: PoseState) -> f32 {
        match self {
            Self::HipVelocityDivergence => HipVelocityDivergence.score(now, t, end),
            Self::FeetReach(r) => r.score(now, t, end),
            Self::StrideLength(r) => r.score(now, t, end),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn state(hip_x: f32, v: f32) -> PoseState {
        PoseState {
            hip: Vec2::new(hip_x, 0.0),
            v_hip: Vec2::new(v, 0.0),
            feet: [Vec2::ZERO; 2],
            v_feet: [Vec2::ZERO; 2],
        }
    }

    fn end_hip(hip_x: f32) -> PoseState {
        PoseState {
            hip: Vec2::new(hip_x, 0.0),
            ..state(0.0, 0.0)
        }
    }

    #[test]
    fn divergence_is_zero_when_the_hip_matches_the_prediction() {
        // now.hip = 100, v = 40, t = 0.28 ⇒ predicted 111.2.
        let now = state(100.0, 40.0);
        let end = end_hip(111.2);
        let c = HipVelocityDivergence.score(now, 0.28, end);
        assert!(c.abs() < 1e-4, "expected ~0, got {c}");
    }

    #[test]
    fn divergence_is_the_squared_cell_error() {
        // One grid cell (5 px) of mismatch costs 1.0.
        let now = state(0.0, 0.0);
        let end = end_hip(GRID_SPACING);
        let c = HipVelocityDivergence.score(now, 0.0, end);
        assert!((c - 1.0).abs() < 1e-6, "expected 1.0, got {c}");
    }

    #[test]
    fn divergence_at_zero_time_is_position_error() {
        // t = 0 ⇒ prediction is the measurement, so velocity is irrelevant.
        let now = state(50.0, 999.0);
        let end = end_hip(60.0);
        let c = HipVelocityDivergence.score(now, 0.0, end);
        let expected = ((60.0 - 50.0) / GRID_SPACING).powi(2);
        assert!((c - expected).abs() < 1e-6, "got {c}, expected {expected}");
    }

    #[test]
    fn feet_reach_rejects_beyond_the_limit() {
        let now = state(0.0, 0.0);
        let reach = FeetReach { limit: 110.0 };
        // both feet within reach ⇒ zero cost
        let inside = PoseState {
            hip: Vec2::new(0.0, 0.0),
            feet: [Vec2::new(30.0, 90.0), Vec2::new(-30.0, 90.0)],
            ..state(0.0, 0.0)
        };
        assert_eq!(reach.score(now, 0.1, inside), 0.0);
        // one foot over the limit ⇒ infinite
        let outside = PoseState {
            hip: Vec2::new(0.0, 0.0),
            feet: [Vec2::new(0.0, 120.0), Vec2::new(0.0, 90.0)],
            ..state(0.0, 0.0)
        };
        assert!(reach.score(now, 0.1, outside).is_infinite());
    }

    /// The stride law: zero cost exactly when the plant is one stride from the
    /// pin, independent of `t`, and `∞` behind the pin.
    #[test]
    fn the_stride_law_measures_the_step_and_ignores_time() {
        let mut end = state(0.0, 0.0);
        end.feet = [Vec2::new(300.0, 0.0), Vec2::new(260.0, 0.0)]; // plant 300, pin 260
        let law = StrideLength {
            stride: 40.0,
            pin_x: 260.0,
            travel_sign: 1.0,
        };

        // One tread ahead: perfect, at ANY `t` — time is not an input.
        assert_eq!(law.score(state(280.0, 120.0), 0.0, end), 0.0);
        assert_eq!(law.score(state(280.0, 120.0), 0.28, end), 0.0);
        assert_eq!(law.score(state(280.0, 120.0), 5.0, end), 0.0);

        // A mid-tread plant (20 px) is a HALF stride: (20-40)/40 = -0.5 => 0.25.
        let mut half = end;
        half.feet = [Vec2::new(280.0, 0.0), Vec2::new(260.0, 0.0)];
        assert!((law.score(state(0.0, 0.0), 0.0, half) - 0.25).abs() < 1e-6);

        // Two treads (80 px) is equally wrong: (80-40)/40 = 1.0 => 1.0.
        let mut two = end;
        two.feet = [Vec2::new(340.0, 0.0), Vec2::new(260.0, 0.0)];
        assert!((law.score(state(0.0, 0.0), 0.0, two) - 1.0).abs() < 1e-6);

        // Behind the pin is not a plant.
        let mut behind = end;
        behind.feet = [Vec2::new(220.0, 0.0), Vec2::new(260.0, 0.0)];
        assert!(law.score(state(0.0, 0.0), 0.0, behind).is_infinite());

        // Backward travel mirrors.
        let back = StrideLength {
            stride: 40.0,
            pin_x: 260.0,
            travel_sign: -1.0,
        };
        let mut bwd = end;
        bwd.feet = [Vec2::new(220.0, 0.0), Vec2::new(260.0, 0.0)];
        assert_eq!(back.score(state(0.0, 0.0), 0.0, bwd), 0.0);
        assert!(back.score(state(0.0, 0.0), 0.0, end).is_infinite());
    }

    #[test]
    fn enum_delegates() {
        let now = state(0.0, 0.0);
        let end = end_hip(GRID_SPACING);
        let a = Scorer::HipVelocityDivergence.score(now, 0.0, end);
        let b = HipVelocityDivergence.score(now, 0.0, end);
        assert_eq!(a, b);
        // Default is the committed law.
        assert!(matches!(Scorer::default(), Scorer::HipVelocityDivergence));
    }
}
