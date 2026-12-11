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
}

impl PoseScorer for Scorer {
    fn score(&self, now: PoseState, t: f32, end: PoseState) -> f32 {
        match self {
            Self::HipVelocityDivergence => HipVelocityDivergence.score(now, t, end),
            Self::FeetReach(r) => r.score(now, t, end),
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
