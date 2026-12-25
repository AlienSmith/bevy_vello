//! **The swing foot's path** — from the measured lift-off point to the scored
//! plant, with the lift that clears a riser.
//!
//! The stance foot is the world pin, verbatim. The swing foot is eased in WORLD
//! x from where the foot actually left the ground to the scored plant, and in y
//! from its measured height to the plant's traced tread, plus a `sin²` lift
//! bell.

use glam::Vec2;

use crate::observe::Fiction;

use super::super::config::ControlConfig;
use super::super::math::smootherstep01;
use super::{WalkingCtrl, CLIMB_EPS, FOOT_ABOVE_HIP_MAX, MIN_SWING_CHORD_FRAC, VERT_LEAD};

/// The vertical-ease parameter for swing progress `u ∈ [0, 1]`.
///
/// A climb runs the ease AHEAD of the clock ([`VERT_LEAD`]) so the foot is on
/// the upper tread before its x reaches the riser face. A descent must NOT:
/// running it early drags the foot down toward the lower tread while the lift
/// bell pulls it up, and the two cancel — measured on the up-then-down hill, the
/// descent's commanded arc bulged only 8.6 px against the ascent's 23.6 px and
/// the live foot sagged 3.4 px BELOW its own chord. Gating on direction restores
/// a 19.8 px bulge with every plant still exactly one tread.
pub(super) fn vertical_ease_u(u: f32, start_y: f32, plant_y: f32) -> f32 {
    let climbing = plant_y < start_y - CLIMB_EPS;
    if climbing {
        (u / VERT_LEAD).min(1.0)
    } else {
        u
    }
}

impl WalkingCtrl {
    /// Emit the two foot targets for this tick: the world pin for the stance
    /// leg and the eased swing arc for the swing leg.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn emit_feet(
        &self,
        swing: bool,
        u: f32,
        plant_y: f32,
        stance_line: f32,
        depth: f32,
        fiction: &Fiction,
        cfg: &ControlConfig,
    ) -> ([Vec2; 2], [bool; 2]) {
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
                // `start_y` and the tread move the foot up as well, so only the
                // part of the ease that sits below the hip may be spent on the
                // bell.
                let eased = start_y + (plant_y - start_y) * e_y;
                let lift_cap = (eased - room_to_hip).max(0.0);
                let lift = (self.swing_lift * bell * bell).min(lift_cap);
                // Land on the traced tread. The straight line from the lift-off
                // foot to `plant_y` is only a first guess — on a climb it runs
                // THROUGH the riser face, because the foot is still on the lower
                // tread while its x has already reached the wall (measured: 10
                // ticks resting on `y=232` at `x=570`, then `(580, 192)` in one
                // frame — a 40 px vertical write in 11 ms, which is the "kicks
                // the step then slides off").
                //
                // So the height ease `e_y` runs AHEAD of the horizontal one
                // (`VERT_LEAD`), and the result is clamped to the ground under the
                // foot. `surface_near` — the column beneath the foot — not
                // `max_ground_between`: the swept-span query returns the TALLEST
                // surface anywhere between lift-off and now, so it yanked the foot
                // 40 px up the tick the sweep first touched the upper tread. That
                // hyper-extended the leg (`FeetReach` began rejecting every column
                // and the gait stalled at `pin=611 hip=516`). The foot may only be
                // kept off the ground it is actually over; the lead is what gets
                // it above the next tread before its x arrives. The margin fades
                // to zero at touchdown (`∝ sin²(πu)`) so it can still land.
                let mut y = eased - lift;
                // The vertical ease runs AHEAD of the hip (see `VERT_LEAD`), so on
                // a tall riser the foot can reach the upper tread while the pelvis
                // is still on the lower one — measured up to 31 px above the hip.
                // Bound the emitted point, not just the bell: a boot may lead a
                // riser, but it may not lead the pelvis.
                //
                // Bound against the LOWER of the pose hip and the measured hip: the
                // pose is what the strut is told, the measured hip is what the plot
                // shows, and it sags a few px behind at touchdown. Clamping only to
                // the pose left the measured foot above the measured hip by that
                // sag.
                let hip_floor = self.pose_y.min(fiction.hip.y);
                // CHORD FLOOR — the fix for the boot reading above the hip.
                // Capping the commanded `y` alone was not enough: a foot 6 px under
                // the hip is a 6 px chord, the strut's `rest_length` collapses, the
                // leg folds, and the PHYSICAL particle is flung far above the
                // command (measured 43 px). So the commanded point must keep a
                // usable chord: raise `y` until `|hip − foot|` is at least the
                // chord floor. The arc's low point is exactly that short chord,
                // which is why the bound has to be a *chord*, not a height.
                let min_chord = MIN_SWING_CHORD_FRAC * depth;
                let chord_x = foot_x - fiction.hip.x;
                let need_dy = (min_chord * min_chord - chord_x * chord_x).max(0.0).sqrt();
                y = y.max(hip_floor + need_dy);
                if let Some(ground) = fiction.terrain.surface_near(foot_x) {
                    let margin = cfg.swing_clearance.max(0.0) * bell * bell;
                    // y-down: clearing the surface means going ABOVE it, i.e. to a
                    // SMALLER y.
                    y = y.min(ground - margin);
                }
                feet[i] = Vec2::new(foot_x, y);
                stance[i] = false;
            } else {
                // Stance: the world pin, verbatim. The foot is an anchor the
                // body pivots over — its position was authored within reach
                // when the pose was stored and must not ride the live hip.
                feet[i] = Vec2::new(self.pin_x[i], self.pin_y[i]);
            }
        }
        (feet, stance)
    }
}
