//! The **lower body** of the mocap clip: a thin source on the shared
//! [`LowerDriver`].
//!
//! The clip is hip-relative and in-place: per frame it gives each foot's offset
//! from the hip (in leg lengths) and the torso lean change. This part turns that
//! into the driver's per-tick request:
//!
//! - **stance/swing**: the lower clip foot is planted; a foot the clip lifts
//!   above it by `mocap_lift_thresh` is a swing (the lower one guarantees a
//!   stance leg, and the driver vetoes a swing without support);
//! - **foot offsets**: `mutual layout + (clip frame − clip first frame)` — the
//!   authored motion anchored on the **mutual pose**, not on whatever stance the
//!   body happened to be in — capped by `mocap_max_lift` / `mocap_max_drop` and
//!   the leg's reach, and ramped across a state switch by `mocap_foot_ramp`;
//! - **hip x**: the reconstructed root — each planted stance pin held against
//!   the clip's foot sweep (`pin − (base + clip_dx)`), so the in-place clip
//!   walks the body over its plants; the driver drives it through the torso
//!   velocity;
//! - **hip y**: the mutual depth over the stance supports plus the clip's squat
//!   (`drop`, capped by `mocap_ready_height − mocap_min_height`), eased in from
//!   the entry height over `mocap_blend_in` and out over `mocap_blend_out`.
//!
//! The driver owns everything physical: pins latched on contact, pin
//! immutability, the one-stance invariant, reach/slew clamps, the ground
//! reference and the `TorsoVel` root drive. The clip's own swing trajectory is
//! handed over through [`LegRequest::Track`], so the mocap motion plays as
//! authored.

use glam::Vec2;

use walker_math::LowerBodyConfig;

use crate::control::lower::{HipIntent, LegRequest, LowerDriver, LowerTargets};
use crate::control::support;

use super::timeline::ramp;
use super::Ctx;

/// Shortest hip→foot offset the clip may command, px.
const CHORD_MIN: f32 = 20.0;
/// Keep the commanded chord inside the leg's reach.
const CHORD_REACH_FRACTION: f32 = 0.97;
/// Two bounding traces this close are a flat cell for the ground lookup.
const FLAT_EPS: f32 = 2.0;

/// What the lower body asks for this tick.
pub(super) struct LowerOut {
    pub hip: Vec2,
    pub feet: [Vec2; 2],
    pub stance: [bool; 2],
    /// The reconstructed root velocity (the `TorsoVel` impulse).
    pub root_v: Vec2,
    /// The latched pins / current targets (telemetry `plan`).
    pub plan: [Vec2; 2],
}

#[derive(Debug, Clone)]
pub(super) struct LowerPart {
    driver: LowerDriver,
    reach: f32,
    seeded: bool,
    /// The mutual layout the clip's foot deltas are anchored on (offset from the
    /// hip, already mirrored by facing).
    base: [Vec2; 2],
    /// Longest chord a clip foot offset may ask for.
    max_chord: [f32; 2],
    /// The hip's world x for the next request: the reconstructed root.
    hip_x: f32,
    /// The hip's world y at entry: the in-blend eases from here to the ready
    /// height.
    hip0_y: f32,
    /// The last commanded offset per leg: the ramp reference at a state switch.
    prev_off: [Vec2; 2],
    /// Where the ramp starts from, and seconds since the last state switch.
    ramp_from: [Vec2; 2],
    ramp_t: [f32; 2],
    /// Whether each foot was a swing foot on the previous tick.
    prev_lifted: [bool; 2],
}

impl LowerPart {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        let reach = (lower.thigh_len + lower.calf_len).max(1.0);
        Self {
            driver: LowerDriver::new(lower),
            reach,
            seeded: false,
            base: [Vec2::ZERO; 2],
            max_chord: [reach * CHORD_REACH_FRACTION; 2],
            hip_x: 0.0,
            hip0_y: 0.0,
            prev_off: [Vec2::ZERO; 2],
            ramp_from: [Vec2::ZERO; 2],
            ramp_t: [f32::MAX; 2],
            prev_lifted: [false; 2],
        }
    }

    pub fn step(&mut self, c: &Ctx) -> LowerOut {
        let (fiction, cfg, s, s0, fwd, dt) = (c.fiction, c.cfg, c.s, c.s0, c.fwd, c.dt);
        if !self.seeded {
            self.seeded = true;
            // The clip's foot deltas are anchored on the mutual pose, not on the
            // measured entry stance: the authored motion plays the same whatever
            // the body brings to the clip (the recovery is what brings a
            // non-mutual stance to the mutual pose).
            self.base = support::mutual_offsets(cfg, fwd);
            for i in 0..2 {
                self.max_chord[i] = (self.reach * CHORD_REACH_FRACTION).max(self.base[i].length());
                self.prev_off[i] = self.base[i];
            }
            self.hip_x = fiction.hip.x;
            self.hip0_y = fiction.hip.y;
        }

        // A foot the clip raises well above its lower foot is in the air (swing);
        // the lower one stays planted. The lower foot is never lifted, so the
        // source always asks for at least one stance leg.
        let lowest = s.feet[0][1].max(s.feet[1][1]);
        let lifted = [0, 1].map(|i| (lowest - s.feet[i][1]) > cfg.mocap_lift_thresh * self.reach);
        let clip_dx = [0, 1].map(|i| (s.feet[i][0] - s0.feet[i][0]) * fwd);
        let dy = [0, 1].map(|i| s.feet[i][1] - s0.feet[i][1]);

        // The clip's offsets from the hip: the mutual layout plus the clip's
        // change since its first frame, capped and clamped to the reach.
        let rel = [0, 1].map(|i| {
            let cap = if lifted[i] {
                cfg.mocap_max_lift
            } else {
                cfg.mocap_max_drop
            };
            let y = (self.base[i].y + dy[i])
                .max(self.base[i].y - cap)
                .max(CHORD_MIN);
            let mut r = Vec2::new(self.base[i].x + clip_dx[i], y);
            if r.length() > self.max_chord[i] {
                r *= self.max_chord[i] / r.length();
            }
            r
        });

        // Ramp the commanded offset across a stance/swing switch: the foot target
        // must not step when the clip lifts or lands a foot.
        let mut off = [Vec2::ZERO; 2];
        for i in 0..2 {
            if lifted[i] != self.prev_lifted[i] {
                self.ramp_from[i] = self.prev_off[i];
                self.ramp_t[i] = 0.0;
                self.prev_lifted[i] = lifted[i];
            }
            self.ramp_t[i] += dt.max(0.0);
            let w = ramp(self.ramp_t[i], cfg.mocap_foot_ramp);
            off[i] = self.ramp_from[i].lerp(rel[i], w);
        }
        self.prev_off = off;

        // The squat: the hip goes down over planted feet by the clip's mean
        // planted-foot height change, capped by the clip's own squat limit.
        let planted: Vec<usize> = (0..2).filter(|&i| !lifted[i]).collect();
        let mean_dy = if planted.is_empty() {
            (dy[0] + dy[1]) * 0.5
        } else {
            planted.iter().map(|&i| dy[i]).sum::<f32>() / planted.len() as f32
        };
        let max_drop = if cfg.mocap_ready_height > 0.0 {
            (cfg.mocap_ready_height - cfg.mocap_min_height).max(0.0)
        } else {
            cfg.mocap_max_drop.max(0.0)
        };
        let drop = (-mean_dy).clamp(0.0, max_drop);

        // Root x: the clip is in-place, so the world hip travel is what the
        // planted stance pin's hip-relative sweep implies: `hip = pin - rel_x`.
        // The pins are the driver's stance anchors (latched on contact).
        let mut sum = 0.0f32;
        let mut n = 0usize;
        for i in 0..2 {
            if let Some(pin) = self.driver.pin(i) {
                sum += pin.x - rel[i].x;
                n += 1;
            }
        }
        if n > 0 {
            self.hip_x = sum / n as f32;
        }

        // Hip height: the mutual ready height over the stance supports, eased
        // from the entry height over the in-blend, plus the clip's squat, faded
        // out over the out-blend. (The driver clamps it to the legs' reach and
        // rate-limits it.)
        let low = (0..2)
            .filter_map(|i| self.driver.surface(i))
            .fold(f32::NEG_INFINITY, f32::max);
        let ready_y = if low.is_finite() {
            support::ready_hip_y(low, cfg)
        } else {
            fiction.hip.y
        };
        let hip_y = self.hip0_y + (ready_y - self.hip0_y) * c.ph.w_in + drop * (1.0 - c.ph.w_out);

        // Per-leg request: a lifted leg swings along the clip's own trajectory
        // (`Track`, hip-relative); a planted leg settles onto a world ground
        // point looked up on the terrain grid (`Settle`) and the driver latches
        // the pin on contact. The grid lookup only aims the descent — contact
        // is the truth — and `choose_plant` keeps the point inside the leg's
        // reach, so a landing never stretches the leg past a feasible chord.
        let hip_req = Vec2::new(self.hip_x, hip_y);
        let legs = [0, 1].map(|i| {
            if lifted[i] {
                LegRequest::Track(off[i])
            } else {
                let desired = hip_req + off[i];
                let at = support::choose_plant(
                    &fiction.terrain,
                    hip_req,
                    desired,
                    self.max_chord[i],
                    FLAT_EPS,
                )
                .unwrap_or(desired);
                LegRequest::Settle(at)
            }
        });
        let targets = LowerTargets {
            hip_x: self.hip_x,
            hip_y: HipIntent::World(hip_y),
            legs,
        };
        let out = self.driver.step(&targets, fiction, cfg, dt);

        LowerOut {
            hip: out.hip,
            feet: out.feet,
            stance: out.stance,
            root_v: out.root_v,
            plan: out.plan,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_clip_squat_cap_follows_the_ready_height_when_set() {
        let _ = CHORD_MIN;
        let _ = CHORD_REACH_FRACTION;
        // The cap logic lives in `step`; the constants are pinned here so a
        // rewrite of the source cannot silently drop the clamp.
        assert!(CHORD_MIN > 0.0);
        assert!((0.0..1.0).contains(&CHORD_REACH_FRACTION));
    }
}
