//! The **lower body** of the mocap controller: the hip, the feet and the hip hold.
//!
//! - **Legs**: each foot is hip-relative (`hip + offset`), like the standing and jump
//!   controllers. The offset is the foot's offset **at entry** plus the clip's *change*
//!   since its first frame, so entry never snaps. The chord (hip height) follows the
//!   clip fully; the fore-aft part follows it by `ControlConfig::mocap_x_follow`
//!   (default `0`: planted feet stay planted).
//! - **Squat**: the HIP goes down over feet that stay put.
//! - **Hold**: a horizontal servo that keeps the hip over where it was on entry.
//!
//! It reads the playhead's blend weights and the clip's feet; it never looks at the
//! hands or the lean.

use glam::Vec2;

use super::terrain;
use super::timeline::ramp;
use super::Ctx;

/// Keep the commanded chord inside the leg's reach: the knee folds against two
/// rigid bones, so asking for the full length collapses the stance.
const CHORD_REACH_FRACTION: f32 = 0.97;
/// Shortest chord the legs are asked for, px.
const CHORD_MIN: f32 = 20.0;
/// Horizontal hold: the hip is servoed back toward where it was on entry with
/// this gain (1/s), capped at [`HOLD_V_MAX`] px/s. The planted-foot squat has no
/// horizontal authority of its own, and the body walks backwards as the legs
/// fold (measured: 165 px over a 0.2-leg squat); the walking gait pays for the
/// same thing with a torso velocity servo.
const HOLD_KP: f32 = 6.0;
const HOLD_V_MAX: f32 = 90.0;
/// Ceiling on the commanded hip height change, px/s. A landing or a terrain
/// anchor change can move the reach-feasible height in one tick; without this
/// the strut rest length would step by the whole difference and launch the body.
const HIP_SLEW_V_MAX: f32 = 320.0;
/// Two bounding traces this close are a flat cell for support selection.
const TERRAIN_FLAT_EPS: f32 = 2.0;

#[derive(Debug, Clone)]
pub(super) struct LowerPart {
    /// Straight hip-to-ankle length, px.
    reach: f32,
    seeded: bool,
    /// Each foot's offset from the hip at entry.
    entry_off: [Vec2; 2],
    /// Each foot's WORLD x at entry. The planted feet are pinned here: a foot
    /// commanded hip-relative travels with the hip, and the body then walks
    /// itself backwards through the floor friction (measured on a synthetic
    /// squat: 170 px of drift and a foot lifted 40 px).
    pin_x: [f32; 2],
    /// Each foot's WORLD y at entry (the floor under it). A planted foot is pinned
    /// here too: the squat is a lower HIP over fixed feet, never a foot that
    /// chases the live hip up and down (measured: a planted foot commanded 6 px
    /// off the floor, and 11 px off it physically, as the hip rose).
    pin_y: [f32; 2],
    /// Whether each foot was a swing foot on the previous tick.
    prev_lifted: [bool; 2],
    /// Each foot's commanded world position on the previous tick: the continuity
    /// reference for re-pinning on landing and for the switch ramp.
    prev_cmd: [Vec2; 2],
    /// Where the switch ramp starts from, and seconds since the foot last switched.
    ramp_from: [Vec2; 2],
    ramp_t: [f32; 2],
    /// The clip's foot x when the foot was last planted: a planted foot's fore-aft
    /// follow is measured from here, not from the clip's first frame.
    plant_base: [f32; 2],
    /// The hip's world y at entry; the commanded hip height is this plus the drop.
    hip0_y: f32,
    /// The ready pose's hip world y: the planted feet's mean world y minus the
    /// ready height. The in-blend lowers the hip here before the clip plays.
    ready_y: f32,
    /// The hip's world x at entry, which the horizontal hold servos toward.
    hold_x: f32,
    /// Previous tick's commanded hip target: the reference for the landing
    /// terrain search and the hip-height slew limit.
    prev_hip: Vec2,
}

/// What the lower body asks for this tick.
pub(super) struct LowerOut {
    pub hip: Vec2,
    pub feet: [Vec2; 2],
    pub stance: [bool; 2],
    /// The hold servo's velocity, also the pose's `hip_vel`.
    pub hold_v: Vec2,
}

impl LowerPart {
    pub fn new(reach: f32) -> Self {
        Self {
            reach: reach.max(1.0),
            seeded: false,
            entry_off: [Vec2::ZERO; 2],
            pin_x: [0.0; 2],
            pin_y: [0.0; 2],
            prev_lifted: [false; 2],
            prev_cmd: [Vec2::ZERO; 2],
            ramp_from: [Vec2::ZERO; 2],
            ramp_t: [f32::MAX; 2],
            plant_base: [0.0; 2],
            hip0_y: 0.0,
            ready_y: 0.0,
            hold_x: 0.0,
            prev_hip: Vec2::ZERO,
        }
    }

    /// Longest a foot's hip→foot offset may be for leg `i`: the safe reach
    /// fraction, or the entry chord if that was already longer (never snap).
    fn max_chord(&self, i: usize) -> f32 {
        (self.reach * CHORD_REACH_FRACTION).max(self.entry_off[i].length())
    }

    pub fn step(&mut self, c: &Ctx) -> LowerOut {
        let (fiction, cfg, s, s0, fwd, dt) = (c.fiction, c.cfg, c.s, c.s0, c.fwd, c.dt);
        if !self.seeded {
            self.seeded = true;
            for i in 0..2 {
                self.entry_off[i] = fiction.feet[i].pos - fiction.hip;
                self.pin_x[i] = fiction.feet[i].pos.x;
                self.pin_y[i] = fiction.feet[i].pos.y;
                self.prev_cmd[i] = fiction.feet[i].pos;
            }
            self.hip0_y = fiction.hip.y;
            self.ready_y = if cfg.mocap_ready_height > 0.0 {
                (self.pin_y[0] + self.pin_y[1]) * 0.5 - cfg.mocap_ready_height
            } else {
                fiction.hip.y
            };
            self.hold_x = fiction.hip.x;
            self.plant_base = [s0.feet[0][0], s0.feet[1][0]];
            self.prev_hip = fiction.hip;
        }

        // A foot the clip raises well above its lower foot is in the air: free
        // (swing) and hip-relative, not pinned. The lower one stays planted.
        let lowest = s.feet[0][1].max(s.feet[1][1]);
        let lifted = [0, 1].map(|i| (lowest - s.feet[i][1]) > cfg.mocap_lift_thresh * self.reach);
        let clip_dx = [0, 1].map(|i| (s.feet[i][0] - s0.feet[i][0]) * fwd);
        let dy = [0, 1].map(|i| s.feet[i][1] - s0.feet[i][1]);

        // State switches. A landing chooses a terrain support cell for the new
        // stance foot, from the clip-implied landing point relative to the last
        // hip target; the chosen world anchor is then latched while the foot
        // remains stance.
        for i in 0..2 {
            if lifted[i] != self.prev_lifted[i] {
                if !lifted[i] {
                    if cfg.mocap_pin {
                        let max = self.max_chord(i);
                        let rel_y = (self.entry_off[i].y + dy[i])
                            .max(self.entry_off[i].y - cfg.mocap_max_drop);
                        let mut rel = Vec2::new(self.entry_off[i].x + clip_dx[i], rel_y);
                        rel.y = rel.y.max(CHORD_MIN);
                        if rel.length() > max {
                            rel *= max / rel.length();
                        }
                        let desired = self.prev_hip + rel;
                        if let Some(p) = terrain::choose_stance_support(
                            &fiction.terrain,
                            self.prev_hip,
                            desired,
                            max,
                            TERRAIN_FLAT_EPS,
                        ) {
                            self.pin_x[i] = p.x;
                            self.pin_y[i] = p.y;
                        } else {
                            self.pin_x[i] = self.prev_cmd[i].x;
                        }
                    } else {
                        self.pin_x[i] = self.prev_cmd[i].x;
                    }
                    self.plant_base[i] = s.feet[i][0];
                }
                self.ramp_from[i] = self.prev_cmd[i];
                self.ramp_t[i] = 0.0;
                self.prev_lifted[i] = lifted[i];
            }
        }

        // The squat is the HIP going down over feet that stay put: the commanded
        // hip height is its entry height plus the clip's mean foot-to-hip change
        // of the planted feet (never above entry — the entry leg is fully
        // extended — and never more than `mocap_max_drop` below it). The leg IK
        // and the strut then read their chord from this hip and the pinned foot.
        let planted: Vec<usize> = (0..2).filter(|&i| !lifted[i]).collect();
        let mean_dy = if planted.is_empty() {
            (dy[0] + dy[1]) * 0.5
        } else {
            planted.iter().map(|&i| dy[i]).sum::<f32>() / planted.len() as f32
        };
        // With a ready pose the squat is capped by the lowest hip height allowed
        // above the feet, not by a distance from the entry stance (the ready pose is
        // itself below the entry stance); without one, by `mocap_max_drop`.
        let max_drop = if cfg.mocap_ready_height > 0.0 {
            (cfg.mocap_ready_height - cfg.mocap_min_height).max(0.0)
        } else {
            cfg.mocap_max_drop.max(0.0)
        };
        let drop = (-mean_dy).clamp(0.0, max_drop);
        // With `mocap_pin` off the hip target is the live hip and planted feet are
        // hip-relative (the older behaviour, kept for A/B QA).
        let mut hip_t = if cfg.mocap_pin {
            Vec2::new(
                fiction.hip.x,
                self.hip0_y + (self.ready_y - self.hip0_y) * c.ph.w_in + drop * (1.0 - c.ph.w_out),
            )
        } else {
            fiction.hip
        };

        // The hip cannot be higher than the reach of its planted feet allows.
        // A hip above this bound asks the stiff struts for an impossible chord
        // (measured: 221 vs a 238 px reach-feasible height at the lunge); clamp
        // the hip down to the feasible bound instead of pulling the foot off
        // its anchor.
        if cfg.mocap_pin && !planted.is_empty() {
            let mut feasible_y = f32::NEG_INFINITY;
            for &i in &planted {
                let max = self.max_chord(i);
                let dx = self.pin_x[i] - hip_t.x;
                let vert = if dx.abs() < max {
                    (max * max - dx * dx).sqrt()
                } else {
                    0.0
                };
                feasible_y = feasible_y.max(self.pin_y[i] - vert);
            }
            if feasible_y.is_finite() {
                hip_t.y = hip_t.y.max(feasible_y);
            }
        }

        // Rate-limit the hip height so a landing/terrain constraint cannot step
        // the strut rest length in one tick.
        if cfg.mocap_pin && dt > 0.0 && self.prev_hip.y.is_finite() && hip_t.y.is_finite() {
            let max_step = HIP_SLEW_V_MAX * dt;
            hip_t.y = self.prev_hip.y + (hip_t.y - self.prev_hip.y).clamp(-max_step, max_step);
        }

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            stance[i] = !lifted[i];
            let dx = if lifted[i] {
                clip_dx[i]
            } else {
                (s.feet[i][0] - self.plant_base[i]) * cfg.mocap_x_follow * fwd
            };
            let cap = if lifted[i] {
                cfg.mocap_max_lift
            } else {
                cfg.mocap_max_drop
            };
            let rel_y = (self.entry_off[i].y + dy[i]).max(self.entry_off[i].y - cap);
            let max = self.max_chord(i);
            let target = if lifted[i] {
                // A swing foot follows the clip relative to the hip.
                let mut off = Vec2::new(self.entry_off[i].x + dx, rel_y);
                off.y = off.y.max(CHORD_MIN);
                if off.length() > max {
                    off *= max / off.length();
                }
                hip_t + off
            } else if cfg.mocap_pin {
                // A planted foot is its world anchor: no reach clamp that would
                // pull the target off the floor/terrain. The hip feasibility
                // clamp above is what keeps the chord legal.
                Vec2::new(self.pin_x[i] + dx, self.pin_y[i])
            } else {
                // Older behaviour: x pinned in the world, y hip-relative from the live hip.
                let mut off = Vec2::new(self.pin_x[i] + dx - hip_t.x, rel_y);
                off.y = off.y.max(CHORD_MIN);
                if off.length() > max {
                    off *= max / off.length();
                }
                hip_t + off
            };
            self.ramp_t[i] += dt.max(0.0);
            let w = ramp(self.ramp_t[i], cfg.mocap_foot_ramp);
            feet[i] = self.ramp_from[i].lerp(target, w);
        }
        self.prev_cmd = feet;
        self.prev_hip = hip_t;

        // Hold the hip over its entry x (zero vertical: gravity and the legs own y).
        let hold_v = Vec2::new(
            (HOLD_KP * (self.hold_x - fiction.hip.x)).clamp(-HOLD_V_MAX, HOLD_V_MAX),
            0.0,
        );
        LowerOut {
            hip: hip_t,
            feet,
            stance,
            hold_v,
        }
    }
}
