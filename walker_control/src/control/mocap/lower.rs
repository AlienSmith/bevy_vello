//! The **lower body** of the mocap controller: the hip, the feet and the root drive.
//!
//! - **Legs**: each foot is hip-relative (`hip + offset`), like the standing and jump
//!   controllers. The offset is the foot's offset **at entry** plus the clip's *change*
//!   since its first frame, so entry never snaps. The chord (hip height) follows the
//!   clip fully; the fore-aft part follows it by `ControlConfig::mocap_x_follow`
//!   (default `0`: planted feet stay planted).
//! - **Squat**: the HIP goes down over feet that stay put.
//! - **Root**: the clip is in-place, so the planted stance foot's hip-relative sweep
//!   reconstructs the world hip x (`pin_x - clip_offset_x`), and the hip's world y is
//!   the clip's height over the planted anchors. Both are driven through the external
//!   torso velocity on the upright pair (hip + waist), so the body actually follows the
//!   clip's root motion and does not sag in single support.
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
/// Root tracking: the hip x target (reconstructed from the planted stance
/// anchor + the clip's hip-relative foot sweep) is tracked by an external torso
/// velocity with this gain (1/s), capped at [`ROOT_V_MAX`] px/s.
const ROOT_KP: f32 = 6.0;
const ROOT_V_MAX: f32 = 90.0;
/// Vertical hip hold: the hip y target (the clip's world height over the planted
/// anchors) is tracked by the same external torso velocity. Without it the body
/// sags in single support under gravity/strut compliance and the second foot's
/// landing releases the stored compression as a launch. Off while both clip feet
/// are swinging (no stance anchor).
const ROOT_Y_KP: f32 = 8.0;
const ROOT_Y_V_MAX: f32 = 200.0;
/// Ceiling on the commanded hip height change, px/s. A landing or a terrain
/// anchor change can move the reach-feasible height in one tick; without this
/// the strut rest length would step by the whole difference and launch the body.
const HIP_SLEW_V_MAX: f32 = 320.0;
/// Ceiling on the commanded root-x change from anchor switches / terrain cells,
/// px/s. The clip's own root speed is much smaller (~20-30 px/s here).
const ROOT_SLEW_V_MAX: f32 = 320.0;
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
    /// The reconstructed root velocity command (also the pose's `hip_vel`).
    pub root_v: Vec2,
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

        // Root x: the clip is in-place, so the world hip travel is implicit in
        // the planted stance foot's hip-relative sweep. With a foot anchored at
        // `pin_x`, the hip must be at `pin_x - clip_foot_offset_x`. Average the
        // planted feet (one in single support, blended in double support).
        let root_x = if cfg.mocap_pin {
            let mut sum = 0.0f32;
            let mut n = 0usize;
            for &i in &planted {
                let foot_x =
                    self.pin_x[i] + (s.feet[i][0] - self.plant_base[i]) * cfg.mocap_x_follow * fwd;
                let rel_x = self.entry_off[i].x + clip_dx[i];
                sum += foot_x - rel_x;
                n += 1;
            }
            if n > 0 {
                Some(sum / n as f32)
            } else {
                Some(self.prev_hip.x)
            }
        } else {
            None
        };

        // With `mocap_pin` off the hip target is the live hip and planted feet are
        // hip-relative (the older behaviour, kept for A/B QA).
        let mut hip_t = if cfg.mocap_pin {
            Vec2::new(
                root_x.unwrap_or(fiction.hip.x),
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

        // Rate-limit the hip target so a landing/terrain constraint cannot step
        // the strut rest length, and an anchor switch cannot step the root.
        if cfg.mocap_pin && dt > 0.0 && self.prev_hip.is_finite() && hip_t.is_finite() {
            let max_y = HIP_SLEW_V_MAX * dt;
            hip_t.y = self.prev_hip.y + (hip_t.y - self.prev_hip.y).clamp(-max_y, max_y);
            let max_x = ROOT_SLEW_V_MAX * dt;
            hip_t.x = self.prev_hip.x + (hip_t.x - self.prev_hip.x).clamp(-max_x, max_x);
        }

        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            // The strut compliance is a contact property, not a clip property:
            // stay idle until the foot actually has measured contact. This keeps
            // the landing leg soft through the clip's early lift threshold and
            // through any airborne frame.
            let contact = fiction.feet[i].touching || fiction.feet_guarded[i];
            stance[i] = !lifted[i] && contact;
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
        // Root drive: feed-forward the slew-limited target velocity and add a P
        // correction on the measured hip x. With `mocap_pin` off keep the old
        // entry-x hold. Vertical holds the clip's world hip height over the
        // planted anchors while a stance foot exists, so gravity/strut compliance
        // cannot sag the body in single support and then launch it on landing.
        let root_v = if cfg.mocap_pin {
            let ff = if dt > 1e-6 {
                (hip_t.x - self.prev_hip.x) / dt
            } else {
                0.0
            };
            let vx = ff + ROOT_KP * (hip_t.x - fiction.hip.x);
            let vy = if planted.is_empty() {
                0.0
            } else {
                let ff_y = if dt > 1e-6 {
                    (hip_t.y - self.prev_hip.y) / dt
                } else {
                    0.0
                };
                (ff_y + ROOT_Y_KP * (hip_t.y - fiction.hip.y)).clamp(-ROOT_Y_V_MAX, ROOT_Y_V_MAX)
            };
            Vec2::new(vx.clamp(-ROOT_V_MAX, ROOT_V_MAX), vy)
        } else {
            Vec2::new(
                (ROOT_KP * (self.hold_x - fiction.hip.x)).clamp(-ROOT_V_MAX, ROOT_V_MAX),
                0.0,
            )
        };
        self.prev_hip = hip_t;
        LowerOut {
            hip: hip_t,
            feet,
            stance,
            root_v,
        }
    }
}
