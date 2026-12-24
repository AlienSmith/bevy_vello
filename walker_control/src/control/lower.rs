//! The shared lower-body driver: a leg is **stance** or **swing**.
//!
//! Every controller that owns the legs (standing, a mocap clip, the gait, the
//! recovery to the mutual pose) is a *source*: it only says, per tick, what the
//! hip is asked to hold and, per leg, a [`LegRequest`] — settle into stance at a
//! world ground point, swing along the source's own trajectory, or swing on the
//! driver's arc to a world plant. The driver owns everything physical:
//!
//! - **stance** is a world pin: latched on contact at the measured position, its
//!   support surface read from the terrain grid; a stance foot never moves, and a
//!   source cannot move it — to move it the source must request a swing first;
//! - **swing** is a trajectory to a world plant: the plant is latched when the
//!   swing starts, the foot lifts over the highest terrain between the start and
//!   the plant, is reach-clamped to the hip, and only turns into stance on
//!   contact (`touching` / `feet_guarded`);
//! - the **hip** is derived from the stance pins only: x from the source's
//!   [`LowerTargets::hip_x`], y from the lower stance support
//!   ([`HipIntent::Mutual`] = `low_surface - depth`, plus the source's drop),
//!   clamped to the stance legs' reach and rate-limited, driven through the
//!   [`LowerOut::root_v`] the `TorsoVel` impulse carries.
//!
//! # One stance invariant
//! While grounded, at least one leg is stance: a `Swing` request is vetoed when
//! the other leg is not in stance and the body is not in a real flight (neither
//! foot in contact). Both legs can be in the air only when neither touches.
//!
//! # Grid is a hint, contact is truth
//! The terrain grid only shapes the swing (arc clearance) and holds the latched
//! support of a stance pin; a foot becomes stance at its measured position on
//! contact, never at a grid cell. No planned, unlanded foot feeds the hip: the
//! tick order is stance pins -> hip -> swing targets, with no back-edge.

use glam::Vec2;

use walker_math::LowerBodyConfig;

use crate::observe::Fiction;

use super::config::ControlConfig;
use super::math::smoothstep01;
use super::support;

/// Keep the commanded chord inside the leg's reach.
const REACH_FRACTION: f32 = 0.97;
/// Hip tracking: the same root drive the mocap lower body uses (an external
/// torso velocity on the hip+waist pair).
const ROOT_KP: f32 = 6.0;
const ROOT_V_MAX: f32 = 90.0;
const ROOT_Y_KP: f32 = 8.0;
const ROOT_Y_V_MAX: f32 = 200.0;
/// Ceiling on the commanded hip change, px/s: a landing or a support change must
/// not step the strut rest length.
const HIP_SLEW_V_MAX: f32 = 320.0;
const ROOT_SLEW_V_MAX: f32 = 320.0;
/// Horizontal band around the latched plant in which a contact may become a
/// stance: a mid-swing floor graze short of the plant must not latch there, or
/// the next step starts from the wrong place.
const LAND_TOL_X: f32 = 6.0;

/// What the source asks the hip to hold this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum HipIntent {
    /// The mutual depth over the stance pins: `low_surface - depth(cfg)`.
    Mutual,
    /// An explicit world y (still reach-clamped and rate-limited).
    World(f32),
}

/// What the source asks of one leg this tick.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) enum LegRequest {
    /// Be stance: hold the pin if already latched; else drive the foot to the
    /// **world ground point** `at` (a support, not reach-clamped — the hip's
    /// feasibility clamp keeps the chord legal) and latch the pin on contact at
    /// the measured position.
    Settle(Vec2),
    /// Swing at `hip + offset` (the source's own trajectory, e.g. clip keys):
    /// reach-clamped, no arc, no latched plant — the source shapes the motion.
    Track(Vec2),
    /// Swing to a latched world plant on the driver's own arc (the recovery):
    /// landed on contact within [`LAND_TOL_X`] of the plant.
    Plant(Vec2),
}

/// One tick's request from a source.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct LowerTargets {
    /// World x the hip should hold / move to.
    pub hip_x: f32,
    /// Hip-height intent (see [`HipIntent`]).
    pub hip_y: HipIntent,
    /// Per-leg request `[left, right]`.
    pub legs: [LegRequest; 2],
}

/// What the driver emits to the pose seam.
#[derive(Debug, Clone, Copy)]
pub(super) struct LowerOut {
    /// Hip target: the rest height / drop over the stance pins.
    pub hip: Vec2,
    /// World foot targets: a stance pin, or the swing arc point.
    pub feet: [Vec2; 2],
    /// Whether each leg is in stance this tick.
    pub stance: [bool; 2],
    /// Whether a swinging leg has reached its latched plant (it still needs
    /// contact to become stance).
    pub swing_done: [bool; 2],
    /// Root velocity target for the `TorsoVel` impulse.
    pub root_v: Vec2,
    /// The latched plant / held pin per leg (telemetry `plan`).
    pub plan: [Vec2; 2],
}

/// The stance/swing state of the legs.
#[derive(Debug, Clone)]
pub(super) struct LowerDriver {
    reach: f32,
    /// Swing duration, seconds (from the rig config).
    swing_ts: f32,
    /// Swing arc height above the terrain, px (from the rig config).
    step_height: f32,
    seeded: bool,
    /// Whether the leg is in stance this tick.
    stance: [bool; 2],
    /// World anchor of a stance leg, latched on contact.
    pin: [Vec2; 2],
    /// Support surface y latched with the pin (the terrain grid, or the pin's
    /// own y when the column was unmeasured).
    surface: [f32; 2],
    /// Longest chord the leg may be asked for: the reach fraction, or the chord
    /// it had at the latch (never snap a pin).
    max_chord: [f32; 2],
    /// Where the current swing started (the pin at lift-off).
    swing_from: [Vec2; 2],
    /// The latched plant of the current swing (`None` = not swinging).
    swing_plant: [Option<Vec2>; 2],
    /// Seconds into the current swing.
    swing_t: [f32; 2],
    /// The latest world ground point asked of a leg (`Settle`): the foot target
    /// while the leg settles into stance.
    settle: [Vec2; 2],
    /// The latest hip-relative offset asked of a leg (`Track`): the foot target
    /// while a source-driven swing is in the air.
    track: [Option<Vec2>; 2],
    prev_hip: Vec2,
}

impl LowerDriver {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        let reach = (lower.thigh_len + lower.calf_len).max(1.0);
        Self {
            reach,
            swing_ts: lower.swing_duration_ts.max(0.05),
            step_height: lower.step_height.max(0.0),
            seeded: false,
            stance: [false; 2],
            pin: [Vec2::ZERO; 2],
            surface: [0.0; 2],
            max_chord: [reach * REACH_FRACTION; 2],
            swing_from: [Vec2::ZERO; 2],
            swing_plant: [None; 2],
            swing_t: [0.0; 2],
            settle: [Vec2::ZERO; 2],
            track: [None; 2],
            prev_hip: Vec2::ZERO,
        }
    }

    /// Is leg `i` in stance?
    pub fn stance(&self, i: usize) -> bool {
        self.stance[i]
    }

    /// The longest chord a swing plant may ask for, px (the reach fraction).
    pub fn max_reach(&self) -> f32 {
        self.reach * REACH_FRACTION
    }

    /// The world pin of a stance leg (the anchor a source may read, e.g. to
    /// reconstruct the root x).
    pub fn pin(&self, i: usize) -> Option<Vec2> {
        self.stance[i].then_some(self.pin[i])
    }

    /// The latched support surface of a stance leg.
    pub fn surface(&self, i: usize) -> Option<f32> {
        self.stance[i].then_some(self.surface[i])
    }

    /// One fixed tick: apply the request, resolve the stance pins, the hip and
    /// the feet.
    pub fn step(
        &mut self,
        targets: &LowerTargets,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
    ) -> LowerOut {
        if !self.seeded {
            self.seeded = true;
            self.prev_hip = fiction.hip;
            for i in 0..2 {
                self.pin[i] = fiction.feet[i].pos;
                self.surface[i] = fiction.feet[i].pos.y;
                self.swing_from[i] = fiction.feet[i].pos;
            }
        }
        let contact = [0, 1].map(|i| fiction.feet[i].touching || fiction.feet_guarded[i]);

        // ---- stance set first: pins are latched on contact and never move ----
        for i in 0..2 {
            let other = 1 - i;
            // Only swing with support: the other leg in stance, or a real flight
            // (neither foot touching).
            let can_swing = self.stance[other] || (!contact[0] && !contact[1]);
            match targets.legs[i] {
                LegRequest::Settle(at) => {
                    self.settle[i] = at;
                    self.track[i] = None;
                    if self.stance[i] {
                        // Held: a stance pin does not move (a new request is ignored).
                    } else if contact[i] && self.at_plant(i, fiction) {
                        // Contact at the plant is the truth: latch the measured position.
                        self.stance[i] = true;
                        self.pin[i] = fiction.feet[i].pos;
                        self.surface[i] = fiction
                            .terrain
                            .surface_near(self.pin[i].x)
                            .unwrap_or(self.pin[i].y);
                        // Keep the reach fraction, or the chord the leg already
                        // had at the latch (never snap a stretched stance) — but
                        // never past the physical leg length.
                        let chord = (self.pin[i] - fiction.hip).length().min(self.reach);
                        self.max_chord[i] = (self.reach * REACH_FRACTION).max(chord);
                        self.swing_plant[i] = None;
                        self.swing_t[i] = 0.0;
                    }
                }
                LegRequest::Track(off) => {
                    self.track[i] = Some(off);
                    if self.stance[i] && can_swing {
                        self.stance[i] = false;
                        self.swing_from[i] = self.pin[i];
                        self.swing_plant[i] = None;
                        self.swing_t[i] = 0.0;
                    }
                    // Else vetoed: the leg stays the support (one-stance invariant).
                }
                LegRequest::Plant(plant) => {
                    self.track[i] = None;
                    if self.stance[i] {
                        if can_swing {
                            self.stance[i] = false;
                            self.swing_from[i] = self.pin[i];
                            self.swing_plant[i] = Some(plant);
                            self.swing_t[i] = 0.0;
                        }
                        // Vetoed: the leg stays the support (one-stance invariant).
                    } else if self.swing_plant[i].is_none() {
                        // A leg already in the air: latch its plant from here.
                        self.swing_from[i] = fiction.feet[i].pos;
                        self.swing_plant[i] = Some(plant);
                        self.swing_t[i] = 0.0;
                    }
                }
            }
        }

        // ---- hip target from the stance pins only (no grid for the hip) ----
        let planted: Vec<usize> = (0..2).filter(|&i| self.stance[i]).collect();
        let low = planted
            .iter()
            .map(|&i| self.surface[i])
            .fold(f32::NEG_INFINITY, f32::max);
        let mut hip_t = Vec2::new(targets.hip_x, self.prev_hip.y);
        if !planted.is_empty() {
            hip_t.y = match targets.hip_y {
                HipIntent::Mutual => support::ready_hip_y(low, cfg),
                HipIntent::World(y) => y,
            };
            // The hip cannot be higher than the stance legs' reach allows.
            let mut feasible_y = f32::NEG_INFINITY;
            for &i in &planted {
                let max = self.max_chord[i];
                let dx = (self.pin[i].x - hip_t.x).abs();
                let vert = if dx < max {
                    (max * max - dx * dx).sqrt()
                } else {
                    0.0
                };
                feasible_y = feasible_y.max(self.pin[i].y - vert);
            }
            if feasible_y.is_finite() {
                hip_t.y = hip_t.y.max(feasible_y);
            }
        }
        // Rate-limit the commanded hip.
        if dt > 1e-6 {
            let max_y = HIP_SLEW_V_MAX * dt;
            hip_t.y = self.prev_hip.y + (hip_t.y - self.prev_hip.y).clamp(-max_y, max_y);
            let max_x = ROOT_SLEW_V_MAX * dt;
            hip_t.x = self.prev_hip.x + (hip_t.x - self.prev_hip.x).clamp(-max_x, max_x);
        }

        // ---- root drive: the torso velocity this request asks for ----
        let mut root_v = Vec2::ZERO;
        if dt > 1e-6 {
            let ff_x = (hip_t.x - self.prev_hip.x) / dt;
            let vx = (ff_x + ROOT_KP * (hip_t.x - fiction.hip.x)).clamp(-ROOT_V_MAX, ROOT_V_MAX);
            let vy = if planted.is_empty() {
                0.0
            } else {
                let ff_y = (hip_t.y - self.prev_hip.y) / dt;
                (ff_y + ROOT_Y_KP * (hip_t.y - fiction.hip.y)).clamp(-ROOT_Y_V_MAX, ROOT_Y_V_MAX)
            };
            root_v = Vec2::new(vx, vy);
        }

        // ---- feet: stance pins and swing arcs ----
        let mut feet = [Vec2::ZERO; 2];
        let mut plan = [f32::NAN; 2].map(|_| Vec2::NAN);
        let mut swing_done = [false; 2];
        for i in 0..2 {
            if self.stance[i] {
                feet[i] = self.pin[i];
                plan[i] = self.pin[i];
            } else if let Some(plant) = self.swing_plant[i] {
                self.swing_t[i] += dt.max(0.0);
                let u = (self.swing_t[i] / self.swing_ts).clamp(0.0, 1.0);
                swing_done[i] = u >= 1.0;
                let p = self.swing_point(
                    self.swing_from[i],
                    plant,
                    u,
                    fiction.feet[i].pos.x,
                    fiction,
                    cfg,
                );
                feet[i] = self.clamp_reach(hip_t, p);
                plan[i] = plant;
            } else if let Some(off) = self.track[i] {
                // A source-driven swing (`Track`): the target is the hip plus
                // the source's latest hip-relative offset, reach-clamped.
                let p = self.clamp_reach(hip_t, hip_t + off);
                feet[i] = p;
                plan[i] = p;
            } else {
                // A foot settling into stance at the source's world ground
                // point: a support target, not reach-clamped (the hip's
                // feasibility clamp keeps the chord legal, and contact latches
                // the pin where the foot actually is).
                feet[i] = self.settle[i];
                plan[i] = self.settle[i];
            }
        }
        self.prev_hip = hip_t;

        LowerOut {
            hip: hip_t,
            feet,
            stance: self.stance,
            swing_done,
            root_v,
            plan,
        }
    }

    /// Whether the measured foot is at its latched plant (within the landing
    /// band). With no plant latched the foot is free to latch anywhere.
    fn at_plant(&self, i: usize, fiction: &Fiction) -> bool {
        match self.swing_plant[i] {
            Some(plant) => (fiction.feet[i].pos.x - plant.x).abs() <= LAND_TOL_X,
            None => true,
        }
    }

    /// Where the swinging foot is commanded at progress `u` (0..1): the straight
    /// line from `from` to `to` (a smoothstep in x and y), lifted by a sine bell
    /// that clears the highest ground between the two columns plus the step
    /// height, and held just above the ground until the measured foot has
    /// actually arrived at the plant.
    ///
    /// The arrival hold matters: with the bell at zero at `u = 1` a foot that is
    /// still short of the plant would be pressed onto the floor and floor
    /// friction would stop it a few px short of the plant (measured: 7 px short,
    /// never latching).
    fn swing_point(
        &self,
        from: Vec2,
        to: Vec2,
        u: f32,
        measured_x: f32,
        fiction: &Fiction,
        cfg: &ControlConfig,
    ) -> Vec2 {
        let e = smoothstep01(u);
        let x = from.x + (to.x - from.x) * e;
        let base_y = from.y + (to.y - from.y) * e;
        let need = fiction
            .terrain
            .max_ground_between(from.x, to.x)
            .map(|top| (from.y.min(to.y) - top).max(0.0))
            .unwrap_or(0.0);
        let step = self.step_height.max(cfg.swing_clearance).max(0.0);
        let amp = need + step;
        let bell = (std::f32::consts::PI * u).sin().max(0.0);
        let band = LAND_TOL_X * 2.0;
        let arrival = (1.0 - (measured_x - to.x).abs() / band).clamp(0.0, 1.0);
        let hold = 0.5 * step * (1.0 - arrival);
        Vec2::new(x, base_y - amp * bell - hold)
    }

    /// Clamp a single foot target onto the leg's reach circle around the hip.
    fn clamp_reach(&self, hip: Vec2, p: Vec2) -> Vec2 {
        let off = p - hip;
        let d = off.length();
        let max = self.reach * REACH_FRACTION;
        if d > max && d > 1e-6 {
            hip + off * (max / d)
        } else {
            p
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::fiction;
    use crate::terrain_grid::{TerrainGrid, GRID_TRACES};

    fn driver() -> LowerDriver {
        LowerDriver::new(&LowerBodyConfig::default())
    }

    fn flat() -> Fiction {
        fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -52.0), Vec2::new(39.5, -52.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        )
    }

    fn both_stance() -> LowerTargets {
        LowerTargets {
            hip_x: 0.0,
            hip_y: HipIntent::Mutual,
            legs: [LegRequest::Settle(Vec2::ZERO); 2],
        }
    }

    fn terrain_with(hip_x: f32, f: impl Fn(f32) -> f32) -> TerrainGrid {
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(f(x)));
        }
        g
    }

    #[test]
    fn stance_latches_on_contact_and_never_moves_while_stance() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let mut f = flat();
        let out = d.step(&both_stance(), &f, &cfg, dt);
        assert_eq!(out.stance, [true, true], "contact latches both legs");
        assert_eq!(out.feet, [Vec2::new(-33.0, -52.0), Vec2::new(39.5, -52.0)]);

        // The measured feet and hip move; a stance foot must stay on its pin.
        f.hip = Vec2::new(4.0, -136.0);
        f.feet[0].pos = Vec2::new(-28.0, -50.0);
        f.feet[1].pos = Vec2::new(44.0, -50.0);
        let out = d.step(&both_stance(), &f, &cfg, dt);
        assert_eq!(
            out.feet,
            [Vec2::new(-33.0, -52.0), Vec2::new(39.5, -52.0)],
            "a stance foot is a world pin"
        );
        assert_eq!(d.pin(0), Some(Vec2::new(-33.0, -52.0)));
    }

    #[test]
    fn a_swing_is_vetoed_when_it_would_leave_no_support() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let f = flat();
        d.step(&both_stance(), &f, &cfg, dt);

        // One leg may lift while the other supports.
        let mut t = both_stance();
        t.legs[0] = LegRequest::Plant(Vec2::new(-60.0, -52.0));
        let out = d.step(&t, &f, &cfg, dt);
        assert_eq!(out.stance, [false, true], "leg 0 swings on leg 1");

        // Now the support leg asks to lift too, while the body is grounded: vetoed.
        let mut t2 = t;
        t2.legs[1] = LegRequest::Plant(Vec2::new(70.0, -52.0));
        let out = d.step(&t2, &f, &cfg, dt);
        assert_eq!(
            out.stance,
            [false, true],
            "the only supporting leg cannot be lifted while grounded"
        );
        assert!(d.stance(1));
    }

    #[test]
    fn a_landing_becomes_stance_only_on_contact() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let mut f = flat();
        d.step(&both_stance(), &f, &cfg, dt);
        let plant = Vec2::new(-60.0, -52.0);
        let mut t = both_stance();
        t.legs[0] = LegRequest::Plant(plant);
        d.step(&t, &f, &cfg, dt);

        // Let the swing play out in the air (foot 0 not touching).
        f.feet[0].touching = false;
        let mut out = d.step(&t, &f, &cfg, dt);
        for _ in 0..60 {
            out = d.step(&t, &f, &cfg, dt);
        }
        assert!(out.swing_done[0], "the swing reached its plant");
        assert!(!out.stance[0], "the swing stays a swing without contact");

        // Ask for it to be stance, still no contact: it waits.
        let mut land = t;
        land.legs[0] = LegRequest::Settle(Vec2::ZERO);
        out = d.step(&land, &f, &cfg, dt);
        assert!(!out.stance[0], "no stance before contact");

        // Contact at the measured position (a few px off the plant is fine).
        f.feet[0].pos = Vec2::new(-58.0, -52.0);
        f.feet[0].touching = true;
        out = d.step(&land, &f, &cfg, dt);
        assert!(out.stance[0], "contact confirms the stance");
        assert_eq!(
            d.pin(0),
            Some(Vec2::new(-58.0, -52.0)),
            "the pin is measured"
        );
    }

    #[test]
    fn a_mid_swing_contact_short_of_the_plant_does_not_latch() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let mut f = flat();
        d.step(&both_stance(), &f, &cfg, dt);
        let plant = Vec2::new(-80.0, -52.0);
        let mut swing = both_stance();
        swing.legs[0] = LegRequest::Plant(plant);
        d.step(&swing, &f, &cfg, dt);

        // The foot grazes the floor mid-swing, well short of the plant.
        f.feet[0].pos = Vec2::new(-55.0, -52.0);
        f.feet[0].touching = true;
        let mut land = swing;
        land.legs[0] = LegRequest::Settle(Vec2::ZERO);
        let out = d.step(&land, &f, &cfg, dt);
        assert!(
            !out.stance[0],
            "a graze short of the plant must not become a stance"
        );

        // At the plant, the same request latches.
        f.feet[0].pos = Vec2::new(-78.0, -52.0);
        let out = d.step(&land, &f, &cfg, dt);
        assert!(out.stance[0], "contact at the plant latches");
        assert_eq!(d.pin(0), Some(Vec2::new(-78.0, -52.0)));
    }

    #[test]
    fn a_track_swing_follows_the_source_offset_and_settles_on_contact() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let mut f = flat();
        d.step(&both_stance(), &f, &cfg, dt);

        // A source-driven swing: the foot target is the hip plus the offset.
        let off = Vec2::new(30.0, -30.0);
        let mut t = both_stance();
        t.legs[0] = LegRequest::Track(off);
        f.feet[0].touching = false;
        let out = d.step(&t, &f, &cfg, dt);
        assert!(!out.stance[0], "the tracked leg lifts off stance");
        assert_eq!(out.stance[1], true, "the other leg stays the support");
        let want = out.hip + off;
        assert!(
            (out.feet[0] - want).length() < 1e-3,
            "the foot follows the source offset: {:?} vs {want:?}",
            out.feet[0]
        );

        // A second track offset moves the target (no latched plant).
        t.legs[0] = LegRequest::Track(Vec2::new(40.0, -60.0));
        let out = d.step(&t, &f, &cfg, dt);
        assert!((out.feet[0] - (out.hip + Vec2::new(40.0, -60.0))).length() < 1e-3);

        // Settle at a world ground point: still not in contact -> stays swing
        // and drives to the world target (not reach-clamped).
        let at = out.hip + Vec2::new(40.0, 60.0);
        t.legs[0] = LegRequest::Settle(at);
        let out = d.step(&t, &f, &cfg, dt);
        assert!(!out.stance[0], "no contact, no stance");
        assert!(
            (out.feet[0] - at).length() < 1e-3,
            "the foot settles at the world point: {:?} vs {at:?}",
            out.feet[0]
        );

        // Contact at the settled position latches the pin there.
        f.feet[0].pos = out.feet[0];
        f.feet[0].touching = true;
        let out = d.step(&t, &f, &cfg, dt);
        assert!(out.stance[0], "contact latches the settle into stance");
        assert_eq!(d.pin(0), Some(f.feet[0].pos));
    }

    #[test]
    fn the_hip_follows_the_lower_support_and_the_reach_clamp() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        // Left foot on a tread 40 px above the right one.
        let mut f = flat();
        f.feet[0].pos = Vec2::new(-33.0, -92.0);
        f.feet[1].pos = Vec2::new(39.5, -52.0);
        f.terrain = terrain_with(0.0, |x| if x < 0.0 { -92.0 } else { -52.0 });
        let mut out = d.step(&both_stance(), &f, &cfg, dt);
        for _ in 0..40 {
            out = d.step(&both_stance(), &f, &cfg, dt);
        }
        let depth = support::depth(&cfg);
        assert!(
            (out.hip.y - (-52.0 - depth)).abs() < 0.5,
            "hip sits the depth above the LOWER support: {:?}",
            out.hip
        );
        // The upper foot is on its own tread, so its chord is shorter.
        let up = (out.feet[0] - out.hip).length();
        let low = (out.feet[1] - out.hip).length();
        assert!(up < low, "the upper leg is the folded one: {up} vs {low}");
    }

    #[test]
    fn the_hip_is_clamped_into_the_stance_legs_reach() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        // The left pin is far to the side: the hip must come down to stay in reach.
        let mut f = flat();
        f.feet[0].pos = Vec2::new(-100.0, -52.0);
        f.feet[1].pos = Vec2::new(39.5, -52.0);
        f.terrain = terrain_with(0.0, |_| -52.0);
        let mut out = d.step(&both_stance(), &f, &cfg, dt);
        for _ in 0..60 {
            out = d.step(&both_stance(), &f, &cfg, dt);
        }
        let reach = 110.0;
        for i in 0..2 {
            let chord = (out.feet[i] - out.hip).length();
            assert!(
                chord <= reach + 0.5,
                "leg {i} chord {chord} exceeds the reach {reach}"
            );
        }
        assert!(
            out.hip.y > -52.0 - support::depth(&cfg) + 1.0,
            "the hip came down from the mutual depth to stay in reach: {:?}",
            out.hip
        );
    }

    #[test]
    fn the_swing_plant_is_latched_and_the_arc_clears_the_step() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let mut f = flat();
        // A 40 px high block between the left foot (-33) and its plant (-80).
        f.terrain = terrain_with(0.0, |x| {
            if (-70.0..=-50.0).contains(&x) {
                -92.0
            } else {
                -52.0
            }
        });
        d.step(&both_stance(), &f, &cfg, dt);
        let plant = Vec2::new(-80.0, -52.0);
        let mut t = both_stance();
        t.legs[0] = LegRequest::Plant(plant);
        let out0 = d.step(&t, &f, &cfg, dt);
        // A different plant requested mid-swing must not move the latched one.
        let mut t2 = t;
        t2.legs[0] = LegRequest::Plant(Vec2::new(0.0, -52.0));
        let out1 = d.step(&t2, &f, &cfg, dt);
        assert_eq!(out0.plan[0], plant);
        assert_eq!(out1.plan[0], plant, "the plant is latched at swing start");

        // Halfway: the foot must be higher than the block top (-92).
        let mut mid = out1;
        for _ in 0..12 {
            mid = d.step(&t2, &f, &cfg, dt);
        }
        assert!(
            mid.feet[0].y < -92.0,
            "the swing must clear the 40 px block: {:?}",
            mid.feet[0]
        );
    }

    #[test]
    fn the_hold_hip_x_drives_the_root_velocity_toward_the_anchor() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let f = flat();
        let t = LowerTargets {
            hip_x: 30.0,
            hip_y: HipIntent::Mutual,
            legs: [LegRequest::Settle(Vec2::ZERO); 2],
        };
        let out0 = d.step(&t, &f, &cfg, dt);
        assert!(out0.root_v.x > 0.0, "the root drive points at the anchor");
        let mut out = out0;
        for _ in 0..90 {
            out = d.step(&t, &f, &cfg, dt);
        }
        assert!(
            (out.hip.x - 30.0).abs() < 1.0,
            "the hip reaches the anchor: {:?}",
            out.hip
        );
    }

    #[test]
    fn a_world_hip_target_lowers_the_hip_by_the_squat() {
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let mut d = driver();
        let f = flat();
        let base = support::ready_hip_y(-52.0, &cfg);
        let t = |y: f32| LowerTargets {
            hip_x: 0.0,
            hip_y: HipIntent::World(y),
            legs: [LegRequest::Settle(Vec2::ZERO); 2],
        };
        let mut up = d.step(&t(base), &f, &cfg, dt);
        for _ in 0..20 {
            up = d.step(&t(up.hip.y), &f, &cfg, dt);
        }
        let sag = up.hip.y + 15.0;
        let mut down = d.step(&t(sag), &f, &cfg, dt);
        for _ in 0..20 {
            down = d.step(&t(sag), &f, &cfg, dt);
        }
        assert!(
            (down.hip.y - (up.hip.y + 15.0)).abs() < 0.5,
            "a 15 px lower world target lowers the hip 15 px: {} vs {}",
            down.hip.y,
            up.hip.y + 15.0
        );
    }
}
