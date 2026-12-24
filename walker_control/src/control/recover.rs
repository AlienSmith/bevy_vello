//! The **recovery** controller: turn whatever stance a previous mode left behind
//! into the **mutual pose**, one support-preserving step at a time.
//!
//! A mocap clip (or a hit, a fall, a stop) can end with the feet anywhere: a
//! lunge, a wide split, one foot in the air. Easing both feet to the rest stance
//! at once slides them across the floor with nothing planted (the throw scene's
//! handoff hop). This controller instead drives the shared [`LowerDriver`]:
//!
//! - the body keeps its hip x (`hold_x` latched on entry) and the mutual depth;
//! - whichever leg is furthest from its mutual plant becomes the **swing** (one
//!   leg at a time, the other the stance **pivot**);
//! - the swing plant is the mutual layout offset looked up on the terrain grid
//!   (`support::choose_plant`: flat tread preferred, reach-gated, and only a
//!   hint — the driver lands it on contact);
//! - when the swing lands, the new pin becomes the pivot and the other leg is
//!   re-evaluated. Both legs within tolerance of the mutual layout on their own
//!   supports → done; `Standing` takes over and holds the mutual pose.
//!
//! The one-stance invariant is enforced by the driver, not here: this controller
//! only ever asks one leg to swing while the other stays stance. Bounded by
//! [`MAX_STEPS`] and [`MAX_TS`]; on timeout it hands over holding the current
//! stance rather than looping.

use glam::Vec2;

use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::lower::{HipIntent, LegRequest, LowerDriver, LowerTargets};
use super::output::{ControlOut, Impulse};
use super::step::Step;
use super::support;

/// Horizontal tolerance for a leg to count as "at its mutual plant", px: the
/// driver's landing band (a foot latches within this of its plant).
const TOL_X: f32 = 6.0;
/// How far a stance pin may sit above its traced support, px: the foot particle
/// hovers a few px above the floor (the collider is below it), measured 3–9 px.
const TOL_Y: f32 = 12.0;
/// Flat-cell tolerance for the plant scoring (see [`support::choose_plant`]).
const FLAT_EPS: f32 = 2.0;
/// Most steps one recovery may take before holding what it has.
const MAX_STEPS: u32 = 6;
/// Hard ceiling on the recovery, seconds.
const MAX_TS: f32 = 2.0;

#[derive(Debug, Clone)]
pub struct RecoverCtrl {
    driver: LowerDriver,
    started: bool,
    /// World x the hip holds: the body stays where the previous mode left it.
    hold_x: f32,
    /// Steps completed so far.
    steps: u32,
    /// Seconds in the recovery.
    since: f32,
    /// The leg currently being moved (the other is the stance pivot).
    swing: Option<usize>,
    /// The plant that leg is heading for.
    plant: Vec2,
    /// The swing reached its plant; now waiting for contact to latch the pin.
    landing: bool,
    done: bool,
}

impl RecoverCtrl {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        Self {
            driver: LowerDriver::new(lower),
            started: false,
            hold_x: 0.0,
            steps: 0,
            since: 0.0,
            swing: None,
            plant: Vec2::ZERO,
            landing: false,
            done: false,
        }
    }

    /// The recovery has converged (or hit its bound): hand to standing.
    pub fn done(&self) -> bool {
        self.done
    }

    /// Steps taken this recovery (telemetry / tests).
    pub fn steps(&self) -> u32 {
        self.steps
    }
}

impl Step for RecoverCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if dt > 0.0 {
            self.since += dt;
        }
        if !self.started {
            self.started = true;
            self.hold_x = fiction.hip.x;
        }
        let off = support::mutual_offsets(cfg, facing);
        let depth = support::depth(cfg);
        // The support reference under the hip column, and the mutual plants:
        // each foot's layout offset looked up on the grid (a hint — the driver
        // lands it on contact).
        let support_y = support::surface_ref(&fiction.terrain, self.hold_x, fiction.hip.y + depth);
        let hip_ref = Vec2::new(self.hold_x, support_y - depth);
        let desired = [
            Vec2::new(hip_ref.x + off[0].x, support_y),
            Vec2::new(hip_ref.x + off[1].x, support_y),
        ];
        let max_chord = self.driver.max_reach();
        let plant = [0, 1].map(|i| {
            support::choose_plant(&fiction.terrain, hip_ref, desired[i], max_chord, FLAT_EPS)
                .unwrap_or(desired[i])
        });

        // ---- decide the next step when none is in flight ----
        if self.swing.is_none() && !self.done {
            let on_support = |i: usize| -> bool {
                match self.driver.pin(i) {
                    Some(p) => {
                        (p.y - support::surface_ref(&fiction.terrain, p.x, p.y)).abs() <= TOL_Y
                    }
                    None => false,
                }
            };
            // The plant is the mutual layout looked up on the terrain: a leg is
            // "in the mutual pose" when its pin is at its plant and on support.
            let converged = (0..2).all(|i| {
                self.driver
                    .pin(i)
                    .map_or(false, |p| (p.x - plant[i].x).abs() <= TOL_X)
                    && on_support(i)
            });
            if converged || self.steps >= MAX_STEPS || self.since >= MAX_TS {
                self.done = true;
            } else {
                // Move the leg furthest from its mutual plant; the other supports.
                let err = [0, 1].map(|i| match self.driver.pin(i) {
                    Some(p) => (p.x - plant[i].x).abs(),
                    None => f32::INFINITY,
                });
                let swing = if self.driver.stance(0) && self.driver.stance(1) {
                    if err[0] >= err[1] {
                        0
                    } else {
                        1
                    }
                } else if self.driver.stance(0) {
                    1
                } else if self.driver.stance(1) {
                    0
                } else {
                    // No support yet: wait for a contact to latch the pivot.
                    usize::MAX
                };
                if swing != usize::MAX {
                    self.swing = Some(swing);
                    self.plant = plant[swing];
                    self.landing = false;
                }
            }
        }

        // ---- the request: one leg swings, the other holds stance ----
        // A leg with no step in flight settles where it is (its latched pin, or
        // the measured foot before the first contact). The landing leg swings
        // on the driver's arc to the plant, then settles on the plant once the
        // arc has played out so the driver can latch the contact.
        let hold = [0, 1].map(|i| self.driver.pin(i).unwrap_or(fiction.feet[i].pos));
        let mut legs = [LegRequest::Settle(hold[0]), LegRequest::Settle(hold[1])];
        if let Some(s) = self.swing {
            legs[1 - s] = LegRequest::Settle(hold[1 - s]);
            legs[s] = if self.landing {
                LegRequest::Settle(self.plant)
            } else {
                LegRequest::Plant(self.plant)
            };
        }
        let targets = LowerTargets {
            hip_x: self.hold_x,
            hip_y: HipIntent::Mutual,
            legs,
        };
        let out = self.driver.step(&targets, fiction, cfg, dt);

        // ---- advance the step state from the driver's answer ----
        if let Some(s) = self.swing {
            if !self.landing && out.swing_done[s] {
                self.landing = true;
            }
            if self.landing && out.stance[s] {
                self.steps += 1;
                self.swing = None;
                self.landing = false;
                if self.steps >= MAX_STEPS {
                    self.done = true;
                }
            }
        }
        self.done |= self.since >= MAX_TS;

        ControlOut {
            pose: Pose {
                hip: out.hip,
                left_foot: FootPose {
                    pos: out.feet[0],
                    stance: out.stance[0],
                },
                right_foot: FootPose {
                    pos: out.feet[1],
                    stance: out.stance[1],
                },
                facing,
                // The mutual pose: spine vertical, arms idle (left to the actuator).
                upper_angle: 0.0,
                stance_split: false,
                left_hand: None,
                right_hand: None,
                torso: None,
            },
            hip_vel: out.root_v,
            impulse: Impulse::torso_vel(out.root_v),
            plan: out.plan,
            mode: LocoMode::Recover,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Recover
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::{fiction, flat_terrain};

    /// A cheap perfect-tracking world for the controller tests: the body and the
    /// commanded feet are the measured ones, and a foot touches the floor when
    /// its commanded y is at the floor.
    fn track(f: &mut Fiction, out: &ControlOut, floor: f32) {
        f.hip = out.pose.hip;
        f.feet[0].pos = out.pose.left_foot.pos;
        f.feet[1].pos = out.pose.right_foot.pos;
        f.feet[0].touching = f.feet[0].pos.y >= floor - 1.0;
        f.feet[1].touching = f.feet[1].pos.y >= floor - 1.0;
        f.grounded = f.feet[0].touching || f.feet[1].touching;
        f.terrain = flat_terrain(f.hip.x, floor);
    }

    #[test]
    fn the_recovery_swaps_the_lunge_in_two_steps_and_keeps_one_stance_foot() {
        let cfg = ControlConfig::default();
        let depth = support::depth(&cfg);
        let floor = 312.0;
        // The pitch's exit lunge: left ahead (+50 of the hip), right behind.
        let mut f = fiction(
            Vec2::new(235.0, floor - depth + 3.0),
            [Vec2::new(285.0, floor - 1.5), Vec2::new(224.0, floor - 1.5)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        f.terrain = flat_terrain(235.0, floor);
        let mut c = RecoverCtrl::new(&LowerBodyConfig::default());
        let dt = 1.0 / 90.0;
        for _ in 0..400 {
            let out = c.step(&Command::default(), &f, &cfg, dt, 1.0);
            assert!(
                out.pose.left_foot.stance || out.pose.right_foot.stance,
                "at least one stance foot on every tick"
            );
            track(&mut f, &out, floor);
            if c.done() {
                break;
            }
        }
        assert!(c.done(), "the recovery converges");
        assert_eq!(c.steps(), 2, "two single-leg steps swap the stance");
        let off = support::mutual_offsets(&cfg, 1.0);
        assert!(
            (f.feet[0].pos.x - (235.0 + off[0].x)).abs() <= TOL_X + 1.0,
            "left at its mutual plant: {:?}",
            f.feet[0].pos
        );
        assert!(
            (f.feet[1].pos.x - (235.0 + off[1].x)).abs() <= TOL_X + 1.0,
            "right at its mutual plant: {:?}",
            f.feet[1].pos
        );
        assert!(
            (f.hip.x - 235.0).abs() < 0.5,
            "the recovery does not walk the body: {:?}",
            f.hip
        );
    }

    #[test]
    fn a_body_already_in_the_mutual_pose_is_done_at_once() {
        let cfg = ControlConfig::default();
        let floor = 312.0;
        let off = support::mutual_offsets(&cfg, 1.0);
        let hip_x = 235.0;
        let mut f = fiction(
            Vec2::new(hip_x, floor - support::depth(&cfg)),
            [
                Vec2::new(hip_x + off[0].x + 2.0, floor - 1.5),
                Vec2::new(hip_x + off[1].x - 1.0, floor - 1.5),
            ],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        f.terrain = flat_terrain(hip_x, floor);
        let mut c = RecoverCtrl::new(&LowerBodyConfig::default());
        // Tick 1 latches the stance pins on contact; tick 2 sees them and the
        // stance is already the mutual pose.
        let mut out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        track(&mut f, &out, floor);
        out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert!(c.done(), "no step when the stance is already mutual");
        assert_eq!(c.steps(), 0);
        assert_eq!(out.mode, LocoMode::Recover);
    }
}
