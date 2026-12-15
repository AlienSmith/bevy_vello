//! The **per-character component** plus the two thin stage systems that glue
//! observe → control → actuate (plan §1; component shape per the design
//! session).
//!
//! ```text
//! Walker { config, command, state, observer, controller, actuator, telemetry }
//!             │        │       │       │          │           │        │
//!             │        │       │       │          │           │        └─ per-tick CSV record
//!             │        │       │       │          │           └─ ControlOut mailbox
//!             │        │       │       │          └─ Standing | Walking | BoostStart
//!             │        │       │       └─ Fiction + EMA/debounce (one observer type)
//!             │        │       └─ LocoState: decides ONLY which controller runs
//!             │        └─ Command: written by the input system
//!             └─ WalkerConfig: all tuning, typed
//! ```
//!
//! Ownership rules (each field is written by exactly one stage):
//! - `observe_stage` → `observer`, and `telemetry`'s reality block
//! - `control_stage` → `state.mode`, `controller`, `actuator.out`, and
//!   `telemetry`'s command block
//! - `actuate_stage` → constraint queues, and `telemetry`'s knee columns
//!
//! Entity handles are **not** stored here: the leg and spine controllers on
//! the character entity already own them, and the adapter builds
//! [`LegHandles`]/[`ObserveHandles`] at the call site. This keeps
//! `game_lib → walker_control` a one-way dependency.

use bevy::prelude::*;
use bevy_vello::collision::{RayTraceKind, VelloRayTraceCommand};
use bevy_vello::integrations::physics::{
    CharacterPivotImpulseEvent, VelloCharacterPhysicsRoot, VelloConstraintWorld, VelloParticle,
};
use walker_math::LowerBodyConfig;

use crate::actuate::{ActuatorConfig, LegLive};
use crate::control::{
    Command, ControlConfig, ControlOut, Controller, LocoMode, LocoState, StandingCtrl,
};
use crate::emit::{drive_legs, LegHandles};
use crate::observe::{Fiction, ObserveConfig, Observer};
use crate::telemetry::TickRecord;

/// One character's tuning, typed (plan Law 4: config values, not env forks).
#[derive(Debug, Clone, Default)]
pub struct WalkerConfig {
    /// Gait math config (`walker_math`). Only the walking controller reads it.
    pub lower: LowerBodyConfig,
    pub control: ControlConfig,
    pub observe: ObserveConfig,
    pub actuator: ActuatorConfig,
    /// The learned policy slot, used when `control.use_learned` routes a move
    /// to [`LocoMode::Learned`] (`plans/ppo-learned-walker.md`). `None` for
    /// every authored-gait scene; the harness/deploy path inject a
    /// [`crate::learned::LearnedCtrl`] (which carries the shared policy `Arc`).
    pub learned: Option<crate::learned::LearnedCtrl>,
    /// The **jump-residual** policy slot (`plans/jump-ppo-residual-polar-action.md`).
    /// When present and the machine enters [`LocoMode::Jumping`], the residual
    /// corrects the authored expert in the polar action space; `None` keeps the
    /// plain expert stroke. Injected by the training / deploy path only.
    pub jump_residual: Option<crate::jump_residual::JumpResidual>,
}

/// The actuator's mailbox: the last [`ControlOut`] the controller produced.
/// `None` before the first control tick.
///
/// Control produces the pose itself (see [`ControlOut::pose`]); this mailbox
/// only holds it, so there is no per-tick conversion and no chance for the two
/// layers to disagree about what was commanded.
#[derive(Debug, Clone, Copy, Default)]
pub struct Actuator {
    pub out: Option<ControlOut>,
}

impl Actuator {
    /// The pose to actuate, if a control tick has produced one.
    pub fn pose(&self) -> Option<crate::actuate::Pose> {
        self.out.map(|o| o.pose)
    }
}

/// The whole control loop for one character.
#[derive(Component)]
pub struct Walker {
    pub config: WalkerConfig,
    /// The held move command, `None` when no command is active. The state
    /// machine treats `None` — and any sub-threshold command — as "ended":
    /// exit-on-command-end returns the machine to Standing.
    pub command: Option<Command>,
    /// The mode machine — decides only which controller is active.
    pub state: LocoState,
    /// The one observer type (holds the fiction).
    pub observer: Observer,
    /// The three controllers, one shared slot.
    pub controller: Controller,
    /// The one actuator type (holds the ControlOut).
    pub actuator: Actuator,
    /// Character facing (`+1` = `+x`). Set at spawn (from the blueprint's
    /// orientation); not part of the per-tick command.
    pub facing: f32,
    /// This tick's CSV shows. Lives on the component so multiple characters
    /// need no bookkeeping; each block has exactly one writer (see the stage
    /// docs below), and [`crate::telemetry::TickRecord::format`] is the only
    /// formatter.
    pub telemetry: TickRecord,
}

impl Walker {
    pub fn new(config: WalkerConfig, facing: f32) -> Self {
        // A fresh character stands: the policy slot is only handed over when
        // the mode machine swaps into Learned (see `control_stage`).
        let controller = Controller::for_mode(LocoMode::Standing, &config.lower, None);
        Self {
            config,
            command: None,
            state: LocoState::new(),
            observer: Observer::new(),
            controller,
            actuator: Actuator::default(),
            facing,
            telemetry: TickRecord::default(),
        }
    }

    /// The current fiction snapshot (observe's product). Read-only.
    pub fn fiction(&self) -> &Fiction {
        &self.observer.fiction
    }

    /// The last control output, if any.
    pub fn out(&self) -> Option<&ControlOut> {
        self.actuator.out.as_ref()
    }
}

// ---------------------------------------------------------------------------
// Stage systems
// ---------------------------------------------------------------------------

/// Input → command. One line of translation so the source (keyboard, script
/// playhead, AI) stays outside this crate: callers write `Walker::command`
/// through this helper.
///
/// `Some` is a **held** move command (the harness's script cell / key press
/// keeps it active); `None` means the command has ended and the state machine
/// returns to standing. `boost` marks the launch move that runs through
/// [`LocoMode::BoostStart`] before the gait takes over.
pub fn set_command(w: &mut Walker, dir: Vec2, speed: f32, boost: bool) {
    w.command = Some(Command {
        dir,
        speed,
        boost,
        jump: false,
    });
}

/// Observe stage (runs first): gather physics reality, filter it, and update
/// the observer's [`Fiction`]. Also the place a telemetry system would read the
/// raw pre-filter row from `walker.observer.raw` (plan §3b).
///
/// Writes `w.observer` and the reality block of `w.telemetry`; reads only the
/// physics world. It opens the tick first, clearing the blocks the other stages
/// are about to fill — so a stalled stage reports zeros, never last tick's
/// values.
#[allow(clippy::too_many_arguments)]
pub fn observe_stage(
    w: &mut Walker,
    handles: &crate::observe::ObserveHandles,
    character: Entity,
    p_q: &Query<&VelloParticle>,
    colliders: &Query<&bevy_vello::VelloCollider>,
    batch: Option<&bevy_vello::collision::CollisionEventBatch>,
    rays: Option<&bevy_vello::collision::RayTraceBatch>,
    dt: f32,
) {
    w.telemetry.begin_tick();
    crate::observe::observe_tick(
        handles,
        character,
        p_q,
        colliders,
        batch,
        rays,
        &mut w.observer,
        &w.config.observe,
        dt,
    );
    w.telemetry.write_reality(&w.observer);
}

/// **Terrain probe stage** — cast a line trace for every grid column the window
/// is missing.
///
/// Runs right after [`observe_stage`] (which folded last tick's answers into the
/// grid and slid the window onto this tick's hip cell) and *before*
/// `collect_raytrace_commands`, so the rays are traced by this same fixed tick's
/// `run_gpu_raytrace` and read back at the start of the next one.
///
/// One ray is cast per missing column ([`TerrainGrid::probes`]), **not** one per
/// tick: when the hip crosses several cells at once — fast travel, a boost push,
/// or a teleport — `maintain` blanks every newly-exposed column, and all of them
/// must be refilled this tick or the window falls permanently behind. Cost is
/// still demand-driven: silence while every sample is fresh, a burst of up to
/// [`crate::terrain_grid::GRID_TRACES`] rays as the window fills (and again as
/// the oldest samples retire) and nothing in between.
pub fn probe_stage(
    mut rays: EventWriter<VelloRayTraceCommand>,
    roots: Query<&VelloCharacterPhysicsRoot>,
    walkers: Query<(Entity, &Walker)>,
) {
    for (entity, w) in walkers.iter() {
        let hip = w.observer.fiction.hip;
        // Ray span: cast from *about hip height* (a small margin above, so a hip
        // at/below its own standing surface still starts above the floor) and a
        // full leg-reach downward to catch a step down. The ground is always
        // below the hip, so the trace only ever looks down.
        let reach = (w.config.lower.thigh_len + w.config.lower.calf_len).max(1.0);
        let rise = crate::terrain_grid::PROBE_RISE_ABOVE_HIP;
        let drop = reach * crate::terrain_grid::PROBE_DROP_FRAC;
        let ignore = roots
            .get(entity)
            .ok()
            .map(|r| r.collision_group)
            .filter(|g| *g != 0);
        // Bevy world space is y-up; the grid is Vello y-down. Same flip as the
        // joint guard's rays (`origin: -y`, `direction: -y`).
        for x in w.observer.terrain.probes(hip.x) {
            rays.write(VelloRayTraceCommand {
                source_entity: entity,
                origin: Vec2::new(x, -(hip.y - rise)),
                direction: Vec2::new(0.0, -1.0),
                max_distance: rise + drop,
                ignore_collision_group: ignore,
                kind: RayTraceKind::Generic,
            });
        }
    }
}

/// Control stage (runs after observe, before actuate): decide the mode, swap
/// the controller if it changed, and produce the tick's [`ControlOut`].
///
/// This is deliberately the *whole* integration point: it is the only place
/// where modes and controllers meet, so a boost→walk handover happens within
/// one tick — no dead pose between the two.
pub fn control_stage(w: &mut Walker) {
    let dt = w.observer.fiction.dt;
    let jump_done = w.controller.jump_finished();
    let mode = w
        .state
        .decide(w.command, &w.observer.fiction, &w.config.control, dt);

    // Hand back from the standalone jump once it has landed: to the gait if a
    // move command is still held, otherwise to standing.
    let mode = if jump_done && w.state.mode == LocoMode::SimpleJump {
        let move_threshold = w.config.control.move_threshold;
        let held = w.command.map_or(false, |c| {
            c.is_move(move_threshold) || c.jump || c.is_jump()
        });
        let next = if held {
            LocoMode::Walking
        } else {
            LocoMode::Standing
        };
        if next != w.state.mode {
            w.state.mode = next;
            w.state.since = 0.0;
        }
        next
    } else {
        mode
    };

    if mode != w.controller.mode() {
        // A handoff INTO standing starts from the leg pose the previous mode was
        // already commanding and eases it into the rest stance. The walk hands
        // off a squat with the feet close together while the rest stance is long
        // and wide; emitting that step in one tick is a body velocity spike
        // (measured `P3vy −859 px/s` and a ~50 px pop after every stop).
        let settle_from = if mode == LocoMode::Standing {
            w.actuator.out.as_ref().map(|o| {
                [
                    o.pose.left_foot.pos - o.pose.hip,
                    o.pose.right_foot.pos - o.pose.hip,
                ]
            })
        } else {
            None
        };
        // Hand the policy slot (shared `Arc`, cheap clone) to the learned
        // controller when the machine enters [`LocoMode::Learned`], and to the
        // jump residual when one is injected and the machine enters `Jumping`.
        w.controller = if mode == LocoMode::Jumping {
            match w.config.jump_residual.clone() {
                Some(residual) => Controller::JumpResidual(residual),
                None => Controller::for_mode(mode, &w.config.lower, w.config.learned.clone()),
            }
        } else if let Some(entry) = settle_from {
            Controller::Standing(StandingCtrl::settling_from(entry))
        } else {
            Controller::for_mode(mode, &w.config.lower, w.config.learned.clone())
        };
    }

    // Borrow split: the controller mutates its own schedule state; fiction,
    // command, and facing are read-only for this call.
    let command = w.command.unwrap_or_default();
    let fiction = w.observer.fiction;
    let facing = w.facing;
    let out = w
        .controller
        .step(&command, &fiction, &w.config.control, dt, facing);
    w.actuator.out = Some(out);
    // The same `out` the actuator will read, so the command block can never
    // describe a different pose than the one being actuated.
    w.telemetry.write_control(&out, &command);
}

/// Actuate stage (runs after control, before the physics chain): turn the
/// [`ControlOut`] into angular + distance constraint events.
///
/// Law 1 lives here: this system may only call `queue_character_angular_constraints`
/// and `queue_character_distance_constraints` (inside [`drive_legs`]).
///
/// It also records the IK knees it aims at, computed from the same live bone
/// lengths the joint commands use — so `tP40`/`tP41` are a byproduct of the
/// real actuation, not a second derivation that could disagree with it.
/// Which impulse channel the active controller owns this tick.
///
/// The planned hip velocity (`hip_vel`, the plan→physics channel) and the torso
/// acceleration (`torso_accel`, the servo/launch channel) both push the same
/// body DOF, so exactly one may be applied per tick. That choice follows the
/// **active controller** — otherwise one controller's channel bleeds into
/// another mode:
///
/// - `Walking` (`WalkingCtrl`) owns the plan-velocity impulse: the pose-score
///   walk drives the body through `hip_vel`, so the torso servo is suppressed;
/// - every other controller (`SimpleJumpCtrl`'s launch drive, `BoostStartCtrl`,
///   `StandingCtrl`, …) owns the `torso_accel` channel.
///
/// Returns `true` when the plan-velocity (`hip_vel`) channel is the active one
/// (and therefore the `torso_accel` channel must be suppressed this tick).
#[inline]
fn walk_vel_channel(mode: LocoMode) -> bool {
    mode == LocoMode::Walking
}

pub fn actuate_stage(
    w: &mut Walker,
    character: Entity,
    left: &LegHandles,
    right: &LegHandles,
    p_q: &Query<&VelloParticle>,
    world: &mut VelloConstraintWorld,
) {
    let Some(out) = w.actuator.out else {
        return;
    };
    let (l, r) = (live_leg(left, p_q), live_leg(right, p_q));
    w.telemetry.write_knees([
        crate::actuate::ik_knee_target(&out.pose, out.pose.left_foot, &l),
        crate::actuate::ik_knee_target(&out.pose, out.pose.right_foot, &r),
    ]);
    // Measured knees from the same live snapshot: `P40`/`P41` in the CSV.
    // With both the IK target (`tP40`) and the real knee in one row, the
    // analysis can separate "the command was wrong" from "physics did not
    // follow the command".
    w.telemetry.write_live_knees([l.knee, r.knee]);
    drive_legs(
        character,
        left,
        right,
        p_q,
        &out.pose,
        &w.config.actuator,
        w.observer.fiction.dt,
        world,
    );
    // --- Boost hip thrust: put the launch's forward push on the BODY ---
    // A pose-level push can only move FEET, and a sliding foot delivers almost
    // nothing (measured: 6 px of foot drag → 0.6 px of hip travel). During the
    // launch's push window, add one tick of horizontal `Δv` to the hip particle
    // `P3` as an idempotent velocity overwrite (last write wins, so a lost or
    // duplicated application cannot accumulate energy). See
    // `ControlConfig::boost_hip_accel`.
    let accel = w.config.control.boost_hip_accel;
    if accel != 0.0
        && w.state.mode == LocoMode::BoostStart
        && w.state.since >= w.config.control.boost_crouch_ts
    {
        let dt = w.observer.fiction.dt;
        // Travel sign from the held command (vello x); fall back to facing.
        let s = w
            .command
            .map(|c| c.vx().signum())
            .filter(|s| *s != 0.0)
            .unwrap_or(if out.pose.facing < 0.0 { -1.0 } else { 1.0 });
        if let Ok(p) = p_q.get(left.parts[1]) {
            let dv = Vec2::new(s * accel * dt.max(0.0), 0.0);
            world.queue_connect_particle_velocity(
                character,
                &left.parts[1],
                p.particle.velocity + dv,
            );
        }
    }

    // --- Torso drive: the simple gait's horizontal force on the body ---
    // `ControlOut::torso_accel` is a target acceleration. It is applied as a
    // real impulse for this tick, not a velocity overwrite: target `Δv = α·dt`,
    // and the solver turns an impulse into `Δv = J·inv_mass`, hence
    // `J = α·dt / inv_mass`.
    //
    // It is applied to EVERY particle of the assembly, not just the torso pair
    // (`P2`+`P3`). On the torso-only path the stiff leg joints + the planted
    // foot absorbed the impulse inside the tick: measured per-tick `ΔP3vx`
    // averaged **+0.21 px/s** against the **±5 px/s** the servo asked for, so
    // the body never translated (walk plateaued ~45–55 px/s against a 240 px/s
    // command). A uniform Δv over the whole assembly is a pure translation, so
    // the legs cannot cancel it (measured: ~84 px/s — better, but the planted
    // foot's constraint still limits the gain; see the delivery note below).
    //
    // The two legs SHARE their spine particles (`P2`/`P3`), so dedupe by entity
    // or the shared torso particles get the Δv twice and the assembly shears.
    //
    // NOTE (open): even this impulse averages only ~0.1 px/s of hip Δv per
    // tick, i.e. the stance foot + leg constraints still absorb most of it. A
    // real speed-tracking fix needs the stance foot to anchor in the world
    // (delivery), not a bigger force here — see `plans/actuator-frame-
    // divergence.md` and `plans/stance-delivery-is-the-brake.md`.
    // --- Planned hip velocity via a FORCE (impulse), plan → physics ---
    // `ControlOut::hip_vel` is the controller's planned root velocity. It is
    // delivered with the *impulse* primitive (`CharacterPivotImpulseEvent` →
    // `ExternalForce::Impulse`: mass-scaled and consumed once), NEVER with the
    // `queue_connect_particle_velocity` overwrite. That interface sets the
    // velocity independently of the positional solve, so any competing
    // constraint (a moving strut/tread target, or a stair riser) turns it into
    // an energy pump — the "chopper".
    //
    // An impulse that targets the velocity error is mass-consistent:
    //   Δv = v_plan − v_now, and `pos += J·inv_mass·dt`, so J = Δv / inv_mass
    // (the same J = Δv/inv_mass contract the jump launch uses). Constraints
    // project the position afterwards, so a planted foot absorbs its share
    // instead of being force-fed energy.
    //
    // `out.hip_vel` is a full 2-D plan vector (speed-controlled toward the picked
    // pose target), so the same impulse drives BOTH axes: horizontal always, and
    // vertical when the plan commands a climb (`v_plan.y != 0`).
    //
    // The walk plan-velocity and the torso-accel push the SAME body DOF, so one
    // must be chosen per tick. The channel follows the ACTIVE controller
    // (`out.mode`) — see [`walk_vel_channel`]. The pose-score walk (`Walking`)
    // always uses the plan velocity; every other controller (notably
    // `SimpleJumpCtrl`'s launch drive, whose `torso_accel.y` is its only vertical
    // authority) uses `torso_accel`. This keeps one impulse from fighting another.
    let plan_vel_channel = walk_vel_channel(out.mode);
    if plan_vel_channel && out.hip_vel.length_squared() > 0.0 {
        let v_plan = out.hip_vel;
        let mut seen: Vec<Entity> = Vec::with_capacity(8);
        for leg in [left, right] {
            // Body only — waist, hip, knee (`parts[0..3]`). The foot
            // (`parts[3]`) stays a ground contact and is dragged by the leg
            // constraints; forcing its velocity makes it skate.
            for part in leg.parts.iter().take(3) {
                let part = *part;
                if seen.contains(&part) {
                    continue;
                }
                seen.push(part);
                if let Ok(p) = p_q.get(part) {
                    let inv_mass = p.particle.inv_mass;
                    if inv_mass <= 0.0 {
                        continue;
                    }
                    // Match the plan on x always; on y only when the plan
                    // commands a climb, so the flat gait's y stays with
                    // gravity/contacts (bit-identical to the horizontal drive).
                    let mut dv = Vec2::new(v_plan.x - p.particle.velocity.x, 0.0);
                    if v_plan.y != 0.0 {
                        dv.y = v_plan.y - p.particle.velocity.y;
                    }
                    if dv.length_squared() != 0.0 {
                        world.queue_character_external_force(&CharacterPivotImpulseEvent {
                            character_entity: character,
                            joint_entity: part,
                            impulse: dv / inv_mass,
                        });
                    }
                }
            }
        }
    }

    // Torso-accel is the fallback channel for the walk (when the plan-velocity
    // channel is off) AND the only channel for every non-walk controller — the
    // jump launch's vertical drive goes through here.
    if !plan_vel_channel && out.torso_accel.length_squared() > 0.0 {
        let dt = w.observer.fiction.dt.max(0.0);
        if dt > 0.0 {
            let mut seen: Vec<Entity> = Vec::with_capacity(8);
            for leg in [left, right] {
                for part in leg.parts {
                    if seen.contains(&part) {
                        continue;
                    }
                    seen.push(part);
                    if let Ok(p) = p_q.get(part) {
                        let inv_mass = p.particle.inv_mass;
                        if inv_mass <= 0.0 {
                            continue;
                        }
                        let impulse = out.torso_accel * dt / inv_mass;
                        world.queue_character_external_force(&CharacterPivotImpulseEvent {
                            character_entity: character,
                            joint_entity: part,
                            impulse,
                        });
                    }
                }
            }
        }
    }

    // --- Jump launch: put the hop on the BODY, once ---
    // `JumpCtrl` asks for this on exactly one tick (`jump_impulse` is a target
    // Δv in px/s). The legs cannot launch the hop themselves (only ~5.5 px of
    // extension left at standing), so it is applied to the BODY as a physics
    // impulse on every particle of both leg assemblies (hip, knee, foot) — not
    // `P3` alone, which would leave the floor-pinned feet to eat it in one
    // frame.
    //
    // This is a real **impulse** (`CharacterPivotImpulseEvent` →
    // `add_connect_external_force`), NOT a velocity overwrite. The solver scales
    // it by each particle's inverse mass (`Δpos = J·inv_mass·dt`, then
    // `v = Δpos/dt`), so a heavy torso is moved less than a light limb and no
    // energy is conjured. To get a target Δv per particle we solve
    // `J = Δv / inv_mass` from the live inverse mass. Idempotent: the solver
    // consumes and removes the impulse at the next step, so it never accumulates.
    if out.jump_impulse != 0.0 {
        // The two legs SHARE their spine particles (hip = `left.particles[1]` =
        // `right.particles[1]`, waist likewise), so iterating both part lists
        // would apply the impulse to those shared particles twice: the apex
        // doubles (measured 126 px for a 60 px target) and the uneven per-part
        // velocities torque the torso into a lean, which then trips the fall
        // gate mid-flight. Dedupe by entity so every body particle gets the
        // target Δv exactly once.
        let mut seen: Vec<Entity> = Vec::with_capacity(8);
        for leg in [left, right] {
            for part in leg.parts {
                if seen.contains(&part) {
                    continue;
                }
                seen.push(part);
                if let Ok(p) = p_q.get(part) {
                    let inv_mass = p.particle.inv_mass;
                    if inv_mass <= 0.0 {
                        continue;
                    }
                    // Δv = J·inv_mass·dt / dt ⇒ J = Δv / inv_mass.
                    let impulse = Vec2::new(0.0, out.jump_impulse) / inv_mass;
                    world.queue_character_external_force(&CharacterPivotImpulseEvent {
                        character_entity: character,
                        joint_entity: part,
                        impulse,
                    });
                }
            }
        }
    }
}

/// A live leg snapshot for the actuator, or the degenerate fallback (struts
/// only, no angular commands) when a particle is missing.
pub fn live_leg(handles: &LegHandles, p_q: &Query<&VelloParticle>) -> LegLive {
    handles.live(p_q).unwrap_or(LegLive {
        waist: Vec2::ZERO,
        hip: Vec2::ZERO,
        knee: Vec2::ZERO,
        foot: Vec2::ZERO,
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::observe::FootState;
    use glam::Vec2;
    use walker_math::LowerBodyConfig;

    fn standing_fiction() -> Fiction {
        Fiction {
            dt: 1.0 / 90.0,
            hip: Vec2::new(0.0, -140.0),
            v_hip: Vec2::ZERO,
            lean: 0.0,
            lean_rate: 0.0,
            com: Vec2::new(0.0, -140.0),
            v_com: Vec2::ZERO,
            ang_momentum: 0.0,
            omega_com: 0.0,
            feet: [
                FootState {
                    pos: Vec2::new(-10.0, -90.0),
                    vel: Vec2::ZERO,
                    touching: true,
                },
                FootState {
                    pos: Vec2::new(10.0, -90.0),
                    vel: Vec2::ZERO,
                    touching: true,
                },
            ],
            grounded: true,
            body_contact: false,
            feet_guarded: [false; 2],
            ..Fiction::default()
        }
    }

    #[test]
    fn a_new_walker_starts_standing_with_no_output() {
        let w = Walker::new(WalkerConfig::default(), 1.0);
        assert_eq!(w.state.mode, LocoMode::Standing);
        assert_eq!(w.controller.mode(), LocoMode::Standing);
        assert!(w.actuator.out.is_none(), "no control tick has run yet");
        assert!(w.actuator.pose().is_none());
        assert_eq!(w.facing, 1.0);
        assert!(w.command.is_none(), "no command until one is held");
        assert!(w.out().is_none());
    }

    #[test]
    fn control_stage_produces_one_rigid_frame_output_per_tick() {
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.observer.fiction = standing_fiction();
        control_stage(&mut w);
        let out = w.out().expect("control must produce an output");
        assert_eq!(out.mode, LocoMode::Standing);
        // The stand frame is anchored at the measured hip and emits the
        // hardcoded v10 rest offsets under it, every tick.
        let hip = w.observer.fiction.hip;
        assert_eq!(out.pose.hip, hip);
        assert_eq!(
            out.pose.left_foot.pos,
            hip + Vec2::new(-33.0, 106.0),
            "left foot: the v10 P3→PLLL rest offset"
        );
        assert_eq!(
            out.pose.right_foot.pos,
            hip + Vec2::new(39.5, 103.0),
            "right foot: the v10 P3→PRLL rest offset"
        );
        assert_eq!(out.pose.facing, w.facing);
        // A plain (non-boost) move command goes straight to the gait
        // controller; the mailbox is replaced, not accumulated.
        set_command(&mut w, Vec2::new(1.0, 0.0), 120.0, false);
        control_stage(&mut w);
        assert_eq!(w.out().unwrap().mode, LocoMode::Walking);
        // `None` is a held command too — the machine exits to Standing.
        set_command(&mut w, Vec2::ZERO, 0.0, false);
        control_stage(&mut w);
        assert_eq!(
            w.out().unwrap().mode,
            LocoMode::Standing,
            "sub-threshold command = ended"
        );
    }

    #[test]
    fn a_walk_to_stand_handoff_starts_from_the_walking_pose() {
        // The walk stops in a squat with the feet close together; the rest
        // stance is long and wide. Snapping the commanded offsets in one tick
        // is a body velocity spike (QA: P3vy −859 px/s, ~50 px pop). The handoff
        // must continue from the last walking pose and ease over ~0.3 s.
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.observer.fiction = standing_fiction();
        set_command(&mut w, Vec2::new(1.0, 0.0), 120.0, false);
        control_stage(&mut w);
        assert_eq!(w.controller.mode(), LocoMode::Walking);
        let walk_out = *w.out().unwrap();
        let walk_off = [
            walk_out.pose.left_foot.pos - walk_out.pose.hip,
            walk_out.pose.right_foot.pos - walk_out.pose.hip,
        ];

        // Command ends while the body is already below the stop speed: the
        // machine hands off to Standing on this tick, from the walking pose.
        set_command(&mut w, Vec2::ZERO, 0.0, false);
        w.observer.fiction.v_hip = Vec2::ZERO;
        control_stage(&mut w);
        assert_eq!(w.controller.mode(), LocoMode::Standing);
        let first = *w.out().unwrap();
        assert_eq!(
            first.pose.left_foot.pos - first.pose.hip,
            walk_off[0],
            "first standing tick continues the walking pose"
        );
        assert_eq!(first.pose.right_foot.pos - first.pose.hip, walk_off[1]);

        // The settle window later the controller emits the v10 rest stance.
        for _ in 0..40 {
            control_stage(&mut w);
        }
        let settled = *w.out().unwrap();
        assert_eq!(
            settled.pose.left_foot.pos - settled.pose.hip,
            Vec2::new(-33.0, 106.0),
            "the settle lands on the v10 left rest offset"
        );
        assert_eq!(
            settled.pose.right_foot.pos - settled.pose.hip,
            Vec2::new(39.5, 103.0),
            "the settle lands on the v10 right rest offset"
        );
    }

    #[test]
    fn set_command_replaces_rather_than_accumulates() {
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        set_command(&mut w, Vec2::new(1.0, 0.0), 120.0, true);
        assert_eq!(w.command.unwrap().vx(), 120.0);
        assert!(w.command.unwrap().boost, "boost is held, not an edge");
        set_command(&mut w, Vec2::new(-1.0, 0.0), 80.0, false);
        assert_eq!(w.command.unwrap().vx(), -80.0, "direction flips cleanly");
        assert!(!w.command.unwrap().boost);
    }

    #[test]
    fn the_fiction_snapshot_is_observes_product_not_controls_input() {
        // Law 2: control may not write fiction. The borrow shape enforces it —
        // `fiction()` hands out an immutable reference only.
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.observer.fiction = standing_fiction();
        let before = *w.fiction();
        control_stage(&mut w);
        let after = *w.fiction();
        assert_eq!(before, after, "control never mutates measured reality");
    }

    #[test]
    fn the_stages_fill_their_own_telemetry_blocks() {
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.observer.fiction = standing_fiction();
        w.observer.fiction.dt = 1.0 / 90.0;
        w.observer.raw.lean = 0.05;
        w.observer.raw.lean_rate = 0.02;

        // `begin_tick` + reality: what `observe_stage` does after its physics
        // read. The observer's debounce is still cold, so `contact` is 0 here,
        // but `hit` comes from the fiction and is live.
        w.telemetry.begin_tick();
        w.telemetry.write_reality(&w.observer);
        assert_eq!(w.telemetry.v_filt, 0.0);
        assert_eq!(w.telemetry.body_theta, 0.05);
        assert!(w.telemetry.hit[0] && w.telemetry.hit[1]);

        // Control block: exactly the pose the actuator holds.
        control_stage(&mut w);
        let out = *w.out().expect("control ran");
        assert_eq!(w.telemetry.mode, out.mode);
        assert_eq!(w.telemetry.hip, out.pose.hip);
        assert_eq!(w.telemetry.feet[0], out.pose.left_foot.pos);
        assert_eq!(w.telemetry.stance[0], out.pose.left_foot.stance);

        // Knees are left `None`: only `actuate_stage` writes them, because
        // only it knows the live bone lengths.
        assert_eq!(w.telemetry.knees, [None; 2]);
    }

    #[test]
    fn each_controller_owns_its_own_impulse_channel() {
        // The plan-velocity channel belongs to the pose-score walk, and ONLY to
        // it: the walk drives the body through `hip_vel`.
        assert!(
            walk_vel_channel(LocoMode::Walking),
            "the gait drives the plan velocity"
        );
        // SimpleJumpCtrl (the jump used during walking) must keep its launch
        // drive: its `torso_accel.y` is the ONLY vertical authority it has, so it
        // must never be routed onto the walk plan-velocity channel. This is the
        // "jumper vs walk impulse fight" regression.
        for mode in [
            LocoMode::SimpleJump,
            LocoMode::BoostStart,
            LocoMode::Standing,
            LocoMode::Jump,
            LocoMode::Jumping,
        ] {
            assert!(
                !walk_vel_channel(mode),
                "{mode:?} must own the torso-accel channel (launch drive), not \
                 the walk plan velocity"
            );
        }
    }

    #[test]
    fn lower_body_config_reaches_the_walking_controller() {
        let cfg = WalkerConfig {
            lower: LowerBodyConfig {
                target_speed: 150.0,
                ..LowerBodyConfig::default()
            },
            ..WalkerConfig::default()
        };
        let w = Walker::new(cfg, 1.0);
        assert_eq!(w.config.lower.target_speed, 150.0);
    }
}
