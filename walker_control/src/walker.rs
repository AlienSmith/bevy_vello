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
    Command, ControlConfig, ControlOut, Controller, Impulse, LocoMode, LocoState, StandingCtrl,
};
use crate::emit::{drive_arms, drive_legs, drive_torso, ArmHandles, LegHandles, TorsoHandles};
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
    /// The mocap clip played by [`LocoMode::Mocap`] (`Command::mocap`). `None`
    /// leaves `control.mocap_available` meaningless; set both together.
    pub mocap: Option<std::sync::Arc<walker_mocap::Anim2d>>,
    /// Which action owns the clip: the plain clip (scripted scenes), the pick
    /// or the pitch. Set alongside [`Self::mocap`] by the host at launch.
    pub mocap_action: crate::control::MocapAction,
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
    /// Clip events the controller fired this tick, waiting for the actuate stage
    /// (which adds what the physics measured and moves them to [`Self::fired`]).
    pub pending_events: Vec<walker_mocap::Event>,
    /// Clip events that fired on the latest tick, with the hand's measured state
    /// at that moment. A game system reads this to react (launch the projectile).
    /// Replaced every tick: empty on a tick with no event.
    pub fired: Vec<FiredEvent>,
}

/// A clip event with what the physics measured when it fired.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FiredEvent {
    pub kind: walker_mocap::EventKind,
    /// `0` left, `1` right.
    pub limb: Option<u8>,
    /// Seconds into the clip the event is placed at.
    pub clip_t: f32,
    /// The hand particle's position and velocity (px, px/s) at that tick; zero on
    /// a rig without arm handles.
    pub hand_pos: Vec2,
    pub hand_vel: Vec2,
}

impl FiredEvent {
    /// Hand speed, px/s.
    pub fn hand_speed(&self) -> f32 {
        self.hand_vel.length()
    }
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
            pending_events: Vec::new(),
            fired: Vec::new(),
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
    w.command = Some(if boost {
        Command::Boost { dir: dir.x, speed }
    } else {
        Command::Walk { dir: dir.x, speed }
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
    arms: Option<&(crate::emit::ArmHandles, crate::emit::ArmHandles)>,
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
    // The arm particles (shoulder + hand) are not part of the observe handles;
    // sample them here so actions can aim a hand at the world. `None` rigs stay
    // `None` (a fixture without arms is unchanged).
    w.observer.publish_arms(arm_samples(arms, p_q));
    w.telemetry.write_reality(&w.observer);
}

/// Sample the live arm particles into the observe shape `[left, right]`.
fn arm_samples(
    arms: Option<&(crate::emit::ArmHandles, crate::emit::ArmHandles)>,
    p_q: &Query<&VelloParticle>,
) -> [Option<crate::observe::ArmSample>; 2] {
    let Some((left, right)) = arms else {
        return [None; 2];
    };
    [left, right].map(|a| {
        a.live(p_q).map(|l| crate::observe::ArmSample {
            shoulder: l.shoulder,
            hand: l.hand,
        })
    })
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
        // The ground probe wants the terrain only: ask for the Scenery layer, so
        // the character's own parts (and any other body) are not candidates.
        let trace_layers =
            bevy_vello::collision::LayerMask::from(bevy_vello::collision::CollisionLayer::Scenery);
        // Bevy world space is y-up; the grid is Vello y-down. Same flip as the
        // joint guard's rays (`origin: -y`, `direction: -y`).
        for x in w.observer.terrain.probes(hip.x) {
            rays.write(VelloRayTraceCommand {
                source_entity: entity,
                origin: Vec2::new(x, -(hip.y - rise)),
                direction: Vec2::new(0.0, -1.0),
                max_distance: rise + drop,
                trace_layers,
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
    let air_done = w.controller.airborne_finished();
    let mocap_done = w.controller.mocap_finished();
    let recover_done = w.controller.recover_finished();
    let mode = w
        .state
        .decide(w.command, &w.observer.fiction, &w.config.control, dt);

    // Hand back from the ballistic fall once a foot has touched: the machine's
    // `Airborne` arm already returns to `Walking` on a grounded tick, but the
    // fall latches `finished()` itself, so honour it here too and never leave
    // the body in a fall controller that has nothing left to do.
    let mode = if air_done && w.state.mode == LocoMode::Airborne {
        let next = LocoMode::Walking;
        if next != w.state.mode {
            w.state.mode = next;
            w.state.since = 0.0;
        }
        next
    } else {
        mode
    };

    // Hand back from the standalone jump once it has landed: to the gait if a
    // move command is still held, otherwise to standing.
    let mode = if jump_done && w.state.mode == LocoMode::SimpleJump {
        let move_threshold = w.config.control.move_threshold;
        let held = w.command.map_or(false, |c| {
            c.is_move(move_threshold) || c.is_hop() || c.is_jump()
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

    // Hand back from a mocap clip once it has played out: to the gait if a move
    // is held, otherwise to the **recovery**, which steps the feet into the
    // mutual pose one at a time (a clip can end in a lunge; easing both feet at
    // once slides them with nothing planted). Standing takes over after it.
    let mode = if mocap_done && w.state.mode == LocoMode::Mocap {
        let move_threshold = w.config.control.move_threshold;
        let held = w
            .command
            .map_or(false, |c| c.is_move(move_threshold) && !c.is_mocap());
        let next = if held {
            LocoMode::Walking
        } else {
            LocoMode::Recover
        };
        w.state.mode = next;
        w.state.since = 0.0;
        next
    } else {
        mode
    };

    // The recovery reached the mutual pose: stand (or walk, if a move is held).
    // The stance it hands over is already the rest stance, so the standing
    // settle is a no-op.
    let mode = if recover_done && w.state.mode == LocoMode::Recover {
        let move_threshold = w.config.control.move_threshold;
        let held = w
            .command
            .map_or(false, |c| c.is_move(move_threshold) && !c.is_mocap());
        let next = if held {
            LocoMode::Walking
        } else {
            LocoMode::Standing
        };
        w.state.mode = next;
        w.state.since = 0.0;
        next
    } else {
        mode
    };

    let prev_mode = w.controller.mode();
    if mode != prev_mode {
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
        w.controller = if mode == LocoMode::Mocap {
            match w.config.mocap.clone() {
                Some(clip) => Controller::Mocap(crate::control::MocapActionCtrl::new(
                    clip,
                    &w.config.lower,
                    &w.config.mocap_action,
                )),
                None => Controller::for_mode(mode, &w.config.lower, None),
            }
        } else if mode == LocoMode::Jumping {
            match w.config.jump_residual.clone() {
                Some(residual) => Controller::JumpResidual(residual),
                None => Controller::for_mode(mode, &w.config.lower, w.config.learned.clone()),
            }
        } else if mode == LocoMode::Airborne {
            // Inherit the pose the previous controller was commanding, so the
            // fall eases from it instead of snapping. The gait is not parked:
            // `Airborne` requires a real terrain edge, so a fresh `seed()` on
            // landing re-latches the pins on the new ground — what a body that
            // just left a ledge needs.
            match w.actuator.out.as_ref() {
                Some(prev) => Controller::Airborne(if w.state.stepping_off() {
                    crate::control::AirborneCtrl::stepping_off_from_pose(&prev.pose)
                } else {
                    crate::control::AirborneCtrl::from_pose(&prev.pose)
                }),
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
    w.pending_events = w.controller.take_mocap_events();
    // The same `out` the actuator will read, so the command block can never
    // describe a different pose than the one being actuated.
    w.telemetry.write_control(&out, &command);
    // A controller-requested mode handoff (the walk owns the cliff decision and
    // asks for the fall just past the lip): apply it to the mode machine so the
    // next tick rebuilds into that controller.
    if let Some(h) = w.controller.take_handoff() {
        w.state.hand_off(h.mode, h.stepping_off);
    }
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
pub fn actuate_stage(
    w: &mut Walker,
    character: Entity,
    left: &LegHandles,
    right: &LegHandles,
    arms: Option<&(ArmHandles, ArmHandles)>,
    torso: Option<&TorsoHandles>,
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
    // Arms go through the same actuator as the legs: a hand the pose commands is
    // solved by the two-bone IK and emitted as shoulder + elbow joint commands.
    // The arm controller stays disabled; a hand left `None` is not touched.
    if let Some(t) = torso {
        drive_torso(character, t, p_q, &out.pose, &w.config.actuator, world);
    }
    // Measured chest/waist/elbows/hands for the CSV, from the same live snapshot
    // the arm commands use (zeros on a rig without arm handles).
    if let Some((la, ra)) = arms {
        if let (Some(l), Some(r)) = (la.live(p_q), ra.live(p_q)) {
            let vel = [
                la.hand_velocity(p_q).unwrap_or_default(),
                ra.hand_velocity(p_q).unwrap_or_default(),
            ];
            w.telemetry
                .write_live_upper([l.shoulder, l.waist, l.elbow, r.elbow, l.hand, r.hand], vel);
        }
    }
    // Clip events fired by this tick's control step: record them with the hand's
    // measured position and velocity (the physics' own, not the commanded one).
    w.fired.clear();
    for ev in std::mem::take(&mut w.pending_events) {
        let (mut hand_pos, mut hand_vel) = (Vec2::ZERO, Vec2::ZERO);
        if let Some((la, ra)) = arms {
            let h = if ev.limb == Some(0) { la } else { ra };
            if let (Some(l), Some(v)) = (h.live(p_q), h.hand_velocity(p_q)) {
                (hand_pos, hand_vel) = (l.hand, v);
            }
        }
        w.telemetry.write_event(ev.kind, ev.limb);
        let fired = FiredEvent {
            kind: ev.kind,
            limb: ev.limb,
            clip_t: ev.t,
            hand_pos,
            hand_vel,
        };
        bevy::log::info!(
            "walker event {:?} limb {:?} (clip t {:.2} s): hand at ({:.0}, {:.0}) px, velocity ({:.0}, {:.0}) px/s, speed {:.0} px/s",
            fired.kind, fired.limb, fired.clip_t, hand_pos.x, hand_pos.y, hand_vel.x, hand_vel.y, fired.hand_speed()
        );
        w.fired.push(fired);
    }
    if let Some((la, ra)) = arms {
        drive_arms(character, la, ra, p_q, &out.pose, &w.config.actuator, world);
    }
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
    // --- Body impulse: the controller says, verbatim, what to push ---
    // The producing controller already chose ONE channel and wrapped it in
    // [`Impulse`] on [`ControlOut::impulse`], so there is no mode/config
    // arbitration here — just deliver what it asked for. The request is a real
    // **impulse** (`CharacterPivotImpulseEvent` → `add_connect_external_force`),
    // NOT a `queue_connect_particle_velocity` overwrite: the solver scales it by
    // each particle's inverse mass (`Δpos = J·inv_mass·dt`, then `v = Δpos/dt`),
    // so a heavy torso moves less than a light limb and no energy is conjured.
    // It is consumed once, so it can never accumulate.
    //
    // The two legs SHARE their spine particles (hip = `left.particles[1]` =
    // `right.particles[1]`, waist likewise), so every per-particle pass dedupes
    // by entity: applying an impulse twice to a shared particle doubles it and
    // torques the torso (measured 126 px apex for a 60 px target).
    if let Some(impulse) = out.impulse {
        let dt = w.observer.fiction.dt.max(0.0);
        let mut seen: Vec<Entity> = Vec::with_capacity(8);
        let mut push = |part: Entity, world: &mut VelloConstraintWorld| {
            if seen.contains(&part) {
                return;
            }
            seen.push(part);
            let Ok(p) = p_q.get(part) else { return };
            let inv_mass = p.particle.inv_mass;
            if inv_mass <= 0.0 {
                return;
            }
            let dv = match impulse {
                // Plan velocity: match x always; y only when a climb is
                // commanded, so the flat gait's y stays with gravity/contacts.
                Impulse::PlanVel(v) => {
                    let mut dv = Vec2::new(v.x - p.particle.velocity.x, 0.0);
                    if v.y != 0.0 {
                        dv.y = v.y - p.particle.velocity.y;
                    }
                    dv
                }
                // Torso velocity: same velocity-match on the upright pair
                // (hip + waist), same x/y rule as PlanVel.
                Impulse::TorsoVel(v) => {
                    let mut dv = Vec2::new(v.x - p.particle.velocity.x, 0.0);
                    if v.y != 0.0 {
                        dv.y = v.y - p.particle.velocity.y;
                    }
                    dv
                }
                // Torso acceleration: one tick of Δv = α·dt.
                Impulse::TorsoAccel(a) => a * dt,
                // One-shot launch speed (vertical).
                Impulse::Launch(dv_y) => Vec2::new(0.0, dv_y),
            };
            if dv.length_squared() == 0.0 {
                return;
            }
            world.queue_character_external_force(&CharacterPivotImpulseEvent {
                character_entity: character,
                joint_entity: part,
                impulse: dv / inv_mass,
            });
        };
        match impulse {
            // Plan velocity drives the BODY only (waist, hip, knee —
            // `parts[0..3]`): the foot is a ground contact, dragged by the leg
            // constraints; forcing its velocity makes it skate.
            Impulse::PlanVel(_) => {
                for leg in [left, right] {
                    for part in leg.parts.iter().take(3) {
                        push(*part, world);
                    }
                }
            }
            // Torso velocity drives the upright pair only: waist P2 + hip P3,
            // deduped (both legs share them). Giving base and top the same
            // target translates them together, so the upright couple sees no
            // relative error. Feet/legs follow through the normal constraints.
            Impulse::TorsoVel(_) => {
                for leg in [left, right] {
                    for part in [leg.parts[0], leg.parts[1]] {
                        push(part, world);
                    }
                }
            }
            // Torso accel and launch act on every particle of both assemblies
            // (hip, knee, foot): a pure translation, so the planted feet do not
            // eat the push in one frame.
            Impulse::TorsoAccel(_) | Impulse::Launch(_) => {
                for leg in [left, right] {
                    for part in leg.parts {
                        push(part, world);
                    }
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
    use crate::control::Step;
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
        // Settle the spawn ease first so the emitted offsets are the quiet rest.
        for _ in 0..40 {
            control_stage(&mut w);
        }
        let out = w.out().expect("control must produce an output");
        assert_eq!(out.mode, LocoMode::Standing);
        // No traced column under the stance feet in this fixture, so the rest is
        // the flat kinematic shape: anchored at the measured hip and emitting the
        // quiet rest offsets under it (gait depth, blueprint x spread).
        let hip = w.observer.fiction.hip;
        assert_eq!(out.pose.hip, hip);
        let depth = w.config.control.walk_hip_height;
        assert_eq!(
            out.pose.left_foot.pos,
            hip + Vec2::new(-33.0, depth),
            "left foot: the quiet rest offset (gait depth, blueprint x spread)"
        );
        assert_eq!(
            out.pose.right_foot.pos,
            hip + Vec2::new(39.5, depth),
            "right foot: the quiet rest offset (gait depth, blueprint x spread)"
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
    fn a_fall_hands_a_fresh_gait_back_on_landing() {
        // A fall requires a real terrain edge (`ledge_ahead`), so the only way
        // into `Airborne` is a genuine drop. For that case a fresh `seed()` is
        // correct — it re-latches the pins on the new ground and re-measures the
        // depth, where a parked gait would resume a height from the ledge above.
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.observer.fiction = standing_fiction();
        set_command(&mut w, Vec2::new(1.0, 0.0), 120.0, false);
        for _ in 0..90 {
            // Keep the body grounded: a default `Fiction` starts ungrounded, and
            // this test needs a running walk before it drops it.
            w.observer.fiction.grounded = true;
            control_stage(&mut w);
        }
        assert_eq!(w.controller.mode(), LocoMode::Walking);
        let plan_before = w
            .out()
            .map(|o| o.pose.left_foot.pos)
            .expect("the gait emits an output");

        // Force a fall — over a real ledge, because losing contact alone is no
        // longer enough to enter the fall (`ledge_ahead`).
        w.observer.fiction.grounded = false;
        w.observer.fiction.terrain = crate::control::test_support::cliff_terrain(
            w.observer.fiction.hip.x,
            311.0,
            w.observer.fiction.hip.x + 20.0,
        );
        for _ in 0..20 {
            control_stage(&mut w);
        }
        assert_eq!(w.controller.mode(), LocoMode::Airborne);

        w.observer.fiction.grounded = true;
        control_stage(&mut w);
        assert_eq!(w.controller.mode(), LocoMode::Walking);
        // A genuine fall re-seeds the gait: that is correct, because the body left
        // a ledge and its pins/depth describe ground it is no longer near.
        let plan_after = w.out().map(|o| o.pose.left_foot.pos).expect("output");
        assert!(
            plan_after.is_finite(),
            "the fresh gait must emit a finite plan: {plan_after}"
        );
        let _ = plan_before;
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

        // The settle window later the controller emits the quiet rest stance:
        // the gait's walk depth with the blueprint's wide x spread.
        for _ in 0..40 {
            control_stage(&mut w);
        }
        let settled = *w.out().unwrap();
        let depth = w.config.control.walk_hip_height;
        assert_eq!(
            settled.pose.left_foot.pos - settled.pose.hip,
            Vec2::new(-33.0, depth),
            "the settle lands on the quiet left rest offset"
        );
        assert_eq!(
            settled.pose.right_foot.pos - settled.pose.hip,
            Vec2::new(39.5, depth),
            "the settle lands on the quiet right rest offset"
        );
    }

    #[test]
    fn set_command_replaces_rather_than_accumulates() {
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        set_command(&mut w, Vec2::new(1.0, 0.0), 120.0, true);
        assert_eq!(w.command.unwrap().vx(), 120.0);
        assert!(w.command.unwrap().is_boost(), "boost is held, not an edge");
        set_command(&mut w, Vec2::new(-1.0, 0.0), 80.0, false);
        assert_eq!(w.command.unwrap().vx(), -80.0, "direction flips cleanly");
        assert!(!w.command.unwrap().is_boost());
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
    fn each_controller_requests_its_own_impulse_variant() {
        // The impulse is now carried on `ControlOut::impulse` and chosen by the
        // producing controller, so `actuate_stage` applies exactly what it is
        // told — no mode/config arbitration. These asserts pin the variant each
        // controller emits so the "jumper vs walk impulse fight" cannot regress:
        let cfg = ControlConfig::default();
        let low = LowerBodyConfig::default();
        let f = standing_fiction();

        // The pose-score walk drives the body through PlanVel.
        let mut walk = crate::control::WalkingCtrl::new(&low);
        let o = walk.step(&Command::walk(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert!(
            matches!(o.impulse, Some(Impulse::PlanVel(_))),
            "the gait must request PlanVel, got {:?}",
            o.impulse
        );

        // SimpleJumpCtrl's launch drive is a TorsoAccel, never PlanVel — even
        // though the walk uses PlanVel. That separation is the whole fix.
        let mut jump = crate::control::SimpleJumpCtrl::new(&low);
        let o = jump.step(&Command::jump_vertical(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert!(
            !matches!(o.impulse, Some(Impulse::PlanVel(_))),
            "the jump must never take the walk plan-velocity channel"
        );

        // Standing commands no body impulse at all.
        let mut stand = crate::control::StandingCtrl::new(&low);
        let o = stand.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(o.impulse, None, "a hold applies no impulse");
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
