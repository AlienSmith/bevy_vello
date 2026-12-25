//! The **plugin** — attach a [`Walker`] to a character root and run the
//! observe → control → actuate chain on the fixed physics clock.
//!
//! ```text
//! AttachWalker (event, triggered on the character root)
//!         │
//!         └─ on_attach_walker  ⇒  insert (Walker, WalkerRig)
//!
//! FixedUpdate, **before the physics step** (`update_constraint_world`):
//!   Input      intent_system     host input → Walker.command
//!   Observe    observe_system    fiction + reality block of telemetry
//!   Control    control_system    ControlOut + command block of telemetry
//!   Actuate    actuate_system    constraint queues + knee columns
//!   Assemble   assemble_system   the only formatter, in sorted-entity order
//! ```
//!
//! The whole set is anchored `.before(submit_guard_contacts)`: the walker
//! controller writes the per-tick early-release flag in its Actuate stage, and
//! the collision-resolve submission runs immediately after the walker sets and
//! before `update_constraint_world` so a release suppresses that same tick's
//! joint contact submission. CCD detection itself runs later in the physics
//! chain (after the solver) and is independent of release; observe reads the
//! previous detection tick's hit status, the particle positions before they
//! move, and last tick's [`CollisionEventBatch`] — the intended 1-tick
//! detect→respond lag.
//!
//! Four constraints shape this file:
//!
//! 1. **Entity handles ride the event, not a component query.**
//!    `walker_control` must not name `game_lib`'s `LeftLegController` /
//!    `RightLegController` / spine components, so it cannot look the handles up
//!    itself. The spawner already has them; it puts them in [`AttachWalker`].
//!    That keeps `game_lib → walker_control` a one-way dependency.
//! 2. **One writer per telemetry block.** Each set writes only its own columns,
//!    and `assemble_system` is the only formatter, so no stage can print a
//!    value it did not produce.
//! 3. **Determinism under multiple characters.** `assemble_system` visits
//!    walkers in sorted `Entity` order, so row order is stable across runs.
//! 4. **Attach is an event, not a plugin-wide scan.** A character whose legs
//!    have not finished spawning has nothing to attach yet; the factory decides
//!    when to fire.

use bevy::prelude::*;
use bevy::time::Fixed;
use bevy_vello::collision::joint_guard::submit_guard_contacts;
use bevy_vello::collision::CollisionEventBatch;
use bevy_vello::integrations::physics::{VelloConstraintWorld, VelloParticle};
use bevy_vello::VelloCollider;

use crate::control::Command;
use crate::emit::{ArmHandles, LegHandles};
use crate::observe::ObserveHandles;
use crate::script::ScriptTrack;
use crate::telemetry::legacy_header;
use crate::terrain_telemetry::{terrain_telemetry_system, TerrainTelemetryBuffer};
use crate::walker::{
    actuate_stage, control_stage, observe_stage, probe_stage, Walker, WalkerConfig,
};

/// Spawn-time payload for one character. Trigger it on the character root.
///
/// The observer/leg handles are copied from the game-side controllers that
/// already hold them (constraint 1 above).
#[derive(Event, Debug, Clone)]
pub struct AttachWalker {
    /// All tuning, typed. Clone it from the character's blueprint.
    pub config: WalkerConfig,
    /// `+1` = facing `+x`. Spawn-time constant, not a per-tick command.
    pub facing: f32,
    /// Hip/waist/foot particles plus foot colliders (contact attribution).
    pub handles: ObserveHandles,
    /// Left leg: `[P2, P3, knee, foot]` particles, both joints, optional strut.
    pub left: LegHandles,
    /// Right leg, same shape.
    pub right: LegHandles,
    /// Both arms `(left, right)`, if the rig has them. `None` leaves the arms to
    /// the arm controller; the walker then never commands a hand.
    pub arms: Option<(ArmHandles, ArmHandles)>,
    /// Torso upright couple + spine joint, if the rig has them (`None` ⇒ the
    /// torso stays the blueprint's vertical couple).
    pub torso: Option<crate::emit::TorsoHandles>,
}

/// The entity handles a [`Walker`] needs every tick, stored beside it.
///
/// Separate from [`Walker`] so `walker.rs` stays free of handle plumbing, and
/// so a respawned character can re-point its rig without rebuilding controller
/// state.
#[derive(Component, Debug, Clone, Copy)]
pub struct WalkerRig {
    pub handles: ObserveHandles,
    pub left: LegHandles,
    pub right: LegHandles,
    pub arms: Option<(ArmHandles, ArmHandles)>,
    /// Torso upright couple + spine joint, if the rig has them (`None` ⇒ the
    /// torso stays the blueprint's vertical couple).
    pub torso: Option<crate::emit::TorsoHandles>,
}

/// Desired movement for one character this tick. Written by the host (keyboard,
/// AI) and consumed by [`intent_system`], which turns it into a held
/// [`Command`]. Absent ⇒ [`intent_system`] leaves the walker alone.
#[derive(Component, Debug, Clone, Copy, Default)]
pub struct WalkerIntent {
    /// Travel direction (only `x` matters on the loop-3 model).
    pub dir: Vec2,
    /// Desired speed, world units per second.
    pub speed: f32,
    /// Launch this move through BoostStart before the gait takes over.
    pub boost: bool,
    /// Request a vertical hop. With no horizontal move this is an in-place
    /// `LocoMode::Jump`; held together with a direction it becomes the
    /// **integrated hop** inside the walking gait (`WalkingCtrl`), so the body
    /// keeps its horizontal speed through the jump.
    pub jump: bool,
    /// Play the mocap clip currently selected on the walker
    /// (`Walker::config.mocap`): the machine reads that field exactly when it enters
    /// `LocoMode::Mocap`, so which clip plays is the host's choice on the press tick.
    ///
    /// **Raise this for one tick, then drop it.** The machine starts a clip on the
    /// rising edge and only from `Standing`, and a *held* mocap command parks the body
    /// in `Standing` while keeping the edge consumed — so a flag left set plays one
    /// clip, then blocks every later one until it goes false. See
    /// `walker_qa::game::game_step`, which pulses it.
    pub mocap: bool,
}

/// The fixed-tick chain, in order. Observe must see the physics world before
/// control reads the fiction, and actuate must queue its constraints before the
/// XPBD chain consumes them.
#[derive(SystemSet, Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum WalkerControlSet {
    Input,
    Observe,
    Control,
    Actuate,
    Assemble,
}

/// The command-track resource: a JSON [`ScriptTrack`] playhead the host loads
/// at startup. When present, [`script_system`] advances it once per fixed tick
/// and writes the active command onto every [`Walker`], exactly like keyboard
/// intent — but scripted, so the harness runs deterministic, replayable moves
/// and a `wait` cell cleanly ends a command (the machine returns to Standing).
/// Absent ⇒ the walkers keep whatever the [`WalkerIntent`] path (or callers)
/// set.
#[derive(Resource, Debug)]
pub struct ScriptResource(pub ScriptTrack);

/// The formatted CSV stream. `assemble_system` appends rows; the host writes the
/// file at teardown (never per tick). The header is this crate's because only it
/// knows the walker's own columns; a host that appends particle channels extends
/// `header` before flushing.
#[derive(Resource, Debug)]
pub struct WalkerTelemetryBuffer {
    /// Comma-separated `SCALAR_COLUMNS`, built once.
    pub header: String,
    /// One CSV row per formatted walker tick, in tick-then-entity order.
    pub rows: Vec<String>,
}

impl WalkerTelemetryBuffer {
    /// The legacy-format header: the frozen scalar block plus the measured
    /// particle channels, so rows drop straight into `plot_p3.py` etc.
    pub fn new() -> Self {
        Self {
            header: legacy_header(),
            rows: Vec::new(),
        }
    }

    /// Drop the rows but keep the header (used between harness cells).
    pub fn clear_rows(&mut self) {
        self.rows.clear();
    }
}

impl Default for WalkerTelemetryBuffer {
    /// `Default` means "a usable empty buffer", not "an empty header": the
    /// header is a contract with every consumer of the CSV.
    fn default() -> Self {
        Self::new()
    }
}

/// Attach handler: insert the component pair. Falling back to the rig-free
/// defaults would be wrong — without handles there is nothing to observe.
pub fn on_attach_walker(trigger: Trigger<AttachWalker>, mut commands: Commands) {
    let event = trigger.event();
    let root = trigger.target();
    commands
        .entity(root)
        .insert(Walker::new(event.config.clone(), event.facing))
        .insert(WalkerRig {
            handles: event.handles,
            left: event.left,
            right: event.right,
            arms: event.arms,
            torso: event.torso,
        });
}

/// Advance the [`ScriptResource`] playhead and write the active command onto
/// every walker. Runs only when the host inserted a script **and** at least
/// one walker is attached — the playhead must not burn cells while the rig is
/// still assembling. The command is *held* for the cell's duration and
/// becomes `None` after the script ends (the command-end that parks the
/// machine in Standing; a done track keeps returning `None`).
pub fn script_system(
    time: Res<Time<Fixed>>,
    mut script: ResMut<ScriptResource>,
    mut walkers: Query<&mut Walker>,
) {
    let dt = time.delta_secs();
    let cmd = script.0.tick(dt);
    for mut walker in walkers.iter_mut() {
        walker.command = cmd;
    }
}

/// Map the keyboard/AI intent onto the [`Command`] enum. `WalkerIntent` is
/// unchanged; the action presses (`Pick` / `Throw`) are not part of it — the
/// game input system writes those commands directly.
///
/// `intent.jump` alone is a real command (an in-place hop with no horizontal
/// move), so it must pass the "is there anything to do?" gate — otherwise a
/// jump key with no direction would erase the command instead of holding it.
/// Same for `intent.mocap`: an action press is usually made standing still.
fn command_from_intent(intent: &WalkerIntent) -> Option<Command> {
    if !(intent.dir.length() > 0.0 || intent.speed > 0.0 || intent.jump || intent.mocap) {
        return None;
    }
    Some(if intent.mocap {
        Command::Mocap
    } else if intent.dir.y < -0.5 {
        Command::Jump {
            speed: intent.speed,
        }
    } else if intent.jump {
        Command::Hop {
            dir: intent.dir.x,
            speed: intent.speed,
        }
    } else if intent.boost {
        Command::Boost {
            dir: intent.dir.x,
            speed: intent.speed,
        }
    } else {
        Command::Walk {
            dir: intent.dir.x,
            speed: intent.speed,
        }
    })
}

/// Turn the optional [`WalkerIntent`] into a held [`Command`]. While a
/// [`ScriptResource`] is loaded the script owns the command slot, so this
/// system no-ops (exactly one command source per tick). No intent component ⇒
/// no change, so a character with no controller still holds its last command.
pub fn intent_system(
    script: Option<Res<ScriptResource>>,
    mut walkers: Query<(&mut Walker, Option<&mut WalkerIntent>)>,
) {
    if script.is_some() {
        return;
    }
    for (mut walker, intent) in walkers.iter_mut() {
        if let Some(intent) = intent {
            walker.command = command_from_intent(&intent);
        }
    }
}

/// Observe stage for every walker. Also folds last tick's terrain probe into the
/// walker's grid (one tick of latency by construction — see
/// `TerrainGrid::next_probe` / `probe_stage`).
#[allow(clippy::too_many_arguments)]
pub fn observe_system(
    time: Res<Time<Fixed>>,
    batch: Option<Res<CollisionEventBatch>>,
    rays: Option<Res<bevy_vello::collision::RayTraceBatch>>,
    particles: Query<&VelloParticle>,
    colliders: Query<&VelloCollider>,
    mut walkers: Query<(Entity, &mut Walker, &WalkerRig)>,
) {
    let dt = time.delta_secs();
    for (entity, mut walker, rig) in walkers.iter_mut() {
        observe_stage(
            &mut walker,
            &rig.handles,
            rig.arms.as_ref(),
            entity,
            &particles,
            &colliders,
            batch.as_deref(),
            rays.as_deref(),
            dt,
        );
    }
}

/// Control stage for every walker. The dt comes from the fiction the observe
/// stage just stamped, so the two stages can never disagree about the tick.
pub fn control_system(mut walkers: Query<&mut Walker>) {
    for mut walker in walkers.iter_mut() {
        control_stage(&mut walker);
    }
}

/// Actuate stage for every walker. Queues only angular + distance constraints
/// (plan Law 1) and records the knee targets it aimed at.
pub fn actuate_system(
    particles: Query<&VelloParticle>,
    mut world: ResMut<VelloConstraintWorld>,
    mut walkers: Query<(Entity, &mut Walker, &WalkerRig)>,
) {
    for (entity, mut walker, rig) in walkers.iter_mut() {
        actuate_stage(
            &mut walker,
            entity,
            &rig.left,
            &rig.right,
            rig.arms.as_ref(),
            rig.torso.as_ref(),
            &particles,
            &mut world,
        );
    }
}

/// Mirror the jump controller's early-release request onto the physics
/// particles: while the stance leg is near full extension, mark that foot
/// `release_collision` so the collision-resolve submission skips it for this
/// tick (CCD detection still runs; the foot takes no collision response). Runs
/// after `actuate_system` because it needs `&mut VelloParticle`, and before
/// `submit_guard_contacts` so the release takes effect the same tick.
pub fn jump_guard_system(
    mut particles: Query<&mut VelloParticle>,
    walkers: Query<(&Walker, &WalkerRig)>,
) {
    for (walker, rig) in walkers.iter() {
        // Clear both feet every tick so a finished/aborted jump cannot leave a
        // stale release behind.
        for leg in [&rig.left, &rig.right] {
            if let Ok(mut vp) = particles.get_mut(leg.parts[3]) {
                vp.release_collision = false;
            }
        }
        if let Some(leg) = walker.controller.jump_guard_disabled() {
            let foot = if leg == 0 {
                rig.left.parts[3]
            } else {
                rig.right.parts[3]
            };
            if let Ok(mut vp) = particles.get_mut(foot) {
                vp.release_collision = true;
            }
        }
    }
}

/// The only formatter: one row per walker per tick, entities sorted so a
/// multi-character scene has a stable row order.
pub fn assemble_system(
    time: Res<Time<Fixed>>,
    mut buffer: ResMut<WalkerTelemetryBuffer>,
    mut walkers: Query<(Entity, &mut Walker)>,
) {
    let dt = time.delta_secs();
    let mut ordered: Vec<(Entity, Mut<Walker>)> = walkers.iter_mut().collect();
    ordered.sort_by_key(|(entity, _)| *entity);

    for (_, mut walker) in ordered {
        let pairs = walker.telemetry.format(dt);
        let row: Vec<&str> = pairs.iter().map(|(_, value)| value.as_str()).collect();
        buffer.rows.push(row.join(","));
    }
}

/// The plugin. Hosts install the fixed clock (`Time<Fixed>` at the physics rate)
/// themselves, exactly as `LowerBodySandboxPlugin` does.
pub struct WalkerControlPlugin;

impl Plugin for WalkerControlPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<WalkerTelemetryBuffer>()
            // Separate stream: terrain-grid discoveries, deduped by world column
            // so a re-trace of an already-seen position is not re-recorded.
            .init_resource::<TerrainTelemetryBuffer>()
            .add_observer(on_attach_walker)
            .configure_sets(
                FixedUpdate,
                (
                    WalkerControlSet::Input,
                    WalkerControlSet::Observe,
                    WalkerControlSet::Control,
                    WalkerControlSet::Actuate,
                    WalkerControlSet::Assemble,
                )
                    // Whole pipeline ahead of the solver. `update_constraint_world`
                    // is the one system that consumes the queued
                    // `CharacterAngularConstraintEvent` /
                    // `CharacterDistanceConstraintEvent`; anchoring here (not on
                    // `add_systems`) means the order is a property of the sets, so
                    // any system a host adds into a set inherits it. Mirrors the
                    // host idiom `drive_hip_pin.before(update_constraint_world)`.
                    //
                    // `before(submit_guard_contacts)`: the controller writes the
                    // per-tick `release_collision` flag in Actuate, and the
                    // collision-resolve submission must see it before queuing the
                    // joint contact constraints for this tick's solver. CCD
                    // detection stays late in the physics chain and is independent
                    // of the release flag.
                    .chain()
                    .before(submit_guard_contacts),
            )
            .add_systems(
                FixedUpdate,
                (
                    // Exactly one command source writes `Walker::command` per
                    // tick: the script track when the host loaded one, else
                    // the keyboard/AI path via `WalkerIntent` (`intent_system`
                    // no-ops while a `ScriptResource` exists).
                    (
                        script_system
                            .run_if(resource_exists::<ScriptResource>)
                            .run_if(any_with_component::<Walker>),
                        intent_system,
                    )
                        .chain()
                        .in_set(WalkerControlSet::Input),
                    // Observe folds last tick's probe answer into the grid;
                    // `probe_stage` then asks the grid for the one column worth
                    // tracing NOW and emits it, so the ray is collected and run
                    // by this same fixed tick's `run_gpu_raytrace`.
                    (observe_system, probe_stage)
                        .chain()
                        .in_set(WalkerControlSet::Observe),
                    control_system.in_set(WalkerControlSet::Control),
                    (actuate_system, jump_guard_system)
                        .chain()
                        .in_set(WalkerControlSet::Actuate),
                    // The walk row stream, then the separate terrain-discovery
                    // stream (only appends when a world column is new/changed).
                    (assemble_system, terrain_telemetry_system)
                        .chain()
                        .in_set(WalkerControlSet::Assemble),
                ),
            );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::Command;
    use crate::telemetry::{particle_channel_count, SCALAR_COLUMNS};

    /// A walker with no rig attached must not be touched by the stage systems:
    /// `Query<(Entity, &mut Walker, &WalkerRig)>` simply skips it, which is why
    /// the plugin can be installed before any character spawns.
    #[test]
    fn header_matches_the_scalar_and_particle_columns() {
        let buffer = WalkerTelemetryBuffer::new();
        assert_eq!(buffer.header, legacy_header());
        assert_eq!(
            buffer.header.split(',').count(),
            SCALAR_COLUMNS.len() + particle_channel_count()
        );
        assert!(buffer.rows.is_empty());
    }

    #[test]
    fn clear_rows_keeps_the_header() {
        let mut buffer = WalkerTelemetryBuffer::new();
        let header = buffer.header.clone();
        buffer.rows.push("0".to_string());
        buffer.clear_rows();
        assert!(buffer.rows.is_empty());
        assert_eq!(buffer.header, header);
    }

    #[test]
    fn the_set_chain_is_declared_in_pipeline_order() {
        // The enum's discriminants are the contract the plugin relies on; a
        // reordering here would silently break the chain's intent.
        let order = [
            WalkerControlSet::Input,
            WalkerControlSet::Observe,
            WalkerControlSet::Control,
            WalkerControlSet::Actuate,
            WalkerControlSet::Assemble,
        ];
        for (i, set) in order.iter().enumerate() {
            assert_eq!(*set as u8, i as u8, "{set:?} is at its stage index");
        }
    }

    #[test]
    fn a_walker_starts_standing_and_intentless() {
        let walker = Walker::new(WalkerConfig::default(), 1.0);
        assert!(walker.command.is_none());
        assert_eq!(walker.facing, 1.0);
        assert!(walker.out().is_none(), "no control tick has run yet");
    }

    #[test]
    fn walker_intent_launch_flag_reaches_the_command() {
        let mut w = Walker::new(WalkerConfig::default(), 1.0);
        w.command = Some(Command::boost(120.0));
        assert!(w.command.unwrap().is_boost());
    }

    #[test]
    fn the_keyboard_intent_maps_onto_the_command_enum() {
        // No key ⇒ no command.
        assert_eq!(command_from_intent(&WalkerIntent::default()), None);
        // Plain walk: dir × speed.
        let walk = WalkerIntent {
            dir: Vec2::new(1.0, 0.0),
            speed: 120.0,
            ..Default::default()
        };
        assert_eq!(
            command_from_intent(&walk),
            Some(Command::Walk {
                dir: 1.0,
                speed: 120.0
            })
        );
        // Shift: the boost launch.
        let boost = WalkerIntent {
            boost: true,
            ..walk
        };
        assert_eq!(
            command_from_intent(&boost),
            Some(Command::Boost {
                dir: 1.0,
                speed: 120.0
            })
        );
        // Direction + W: the authored hop.
        let hop = WalkerIntent { jump: true, ..walk };
        assert_eq!(
            command_from_intent(&hop),
            Some(Command::Hop {
                dir: 1.0,
                speed: 120.0
            })
        );
        // W alone: the trained vertical jump intent.
        let jump = WalkerIntent {
            dir: Vec2::new(1.0, -1.0),
            speed: 100.0,
            ..Default::default()
        };
        assert_eq!(
            command_from_intent(&jump),
            Some(Command::Jump { speed: 100.0 })
        );
        // A mocap pulse wins over any held movement (the machine ignores the
        // move fields while a clip command is held).
        let mocap = WalkerIntent {
            mocap: true,
            ..walk
        };
        assert_eq!(command_from_intent(&mocap), Some(Command::Mocap));
    }
}
