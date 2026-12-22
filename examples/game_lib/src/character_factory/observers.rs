use std::f32::consts::PI;

use bevy::{ecs::intern::Interned, platform::collections::HashMap, prelude::*};

// ---------------------------------------------------------------------------
// Payload component for delayed detach
// ---------------------------------------------------------------------------

/// Payload attached to a delayed-event entity. When the timer fires,
/// [`on_delayed_detach`] writes a [`ChannelMessage<Detach>`] targeting
/// the original body-part entity.
#[derive(Component)]
pub struct DelayedDetachPayload {
    pub character: Entity,
    pub part: Entity,
}

/// Payload attached to a delayed-event entity. When the timer fires,
/// [`on_delayed_character_death`] performs the whole-character teardown
/// (detaching every body part from one another).
#[derive(Component)]
pub struct DelayedDeathPayload {
    pub root: Entity,
}

/// Delay (in seconds) between the killing blow and the whole-character
/// teardown. Giving the XPBD solver a few frames lets it propagate the
/// killing blow's momentum through the *intact* skeleton constraint network,
/// so the entire body flies apart instead of only the directly-struck part.
pub const CHARACTER_DEATH_DETACH_DELAY: f32 = 0.1;

// ---------------------------------------------------------------------------
// Body-part observers: 3 observers attached to each body-part entity
// ---------------------------------------------------------------------------

/// Observer on [`Trigger<Die>`] for a body part that is NOT yet detached
/// (first hit). Spawns a [`DelayedEvent`] entity that will later write a
/// [`ChannelMessage<Detach>`], giving a visual flying-off effect before
/// the part becomes a free physics body with Health(1) + Detached.
pub fn on_bodypart_first_hit(
    trigger: Trigger<Die>,
    mut commands: Commands,
    part_query: Query<&Connectivity>,
) {
    let part_entity = trigger.target();

    // Look up the character root from Connectivity (still present on first hit).
    let Ok(connectivity) = part_query.get(part_entity) else {
        return;
    };
    let character = connectivity.character;

    // Spawn a delayed-event entity that will write ChannelMessage<Detach>
    // after 0.05s, mirroring the delayed-unregister logic that was previously
    // in on_collision_bullet.
    commands
        .spawn((
            DelayedEvent::new(0.05),
            DelayedDetachPayload {
                character,
                part: part_entity,
            },
        ))
        .observe(on_delayed_detach);
}

/// Observer on [`Trigger<Die>`] for a body part that IS already detached
/// (second hit). Despawns the entity.
///
/// NOTE: Observer system params do NOT filter execution — this function runs
/// for EVERY Trigger<Die> on the entity. We must explicitly check for the
/// Detached marker before despawning.
pub fn on_bodypart_second_hit(
    trigger: Trigger<Die>,
    mut commands: Commands,
    detached_q: Query<(), With<Detached>>,
) {
    if detached_q.get(trigger.target()).is_err() {
        return; // Not detached — this is a first hit, skip.
    }
    commands.entity(trigger.target()).despawn();
}

/// Observer on [`Trigger<Detach>`] for a body part. Inserts [`Health`]`{1,1}`
/// and the [`Detached`] marker, making it a free physics body that can be
/// killed with a second hit.
pub fn on_bodypart_detach(trigger: Trigger<Detach>, mut commands: Commands) {
    let part_entity = trigger.target();
    commands
        .entity(part_entity)
        .insert((Health::new(1.0), Detached));
}

/// Observer on [`DelayedEventTrigger`]: writes a [`ChannelMessage<Detach>`]
/// via [`EventWriter`] so the `process_channel_system<Detach>` can dispatch
/// it in the correct schedule order.
pub fn on_delayed_detach(
    trigger: Trigger<DelayedEventTrigger>,
    q: Query<&DelayedDetachPayload>,
    mut writer: EventWriter<ChannelMessage<Detach>>,
) {
    let Ok(payload) = q.get(trigger.target()) else {
        return;
    };
    // The delayed-event entity is about to be despawned by tick_delayed_events,
    // but we still have access to its components during the observer call.
    writer.write(ChannelMessage {
        target: payload.part, // the original body-part entity
        payload: Detach {
            character: payload.character,
        },
    });
}

// ---------------------------------------------------------------------------
// Whole-character death: free body parts when TotalHealth hits zero
// ---------------------------------------------------------------------------

/// Observer on [`Trigger<Die>`] for the **character root**.
///
/// Fired when [`crate::damage::TotalHealth`] drops to zero (via
/// [`crate::damage::resolve`] writing `ChannelMessage<Die>` on the root).
///
/// Rather than tearing the character apart on the very frame of the killing
/// blow, this defers the teardown by [`CHARACTER_DEATH_DETACH_DELAY`] seconds
/// (mirroring the cut-damage `DelayedEvent` detach pattern). That gives the
/// physics solver a chance to propagate the last hit's momentum through the
/// intact skeleton, so the *whole* body flies apart — not just the part that
/// took the killing blow.
pub fn on_character_root_death(trigger: Trigger<Die>, mut commands: Commands) {
    let root_entity = trigger.target();

    commands
        .spawn((
            DelayedEvent::new(CHARACTER_DEATH_DETACH_DELAY),
            DelayedDeathPayload { root: root_entity },
        ))
        .observe(on_delayed_character_death);
}

/// Deferred whole-character teardown: detaches every body part from the
/// character so they become independent, free-falling physics bodies, and
/// dissolves the skeleton (connection particles + joints) that previously
/// bound them together.
pub fn on_delayed_character_death(
    trigger: Trigger<DelayedEventTrigger>,
    q: Query<&DelayedDeathPayload>,
    mut commands: Commands,
    root_q: Query<&ConnectivityRoot>,
    collider_q: Query<(), With<VelloCollider>>,
    particle_q: Query<(), With<VelloParticle>>,
) {
    let Ok(payload) = q.get(trigger.target()) else {
        return;
    };
    let root_entity = payload.root;

    // 1. Enumerate the body-part entities from the root's connectivity map.
    let parts: Vec<Entity> = match root_q.get(root_entity) {
        Ok(root) => root.parts.values().copied().collect(),
        Err(_) => return, // Already torn down (e.g. a second Die); nothing to detach.
    };

    // 2. Free every body part. Colliders keep their global soft-body frame (so
    //    they fall under gravity); skeleton particles are despawned to dissolve.
    for part in parts {
        let Ok(mut entity_cmd) = commands.get_entity(part) else {
            continue; // Already despawned (e.g. propaged joint despawn).
        };
        if collider_q.contains(part) {
            // Remove Connectivity -> becomes a standalone free soft body. The
            // on_remove_connectivity hook drops it from ConnectivityRoot.parts and
            // auto-despawns any connected joints (death_propegate).
            entity_cmd.remove::<Connectivity>();
        } else if particle_q.contains(part) {
            entity_cmd.despawn();
        }
        // Remaining entries are VelloJoints: despawned via Connectivity
        // propagation or left for the root despawn step below.
    }

    // 3. Safety-empty the root part map so on_remove_connectivity_root (which
    //    despawns every entry) has nothing to despawn, protecting freed colliders.
    if let Ok(mut cmd) = commands.get_entity(root_entity) {
        cmd.insert(ConnectivityRoot::default());
    }

    // 4. Retire the root. Removing VelloCharacterPhysicsRoot triggers
    //    remove_group; despawning cleans up remaining joints/particles/controllers.
    if let Ok(mut cmd) = commands.get_entity(root_entity) {
        cmd.despawn();
    }
}
use bevy_vello::{
    collision::{path_to_ccw_quad_path, VELLO_COLLISION_COOL_DOWN_TIME},
    integrations::physics::{VelloCharacterPhysicsRoot, VelloJoint, VelloParticle},
    VelloCollider, VelloScene, VelloSceneBundle,
};
use vello::{
    kurbo::{self, Affine, BezPath, Shape},
    peniko::{self, GlowColor},
};
use vello_physics::{
    collision_response::Particle, generate_uvs, soft_body_connection::ConnectionInitConfig,
    ArmControllerConfig, CollisionConstraintConfig, ConnectionConstraintInitConfig,
    SoftBodyInitConfig, SPINE_FRAME_PARTICLES_COUNT,
};

use crate::{
    character::{
        Connectivity, ConnectivityRoot, IkMode, LeftArmController, LeftLegController, LimbConfig,
        RightArmController, RightLegController, SpineConfig, SpineController, StringPool,
    },
    character_asset::{
        BlueprintCharacterAsset, BlueprintCharacterAssetManager, ColliderData, SvgCharacterAsset,
        SvgCharacterAssetManager,
    },
    character_factory::{CharacterPartEvent, CharacterRoot},
    damage::{
        components::{Damageable, PartKind},
        TotalHealth,
    },
    death_channel::{channel::ChannelMessage, components::Detached, Detach},
    decorations::{
        bake_authored_decoration, spawn_decoration, spawn_health_decoration, HealthDecoration,
        HealthDecorations,
    },
    health::{Die, Health},
    utility::{DelayedEvent, DelayedEventTrigger},
    weapons::{observer::on_collision_character, MeleeWeapon},
};

// ---------------------------------------------------------------------------
// System 1: Spawn everything EXCEPT Connectivity
// ---------------------------------------------------------------------------

/// Spawns colliders, particles, and joints from [`CharacterPartEvent`] events.
///
/// Colliders, particles, and registered parts get their [`Connectivity`] component
/// attached here (via deferred commands). Joints get their [`Connectivity`] in
/// [`add_connectivity_to_parts`] (System 2), which runs after commands are flushed
/// so that all entities exist and have their `Connectivity` when back-references
/// are added.
pub fn spawn_character_parts(
    mut events: EventReader<CharacterPartEvent>,
    mut commands: Commands,
    string_pool: ResMut<StringPool>,
    mut root_query: Query<&mut ConnectivityRoot>,
) {
    let event_vec: Vec<&CharacterPartEvent> = events.read().collect();

    // ── Pass 1: Spawn colliders and particles ──────────────────────────
    for event in &event_vec {
        match event {
            CharacterPartEvent::AddCollider {
                character,
                path_id,
                svg_path,
                rect,
                inv_mass,
                soft_body_config,
                collision_config,
                transform,
            } => {
                info!("[spawn] spawning collider '{path_id}' for character {character:?}");
                let collider_entity = spawn_collider(
                    &mut commands,
                    svg_path,
                    rect,
                    *inv_mass,
                    soft_body_config.clone(),
                    collision_config.clone(),
                    transform,
                );
                let name = string_pool.pool.intern(path_id);
                commands
                    .entity(collider_entity)
                    .insert(Connectivity::new(*character, true, name));
                if let Ok(mut root) = root_query.get_mut(*character) {
                    root.parts.insert(name, collider_entity);
                }
            }
            CharacterPartEvent::AddParticle {
                character,
                path_id,
                particle,
            } => {
                info!("[spawn] spawning particle '{path_id}' for character {character:?}");
                let particle_entity = commands
                    .spawn(VelloParticle::new(*particle, *character))
                    .id();
                let name = string_pool.pool.intern(path_id);
                commands
                    .entity(particle_entity)
                    .insert(Connectivity::new(*character, true, name));
                if let Ok(mut root) = root_query.get_mut(*character) {
                    root.parts.insert(name, particle_entity);
                }
            }
            CharacterPartEvent::RegisterPart {
                character,
                entity,
                path_id,
            } => {
                info!("[spawn] registering existing entity {entity:?} as '{path_id}'");
                let name = string_pool.pool.intern(path_id);
                commands
                    .entity(*entity)
                    .insert(Connectivity::new(*character, true, name));
                if let Ok(mut root) = root_query.get_mut(*character) {
                    root.parts.insert(name, *entity);
                }
            }
            _ => {}
        }
    }

    // ── Pass 2: Spawn joints ───────────────────────────────────────────
    for event in &event_vec {
        let CharacterPartEvent::AddJoint {
            character,
            path_id,
            config,
        } = event
        else {
            continue;
        };
        info!("[spawn] spawning joint '{path_id}' for character {character:?}");
        let Ok(root) = root_query.get(*character) else {
            warn!("[spawn] AddJoint: character {character:?} has no ConnectivityRoot");
            continue;
        };
        let resolve = |name: &str| -> Option<Entity> {
            let interned = string_pool.pool.intern(name);
            root.parts.get(&interned).copied()
        };
        let resolved_config = match config {
            ConnectionConstraintInitConfig::Bilinear(a, b, c, uv) => {
                let Some(pa) = resolve(a) else {
                    warn!("[spawn] AddJoint: character missing part '{a}' for joint '{path_id}'");
                    continue;
                };
                let Some(pb) = resolve(b) else {
                    warn!("[spawn] AddJoint: character missing part '{b}' for joint '{path_id}'");
                    continue;
                };
                ConnectionConstraintInitConfig::Bilinear(pa, pb, *c, *uv)
            }
            ConnectionConstraintInitConfig::Distance(a, b, c) => {
                let Some(pa) = resolve(a) else {
                    warn!("[spawn] AddJoint: character missing part '{a}' for joint '{path_id}'");
                    continue;
                };
                let Some(pb) = resolve(b) else {
                    warn!("[spawn] AddJoint: character missing part '{b}' for joint '{path_id}'");
                    continue;
                };
                ConnectionConstraintInitConfig::Distance(pa, pb, *c)
            }
            ConnectionConstraintInitConfig::Angular(a, b, c, d, max_angle) => {
                let Some(pa) = resolve(a) else {
                    warn!("[spawn] AddJoint: character missing part '{a}' for joint '{path_id}'");
                    continue;
                };
                let Some(pb) = resolve(b) else {
                    warn!("[spawn] AddJoint: character missing part '{b}' for joint '{path_id}'");
                    continue;
                };
                let Some(pc) = resolve(c) else {
                    warn!("[spawn] AddJoint: character missing part '{c}' for joint '{path_id}'");
                    continue;
                };
                ConnectionConstraintInitConfig::Angular(pa, pb, pc, *d, *max_angle)
            }
            ConnectionConstraintInitConfig::Upright(a, b, c) => {
                let Some(pa) = resolve(a) else {
                    warn!("[spawn] AddJoint: character missing part '{a}' for joint '{path_id}'");
                    continue;
                };
                let Some(pb) = resolve(b) else {
                    warn!("[spawn] AddJoint: character missing part '{b}' for joint '{path_id}'");
                    continue;
                };
                ConnectionConstraintInitConfig::Upright(pa, pb, *c)
            }
        };
        let joint_entity = commands
            .spawn(VelloJoint::new(resolved_config, *character))
            .id();
        let joint_name = string_pool.pool.intern(path_id);
        if let Ok(mut root) = root_query.get_mut(*character) {
            root.parts.insert(joint_name, joint_entity);
        }
    }
}

// ---------------------------------------------------------------------------
// System 2: Add Connectivity to joints spawned in System 1
// ---------------------------------------------------------------------------

/// Attaches [`Connectivity`] to joints spawned by [`spawn_character_parts`].
/// Because commands are flushed between systems, all colliders, particles, and
/// registered parts already have their [`Connectivity`] component (inserted in
/// System 1), so back-references from those entities to the joint work correctly.
///
/// Joints get `death_propegate: false` and their `Connectivity.parts` is populated
/// with the entities referenced in their [`VelloJoint.init_config`].
pub fn add_connectivity_to_parts(
    mut commands: Commands,
    mut root_query: Query<(Entity, &mut ConnectivityRoot)>,
    joint_query: Query<&VelloJoint>,
    mut connectivity_query: Query<&mut Connectivity>,
) {
    for (character_entity, mut root) in root_query.iter_mut() {
        // Collect joint entries that lack Connectivity.
        let entries: Vec<(Interned<str>, Entity)> = root
            .parts
            .iter()
            .filter(|(_, &entity)| {
                joint_query.contains(entity) && !connectivity_query.contains(entity)
            })
            .map(|(name, &entity)| (*name, entity))
            .collect();

        for (name, entity) in entries {
            let Ok(joint) = joint_query.get(entity) else {
                continue;
            };
            let connected = connected_entities_from_config(&joint.init_config);
            let mut connectivity = Connectivity::new(character_entity, false, name);
            for &e in &connected {
                connectivity.parts.insert(e);
            }
            commands.entity(entity).insert(connectivity);

            // Add back-references from connected entities to this joint.
            // These entities already have Connectivity (inserted in System 1).
            for &e in &connected {
                if let Ok(mut conn) = connectivity_query.get_mut(e) {
                    conn.parts.insert(entity);
                }
            }
        }
    }
}

/// Extract all entity handles from a [`ConnectionConstraintInitConfig<Entity>`].
fn connected_entities_from_config(config: &ConnectionConstraintInitConfig<Entity>) -> Vec<Entity> {
    match config {
        ConnectionConstraintInitConfig::Bilinear(a, b, _, _) => vec![*a, *b],
        ConnectionConstraintInitConfig::Distance(a, b, _) => vec![*a, *b],
        ConnectionConstraintInitConfig::Angular(a, b, c, _, _) => vec![*a, *b, *c],
        ConnectionConstraintInitConfig::Upright(a, b, _) => vec![*a, *b],
    }
}

// ---------------------------------------------------------------------------
// System 3: Handle UnregisterPart
// ---------------------------------------------------------------------------

/// Handles [`CharacterPartEvent::UnregisterPart`] events.
///
/// Uses the [`Connectivity`] component's `parts` set (which contains
/// back-references to dependent joints, added in
/// [`add_connectivity_to_parts`]) to find and despawn joints before
/// removing `Connectivity` from the unregistered entity.
///
/// The `on_remove_connectivity` observer then cleans up the
/// [`ConnectivityRoot`] entry automatically.
pub fn handle_unregister_part(
    mut events: EventReader<CharacterPartEvent>,
    mut commands: Commands,
    root_query: Query<&ConnectivityRoot>,
    connectivity_query: Query<&Connectivity>,
) {
    for event in events.read() {
        let CharacterPartEvent::UnregisterPart { character, part } = event else {
            continue;
        };
        info!("[unregister] looking up '{part:?}' on character {character:?}");

        let Ok(connectivity) = connectivity_query.get(*part) else {
            warn!(
                "[unregister] part entity {part:?} no longer has Connectivity (already unregistered or despawned?); skipping"
            );
            continue;
        };
        let interned = connectivity.name;
        let entity = match root_query.get(*character) {
            Ok(root) => match root.parts.get(&interned) {
                Some(e) => *e,
                None => {
                    warn!("[unregister] character {character:?} has no part '{part:?}'");
                    continue;
                }
            },
            Err(_) => {
                warn!("[unregister] character {character:?} has no ConnectivityRoot");
                continue;
            }
        };

        // Remove Connectivity from the entity so it becomes a free physics body.
        // The on_remove_connectivity observer will clean up ConnectivityRoot.
        // NOTE: This runs AFTER process_channel_system<Die> so the Die observer
        // (on_bodypart_first_hit) still sees Connectivity.
        if let Ok(mut entity_cmd) = commands.get_entity(entity) {
            entity_cmd.remove::<Connectivity>();
        } else {
            warn!("[unregister] entity {entity:?} not found");
        }
    }
}

// ---------------------------------------------------------------------------
// Helper: spawn_collider
// ---------------------------------------------------------------------------

fn spawn_collider(
    commands: &mut Commands,
    svg_path: &BezPath,
    rect: &kurbo::Rect,
    inv_mass: f32,
    soft_body_config: SoftBodyInitConfig,
    collision_config: CollisionConstraintConfig,
    transform: &Transform,
) -> Entity {
    let shape = path_to_ccw_quad_path(svg_path);
    let mut scene = VelloScene::default();
    scene.fill(
        peniko::Fill::NonZero,
        kurbo::Affine::default(),
        peniko::Color::rgba(0.0, 1.0, 0.0, 0.7),
        None,
        &shape,
    );
    let translation = transform.translation;
    commands
        .spawn((
            VelloSceneBundle {
                scene,
                transform: Transform {
                    translation: Vec3::new(translation.x, translation.y, 0.0),
                    ..Default::default()
                },
                ..Default::default()
            },
            VelloCollider::new(
                &shape,
                None,
                rect,
                Vec2::ZERO,
                peniko::Brush::SolidGlow(GlowColor {
                    color: peniko::Color::PINK,
                    glow: 1.0,
                }),
                inv_mass,
                true,
                None,
                Some(soft_body_config),
                Some(collision_config),
                bevy_vello::collision::CollisionLayer::Player,
                *transform,
                VELLO_COLLISION_COOL_DOWN_TIME,
            ),
            Damageable::part(2.0, PartKind::NonVital, 1.0),
        ))
        .id()
}

// ---------------------------------------------------------------------------
// assemble_character (unchanged)
// ---------------------------------------------------------------------------

pub fn assemble_character(
    trigger: Trigger<OnAdd, CharacterRoot>,
    mut commands: Commands,
    query: Query<(&CharacterRoot, &Transform)>,
    svg_manager: Res<SvgCharacterAssetManager>,
    blueprint_manager: Res<BlueprintCharacterAssetManager>,
    svg_assets: Res<Assets<SvgCharacterAsset>>,
    blueprint_assets: Res<Assets<BlueprintCharacterAsset>>,
    string_pool: ResMut<StringPool>,
) {
    let root_entity = trigger.target();
    let (config, transform) = query.get(root_entity).unwrap();
    let affine = transform_to_affine(transform);
    let apply_transform_to_particle = |p: &mut Particle| {
        let point = kurbo::Point::new(p.pos.x as f64, p.pos.y as f64);
        let result = affine * point;
        p.pos = Vec2::new(result.x as f32, result.y as f32);
    };
    let Some(blueprint_handle) = blueprint_manager.get_index_from_name(&config.blueprint_asset_id)
    else {
        warn!(
            "could not found character blueprint asset {:?}",
            config.blueprint_asset_id
        );
        return;
    };
    let Some(svg_handle) = svg_manager.get_index_from_name(&config.svg_asset_id) else {
        warn!(
            "could not found character svg asset {:?}",
            config.svg_asset_id
        );
        return;
    };
    let blueprint = blueprint_assets.get(blueprint_handle.id()).unwrap();
    let svgs = svg_assets.get(svg_handle.id()).unwrap();
    let mut character_connectivity = ConnectivityRoot::default();
    let mut colliders_particle_entity: HashMap<String, (Entity, Connectivity)> = HashMap::new();
    let mut collider_aabb: HashMap<String, kurbo::Rect> = HashMap::new();
    for item in blueprint.data.colliders.iter() {
        let Some(collider) = svgs.data.get(&item.path_id) else {
            warn!(
                "could not found character svg path {:?}, {:?}",
                config.svg_asset_id, item.path_id
            );
            return;
        };
        let inv_mass = item.softbody.total_inv_mass;
        let color = bevy_vello::prelude::peniko::Brush::SolidGlow(GlowColor {
            color: peniko::Color::PINK,
            glow: 1.0,
        });

        let entity = make_collision_shape(
            &mut commands,
            &item.path_id,
            transform,
            &collider.shape,
            &collider.aabb,
            color,
            inv_mass,
            true,
            Some(item.softbody),
            Some(item.collision),
            config.collision_group,
            collider.image.as_ref(),
        );

        let collider_name = string_pool.pool.intern(&item.path_id);
        collider_aabb.insert(item.path_id.to_string(), collider.aabb);
        colliders_particle_entity.insert(
            item.path_id.to_string(),
            (entity, Connectivity::new(root_entity, true, collider_name)),
        );
        character_connectivity.parts.insert(collider_name, entity);
    }

    // Process blueprint-driven decorations. Each decoration declares a `host`
    // body part (a collider from the loop above) whose frame it rides, plus an
    // anchor mode. The loader extracted the authored `Decoration` geometry
    // (raw world/author-space shape, no uv/offset); the bake utility here
    // re-centers it onto the host AABB and produces a frame-local scene plus a
    // runtime anchor. We spawn a rendering-only decoration (no mass, collision,
    // or connectivity).
    // Any HP decoration spawned here registers its entity on the root so the
    // health-fade system can find it in O(1).
    let mut hp_decoration_entities: Vec<Entity> = Vec::new();
    for decoration in blueprint.data.decorations.iter() {
        let host = &decoration.config.host;
        let Some((host_entity, _)) = colliders_particle_entity.get(host) else {
            warn!(
                "decoration '{}' host '{}' is not a known body part; skipped",
                decoration.path_id, host
            );
            continue;
        };
        // `decoration_shapes` is keyed by the decoration's short id (the
        // `Decoration/<name>` sub-group), equal to the blueprint's `path_id`.
        // The host's rest AABB is needed by the bake: RigidRotation rides the
        // normalized (unit) frame basis where the host center is at its rest
        // half-extents from the frame origin.
        let Some(shape) = svgs.decoration_shapes.get(&decoration.path_id) else {
            warn!(
                "decoration '{}' has no authored SVG shape; skipped",
                decoration.path_id
            );
            continue;
        };
        let Some(host_aabb) = collider_aabb.get(host) else {
            warn!(
                "decoration '{}' host '{}' has no known AABB; skipped",
                decoration.path_id, host
            );
            continue;
        };
        // RigidRotation's unit basis carries no scale, so the baked local
        // geometry must be pre-scaled by the character's world scale to match
        // the (scaled) frame_particles space.
        let host_scale = transform.scale.truncate().x;
        let (deco_scene, anchor, bake_affine) =
            bake_authored_decoration(shape, host_aabb, &decoration.config.anchor, host_scale);
        if decoration.path_id.starts_with("Hp") {
            let entity = spawn_health_decoration(
                &mut commands,
                *host_entity,
                deco_scene,
                anchor,
                HealthDecoration {
                    shape: shape.clone(),
                    bake_affine,
                },
            );
            hp_decoration_entities.push(entity);
        } else {
            spawn_decoration(&mut commands, *host_entity, deco_scene, anchor);
        }
    }
    if !hp_decoration_entities.is_empty() {
        commands.entity(root_entity).insert(HealthDecorations {
            hp_decorations: hp_decoration_entities,
        });
    }

    for item in blueprint.data.particles.iter() {
        let mut particle = item.particle.clone();
        apply_transform_to_particle(&mut particle);
        let entity = make_particle(&mut commands, particle, &root_entity);
        let particle_name = string_pool.pool.intern(&item.path_id);
        colliders_particle_entity.insert(
            item.path_id.to_string(),
            (entity, Connectivity::new(root_entity, true, particle_name)),
        );
        character_connectivity.parts.insert(particle_name, entity);
    }
    let mut sibling: Vec<(String, Entity)> = vec![];
    let process_name = |colliders_particle_entity: &HashMap<String, (Entity, Connectivity)>,
                        sibling: &mut Vec<(String, Entity)>,
                        name: &String,
                        path_name: &String|
     -> Entity {
        let (entity_a, _) = colliders_particle_entity.get(name).expect(&format!(
            "could not found collider {:?}, constraint {:?}, in {:?}",
            name, path_name, config.svg_asset_id
        ));
        sibling.push((name.clone(), *entity_a));
        *entity_a
    };

    for item in blueprint.data.joints.iter() {
        sibling.clear();
        let joint_config = match &item.config {
            ConnectionInitConfig::Bilinear(s0, s1, compliance, uv) => {
                let e0 = process_name(&colliders_particle_entity, &mut sibling, s0, &item.path_id);
                let e1 = process_name(&colliders_particle_entity, &mut sibling, s1, &item.path_id);
                ConnectionConstraintInitConfig::<Entity>::Bilinear(
                    e0,
                    e1,
                    *compliance,
                    uv.map(|(u, v)| Vec2::new(u, v)),
                )
            }
            ConnectionInitConfig::Distance(s0, s1, compliance) => {
                let e0 = process_name(&colliders_particle_entity, &mut sibling, s0, &item.path_id);
                let e1 = process_name(&colliders_particle_entity, &mut sibling, s1, &item.path_id);
                ConnectionConstraintInitConfig::<Entity>::Distance(e0, e1, *compliance)
            }
            ConnectionInitConfig::Angular(s0, s1, s2, compliance, max_angle) => {
                let e0 = process_name(&colliders_particle_entity, &mut sibling, s0, &item.path_id);
                let e1 = process_name(&colliders_particle_entity, &mut sibling, s1, &item.path_id);
                let e2 = process_name(&colliders_particle_entity, &mut sibling, s2, &item.path_id);
                ConnectionConstraintInitConfig::<Entity>::Angular(
                    e0,
                    e1,
                    e2,
                    *compliance,
                    *max_angle,
                )
            }
            ConnectionInitConfig::Upright(s0, s1, compliance) => {
                let e0 = process_name(&colliders_particle_entity, &mut sibling, s0, &item.path_id);
                let e1 = process_name(&colliders_particle_entity, &mut sibling, s1, &item.path_id);
                ConnectionConstraintInitConfig::<Entity>::Upright(e0, e1, *compliance)
            }
        };
        let joint_name = string_pool.pool.intern(&item.path_id);
        let joint_entity = make_joint(
            &mut commands,
            joint_config,
            &sibling,
            root_entity,
            joint_name,
        );
        for (s, _) in sibling.iter() {
            colliders_particle_entity
                .get_mut(s)
                .unwrap()
                .1
                .parts
                .insert(joint_entity);
        }
        character_connectivity
            .parts
            .insert(joint_name, joint_entity);
    }

    // Look up controller entity handles BEFORE character_connectivity is moved.
    let intern = |name: &str| string_pool.pool.intern(name);
    let get = |name: &str| -> Entity {
        *character_connectivity
            .parts
            .get(&intern(name))
            .unwrap_or_else(|| panic!("missing entity for {name}"))
    };
    // Optional lookup for bindings a blueprint may omit (e.g. `strut_joint` on
    // characters without a hip↔foot distance joint). Empty name ⇒ `None`.
    let try_get = |name: &str| -> Option<Entity> {
        if name.is_empty() {
            None
        } else {
            character_connectivity.parts.get(&intern(name)).copied()
        }
    };

    // Spine particles: [PH, P0, P1, P2, P3]
    // Driving config (compliance, damping, max_pos_speed) is now owned by the
    // SpineIndicator and UI-controlled, so it is intentionally NOT read from the
    // blueprint here anymore.
    let spine = SpineController {
        particles: [get("PH"), get("P0"), get("P1"), get("P2"), get("P3")],
        angulars: [get("PH_P0_P1"), get("P0_P1_P2"), get("P1_P2_P3")],
    };

    // Arm particle/joint bindings come from the blueprint's `controllers`
    // block (per-character topology: V8 has shoulder/hip particles, V10 does
    // not). The `#[serde(default)]`/`Default` on `ArmControllerConfig` falls
    // back to the V10 names for older blueprints that omit the fields.
    let right_arm_cfg = &blueprint.data.controllers.right_arm;
    let right_arm = RightArmController {
        particles: [
            get(&right_arm_cfg.particles[0]),
            get(&right_arm_cfg.particles[1]),
            get(&right_arm_cfg.particles[2]),
            get(&right_arm_cfg.particles[3]),
        ],
        joints: [get(&right_arm_cfg.joints[0]), get(&right_arm_cfg.joints[1])],
        config: LimbConfig {
            bend_sign: 1.0,
            ..Default::default()
        },
        target: Vec2::ZERO,
    };

    let left_arm_cfg = &blueprint.data.controllers.left_arm;
    let left_arm = LeftArmController {
        particles: [
            get(&left_arm_cfg.particles[0]),
            get(&left_arm_cfg.particles[1]),
            get(&left_arm_cfg.particles[2]),
            get(&left_arm_cfg.particles[3]),
        ],
        joints: [get(&left_arm_cfg.joints[0]), get(&left_arm_cfg.joints[1])],
        config: LimbConfig {
            bend_sign: 1.0,
            ..Default::default()
        },
        target: Vec2::ZERO,
    };

    // ---- Legs (optional; Reach mode only in Stage 1) ----
    // Legs reuse the arm limb machinery verbatim: the same `[ref, pivot, mid,
    // end]` particle / `[j0, j1]` joint shape and the same `LimbConfig` defaults
    // (V10 legs and arms are near-equal bone length). `right_leg`/`left_leg` are
    // `Option` so blueprints without legs spawn no controller. `ik_mode: Reach`
    // selects the straight-line reach solver; both bend upward (`bend_sign:
    // 1.0`) to match the arms. V10 leg topology:
    //   right `[P2, P3, P41, PRLL]` / `[P2_P3_P41, P3_P41_PRLL]`
    //   left  `[P2, P3, P40, PLLL]` / `[P2_P3_P40, P3_P40_PLLL]`
    // Resolve a particle's rest foot position into the Bevy world frame
    // (y-up), matching `calculate_limb_ik`'s `bevy_to_vello` convention, so the
    // leg target can be seeded at its rest pose. With the target at rest the
    // reach solver's convergence threshold `|foot - target| <= threshold`
    // holds, so the legs hold their pose until a gait/AI driver writes a
    // target — no spurious re-pose at spawn, and no drag toward the origin
    // (which an unseeded `Vec2::ZERO` target would cause).
    let rest_bevy = |name: &str| -> Option<Vec2> {
        let p = blueprint
            .data
            .particles
            .iter()
            .find(|it| it.path_id.as_str() == name)?;
        let point = kurbo::Point::new(p.particle.pos.x as f64, p.particle.pos.y as f64);
        let r = affine * point;
        Some(Vec2::new(r.x as f32, -(r.y as f32)))
    };

    // Legs are driven by the resolver's angular targets, not by the arm-style
    // reach chase. The arm defaults (rest chase α=0.5, ω-softening ×20,
    // compliance 5e-8, ζ=2.5) stack three lags on top of each other; measured
    // on the walk gate they plateau at ~15-38px. With the pose-aware bridge and
    // the pinned-mass anchor, direct stiff tracking (α=1, no schedule,
    // compliance 1e-10, ζ=0.5) brings the same walk to <1px mean / <4px peak.
    let leg_config = || LimbConfig {
        bend_sign: 1.0,
        ik_mode: IkMode::Reach,
        zeta: 0.5,
        angular_compliance: 1e-10,
        soft_scale: 1.0,
        rest_chase_alpha: 1.0,
        max_angle_rate: 1e6,
        ..Default::default()
    };

    let leg_controllers = match (
        &blueprint.data.controllers.right_leg,
        &blueprint.data.controllers.left_leg,
    ) {
        (Some(right_cfg), Some(left_cfg)) => {
            let right_target = rest_bevy(&right_cfg.particles[3]).unwrap_or(Vec2::ZERO);
            let left_target = rest_bevy(&left_cfg.particles[3]).unwrap_or(Vec2::ZERO);
            let right_leg = RightLegController {
                particles: [
                    get(&right_cfg.particles[0]),
                    get(&right_cfg.particles[1]),
                    get(&right_cfg.particles[2]),
                    get(&right_cfg.particles[3]),
                ],
                joints: [get(&right_cfg.joints[0]), get(&right_cfg.joints[1])],
                strut: try_get(&right_cfg.strut_joint),
                config: leg_config(),
                pd_memory: Default::default(),
                target: right_target,
                target_vel: Vec2::ZERO,
                hip_target: right_target,
                knee_target: right_target,
                hip_vel: Vec2::ZERO,
                knee_vel: Vec2::ZERO,
            };
            let left_leg = LeftLegController {
                particles: [
                    get(&left_cfg.particles[0]),
                    get(&left_cfg.particles[1]),
                    get(&left_cfg.particles[2]),
                    get(&left_cfg.particles[3]),
                ],
                joints: [get(&left_cfg.joints[0]), get(&left_cfg.joints[1])],
                strut: try_get(&left_cfg.strut_joint),
                config: leg_config(),
                pd_memory: Default::default(),
                target: left_target,
                target_vel: Vec2::ZERO,
                hip_target: left_target,
                knee_target: left_target,
                hip_vel: Vec2::ZERO,
                knee_vel: Vec2::ZERO,
            };
            Some((right_leg, left_leg))
        }
        _ => None,
    };

    commands.entity(root_entity).insert(character_connectivity);
    commands.entity(root_entity).insert(TotalHealth::new(100.0));
    // Whole-character death observer: when TotalHealth hits zero the body parts
    // are detached into independent free-falling colliders and the skeleton
    // (particles + joints) is dissolved.
    commands
        .entity(root_entity)
        .observe(on_character_root_death);
    // The rigid collision frame is now defined by THREE spine particles:
    //   spine_start -> P1 (upper spine / shoulders; the arm-IK segment anchor)
    //   spine_mid   -> P2 (waist; the shared pivot / rotation center)
    //   spine_end   -> P3 (lower spine / hips)
    // (see plans/two_particle_spine_frames.md — "frame particles = P1/P2/P3").
    let frame_config = blueprint.data.frame.init_config.clone();
    let spine_start = colliders_particle_entity
        .get(&frame_config.spine_start)
        .unwrap()
        .0
        .clone();
    let spine_mid = colliders_particle_entity
        .get(&frame_config.spine_mid)
        .unwrap()
        .0
        .clone();
    let spine_end = colliders_particle_entity
        .get(&frame_config.spine_end)
        .unwrap()
        .0
        .clone();
    // The spine frame is the 3-particle triple `[spine_start, spine_mid,
    // spine_end]` (`SPINE_FRAME_PARTICLES_COUNT`), matching the library's
    // `SoftBodyConnections.frame_particles`. The quad-collider frame (4 corners)
    // is a separate `SoftBody` concept and is not passed here.
    let frame_entities: [Entity; SPINE_FRAME_PARTICLES_COUNT] = [spine_start, spine_mid, spine_end];

    commands.entity(root_entity).insert((
        VelloCharacterPhysicsRoot::new(frame_config, frame_entities, config.collision_group),
        spine,
        right_arm,
        left_arm,
    ));

    // Legs are optional; only inserted when the blueprint declares both.
    if let Some((right_leg, left_leg)) = leg_controllers {
        commands.entity(root_entity).insert((right_leg, left_leg));
    }

    for (_, (e, c)) in colliders_particle_entity.drain() {
        commands.entity(e).insert(c);
    }
}

fn make_particle(commands: &mut Commands, particle: Particle, root_entity: &Entity) -> Entity {
    commands
        .spawn(VelloParticle::new(particle, *root_entity))
        .id()
}

fn make_joint(
    commands: &mut Commands,
    connection_config: ConnectionConstraintInitConfig<Entity>,
    entity: &[(String, Entity)],
    character: Entity,
    name: Interned<str>,
) -> Entity {
    let mut connectivity = Connectivity::new(character, false, name);
    for item in entity {
        connectivity.parts.insert(item.1.clone());
    }
    commands
        .spawn((VelloJoint::new(connection_config, character), connectivity))
        .id()
}

fn make_collision_shape(
    commands: &mut Commands,
    path_id: &str,
    transform: &Transform,
    s: &BezPath,
    rect: &kurbo::Rect,
    color: peniko::Brush,
    inverse_mass: f32,
    is_soft_body: bool,
    soft_body_init_config: Option<SoftBodyInitConfig>,
    collision_config: Option<CollisionConstraintConfig>,
    collision_group: bevy_vello::collision::CollisionLayer,
    image: Option<&peniko::Image>,
) -> Entity {
    let mut scene: VelloScene = VelloScene::default();
    let shape = path_to_ccw_quad_path(&s);
    scene.fill(
        peniko::Fill::NonZero,
        kurbo::Affine::default(),
        peniko::Color::rgba(0.0, 1.0, 0.0, 0.7),
        None,
        &shape,
    );
    let brush = if let Some(img) = image {
        peniko::Brush::Image(img.clone().with_usage(peniko::ImageUsageType::MASKED))
    } else {
        color
    };
    let uvs = match &brush {
        peniko::Brush::Image(_) | peniko::Brush::PBRImage(_) => Some(generate_uvs(&shape, rect)),
        _ => None,
    };
    let soft_body_init_transform = *transform;
    let translation = transform.translation;
    commands
        .spawn((
            VelloSceneBundle {
                scene,
                transform: Transform {
                    translation: Vec3::new(translation.x, translation.y, 0.0),
                    ..Default::default()
                },
                ..Default::default()
            },
            VelloCollider::new(
                &shape,
                None,
                &rect,
                Vec2::new(0.0, 0.0),
                brush,
                inverse_mass,
                is_soft_body,
                uvs,
                soft_body_init_config,
                collision_config,
                collision_group,
                soft_body_init_transform,
                VELLO_COLLISION_COOL_DOWN_TIME,
            ),
            Damageable::part(2.0, PartKind::NonVital, 1.0),
            MeleeWeapon::new(10.0),
        ))
        .observe(on_bodypart_first_hit)
        .observe(on_bodypart_second_hit)
        .observe(on_bodypart_detach)
        .observe(on_collision_character)
        .id()
}

pub fn transform_to_affine(transform: &Transform) -> Affine {
    let mut model_matrix = transform.compute_matrix();
    model_matrix.w_axis.y *= -1.0;
    let transform: [f32; 16] = model_matrix.to_cols_array();
    let transform: [f64; 6] = [
        transform[0] as f64,  // a
        -transform[1] as f64, // b
        -transform[4] as f64, // c
        transform[5] as f64,  // d
        transform[12] as f64, // e
        transform[13] as f64, // f
    ];
    Affine::new(transform)
}
