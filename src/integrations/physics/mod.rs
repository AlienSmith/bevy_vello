mod plugin;
// pub: headless/tooling binaries reuse the pub physics systems to run the
// same FixedUpdate chain without the GPU collision tail.
pub mod systems;

use bevy::{
    ecs::{
        component::{Component, ComponentHooks, HookContext, Mutable, StorageType},
        entity::Entity,
        event::Event,
        resource::Resource,
        world::DeferredWorld,
    },
    math::Vec2,
};

use bevy::prelude::*;

#[derive(Resource)]
pub struct VelloConstraintWorld {
    data: ConstraintWorld<Entity>,
}

impl VelloConstraintWorld {
    pub fn new(gravity: Vec2) -> Self {
        VelloConstraintWorld {
            data: ConstraintWorld {
                gravity,
                ..Default::default()
            },
        }
    }
    // vello coordinate is x right y down
    pub fn set_gravity(&mut self, gravity: Vec2) {
        self.data.gravity = gravity;
    }

    /// Current gravity in vello coordinates (x right, y down).
    pub fn gravity(&self) -> Vec2 {
        self.data.gravity
    }

    /// Test support: queue a synthetic collision hit on the soft body of
    /// `collider`. Consumed by the next physics step; the body frame receives
    /// the kinematic delta and the skeleton sees the same offsets through
    /// `apply_collision_correction`. Headless probes use this to exercise the
    /// collision→skeleton channel without GPU collision detection.
    pub fn queue_test_hit(&mut self, collider: Entity, pos_offset: Vec2, vel_offset: Vec2) {
        self.data.queue_test_hit(&collider, pos_offset, vel_offset);
    }

    /// Entity keys of all soft bodies currently in the world (probe helper).
    pub fn softbody_collider_keys(&self) -> Vec<Entity> {
        self.data.collider_to_body.keys().copied().collect()
    }

    /// Frame-particle info (index, position, inverse mass) of a soft body
    /// keyed by its collider root. Debug/probe helper.
    pub fn frame_info(&self, root: Entity) -> Option<Vec<vello_physics::soft_body::ParticleInfo>> {
        self.data.get_all_frame_info(root)
    }

    /// The outline ring (fine particles: position, velocity, inverse mass; world space) of a
    /// soft body keyed by its collider root, in ring order: curve `i` is particles `2i`,
    /// `2i + 1` (its control point) and `2i + 2`, wrapping. Read-only, for game-side logic
    /// that needs the live deformed outline (splitting a body on impact).
    pub fn fine_info(&self, root: Entity) -> Option<Vec<vello_physics::soft_body::FineParticleInfo>> {
        self.data.get_all_fine_info(root)
    }

    /// Queue an external force on a soft body keyed by its collider root.
    /// Applied at the next physics step. Debug/probe helper.
    pub fn queue_external_force(
        &mut self,
        root: Entity,
        force: vello_physics::soft_body::ExternalForce,
    ) {
        self.data.add_external_force(root, force);
    }

    pub fn queue_character_external_force(&mut self, event: &CharacterPivotImpulseEvent) {
        if let Ok(group) = self.data.get_group_mut(event.character_entity) {
            group.add_connect_external_force(&event.joint_entity, &event.impulse);
        }
    }

    /// Read an upright couple's current config (compliance + lean), if it exists.
    pub fn upright_config(&self, character: Entity, joint: Entity) -> Option<UprightConstraintConfig> {
        self.data
            .get_group_ref(character)
            .ok()
            .and_then(|g| g.get_connect_upright_config(&joint))
    }

    /// Queue a per-frame update of the upright couple's compliance + lean target
    /// (the actuator's torso-tilt command). Inert if the joint is not an upright.
    pub fn queue_character_upright_constraints(&mut self, event: &CharacterUprightConstraintEvent) {
        if let Ok(group) = self.data.get_group_mut(event.character_entity) {
            group.set_connect_upright_config(&event.joint_entity, &event.config);
        }
    }

    pub fn queue_character_angular_constraints(&mut self, event: &CharacterAngularConstraintEvent) {
        if let Ok(group) = self.data.get_group_mut(event.character_entity) {
            group.set_connect_angular_config(&event.joint_entity, &event.config);
        }
    }

    /// Queue a per-frame update of a **distance** constraint's rest length +
    /// compliance (a dynamic strut the game re-sources from the IK each tick),
    /// mirroring [`Self::queue_character_angular_constraints`]. Idempotent
    /// last-write-wins on the proxy joint entity; inert if that joint is not a
    /// distance constraint.
    pub fn queue_character_distance_constraints(
        &mut self,
        event: &CharacterDistanceConstraintEvent,
    ) {
        if let Ok(group) = self.data.get_group_mut(event.character_entity) {
            group.set_connect_distance_config(&event.joint_entity, &event.config);
        }
    }

    pub fn queue_character_one_time_external_position_constraint(
        &mut self,
        event: &CharacterExternalPositionConstraintEvent,
    ) {
        if let Ok(group) = self.data.get_group_mut(event.character_entity) {
            group.add_one_time_external_position_constraint(&event.joint_entity, &event.config);
        }
    }

    /// Arm a raytrace-resolved joint contact guard on one skeleton joint
    /// particle for a single frame — the joint-particle analogue of the per-frame
    /// collider-against-collider constraints (`make_collision_constraints`). Must
    /// be re-armed every frame while wanted; the engine drops it at frame end.
    /// An armed guard supersedes the contact-report-driven soft collision for
    /// that joint. `point`/`normal` are in engine physics space (x right, y
    /// down); the normal points to the side the particle must stay on. Resolution
    /// is kinematic: project to the plane within the arming frame, then rewrite
    /// the carrier velocity with `friction` (planted vs. sliding).
    pub fn arm_joint_contact(
        &mut self,
        character: Entity,
        joint: Entity,
        point: Vec2,
        normal: Vec2,
        friction: f32,
        restitution: f32,
        pressure: f32,
        margin: f32,
        pin_band: f32,
    ) {
        if let Ok(group) = self.data.get_group_mut(character) {
            group.arm_joint_contact(
                &joint,
                point,
                normal,
                friction,
                restitution,
                pressure,
                margin,
                pin_band,
            );
        }
    }

    /// Queue an idempotent velocity overwrite on one connection particle of
    /// a character group. Applied at the start of the next physics step;
    /// last write wins (HashMap insert), so a duplicated or lost application
    /// can never accumulate energy. Tick-native controller path.
    pub fn queue_connect_particle_velocity(
        &mut self,
        character: Entity,
        joint: &Entity,
        velocity: Vec2,
    ) -> bool {
        match self.data.get_group_mut(character) {
            Ok(group) => group.queue_connect_particle_velocity(joint, velocity),
            Err(_) => false,
        }
    }
}

#[derive(Clone, Copy)]
pub struct FilterData {
    pub impulse: Vec2,
}

pub use plugin::VelloCollisionResponsePlugin;
pub use thunderdome::Index;
pub use vello_physics::collision_response::Particle;
pub use vello_physics::soft_body::ExternalForce;
pub use vello_physics::soft_body::{FineParticleInfo, ParticleInfo};
pub use vello_physics::soft_body_connection::ConnectionInitConfig;
pub use vello_physics::ConnectionConstraintInitConfig;
use vello_physics::{
    utility::BalancedCoreFrame, AngularConstraintConfig, ConnectionConstraint, ConstraintWorld,
    DistanceConstraintConfig, ExternalPositionConstraintConfig, FrameInitConfig,
    UprightConstraintConfig, FRAME_PARTICLES_COUNT, SPINE_FRAME_PARTICLES_COUNT,
};

// #[derive(Event)]
// pub struct ColliderExternalImpulseEvent {
//     pub entity: Entity,
//     pub impulse: Vec2,
// }
//in vello space
#[derive(Event)]
pub struct ColliderExternalImpulseEvent {
    pub entity: Entity,
    pub impulse: [Vec2; FRAME_PARTICLES_COUNT],
}
//in vello space
#[derive(Event)]
pub struct CharacterPivotForceEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub force: Vec2,
}
//in vello space
#[derive(Event)]
pub struct CharacterFrameForceEvent {
    pub character_entity: Entity,
    pub forces: Vec<Vec2>,
}
//in vello space
#[derive(Event)]
pub struct CharacterPivotVelocityEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub velocity: Vec2,
}
//in vello space
#[derive(Event)]
pub struct CharacterPivotImpulseEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub impulse: Vec2,
}
//in vello space
#[derive(Event)]
pub struct CharacterAngularConstraintEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub config: AngularConstraintConfig,
}

/// Per-frame update of the upright couple (compliance + lean target).
#[derive(Event)]
pub struct CharacterUprightConstraintEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub config: UprightConstraintConfig,
}

#[derive(Event)]
pub struct CharacterExternalPositionConstraintEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub config: ExternalPositionConstraintConfig,
}

/// Per-frame dynamic update of a distance constraint's rest condition +
/// compliance, mirroring [`CharacterAngularConstraintEvent`]. The game layer
/// emits one per tick for a hip↔stance-foot strut whose `rest_length` is the
/// IK-solved leg reach (see `plans/hip-foot-strut.md`).
#[derive(Event)]
pub struct CharacterDistanceConstraintEvent {
    pub character_entity: Entity,
    pub joint_entity: Entity,
    pub config: DistanceConstraintConfig,
}

#[derive(Component)]
pub struct PivotVisualizer;

#[derive(Clone)]
pub struct VelloJoint {
    pub init_config: ConnectionConstraintInitConfig<Entity>,
    pub root_entity: Entity,
    pub constraint: ConnectionConstraint,
    pub init_constrats: Option<ConnectionConstraint>,
}

impl VelloJoint {
    pub fn new(
        connection_config: ConnectionConstraintInitConfig<Entity>,
        character: Entity,
    ) -> Self {
        let constraint = match connection_config {
            ConnectionConstraintInitConfig::Bilinear(_, _, _, _) => ConnectionConstraint::Bilinear,
            ConnectionConstraintInitConfig::Distance(_, _, _) => ConnectionConstraint::Distance,
            ConnectionConstraintInitConfig::Angular(_, _, _, _, _) => {
                ConnectionConstraint::Angular(AngularConstraintConfig::default())
            }
            ConnectionConstraintInitConfig::Upright(_, _, c) => {
                ConnectionConstraint::Upright(UprightConstraintConfig { compliance: c, lean: 0.0 })
            }
        };
        Self {
            init_config: connection_config,
            root_entity: character,
            constraint,
            init_constrats: None,
        }
    }
}

impl Component for VelloJoint {
    const STORAGE_TYPE: StorageType = StorageType::Table;
    type Mutability = Mutable;

    fn register_component_hooks(hooks: &mut ComponentHooks) {
        // Match the signature: (DeferredWorld, HookContext)
        hooks.on_remove(|mut world: DeferredWorld, context: HookContext| {
            let entity = context.entity; // Entity ID is now inside the context

            // 1. Read the data
            let character = {
                let joint = world.get::<VelloJoint>(entity).unwrap();
                joint.root_entity
            };

            // 2. Queue the mutation
            world.commands().queue(move |world: &mut World| {
                if let Some(mut cv) = world.get_resource_mut::<VelloConstraintWorld>() {
                    if let Ok(group) = cv.data.get_group_mut(character) {
                        group.remove_connect_constraint(&entity);
                    }
                }
            });
        });
    }
}

/// A simple newtype component wrapper for [`vello::Scene`] for rendering.
#[derive(Clone)]
pub struct VelloParticle {
    pub particle_init: Particle,
    pub particle: Particle,
    pub root_entity: Entity,
    /// The most recent rigid-FK target position for this particle, pulled from
    /// the physics group each sync (same path as `particle`). Used by the game
    /// side for debug rendering of the FK target.
    pub fk_target: Option<Vec2>,
    /// True on frames the joint guard arms this particle. Arming is exactly
    /// when the anisotropic contact tensor (`inv_mass_normal`) and the contact
    /// friction budget are applied, so this is the "the foot is anchored THIS
    /// frame" status. Cleared every arm pass and set only on the armed frames
    /// (including the hold's second frame); always false with `JOINT_GUARD=0`.
    pub guard_armed: bool,
    /// Runtime **override**: when true the joint guard skips this particle for
    /// the frame — no ray is emitted, no engine contact is armed, and any held
    /// latch is dropped. A controller can set this per tick (e.g. a jump
    /// releasing the stance foot at full extension where the strict line trace
    /// and the soft body disagree). Consumed by [`crate::collision::joint_guard`]
    /// on the following fixed tick. Default false.
    pub guard_disabled: bool,
}

impl VelloParticle {
    pub fn new(particle: Particle, entity: Entity) -> Self {
        Self {
            particle_init: particle,
            particle,
            root_entity: entity,
            fk_target: None,
            guard_armed: false,
            guard_disabled: false,
        }
    }
}

impl Component for VelloParticle {
    const STORAGE_TYPE: StorageType = StorageType::Table;
    type Mutability = Mutable;

    fn register_component_hooks(hooks: &mut ComponentHooks) {
        hooks.on_remove(|mut world: DeferredWorld, context: HookContext| {
            let entity = context.entity;
            // 1. Read the data
            let character = {
                let joint = world.get::<VelloParticle>(entity).unwrap();
                joint.root_entity
            };
            world.commands().queue(move |world: &mut World| {
                if let Some(mut cv) = world.get_resource_mut::<VelloConstraintWorld>() {
                    if let Ok(group) = cv.data.get_group_mut(character) {
                        group.remove_connect_particle(&entity);
                    }
                }
            });
        });
    }
}

#[derive(Clone)]
pub struct VelloCharacterPhysicsRoot {
    pub shape_matching_frame_config: FrameInitConfig,
    pub frame_entities: [Entity; SPINE_FRAME_PARTICLES_COUNT],
    pub frame_coordinates: BalancedCoreFrame,
    pub initial_frame_coordinates: Option<BalancedCoreFrame>, //this is used to indicate that the physics world is in sync with game world.
    /// The character's collision group, mirroring `CharacterRoot.collision_group`
    /// and every `VelloCollider.collision_group` on the character's parts. Used
    /// by the joint-particle guard rays to skip the character's own colliders
    /// (same non-zero group never interacts — the collider-vs-collider rule).
    pub collision_group: u32,
}

impl VelloCharacterPhysicsRoot {
    pub fn new(
        config: FrameInitConfig,
        frame_entities: [Entity; SPINE_FRAME_PARTICLES_COUNT],
        collision_group: u32,
    ) -> Self {
        Self {
            shape_matching_frame_config: config,
            frame_entities,
            initial_frame_coordinates: None,
            frame_coordinates: Default::default(),
            collision_group,
        }
    }
}

impl Component for VelloCharacterPhysicsRoot {
    const STORAGE_TYPE: StorageType = StorageType::Table;
    type Mutability = Mutable;

    fn register_component_hooks(hooks: &mut ComponentHooks) {
        hooks.on_remove(|mut world: DeferredWorld, context: HookContext| {
            let entity = context.entity;
            world.commands().queue(move |world: &mut World| {
                if let Some(mut cv) = world.get_resource_mut::<VelloConstraintWorld>() {
                    cv.data.remove_group(entity);
                }
            });
        });
    }
}
