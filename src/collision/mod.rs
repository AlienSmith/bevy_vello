use std::sync::{Arc, Mutex};

use avian2d::parry::utils::hashmap::HashMap;
use bevy::prelude::*;
use bevy::{
    ecs::{component::Component, entity::Entity, schedule::SystemSet},
    math::{Vec2, Vec4},
};
pub use plugin::VelloCollisionPlugin;
use vello::kurbo::Affine;
use vello::{
    kurbo::{self, BezPath},
    peniko, CollisionResult, CollisionScene, RendererOptions,
};

mod broad_phase;
pub mod curve;
mod extract;
pub mod joint_guard;
mod plugin;
pub mod raytrace;
pub mod systems;

pub const VELLO_COLLISION_WORLD_RATIO: f32 = 4.0;
pub const VELLO_COLLISION_COOL_DOWN_TIME: f32 = 0.5;

use broad_phase::BroadPhaseQbvh;

// ── Collision layers ────────────────────────────────────────────────────────
//
// A fixed set of layers and ONE table saying which pairs collide. The table is
// the only place a collision decision lives: a collider stores a layer, never a
// policy, and the coplanar gate asks `layers_collide(a, b)`. See
// `plans/collision-layers.md` for why the old scalar group could not express
// "pieces hit scenery but no character".

/// What a collider *is*, for the purpose of the collision table.
///
/// Backed by a `u32` bit (`1 << self`), so a pair test is two shifts and an
/// `and`. [`CollisionLayer::None`] is the `Default`: a collider that was never
/// classified collides with nothing and is visibly broken rather than silently
/// colliding with the world.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
#[repr(u8)]
pub enum CollisionLayer {
    /// Collides with nothing.
    #[default]
    None = 0,
    /// Floor, wall, slabs, snow support. Same-layer scenery does not pair:
    /// overlapping static terrain must not fight itself.
    Scenery = 1,
    /// The player character's parts.
    Player = 2,
    /// Any other character's parts.
    Enemy = 3,
    /// Snow fracture pieces / debris: scenery only, never a character, never
    /// each other (so cuts do not jitter).
    Piece = 4,
}

/// A set of [`CollisionLayer`]s, stored as the `u32` bitmask directly.
///
/// Operators live here, not on [`CollisionLayer`]: Rust forbids
/// `impl BitOr<CollisionLayer> for u32` (foreign type with a local operand in
/// reverse position), and a mask is what you actually combine.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct LayerMask(pub u32);

impl std::ops::BitOr for LayerMask {
    type Output = Self;
    fn bitor(self, rhs: Self) -> Self {
        Self(self.0 | rhs.0)
    }
}

impl std::ops::BitOrAssign for LayerMask {
    fn bitor_assign(&mut self, rhs: Self) {
        self.0 |= rhs.0;
    }
}

impl std::ops::BitAnd for LayerMask {
    type Output = Self;
    fn bitand(self, rhs: Self) -> Self {
        Self(self.0 & rhs.0)
    }
}

impl std::ops::Not for LayerMask {
    type Output = Self;
    fn not(self) -> Self {
        Self(!self.0)
    }
}

impl From<CollisionLayer> for LayerMask {
    fn from(layer: CollisionLayer) -> Self {
        Self(layer.bit())
    }
}

impl CollisionLayer {
    /// The single bit this layer occupies.
    pub const fn bit(self) -> u32 {
        1 << (self as u32)
    }

    /// The layers this one collides with. The table.
    ///
    /// Both directions are checked by [`layers_collide`], so a layer cannot
    /// collide with something that does not collide back:
    ///
    /// | | Scenery | Player | Enemy | Piece |
    /// | --- | --- | --- | --- | --- |
    /// | Scenery | – | yes | yes | yes |
    /// | Player | yes | – | yes | – |
    /// | Enemy | yes | yes | – | – |
    /// | Piece | yes | – | – | – |
    pub const fn mask(self) -> LayerMask {
        use CollisionLayer::*;
        LayerMask(match self {
            None => 0,
            // Scenery does NOT include itself: overlapping static terrain must
            // not pair (the old group 0-vs-0 only avoided it via the soft gate).
            Scenery => Player.bit() | Enemy.bit() | Piece.bit(),
            Player => Scenery.bit() | Enemy.bit(),
            Enemy => Scenery.bit() | Player.bit(),
            Piece => Scenery.bit(),
        })
    }
}

/// The only collider-vs-collider collision decision in the engine.
///
/// Symmetric by construction: both sides must admit the other. A layer table
/// that is half-applied fails the pair.
pub fn layers_collide(a: CollisionLayer, b: CollisionLayer) -> bool {
    (a.mask().0 & b.bit()) != 0 && (b.mask().0 & a.bit()) != 0
}

#[cfg(test)]
mod layer_tests {
    use super::CollisionLayer::*;
    use super::*;

    const ALL: [CollisionLayer; 5] = [None, Scenery, Player, Enemy, Piece];

    #[test]
    fn the_table_is_symmetric() {
        for a in ALL {
            for b in ALL {
                assert_eq!(
                    layers_collide(a, b),
                    layers_collide(b, a),
                    "{a:?} vs {b:?} must agree both ways"
                );
            }
        }
    }

    #[test]
    fn the_four_rows_are_what_was_asked() {
        // The 4x4 matrix from plans/collision-layers.md, cell by cell.
        let expect = |a: CollisionLayer, b: CollisionLayer| match (a, b) {
            (Scenery, Scenery) | (Player, Player) | (Enemy, Enemy) => false,
            (Piece, Piece) | (Piece, Player) | (Piece, Enemy) => false,
            (Player, Piece) | (Enemy, Piece) => false,
            _ => true,
        };
        let four = [Scenery, Player, Enemy, Piece];
        for a in four {
            for b in four {
                assert_eq!(
                    layers_collide(a, b),
                    expect(a, b),
                    "{a:?} vs {b:?} is wrong"
                );
            }
        }
    }

    #[test]
    fn the_default_layer_is_inert() {
        let d = CollisionLayer::default();
        assert_eq!(d, None);
        for x in ALL {
            assert!(!layers_collide(d, x), "Default must collide with nothing");
        }
    }

    #[test]
    fn two_scenery_colliders_do_not_pair() {
        assert!(!layers_collide(Scenery, Scenery));
    }

    #[test]
    fn a_new_layer_collides_with_nothing_until_its_arm_is_written() {
        // An empty mask is what a freshly added variant has before its arm is
        // written; it must pair with nothing, including itself.
        let empty = LayerMask(0);
        for x in ALL {
            assert_eq!(empty.0 & x.bit(), 0);
            assert_eq!(LayerMask::from(x).0 & 0, 0);
        }
    }

    #[test]
    fn mask_operators_compose() {
        let aim = LayerMask::from(Enemy) | Scenery.into();
        assert_eq!(aim.0, Enemy.bit() | Scenery.bit());
        assert_eq!((aim & LayerMask::from(Scenery)).0, Scenery.bit());
        assert_eq!((!aim).0, !(Enemy.bit() | Scenery.bit()));
    }
}

#[derive(Default, Resource, Clone)]
pub struct VelloCollisionScene {
    scene: CollisionScene,
    pair: Vec<(Entity, Entity)>,
    pub state: CollisionSceneState,
}

#[derive(Clone, Copy, Default, PartialEq)]
// our gpu collision logic which running in the render world of bevy runs at a different frequency with our phycis system.
// we use this state to avoid duplucated collision test(which would cause the programe to stuck since we used bounded channel to send collision result back)
pub enum CollisionSceneState {
    Created,
    NeedExtract,
    #[default]
    Extracted, // if it is extracted don't extract it again.
}

#[derive(Default, Resource, Clone)]
pub struct VelloCollisionWorld {
    pub(crate) collision_pairs_bvh: Vec<(Entity, Entity)>,
    pub(crate) collision_pairs: Vec<(Entity, Entity)>,
    pub paused: bool,
    pub substeps: u32,
}

#[derive(Default, Resource, Clone)]
pub struct RemovedColliders {
    pub(crate) colliders: Vec<Entity>,
}

impl VelloCollisionWorld {
    pub fn update_collision_pairs_if_previous_one_has_been_consumed(
        &mut self,
        q: &Query<(&VelloCollider, &GlobalTransform)>,
    ) -> bool {
        self.collision_pairs.clear();
        let mut temp: Vec<(Entity, Entity)> = vec![];
        //TODO: Fix the removecompoents missing some entity problem
        //we could have a more complicated filter here
        for (e0, e1) in &self.collision_pairs_bvh {
            if let Ok((c, _t)) = q.get(*e0) {
                if let Ok((c1, _t1)) = q.get(*e1) {
                    if (c.is_soft_body() || c1.is_soft_body()) && layers_collide(c.layer, c1.layer)
                    {
                        temp.push((*e0, *e1));
                    }
                }
            }
        }
        self.collision_pairs = temp;
        return true;
    }
}

#[derive(Default, Resource, Clone)]
pub struct VelloCollisionBroadPhase {
    pub(crate) broad_phase: BroadPhaseQbvh,
}

impl VelloCollisionBroadPhase {
    pub fn find_first_constains_point(&self, world_position: Vec2) -> Option<Entity> {
        self.broad_phase
            .find_first_constains_point(world_position.x, world_position.y)
    }

    /// Ray-cast against the BVH, returning all (Entity, t_entry) pairs for AABBs
    /// intersected by the ray. Unsorted; caller should sort by t_entry ascending.
    pub fn ray_cast(&self, origin: Vec2, direction: Vec2, max_distance: f32) -> Vec<(Entity, f32)> {
        self.broad_phase.ray_cast(origin, direction, max_distance)
    }
}

#[derive(Default, Resource, Clone)]
pub struct SimpleBroadPhase {
    pub(crate) broad_phase: BroadPhaseSimple,
}

/// Describes the *intent* of a collision response modification.
/// Game systems write per-pair overrides into `CollisionEventBatch`
/// (in PostUpdate observers). `make_collision_constraints` (in the next
/// FixedUpdate) resolves this intent into actual `other_inv_mass` and
/// `other_velocity` values using the physics state captured at detection time.
///
/// This separation exists because game systems do NOT have access to
/// the constraint world's internal physics state (inv_mass, frame_velocity
/// of the soft body). The physics snapshot is captured once by
/// `run_gpu_collision` and stored in `VelloCollisionEvent`.
#[derive(Clone, Debug, Default)]
pub struct CollisionOverride {
    /// Desired "explosion" impulse applied to the soft body side of the collision.
    /// This is a non-physical energy injection -- like a tiny explosion at the
    /// contact point. Specified as a world-space impulse vector (force * time).
    ///
    /// None = no explosion effect (use default collision params).
    pub explosion_impulse: Option<Vec2>,

    /// Scale factor for the opponent's velocity contribution.
    /// 1.0 = use actual opponent velocity (default behavior).
    /// 0.0 = treat opponent as static (no velocity transfer).
    /// >1.0 = amplify opponent velocity (makes hit feel heavier).
    pub velocity_scale: Option<f32>,

    /// Scale factor for the opponent's inverse mass.
    /// 1.0 = use actual opponent inv_mass (default behavior).
    /// 0.0 = treat opponent as infinitely heavy (like bullet hack).
    /// >1.0 = treat opponent as lighter (less reaction).
    pub inv_mass_scale: Option<f32>,

    /// Guaranteed minimum separation speed (a SCALAR magnitude) applied along
    /// the REAL collision normal of this side, independent of contact velocity.
    ///
    /// This is the "bumper-car" floor: even two stopped characters are pushed
    /// apart enough to create room to aim/rotate/flee. It is a scalar because
    /// the direction must come from the collision system's real per-side normal
    /// (see `make_collision_constraints`), not a vector invented by the game.
    ///
    /// None = no minimum separation floor.
    pub minimum_separation_speed: Option<f32>,
}

impl CollisionOverride {
    /// Returns true if this override has any non-default values set.
    pub fn is_active(&self) -> bool {
        self.explosion_impulse.is_some()
            || self.velocity_scale.is_some()
            || self.inv_mass_scale.is_some()
            || self.minimum_separation_speed.is_some()
    }
}

// ── Collision Event Batch ──────────────────────────────────────────────────
/// A single entry in the collision event batch, pairing a raw collision event
/// with per-pair game-level overrides. Game systems modify `override_a` and
/// `override_b` via the batch resource (indexed by `batch_index` on the trigger).
#[derive(Clone, Debug)]
pub struct CollisionEventEntry {
    pub event: VelloCollisionEvent,
    /// Override for how entity_a wants entity_b to respond.
    pub override_a: CollisionOverride,
    /// Override for how entity_b wants entity_a to respond.
    pub override_b: CollisionOverride,
}

/// Resource holding all collision events and their per-pair overrides for the
/// current frame. Populated by `run_gpu_collision` at the end of FixedUpdate,
/// read by game observers in PostUpdate, and consumed by
/// `make_collision_constraints` at the start of the next FixedUpdate.
#[derive(Resource, Default, Clone)]
pub struct CollisionEventBatch {
    pub entries: Vec<CollisionEventEntry>,
}

//Use the debug_color and soft_body_global_transform in here to initialize this entity, instead of using the transform and scene
//in the VelloBundle.

/// Marker: simulate this collider but keep it out of the collider **debug**
/// visualization. The debug pass normally clears the entity's `VelloScene` each
/// frame and repaints it with the collider fill + magenta outline; with this
/// marker the scene is left alone, so an owner that drew its own geometry (e.g.
/// a static map slab) keeps that drawing, and a collider with an empty scene
/// (e.g. a snow support band) draws nothing.
#[derive(Clone, Copy, Default, Debug, Component)]
pub struct ColliderDebugHidden;

//at this point we only use the translation from bevy global transform. and since we are not allowed to modify the global transform
//we need to make sure the item is initialized at the right location. otherwise the first frame of rendering is wrong.
#[derive(Clone, Default, Component)]
pub struct VelloCollider {
    pub(crate) shape: BezPath,
    pub frame_particles: [Particle; FRAME_PARTICLES_COUNT], //particles are always in world space.
    pub(crate) initilized_by_physics: bool, //some data are calculated in engine for softbody, this marks the entity is ready.
    pub(crate) aabb: kurbo::Rect, //use for coarse collision detection and actually in local space.
    /// Optional explicit frame (Quad) for the XPBD coarse layer, in local space.
    /// When `Some`, the engine builds the initial frame particles from the
    /// quad's corners (preserving orientation/skew). When `None`, it computes an
    /// OBB from the path points. This is independent of [`Self::aabb`], which is
    /// purely the world-space axis-aligned bound used by the broad-phase BVH.
    pub(crate) initial_frame: Option<vello::Quad>,
    pub(crate) initial_velocity: Vec2,
    pub(crate) collision_inverse_mass: f32,
    pub(crate) debug_color: peniko::Brush,
    pub(crate) is_soft_body: bool,
    pub(crate) uvs: Option<Vec<f32>>,
    pub(crate) soft_body_config: Option<SoftBodyInitConfig>,
    pub(crate) collision_config: Option<CollisionConstraintConfig>,
    pub(crate) soft_body_global_transform: Transform,
    /// The collider's layer; see [`CollisionLayer`] and [`layers_collide`].
    /// A pair collides only if the layer table admits it in both directions.
    pub(crate) layer: CollisionLayer,
    pub collision_cooled_down: f32,
    pub is_selected: bool,
    pub initial_scale: Vec2,
}

impl VelloCollider {
    pub fn is_soft_body(&self) -> bool {
        self.is_soft_body
    }

    /// Replace the brush this collider is drawn with. The QA uses it to paint
    /// the thrown snowball in the snow colour instead of its PBR ammunition
    /// texture; the shape, UVs and physics are untouched.
    pub fn set_brush(&mut self, brush: peniko::Brush) {
        self.debug_color = brush;
    }

    pub fn new(
        path: &BezPath,
        frame: Option<vello::Quad>,
        aabb: &kurbo::Rect,
        initial_velocity: Vec2,
        color: peniko::Brush,
        collision_inverse_mass: f32,
        is_soft_body: bool,
        uvs: Option<Vec<f32>>,
        soft_body_init_config: Option<SoftBodyInitConfig>,
        collision_constraint_config: Option<CollisionConstraintConfig>,
        layer: CollisionLayer,
        transform: Transform,
        collision_cooled_down: f32,
    ) -> Self {
        let scale_x = (aabb.x1 - aabb.x0) as f32 * transform.scale.x;
        let scale_y = (aabb.y1 - aabb.y0) as f32 * transform.scale.y;
        Self {
            shape: path.clone(),
            frame_particles: Default::default(),
            aabb: *aabb,
            initial_frame: frame,
            initial_velocity,
            collision_inverse_mass,
            debug_color: color,
            is_soft_body,
            uvs,
            is_selected: false,
            soft_body_config: soft_body_init_config,
            collision_config: collision_constraint_config,
            layer,
            soft_body_global_transform: transform,
            collision_cooled_down,
            initial_scale: Vec2::new(scale_x, scale_y),
            initilized_by_physics: !is_soft_body,
        }
    }

    pub fn get_aabb(&self) -> Vec4 {
        Vec4::new(
            self.aabb.x0 as f32,
            self.aabb.y0 as f32,
            self.aabb.x1 as f32,
            self.aabb.y1 as f32,
        )
    }
}

pub use vello_physics::CollisionConstraintConfig;
pub use vello_physics::SoftBodyInitConfig;
use vello_physics::{Particle, FRAME_PARTICLES_COUNT};

use crate::collision::broad_phase::BroadPhaseSimple;

/// "Bright red alert": the GPU bump allocator signalled that a stage ran out
/// of space (`failed != 0`), so that dispatch dropped primitives/paths and
/// every result derived from it is incomplete. This is the direct signal —
/// never infer pipeline failure from bad/missing results. Rate-limited to the
/// first few occurrences and then roughly once a minute at 60 Hz.
pub(crate) fn alert_bump_failed(pipeline: &str, bump: &vello::BumpAllocators) {
    if bump.failed == 0 {
        return;
    }
    use std::sync::atomic::{AtomicU32, Ordering};
    static COUNT: AtomicU32 = AtomicU32::new(0);
    let n = COUNT.fetch_add(1, Ordering::Relaxed) + 1;
    if n > 5 && n % 3600 != 0 {
        return;
    }
    const STAGES: [(u32, &str); 9] = [
        (0x1, "binning"),
        (0x2, "tile_alloc"),
        (0x4, "path_coarse"),
        (0x8, "coarse"),
        (0x10, "pattern"),
        (0x20, "fine_setup"),
        (0x40, "shadow_lines"),
        (0x80, "shadow_vertex"),
        (0x100, "instance"),
    ];
    let failed: Vec<&str> = STAGES
        .iter()
        .filter(|(bit, _)| bump.failed & bit != 0)
        .map(|(_, name)| *name)
        .collect();
    eprintln!(
        "\n\x1b[41;97m!!! GPU {pipeline} PIPELINE OVERFLOW: bump.failed=0x{:x} [{}] !!!\x1b[0m\n  \
         primitives/paths were DROPPED, results from this dispatch are incomplete. \
         used: tiles={} segments={} cubics={} binning={} (stage bits: shader/shared/bump.wgsl). \
         Chunk/reduce the offending colliders or raise the pipeline buffer sizes.\n",
        bump.failed,
        failed.join(","),
        bump.tile,
        bump.segments,
        bump.cubics,
        bump.binning,
    );
}

/// Runs GPU collision detection synchronously from the main world.
/// Shares the `vello::Renderer` with the rendering pipeline via `Arc<Mutex<>>`
/// to avoid duplicating GPU buffer allocations.
#[derive(Resource, Clone)]
pub struct GpuCollisionRunner {
    renderer: Arc<Mutex<vello::Renderer>>,
    device: Arc<wgpu::Device>,
    queue: Arc<wgpu::Queue>,
}

impl GpuCollisionRunner {
    pub fn new(
        renderer: Arc<Mutex<vello::Renderer>>,
        device: wgpu::Device,
        queue: wgpu::Queue,
    ) -> Self {
        Self {
            renderer,
            device: Arc::new(device),
            queue: Arc::new(queue),
        }
    }

    /// Run GPU collision detection synchronously.
    /// Blocks until the GPU results are available.
    ///
    /// Also returns the bump allocator state: `bump.failed != 0` means the GPU
    /// dropped primitives and the result vector is incomplete. Callers should
    /// pass it to [`alert_bump_failed`].
    pub fn run_collision(
        &self,
        scene: &CollisionScene,
    ) -> (Vec<CollisionResult>, vello::BumpAllocators) {
        let mut renderer = self.renderer.lock().unwrap();
        vello::util::block_on_wgpu(
            &self.device,
            renderer.render_collision_with_diagnostics_async(&self.device, &self.queue, scene),
        )
        .unwrap()
        .unwrap_or_default()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, SystemSet)]
pub enum CollisionSystems {
    CollectRemovedColliders,  //collect removed colliders
    SendCollisionEvent,       //send collision event
    CollisionResponsePhysics, // response to collsion event physics logic
    MakeCollisionScene, // this would collect collision paires from broad phase and prepare it for collision on gpu.
}

#[derive(Clone, Default)]
pub struct CollisionResults {
    pub pairs: Vec<(Entity, Entity)>,
    pub results: Vec<CollisionResult>,
}

pub use vello_physics::utility::generate_uvs;
pub use vello_physics::utility::path_to_ccw_quad_path;
//in bevy space use a y up x right coordinate.
#[derive(Event, Debug, Clone)]
pub struct VelloCollisionEvent {
    pub entity_a: Entity,
    pub entity_b: Entity,
    pub collision_point_a: Vec2,
    pub collision_point_b: Vec2,
    pub collision_normal_a: Vec2,
    pub collision_normal_b: Vec2,
    pub curve_index_a: u32,
    pub curve_index_b: u32,
    /// Physics snapshot: velocity of entity_a at collision detection time.
    pub velocity_a: Vec2,
    /// Physics snapshot: velocity of entity_b at collision detection time.
    pub velocity_b: Vec2,
    /// Physics snapshot: inverse mass of entity_a.
    pub inv_mass_a: f32,
    /// Physics snapshot: inverse mass of entity_b.
    pub inv_mass_b: f32,
}

//in bevy space use a y up x right coordinate.
#[derive(Event, Debug, Clone)]
pub struct VelloCollisionTrigger {
    pub entity_self: Entity,
    pub entity_other: Entity,
    pub collision_point: Vec2,
    pub normal_self: Vec2,
    pub normal_other: Vec2,
    /// Index into `CollisionEventBatch.entries` for this collision pair.
    pub batch_index: usize,
    /// Physics snapshot: velocity of self at detection time.
    pub self_velocity: Vec2,
    /// Physics snapshot: velocity of other at detection time.
    pub other_velocity: Vec2,
    /// Physics snapshot: inverse mass of self.
    pub self_inv_mass: f32,
    /// Physics snapshot: inverse mass of other.
    pub other_inv_mass: f32,
}

#[derive(Resource)]
pub struct CollisionCoolDownPairManager {
    pairs: HashMap<u64, (f32, f32)>,
    last_purge_time: f32,
    purge_time_gaps: f32,
}

impl Default for CollisionCoolDownPairManager {
    fn default() -> Self {
        Self {
            pairs: Default::default(),
            last_purge_time: 0.0,
            purge_time_gaps: 1.0,
        }
    }
}

impl CollisionCoolDownPairManager {
    pub fn pack_entity_pair(entity_a: Entity, entity_b: Entity) -> u64 {
        let id_a = entity_a.index();
        let id_b = entity_b.index();
        let min = std::cmp::min(id_a, id_b) as u64;
        let max = std::cmp::max(id_a, id_b) as u64;
        (min << 32) | max
    }
}

// ── Ray Trace Pipeline ────────────────────────────────────────────────────

/// Logical purpose of a ray trace command. Single-ray emitters use
/// [`Self::Generic`]; the joint guard emits two rays per guarded particle and
/// uses the kind to tell the motion segment from the held outside anchor.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RayTraceKind {
    #[default]
    Generic,
    /// Joint guard: maintained previous position → current particle position.
    JointGuardMotion,
    /// Joint guard: held outside-of-collider position → current particle position.
    JointGuardOutside,
}

/// A GPU ray trace command emitted by game systems.
///
/// Collected in `FixedUpdate`, run through BVH broad phase + GPU raytrace,
/// and results are redistributed as [`VelloRayTraceTrigger`] in `PostUpdate`.
#[derive(Event, Clone)]
pub struct VelloRayTraceCommand {
    /// The entity that emitted this ray (e.g., a gun).
    pub source_entity: Entity,
    /// Ray origin in bevy world space (y-up, x-right).
    pub origin: Vec2,
    /// Normalized ray direction in bevy world space (y-up, x-right).
    pub direction: Vec2,
    /// Maximum ray length; intersections beyond this are culled at broad phase.
    pub max_distance: f32,
    /// Layers this ray may hit. A collider is a candidate iff its layer bit is
    /// in this mask. A ray has no response to give back, so this is a single
    /// `and` rather than the two-way layer table. `LayerMask(!0)` = every
    /// layer, `LayerMask(0)` = hit nothing. The joint guard asks for
    /// `Scenery`: guard particles live inside their own boot/leg colliders.
    pub trace_layers: LayerMask,
    /// Logical ray purpose; lets multi-ray emitters attribute results.
    pub kind: RayTraceKind,
}

/// Triggered on the source entity after GPU raytrace completes.
///
/// Game systems observe this to react to ray hits (e.g., apply damage).
/// `hit_entity` is `None` when the ray missed all geometry.
#[derive(Event, Clone)]
pub struct VelloRayTraceTrigger {
    /// The entity that emitted the ray.
    pub source_entity: Entity,
    /// The entity that was hit, or `None` if the ray missed.
    pub hit_entity: Option<Entity>,
    /// Hit point in bevy world space (y-up, x-right).
    pub hit_point: Vec2,
    /// Hit normal in bevy world space (y-up, x-right).
    pub hit_normal: Vec2,
    /// Distance along the ray to the hit point. Negative if miss.
    pub distance: f32,
    /// Index of the cubic segment that was hit.
    pub cubic_index: u32,
}

/// A single entry in the ray trace batch, pairing a command with its GPU result.
#[derive(Clone)]
pub struct RayTraceBatchEntry {
    /// The original ray trace command.
    pub command: VelloRayTraceCommand,
    /// The GPU ray trace result (one per (ray, candidate_shape) pair submitted).
    pub result: vello::RayTraceResult,
    /// The entity that was hit, resolved from the BVH candidate list.
    pub hit_entity: Option<Entity>,
}

/// Resource holding all ray trace results for the current frame.
///
/// Populated by `run_gpu_raytrace` in `FixedUpdate`, read by
/// `redistribute_raytrace_results` in `PostUpdate`.
#[derive(Resource, Default, Clone)]
pub struct RayTraceBatch {
    /// Per-ray entries with GPU results.
    pub entries: Vec<RayTraceBatchEntry>,
}

/// Runs GPU ray tracing synchronously from the main world.
///
/// Shares the `vello::Renderer` with the rendering pipeline via `Arc<Mutex<>>`
/// (same renderer used by [`GpuCollisionRunner`]).
#[derive(Resource, Clone)]
pub struct GpuRayTraceRunner {
    renderer: Arc<Mutex<vello::Renderer>>,
    device: Arc<wgpu::Device>,
    queue: Arc<wgpu::Queue>,
}

impl GpuRayTraceRunner {
    pub fn new(
        renderer: Arc<Mutex<vello::Renderer>>,
        device: wgpu::Device,
        queue: wgpu::Queue,
    ) -> Self {
        Self {
            renderer,
            device: Arc::new(device),
            queue: Arc::new(queue),
        }
    }

    /// Run GPU ray tracing synchronously on the given scene.
    /// Blocks until the GPU results are available.
    /// Returns one [`vello::RayTraceResult`] per encoded (ray, shape) pair, plus
    /// the bump allocator state: `bump.failed != 0` means paths were dropped
    /// (their result slots stay zeroed). Callers should pass it to
    /// [`alert_bump_failed`].
    pub fn run_raytrace(
        &self,
        scene: &vello::RayTraceScene,
    ) -> (Vec<vello::RayTraceResult>, vello::BumpAllocators) {
        let mut renderer = self.renderer.lock().unwrap();
        vello::util::block_on_wgpu(
            &self.device,
            renderer.render_raytrace_with_diagnostics_async(
                &self.device,
                &self.queue,
                scene.data(),
            ),
        )
        .unwrap()
        .unwrap_or_default()
    }
}
