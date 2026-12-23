//! `SNOW=1`: draw the `walker_snow` layer in the QA scene, spawn its support
//! colliders, and fill it from ball hits.
//!
//! This is plan steps 3-6 (partial). The layer is built over the static map: the
//! flat floor, the FBM height field, or the slope-matched staircase (anything
//! exposing a `HeightMapSource`), plus `WALL_X` when set. Three startup mounds
//! show the layer; the one at the v10 spawn pose makes the walker stand on it. A thrown ball deposits its area at the first hard hit after the release, a
//! foot presses the snow it stands in (footprint compaction), and the mocap
//! squash-and-pick digs a handful at the hand (direct removal; collapse and
//! pieces are later steps). With `BALL_BURST=1` the ball's area is instead
//! carried by the fracture pieces and the splash bits, which deposit when they
//! land (`burst::on_piece_hit` and the [`GroundOps`] queue).
//!
//! Every landing goes in through [`Snow::deposit_rough`] at `SNOW_ROUGH` (default
//! 0.5), so it leans and leaves half-full cells instead of stamping the same
//! symmetric dome. The salt comes from the contact position, so two splashes in one
//! spot differ but a replay is identical; the placed area is untouched either way.
//!
//! `SNOW_LAYER=<px>` replaces the test mounds with a uniform soft layer of that
//! thickness over the whole map (settled by `cap`, so 60 px of soft becomes
//! ~6 px of compressed support under ~20 px of visible snow). That is the mode
//! for walking on snow.
//!
//! Coordinates: `walker_snow` is physics y-down; Bevy is y-up. The scene entity
//! has an identity local transform at `z = 105`, so the layer draws above the
//! character (z = 100) and the terrain (z = 0): a foot sunk into snow is covered
//! by the visible shape. Terrain-over-snow is not needed for the seam here; the
//! snow lobe overlaps the ground and is drawn over it instead.
//!
//! The picture is two layers: the drawn snow over the map's own terrain scene.
//! The snow's support colliders and the map colliders carry [`ColliderDebugHidden`],
//! so the engine's collider debug pass never fills them. With `SNOW_DEBUG` on
//! (the default) the snow adds exactly one mark — a red line at `SUPPORT_Z`
//! tracing the support surface; `SNOW_DEBUG=0` leaves only snow over terrain.
//!
//! The ground is ONE collider family: the snow's `ground_blocks` — the terrain
//! outline cut at fixed world columns (100 px), floor samples lifted by the
//! compressed depth, risers left at the terrain — each spawned as one closed band
//! (block surface + a skirt below the block's lowest point). Bare ground is still
//! a block, so the maps that snow supports spawn no floor slabs or terrain blobs
//! at all: there is no slab/band seam left to fall through. Block ids are stable
//! for the life of the map, so a rebuild under a loaded foot only moves points;
//! the joint guard anchors its outside ray to `(block, quad, t)` through
//! `GroundRegistry`, which this module fills as it spawns.
//!
//! **Nothing here writes a cell.** A ball hit, a sticking splash bit, a pressing foot
//! and a digging hand each post a [`GroundOp`] into [`GroundOps`], and
//! [`apply_ground_changes`] — first system in `FixedUpdate`, ahead of collision
//! constraint creation — drains the batch, settles it once, and rebuilds from what the
//! field reported back: the drawn shape always, the ground colliders only if a landing
//! or a dig moved the surface (a foot press converts in place and leaves the compressed
//! depth invariant, so it redraws without touching a collider). Dirtiness is therefore
//! an answer, not a flag: there is no state between ticks saying "something changed",
//! which is exactly what let a band list be swapped mid-frame under a loaded foot.
//! The collider rebuild is now scoped by that answer: only the blocks whose x range
//! overlaps [`Applied::dirty`] respawn, and the registry follows them.

use std::collections::HashMap;

use bevy::prelude::*;
use bevy::time::Fixed;
use bevy_vello::{
    collision::{
        joint_guard::GroundRegistry, path_to_ccw_quad_path, ColliderDebugHidden,
        CollisionEventBatch, VelloCollisionTrigger, VELLO_COLLISION_COOL_DOWN_TIME,
    },
    integrations::physics::{
        systems::{make_collision_constraints, run_gpu_collision, update_constraint_world},
        VelloParticle,
    },
    vello::{kurbo, peniko},
    VelloCollider, VelloScene, VelloSceneBundle,
};
use walker_control::{control::LocoMode, plugin::WalkerRig, walker::Walker};

use walker_snow::{Bounds, Cell, GroundBlock, GroundOp, Snow, Terrain, DEFAULT_CELL};

use crate::ball::{Ball, Phase};
use crate::maps::{FbmTerrain, FOOT_SURFACE_Y};
use walker_terrain::HeightMapSource;

/// Layer bounds in physics coordinates (y-down). The x extent MUST match the
/// floor the blocks replace: the level floor runs `±FLOOR_HALF_LEN` (2400), and
/// the blocks are now the only ground colliders on snow maps — a narrower grid
/// would shrink the walkable world (the jump scene reaches x≈1908). The wall
/// height still fits inside y ∈ [40, 380].
const SNOW_BOUNDS: Bounds = Bounds {
    min: Vec2::new(-2400.0, 40.0),
    max: Vec2::new(2400.0, 380.0),
};
/// Ground block width in cells (100 px at 10 px cells): 48 blocks over the
/// 4800 px floor, replacing today's 48 bands + 8 slabs = 56 paths with fewer,
/// shorter ones. Chosen from the raytrace tile budget (a path's tiles scale
/// with its bbox); `run_raytrace_check.sh` is the instrument, and if the wider
/// grid pushes it over, the answer is NARROWER blocks — never slab/band seams.
const GROUND_BLOCK_COLS: usize = 10;
/// Outline sampling for the base surface, px.
const OUTLINE_STEP: f32 = 2.0;
/// Draw above the character root (z = 100) and terrain (z = 0).
const SNOW_Z: f32 = 105.0;
/// The debug support line draws above the visible snow, so it stays readable
/// where the snow covers it.
const SUPPORT_Z: f32 = 106.0;
/// The v10 spawn pose puts the feet near x = 190 in physics coordinates; the
/// mound here is what the walker lands on.
const FEET_X: f32 = 190.0;
/// Small visual mounds at x = ±300.
const SIDE_AREA: f32 = 900.0;
/// The mound under the feet; large enough for a few px of compressed support.
const FOOT_AREA: f32 = 4000.0;
/// Support collider bands reach this far below their lowest support point, so
/// they overlap the base terrain and cannot leave a gap.
const BAND_BELOW: f32 = 40.0;
/// Ignore gentle touches (Bevy px/s).
const MIN_HIT_SPEED: f32 = 120.0;
/// Width of the disk a foot presses into the snow, px. Two 10 px cells; the
/// plan's "2-4 cells touched". `SNOW_FOOT_WIDTH` overrides it for tuning.
const FOOT_WIDTH: f32 = 20.0;
/// How irregularly a landing fills its cells. A thrown ball does not pour itself
/// into a symmetric dome, so each cell's rank and its share of the fill are
/// tilted per landing; `SNOW_ROUGH=0` gets the old smooth mound back. See
/// [`Snow::deposit_rough`].
const DEPOSIT_ROUGH: f32 = 0.5;
/// Area admitted per fixed tick (deposits and covers), px² (`DEPOSIT_BUDGET`;
/// `0` = unlimited).
///
/// The support surface a foot stands on is `terrain + compressed depth`, and a deposit
/// raises it. The guard's recovery (port a swallowed seed back out, `GUARD_PORT_REACH`)
/// only works if the surface moves a little per tick, so the rate is bounded here, at the
/// one place that applies ground ops: whatever the requesters ask for lands as fast as
/// this allows and the rest waits in a backlog. 200 px² is the worst case of one 10 px
/// column taking all of it: 20 px of soft snow, which is 2 px of support (soft counts
/// 1/10). Spread over several columns it is less.
const DEFAULT_DEPOSIT_BUDGET: f32 = 200.0;
/// Radius of the brush a hand digs with, px. `SNOW_DIG_RADIUS` overrides it.
const DIG_RADIUS: f32 = 16.0;
/// Visible area a hand scoop removes, px². Smaller than the whole disk
/// (`πr²` ≈ 804 at the default radius) so the scoop is a handful rather than a
/// hole to the ground; `SNOW_DIG_VOLUME` overrides it.
const DIG_VOLUME: f32 = 400.0;
/// A hand counts as inside the drawn snow above this sampled occupancy. The
/// pickup's hand crosses the bilinear fringe (total ≈ 0.17) well before it is
/// really in the snow; 0.3 waits until it is a little inside so the scoop has
/// snow to take.
const DIG_ENTER_EPS: f32 = 0.3;
/// How far a hand must rise above its dig point before it may dig again, px.
const DIG_REARM_ABOVE: f32 = 20.0;
/// Half-width, in 2 px outline samples, of the tent filter applied to the snow
/// depth before drawing it. The cells make prints and dug lips change by a whole
/// cell over one sample gap; the filter turns those walls into short slopes so
/// the band reads as a curve instead of a staircase. Keep it narrow (a few
/// samples): a wide window averages a whole print away and the surface goes
/// flat.
const DEPTH_SMOOTH_RADIUS: usize = 4;
/// Below this column depth a sample counts as bare; the drawn band pinches to
/// the terrain and the top stroke breaks.
const DEPTH_EPS: f32 = 0.05;

pub(crate) fn snow_fill() -> peniko::Color {
    peniko::Color::rgba(0.82, 0.90, 1.0, 0.95)
}

pub fn enabled() -> bool {
    crate::env::env_flag("SNOW")
}

/// Who asked for a ground change. The queue carries it so [`apply_ground_changes`]
/// can report each action in the terms of whoever requested it, and credit the
/// pick-up's scoop from the area the dig actually took, without the layer having to
/// remember anything between ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GroundSource {
    /// A thrown ball's first hard hit after release.
    Ball,
    /// A fracture piece's first contact with a static surface.
    Piece,
    /// A splash bit that stuck.
    Bit,
    /// The acting hand's scoop, during the pick-up clip.
    Hand { slot: usize },
    /// A stance foot pressing the snow it stands in.
    Foot,
    /// A CONSTRUCTED landing under a loaded stance foot, for the acceptance scene
    /// below (`SNOW_TRIGGER=<s>`). Not a thing the walker does; a thing the harness
    /// makes happen at an enumerable tick so a rebuild under load is deterministic.
    Trigger,
}

/// The ground changes waiting to be applied.
///
/// This is the whole of step (b): nothing outside [`apply_ground_changes`] writes a
/// cell. A hit, a sticking bit, a pressing foot and a digging hand each post a
/// [`GroundOp`] and get on with what they were doing, so the field — and the drawn
/// shape, the support colliders and the contact report derived from it — changes at
/// one point of one fixed tick instead of whenever a callback happened to fire.
///
/// `Arc<Mutex<..>>` because the splash effect updates its particles with no world
/// access; every other producer is an ordinary system that could hold a `ResMut`.
#[derive(Resource, Clone, Default)]
pub struct GroundOps(std::sync::Arc<std::sync::Mutex<Vec<(GroundSource, GroundOp)>>>);

impl GroundOps {
    pub fn push(&self, from: GroundSource, op: GroundOp) {
        if let Ok(mut queue) = self.0.lock() {
            queue.push((from, op));
        }
    }

    fn take(&self) -> Vec<(GroundSource, GroundOp)> {
        self.0
            .lock()
            .map(|mut queue| std::mem::take(&mut *queue))
            .unwrap_or_default()
    }
}

/// A per-landing salt from the contact position (and a tie-breaker), so two
/// splashes at the same spot still differ while a replay stays identical.
fn landing_salt(pos: Vec2, extra: u32) -> u32 {
    let x = pos.x.to_bits();
    let y = pos.y.to_bits();
    (x ^ y.rotate_left(11) ^ extra.wrapping_mul(0x9e37_79b1)) as u32
}

/// A landing where `pos` met the surface from the `normal` side, carrying `area`
/// px². Salted from the contact so two splashes in one spot still differ.
pub(crate) fn deposit_op(pos: Vec2, normal: Vec2, area: f32) -> GroundOp {
    GroundOp::Deposit {
        pos,
        normal,
        area,
        salt: landing_salt(pos, area.to_bits()),
    }
}

/// The same, with the requester's own tie-breaker mixed into the salt — a ball
/// mixes in its seed so two throws that land on the same pixel still pile apart.
pub(crate) fn deposit_op_seeded(pos: Vec2, normal: Vec2, area: f32, mix: u32) -> GroundOp {
    GroundOp::Deposit {
        pos,
        normal,
        area,
        salt: landing_salt(pos, area.to_bits() ^ mix),
    }
}

/// The layer's configuration, read by the systems that request changes.
///
/// There are no dirty flags here, and no record of who deposited what. Both used to
/// live here because the grid could be written from four places on three schedules,
/// so somebody had to remember that a change happened between the write and the
/// rebuild. With one apply point, dirtiness is what that point was *told* by
/// [`walker_snow::Applied`] and it is consumed in the same breath. What remains is
/// only what startup read from the environment and the shape of the support.
#[derive(Resource)]
pub struct SnowLayer {
    snow: Snow,
    /// Nothing has published this layer yet. Startup writes mounds and the uniform
    /// layer straight into the grid, so the first tick builds shape and colliders
    /// regardless of whether it applied anything.
    unbuilt: bool,
    /// Width of the disk a foot presses, px.
    foot_width: f32,
    /// Radius of a hand's dig brush, px.
    dig_radius: f32,
    /// Visible area a hand scoop removes, px².
    dig_volume: f32,
    /// Which arm digs: `0` left, `1` right. The pickup's acting hand is the
    /// right; `SNOW_DIG_HAND=left` switches it for a mirrored clip.
    dig_hand: usize,
    /// The ground bands currently in the world, by STABLE block index. A rebuild
    /// replaces a block's entity but never its index — the id the guard anchor
    /// points through — and only blocks overlapping the applied batch's dirty box
    /// are respawned at all.
    blocks: HashMap<usize, Entity>,
    /// Each block's support surface as last built, by block index — what the next
    /// rebuild is measured against. `rise` below is the instrument for the deposit
    /// budget: how far the surface under a foot actually moved in one rebuild.
    surfaces: HashMap<usize, Vec<Vec2>>,
    /// Largest single-rebuild upward move of any support sample so far, px.
    max_rise: f32,
}

impl SnowLayer {
    /// Is `entity` one of the current ground block colliders? (Contacts with the
    /// base terrain or platforms must not press snow.)
    fn is_ground(&self, entity: Entity) -> bool {
        self.blocks.values().any(|&e| e == entity)
    }
}

#[derive(Component)]
struct SnowView;

/// The debug scene that strokes the support surface as a single red line.
#[derive(Component)]
struct SupportView;

/// `SNOW_DEBUG=0` drops the snow's only debug mark, leaving the two-layer view
/// (drawn snow over terrain). Independent of `TERRAIN_DEBUG`, which controls the
/// walking terrain-grid overlay.
fn support_debug_enabled() -> bool {
    std::env::var("SNOW_DEBUG")
        .map(|v| v.trim() != "0")
        .unwrap_or(true)
}

fn support_line_color() -> peniko::Color {
    peniko::Color::rgb(1.0, 0.0, 0.0)
}

pub struct SnowPlugin;

impl Plugin for SnowPlugin {
    fn build(&self, app: &mut App) {
        if !enabled() {
            return;
        }
        // The ONLY writer of snow cells. First in `FixedUpdate`, ahead of
        // constraint creation, guard arming and the step itself, so the grid, the
        // drawn shape, the support colliders and the collider list all describe this
        // tick before anything in it reads them. That ordering is the point of the
        // whole step: a band list rebuilt mid-frame under a loaded foot is how a foot
        // ended up stranded on the wrong face of the ground.
        app.add_systems(
            FixedUpdate,
            apply_ground_changes.before(make_collision_constraints),
        )
        // The constructed trigger fires BEFORE the apply point, so its deposits
        // land in the batch the SAME tick applies and rebuilds — the window the
        // defect needs is exactly "collider list swapped under a loaded foot".
        .add_systems(FixedUpdate, trigger_landing.before(apply_ground_changes))
        // Producers. Each reads state that only exists this late in the tick —
        // last tick's contact batch, this tick's actuated pose — and posts a
        // request instead of writing a cell.
        .add_systems(FixedUpdate, compact_feet.before(run_gpu_collision))
        .add_systems(
            FixedUpdate,
            dig_hands
                .after(update_constraint_world)
                .before(run_gpu_collision),
        )
        .add_systems(Update, paint_snowball);
    }
}

/// Startup: build the layer over the selected map and spawn the visual entity.
pub fn setup_snow(mut commands: Commands, map: Res<crate::maps::Map>) {
    if !enabled() {
        return;
    }

    let mut terrain;
    let mut tests: Vec<(Vec2, f32)> = Vec::new();
    match &*map {
        crate::maps::Map::Flat(_) => {
            terrain =
                Terrain::heightfield(SNOW_BOUNDS, DEFAULT_CELL, OUTLINE_STEP, |_| FOOT_SURFACE_Y);
            for (x, area) in [(-300.0, SIDE_AREA), (FEET_X, FOOT_AREA), (300.0, SIDE_AREA)] {
                tests.push((Vec2::new(x, FOOT_SURFACE_Y), area));
            }
        }
        crate::maps::Map::Fbm(FbmTerrain { height, .. }) => {
            let height = *height;
            terrain = Terrain::heightfield(SNOW_BOUNDS, DEFAULT_CELL, OUTLINE_STEP, |x| {
                height.height(x)
            });
            for (x, area) in [(-300.0, SIDE_AREA), (FEET_X, FOOT_AREA), (300.0, SIDE_AREA)] {
                tests.push((Vec2::new(x, height.height(x)), area));
            }
        }
        crate::maps::Map::SlopeStairs(map) => {
            // The staircase is a height field like FBM; its sharp treads/risers
            // become floor-like support runs on the treads, and the base terrain
            // keeps its own colliders under each riser.
            let height = crate::maps::TerrainProvider::height_map(map);
            terrain = Terrain::heightfield(SNOW_BOUNDS, DEFAULT_CELL, OUTLINE_STEP, |x| {
                height.height(x)
            });
            // Test mounds only on the floor before the flight; the treads are
            // the stair test itself (walk them with `SNOW_LAYER`).
            for (x, area) in [(-300.0, SIDE_AREA), (FEET_X, FOOT_AREA)] {
                tests.push((Vec2::new(x, height.height(x)), area));
            }
        }
        other => {
            warn!(
                "snow: map '{}' is not supported yet (flat, fbm, slope_stairs); SNOW=1 ignored",
                other.name()
            );
            return;
        }
    }

    if let Some((x, h)) = crate::maps::wall_from_env() {
        let wall = Bounds::new(
            Vec2::new(x, FOOT_SURFACE_Y - h),
            Vec2::new(x + 40.0, FOOT_SURFACE_Y),
        );
        terrain.add_rect(wall, OUTLINE_STEP);
    }

    let mut snow = Snow::new(terrain);
    // How irregularly a landing fills its cells. A property of this snow rather than
    // of each request, so a burst of twenty bits fills alike however it was spawned.
    snow.set_deposit_roughness(
        crate::env::env_f32("SNOW_ROUGH")
            .unwrap_or(DEPOSIT_ROUGH)
            .clamp(0.0, 1.0),
    );
    let layer_px = crate::env::env_f32("SNOW_LAYER").unwrap_or(0.0).max(0.0);
    if layer_px > 0.0 {
        fill_layer(&mut snow, layer_px);
    } else {
        // The test mounds stay smooth: they are set dressing for the dig tests, and
        // their exact profile is what those tests assert on.
        for (contact, area) in tests {
            snow.deposit(contact, Vec2::NEG_Y, area);
        }
    }
    // Startup is the map, not an action: the mounds and the uniform layer are bulk
    // writes (`fill_layer` packs columns directly), so they settle here rather than
    // posing as a landing. From the first tick on, the only writer of a cell is
    // `apply_ground_changes`.
    snow.cap();

    let visible = snow.total_area();
    let blocks = snow.ground_blocks(GROUND_BLOCK_COLS).len();
    // The snow-owned ground replaces the map's slabs/blobs as COLLIDERS; this
    // entity restores the terrain as a PICTURE (the bare outline filled down to
    // the grid bottom, no collider). Built before `snow` moves into the layer.
    spawn_ground_visual(&mut commands, &snow);
    commands.insert_resource(GroundOps::default());
    commands.insert_resource(SnowLayer {
        snow,
        unbuilt: true,
        foot_width: crate::env::env_f32("SNOW_FOOT_WIDTH")
            .unwrap_or(FOOT_WIDTH)
            .max(1.0),
        dig_radius: crate::env::env_f32("SNOW_DIG_RADIUS")
            .unwrap_or(DIG_RADIUS)
            .max(1.0),
        dig_volume: crate::env::env_f32("SNOW_DIG_VOLUME")
            .unwrap_or(DIG_VOLUME)
            .max(0.0),
        dig_hand: if std::env::var("SNOW_DIG_HAND")
            .map(|v| v.trim().eq_ignore_ascii_case("left"))
            .unwrap_or(false)
        {
            0
        } else {
            1
        },
        blocks: HashMap::new(),
        surfaces: HashMap::new(),
        max_rise: 0.0,
    });
    commands.spawn((
        VelloSceneBundle {
            scene: VelloScene::default(),
            transform: Transform::from_xyz(0.0, 0.0, SNOW_Z),
            ..default()
        },
        SnowView,
    ));
    // The support line is debug only; the scene stays empty when debug is off.
    commands.spawn((
        VelloSceneBundle {
            scene: VelloScene::default(),
            transform: Transform::from_xyz(0.0, 0.0, SUPPORT_Z),
            ..default()
        },
        SupportView,
    ));
    info!(
        "snow: layer over '{}' ({} x {} px, {} soft layer, {:.0} px² visible, {} ground blocks)",
        map.name(),
        SNOW_BOUNDS.width(),
        SNOW_BOUNDS.height(),
        if layer_px > 0.0 {
            format!("{layer_px:.0} px")
        } else {
            "test mounds".to_string()
        },
        visible,
        blocks
    );
}

/// One static fill under the bare terrain outline — what the map used to draw
/// with its slabs. No collider: the block bands are the ground.
fn spawn_ground_visual(commands: &mut Commands, snow: &Snow) {
    let mut scene = VelloScene::default();
    let mut drawn = false;
    for samples in snow.terrain().outlines() {
        if !walker_snow::ground::is_open_profile(samples) {
            continue;
        }
        let bottom = SNOW_BOUNDS.max.y + 40.0;
        let mut path = kurbo::BezPath::new();
        path.move_to(pt(samples[0].p));
        for s in &samples[1..] {
            path.line_to(pt(s.p));
        }
        path.line_to(kurbo::Point::new(
            samples[samples.len() - 1].p.x as f64,
            bottom as f64,
        ));
        path.line_to(kurbo::Point::new(samples[0].p.x as f64, bottom as f64));
        path.close_path();
        scene.fill(
            peniko::Fill::NonZero,
            kurbo::Affine::IDENTITY,
            peniko::Color::rgb(0.6, 0.6, 0.6),
            None,
            &path,
        );
        drawn = true;
    }
    if drawn {
        commands.spawn(VelloSceneBundle { scene, ..default() });
    }
}

/// Fill a uniform vertical soft layer `thickness` px thick above the top solid
/// cell of every column. `cap` then settles it: 60 px of soft fill becomes about
/// 6 px of compressed support under ~20 px of visible snow.
fn fill_layer(snow: &mut Snow, thickness: f32) {
    let cell = snow.cell();
    let cols = snow.grid().cols() as i32;
    let rows = snow.grid().rows() as i32;
    for ix in 0..cols {
        let top = (0..rows).find(|&iy| snow.terrain().is_solid_cell(ix, iy));
        let Some(top) = top else { continue };
        let mut remaining = thickness;
        let mut iy = top - 1;
        while remaining > 1e-3 && iy >= 0 {
            if snow.terrain().is_solid_cell(ix, iy) {
                break;
            }
            let take = remaining.min(cell);
            let frac = take / cell;
            let c = snow.get_cell(ix, iy);
            snow.set_cell(ix, iy, Cell::new((c.soft + frac).min(1.0), c.hard));
            remaining -= take;
            iy -= 1;
        }
    }
}

/// Ball observer: deposit the ball's area on the first hard hit after release.
pub fn on_snow_hit(
    trigger: Trigger<VelloCollisionTrigger>,
    ball: Res<Ball>,
    ops: Option<Res<GroundOps>>,
    mut deposited: Local<Option<Entity>>,
) {
    let Some(ops) = ops else {
        return;
    };
    if ball.phase != Phase::Released {
        return;
    }
    let ev = trigger.event();
    if ev.other_inv_mass > 0.0 {
        // Snow only takes on a static surface. A character hit (soft body, inv mass
        // > 0) is the hit-response path, not a deposit: snow left at the contact
        // point would hang in the air and follow nothing.
        return;
    }
    if ball.vel.length() < MIN_HIT_SPEED {
        return;
    }
    // With the burst on, the hit is split into pieces and splash bits that
    // carry the ball's own area; depositing the whole ball here as well would
    // count the snow twice.
    if crate::burst::enabled() && ev.self_velocity.length() >= crate::burst::MIN_SPLIT_SPEED {
        return;
    }
    // One deposit per ball entity; a ball that bounces again does not keep piling
    // snow. A latch on the *request*, so it lives with the requester and not on the
    // field — the field has no idea who asked.
    if *deposited == ball.entity {
        return;
    }
    // Bevy y-up -> physics y-down.
    let contact = Vec2::new(ev.collision_point.x, -ev.collision_point.y);
    // The outward surface normal points from the contact into the air, i.e.
    // from the contact toward the ball's centre. Using the collision velocity
    // is wrong: the snapshot can already be the post-bounce velocity.
    let normal = (ball.centre - contact)
        .try_normalize()
        .unwrap_or(Vec2::NEG_Y);
    // A ball the game picked up (`snow_area`) hands back the scoop it took; a
    // lumpy ball carries its generated polygon area; the plain circle keeps
    // `pi r^2`. See [`crate::ball::Ball::deposit_area`].
    let area = ball.deposit_area();
    ops.push(
        GroundSource::Ball,
        deposit_op_seeded(contact, normal, area, ball.seed as u32),
    );
    *deposited = ball.entity;
}

/// `SNOW=1`: a thrown ball is snow, so draw its collider with the snow fill
/// instead of the ammunition PBR texture. Retried until the collider factory
/// has inserted the collider. Optional because the `Ball` resource only exists
/// with `BALL=1`, while snow alone (walk, dig) is the common case.
fn paint_snowball(
    ball: Option<Res<Ball>>,
    mut colliders: Query<&mut VelloCollider>,
    mut painted: Local<Option<Entity>>,
) {
    let Some(entity) = ball.as_ref().and_then(|ball| ball.entity) else {
        return;
    };
    if *painted == Some(entity) {
        return;
    }
    if let Ok(mut collider) = colliders.get_mut(entity) {
        collider.set_brush(peniko::Brush::Solid(snow_fill()));
        *painted = Some(entity);
        info!("snow: ball drawn in the snow fill");
    }
}

/// The single place the ground changes.
///
/// Everything that happened since the last tick — a ball hitting, bits sticking, a
/// foot pressing, a hand scooping — arrives as a [`GroundOp`]. They are applied in the
/// order they were posted, the batch is settled once, and the field answers with what
/// it actually did: the cells touched, the area placed or removed, and whether the
/// support surface moved. The rebuild below is driven by that answer and nothing else,
/// so there is no flag set on one schedule and drained on another, and no producer has
/// to know that a cap or a collider refresh is owed.
///
/// Running first in `FixedUpdate` is what makes the answer usable. A band list swapped
/// mid-frame under a loaded foot used to mean the contact report, the collider list
/// and the drawn shape each described a different frame; now they are all rebuilt
/// before the tick reads any of them.
/// The area a queued op asks for, if it is an area request the tick's budget
/// must gate (a landing or a snow cover).
fn area_request(op: &GroundOp) -> Option<f32> {
    match *op {
        GroundOp::Deposit { area, .. } | GroundOp::Cover { area, .. } => Some(area),
        GroundOp::Dig { .. } | GroundOp::Compact { .. } => None,
    }
}

/// The same request with its area cut down (the rest stays in the backlog).
fn with_area(op: GroundOp, area: f32) -> GroundOp {
    match op {
        GroundOp::Deposit {
            pos, normal, salt, ..
        } => GroundOp::Deposit {
            pos,
            normal,
            area,
            salt,
        },
        GroundOp::Cover { lo_x, hi_x, .. } => GroundOp::Cover { lo_x, hi_x, area },
        other => other,
    }
}

fn apply_ground_changes(
    mut commands: Commands,
    mut layer: Option<ResMut<SnowLayer>>,
    queue: Option<Res<GroundOps>>,
    // Engine-side block → entity table. `GroundRegistry` is inserted by
    // `VelloCollisionResponsePlugin`, which is the schedule this system runs in.
    mut registry: ResMut<GroundRegistry>,
    mut scoop: Option<ResMut<crate::game::PickScoop>>,
    mut view: Query<&mut VelloScene, (With<SnowView>, Without<SupportView>)>,
    mut support: Query<&mut VelloScene, (With<SupportView>, Without<SnowView>)>,
    time: Res<Time<Fixed>>,
    mut reported_press: Local<bool>,
    // Area requests (deposits and covers) not yet admitted (see `DEFAULT_DEPOSIT_BUDGET`).
    mut backlog: Local<Vec<(GroundSource, GroundOp)>>,
    mut backlog_logged: Local<bool>,
) {
    let (Some(mut layer), Some(queue)) = (layer.as_mut(), queue) else {
        return;
    };
    let budget = crate::env::env_f32("DEPOSIT_BUDGET").unwrap_or(DEFAULT_DEPOSIT_BUDGET);
    let mut batch: Vec<(GroundSource, GroundOp)> = Vec::new();
    for (from, op) in queue.take() {
        // Deposits and covers are requests for area; they wait their turn.
        if matches!(op, GroundOp::Deposit { .. } | GroundOp::Cover { .. }) && budget > 0.0 {
            backlog.push((from, op));
        } else {
            batch.push((from, op));
        }
    }
    // Admit the backlog oldest-first until this tick's area is spent; an area
    // request that does not fit lands in part and keeps the rest for the next tick.
    let mut room = budget;
    let mut kept: Vec<(GroundSource, GroundOp)> = Vec::new();
    for (from, op) in backlog.drain(..) {
        let Some(area) = area_request(&op) else {
            batch.push((from, op));
            continue;
        };
        if room <= 1e-3 {
            kept.push((from, op));
        } else if area <= room {
            room -= area;
            batch.push((from, op));
        } else {
            batch.push((from, with_area(op, room)));
            kept.push((from, with_area(op, area - room)));
            room = 0.0;
        }
    }
    *backlog = kept;
    if !backlog.is_empty() && !*backlog_logged {
        *backlog_logged = true;
        info!(
            "snow: deposit backlog building (budget {budget:.0} px²/tick): {} op(s) waiting",
            backlog.len()
        );
    } else if backlog.is_empty() && *backlog_logged {
        *backlog_logged = false;
        info!("snow: deposit backlog drained");
    }
    let mut applied = walker_snow::Applied::default();
    if !batch.is_empty() {
        let ops: Vec<GroundOp> = batch.iter().map(|(_, op)| *op).collect();
        applied = layer.snow.apply_ops(&ops);
        let mut bits = 0usize;
        let mut bit_area = 0.0f32;
        let mut trig = 0usize;
        let mut trig_area = 0.0f32;
        for ((from, op), out) in batch.iter().zip(&applied.outcomes) {
            match from {
                // Each action is reported as its requester would have reported it,
                // now that its outcome is known instead of assumed.
                GroundSource::Ball | GroundSource::Piece => {
                    let GroundOp::Deposit { pos, normal, .. } = op else {
                        continue;
                    };
                    if out.dirty.is_none() {
                        if *from == GroundSource::Piece {
                            info!(
                                "snow: piece deposited 0 px² at ({:.0}, {:.0}) (no room)",
                                pos.x, pos.y
                            );
                        }
                        continue;
                    }
                    if *from == GroundSource::Ball {
                        info!(
                            "snow: deposited {:.0} px² at ({:.0}, {:.0}), normal ({:.2}, {:.2})",
                            out.amount, pos.x, pos.y, normal.x, normal.y
                        );
                    } else {
                        info!(
                            "snow: piece deposited {:.0} px² at ({:.0}, {:.0})",
                            out.amount, pos.x, pos.y
                        );
                    }
                }
                GroundSource::Bit => {
                    if out.dirty.is_some() {
                        bits += 1;
                        bit_area += out.amount;
                    }
                }
                GroundSource::Hand { slot } => {
                    if out.amount <= 1e-3 {
                        continue;
                    }
                    // The scoop is credited from what the dig took, at the moment it
                    // took it — not from what the hand asked for.
                    if let Some(s) = scoop.as_mut().filter(|s| s.window) {
                        s.taken += out.amount;
                    }
                    let GroundOp::Dig { center, radius, .. } = op else {
                        continue;
                    };
                    info!(
                        "snow: hand dig slot {slot} at t={:.2}: removed {:.0} px² at ({:.0}, {:.0}), radius {:.0}",
                        time.elapsed_secs(),
                        out.amount,
                        center.x,
                        center.y,
                        radius
                    );
                }
                GroundSource::Trigger => {
                    if out.dirty.is_some() {
                        trig += 1;
                        trig_area += out.amount;
                    }
                }
                GroundSource::Foot => {
                    if out.dirty.is_some() && !*reported_press {
                        *reported_press = true;
                        let GroundOp::Compact {
                            contact,
                            normal,
                            width,
                            ..
                        } = op
                        else {
                            continue;
                        };
                        info!(
                            "snow: foot compaction at ({:.0}, {:.0}), normal ({:.2}, {:.2}), width {:.0}",
                            contact.x, contact.y, normal.x, normal.y, width
                        );
                    }
                }
            }
        }
        if bits > 0 {
            info!("snow: splash deposited {bit_area:.0} px² in {bits} bits");
        }
        if trig > 0 {
            // Per firing tick: the rebuild the defect needs, at a moment the run
            // can name. `moved` means loaded ground actually re-entered colliders.
            info!(
                "snow: trigger t={:.3}: {trig} op(s), {trig_area:.0} px², support {}",
                time.elapsed_secs(),
                if applied.support_moved {
                    "moved (blocks rebuilt)"
                } else {
                    "held"
                }
            );
        }
    }
    // Startup wrote the mounds and the uniform layer straight into the grid, so the
    // first tick has to publish both shapes even though it applied no action. Without
    // this the support colliders would never exist: this is the only place they are
    // ever spawned.
    let first = layer.unbuilt;
    layer.unbuilt = false;
    if applied.is_clean() && !first {
        return;
    }
    if let Some(b) = applied.dirty {
        trace!(
            "snow: {} action(s) touched {} x {} px, support {}",
            batch.len(),
            b.width(),
            b.height(),
            if applied.support_moved {
                "moved"
            } else {
                "held (no collider rebuild)"
            }
        );
    }
    rebuild_view(
        &mut commands,
        &mut layer,
        &mut registry,
        applied.support_moved || first,
        applied.dirty,
        &mut view,
        &mut support,
    );
}

/// Publish the field: the drawn shape always, the ground colliders only when the
/// batch moved the surface. `dirty` is the union of the cells that changed, and it
/// now DOES scope the rebuild: only blocks whose x span intersects it (plus one
/// cell of slack for the shared boundary sample and bilinear reach) are respawned.
/// A block keeps its index across a respawn, so `GroundRegistry` and any guard
/// anchor pointing through it stay valid; compaction never gets here at all (the
/// compressed depth is invariant under a press).
fn rebuild_view(
    commands: &mut Commands,
    layer: &mut SnowLayer,
    registry: &mut GroundRegistry,
    support_moved: bool,
    dirty: Option<Bounds>,
    view: &mut Query<&mut VelloScene, (With<SnowView>, Without<SupportView>)>,
    support: &mut Query<&mut VelloScene, (With<SupportView>, Without<SnowView>)>,
) {
    let built = build_scene(&layer.snow);
    for mut target in view.iter_mut() {
        *target = built.clone();
    }
    if !support_moved {
        return;
    }
    // Only a landing or a dig gets here: compaction repacks in place and leaves the
    // compressed depth unchanged, so the surface a foot stands on did not move.
    let snow = &layer.snow;
    let rect = match dirty {
        // `first` with no batch (startup wrote the grid directly): build every block.
        None => snow.bounds(),
        Some(b) => Bounds::new(
            Vec2::new(b.min.x - snow.cell(), b.min.y),
            Vec2::new(b.max.x + snow.cell(), b.max.y),
        ),
    };
    let mut rise = 0.0f32;
    for block in snow.ground_blocks_in(rect, GROUND_BLOCK_COLS) {
        // Upward move of this block's surface since the last build (physics y is down,
        // so a smaller y is higher).
        if let Some(old) = layer.surfaces.get(&block.index) {
            if old.len() == block.points.len() {
                for (o, n) in old.iter().zip(&block.points) {
                    rise = rise.max(o.y - n.y);
                }
            }
        }
        layer.surfaces.insert(block.index, block.points.clone());
        // A block keeps its entity across a rebuild: the collider is REPLACED in place,
        // not despawned and respawned (`GROUND_RESPAWN=1` restores the old behaviour for
        // A/B). The engine sees a changed collider on a live entity, so contacts, the
        // raytrace and the guard keep one identity for the block's whole life.
        let respawn = crate::env::env_flag("GROUND_RESPAWN");
        let entity = match layer.blocks.get(&block.index).copied() {
            Some(old) if !respawn => {
                let (collider, transform) = block_band_collider(&block);
                commands.entity(old).insert((collider, transform));
                old
            }
            Some(old) => {
                commands.entity(old).despawn();
                spawn_block_band(commands, &block)
            }
            None => spawn_block_band(commands, &block),
        };
        // The index is the id; the entity is who currently answers to it.
        layer.blocks.insert(block.index, entity);
        registry.set(block.index, entity);
    }
    if rise > layer.max_rise + 0.05 {
        layer.max_rise = rise;
        info!("snow: support rose {rise:.2} px in one rebuild (new maximum)");
    }
    // Debug view: one red line on the snowed part of the support surface. Bare
    // blocks coincide with the terrain (which has its own picture), so the line
    // keeps the old meaning — "snow support is here" — while the COLLIDERS now
    // cover every block, bare or not.
    let mut line = VelloScene::default();
    if support_debug_enabled() {
        let curve = support_curve(snow);
        if !curve.elements().is_empty() {
            line.stroke(
                &kurbo::Stroke::new(1.5),
                kurbo::Affine::IDENTITY,
                support_line_color(),
                None,
                &curve,
            );
        }
    }
    for mut target in support.iter_mut() {
        *target = line.clone();
    }
}

/// The support surface as a world-space (physics y-down) quad curve: one open
/// subpath per block that carries snow, matching the colliders' top edge.
fn support_curve(snow: &Snow) -> kurbo::BezPath {
    let mut path = kurbo::BezPath::new();
    for block in snow.ground_blocks(GROUND_BLOCK_COLS) {
        if block.max_depth < walker_snow::SUPPORT_MIN_DEPTH || block.points.len() < 2 {
            continue;
        }
        path.move_to(pt(block.points[0]));
        for q in &block.quads {
            path.quad_to(pt(q[1]), pt(q[2]));
        }
    }
    path
}

/// `SNOW_TRIGGER=<s>` — the constructed rebuild-under-load, the acceptance
/// instrument step (b) exists to allow.
///
/// The kneel used to be a lottery because the whole-map rebuild could land on any
/// tick relative to the loaded stance — and pinning the particle clock (§6) removed
/// that variation along with the repro. This system replaces the luck with a
/// schedule: from fixed second `<s>` for 0.4 s, EVERY tick queues a ground op at
/// each foot's own position. The apply point runs after, so the batch is applied —
/// and the colliders rebuilt — at one enumerable moment of the tick, with a foot
/// standing on them. A swung foot sits in air: a deposit finds no eligible cells
/// and the batch reports itself clean, so only load-bearing ticks rebuild.
///
/// Modes, each stressing a DIFFERENT failure:
/// - `deposit` (default) raises the surface under the foot. `SNOW_TRIGGER_AREA`
///   px²/tick per foot, default 150.
/// - `dig` (`SNOW_TRIGGER_MODE=dig`) LOWERS the support out from under the foot —
///   the scenario that strands a stale outside anchor at a band seam (the raw-point
///   bug) while a curve-referenced anchor re-resolves to the new surface.
///   `SNOW_TRIGGER_VOLUME` px³/tick per foot, default 2000, radius 30 px.
/// - `fall` (`SNOW_TRIGGER_MODE=fall`) is continuous snowfall: one `GroundOp::Cover`
///   per walker per tick spreads `SNOW_TRIGGER_AREA` px² uniformly over the strip
///   `SNOW_FALL_BEHIND`/`AHEAD` around the walker; every 10 px column gets the same
///   share at its own snow top.
///
/// The discriminating measurement is not the kneel — with the armed-only
/// exemption (commit (a)) already merged, an unarmed frame falls back to soft
/// collision, so nothing sinks unboundedly on EITHER tree. It is the guard's own
/// verdict: `far-from-plane` misses, the deep signature of a stale anchor, should
/// appear on the raw-point tree and not on the curve-anchor tree.
fn trigger_landing(
    time: Res<Time<Fixed>>,
    ops: Option<Res<GroundOps>>,
    rigs: Query<&WalkerRig>,
    particles: Query<&VelloParticle>,
    mut logged: Local<bool>,
) {
    let Some(at) = crate::env::env_f32("SNOW_TRIGGER") else {
        return;
    };
    let Some(ops) = ops else {
        return;
    };
    let t = time.elapsed_secs();
    // `SNOW_TRIGGER_SECS` stretches the window (default 0.4 s): a long window is the
    // continuous-deposit run — the support keeps rising under the walker.
    let secs = crate::env::env_f32("SNOW_TRIGGER_SECS").unwrap_or(0.4);
    if t < at || t > at + secs {
        return;
    }
    let dig = std::env::var("SNOW_TRIGGER_MODE")
        .map(|v| v.trim().eq_ignore_ascii_case("dig"))
        .unwrap_or(false);
    let amount = crate::env::env_f32(if dig {
        "SNOW_TRIGGER_VOLUME"
    } else {
        "SNOW_TRIGGER_AREA"
    })
    .unwrap_or(if dig { 2000.0 } else { 150.0 });
    // `SNOW_TRIGGER_MODE=fall`: snowfall. `SNOW_TRIGGER_AREA` px² per tick in TOTAL,
    // spread uniformly over a strip around the walker (`SNOW_FALL_BEHIND`/`AHEAD`),
    // so the floor rises everywhere the walker is about to step instead of in a mound
    // that a moving foot leaves behind. One `Cover` per walker: every 10 px column
    // under the strip gets the same share at its own snow top, so no column can win a
    // heap contest against its neighbours.
    let fall = std::env::var("SNOW_TRIGGER_MODE")
        .map(|v| v.trim().eq_ignore_ascii_case("fall"))
        .unwrap_or(false);
    if !*logged {
        *logged = true;
        let tick = (t / time.delta_secs().max(1e-6)).round() as u64;
        info!(
            "snow: trigger window t={at:.2}..{:.2} (from tick {tick}): {} {amount:.0} px²/tick {}",
            at + secs,
            if dig {
                "dig"
            } else if fall {
                "cover"
            } else {
                "deposit"
            },
            if fall {
                "over the strip"
            } else {
                "at each foot"
            }
        );
    }
    if fall {
        let behind = crate::env::env_f32("SNOW_FALL_BEHIND").unwrap_or(100.0);
        let ahead = crate::env::env_f32("SNOW_FALL_AHEAD").unwrap_or(200.0);
        for rig in &rigs {
            let low = (0..2)
                .filter_map(|slot| particles.get(rig.handles.feet[slot]).ok())
                .map(|p| p.particle.pos)
                .max_by(|a, b| a.y.total_cmp(&b.y));
            let Some(base) = low else {
                continue;
            };
            ops.push(
                GroundSource::Trigger,
                GroundOp::Cover {
                    lo_x: base.x - behind,
                    hi_x: base.x + ahead,
                    area: amount,
                },
            );
        }
        return;
    }
    for rig in &rigs {
        for slot in 0..2 {
            let Ok(fp) = particles.get(rig.handles.feet[slot]) else {
                continue;
            };
            let pos = fp.particle.pos;
            let op = if dig {
                GroundOp::Dig {
                    center: pos,
                    radius: 30.0,
                    volume: amount,
                }
            } else {
                GroundOp::Deposit {
                    pos,
                    normal: Vec2::NEG_Y,
                    area: amount,
                    salt: 0x7113 + slot as u32,
                }
            };
            ops.push(GroundSource::Trigger, op);
        }
    }
}

/// Press the layer under each foot from last tick's collision batch.
///
/// Only contacts with a **snow support band** count: the base terrain and
/// platforms are ignored, so a foot on bare ground cannot press snow that
/// happens to sit above another cell. The contact point is taken on the static
/// support side (the pair's other side can be the foot's deep, penetrating
/// frame point). The normal is geometric — from the contact toward the foot
/// particle — which matches the ball path and avoids depending on the event's
/// normal ordering. Points are in Bevy space (y-up), flipped to physics y-down.
/// Reads only. The press it observes becomes a [`GroundOp::Compact`]; the apply
/// point decides whether the field moved, and says so in the foot's terms.
fn compact_feet(
    batch: Option<Res<CollisionEventBatch>>,
    layer: Option<Res<SnowLayer>>,
    ops: Option<Res<GroundOps>>,
    rigs: Query<&WalkerRig>,
    particles: Query<&VelloParticle>,
    time: Res<Time<Fixed>>,
) {
    let (Some(batch), Some(layer), Some(ops)) = (batch, layer, ops) else {
        return;
    };
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    let width = layer.foot_width;
    for rig in &rigs {
        for slot in 0..2 {
            let foot = rig.handles.foot_colliders[slot];
            let Ok(fp) = particles.get(rig.handles.feet[slot]) else {
                continue;
            };
            let foot_pos = fp.particle.pos;
            // Average the support-side contact points for this foot.
            let mut sum = Vec2::ZERO;
            let mut n = 0u32;
            for entry in &batch.entries {
                let ev = &entry.event;
                let (foot_is_a, other) = if ev.entity_a == foot {
                    (true, ev.entity_b)
                } else if ev.entity_b == foot {
                    (false, ev.entity_a)
                } else {
                    continue;
                };
                if !layer.is_ground(other) {
                    continue; // platforms / the ball do not press snow
                }
                let p = if foot_is_a {
                    ev.collision_point_b
                } else {
                    ev.collision_point_a
                };
                sum += Vec2::new(p.x, -p.y);
                n += 1;
            }
            if n == 0 {
                continue;
            }
            let contact = sum / n as f32;
            // Support bands are floor-like by construction, so the press must
            // point into the air (up, negative physics y). During a drop the
            // foot particle can lag below the contact (penetration), which
            // would otherwise aim the press into the ground.
            let mut normal = (foot_pos - contact).try_normalize().unwrap_or(Vec2::NEG_Y);
            if normal.y > 0.0 {
                normal = -normal;
            }
            ops.push(
                GroundSource::Foot,
                GroundOp::Compact {
                    contact,
                    normal,
                    width,
                    dt,
                },
            );
        }
    }
}

/// One hand's dig hysteresis. A hand digs once on entering the drawn snow, then
/// stays disarmed until it is out of the snow and has risen clear of the hole
/// it made (the dig empties the sample at the hand while the hand is still
/// down, so "inside" alone cannot gate a re-arm).
#[derive(Debug, Clone, Copy)]
struct DigLatch {
    armed: bool,
    dig_y: f32,
}

impl Default for DigLatch {
    fn default() -> Self {
        Self {
            armed: true,
            dig_y: f32::INFINITY,
        }
    }
}

impl DigLatch {
    /// Should this hand dig now? Re-arms on a risen, out-of-snow hand.
    fn wants_dig(&mut self, inside: bool, hand_y: f32) -> bool {
        if !self.armed && !inside && hand_y <= self.dig_y - DIG_REARM_ABOVE {
            self.armed = true;
        }
        self.armed && inside
    }

    /// Consume the scoop and remember where it happened.
    fn dug(&mut self, hand_y: f32) {
        self.armed = false;
        self.dig_y = hand_y;
    }
}

/// Ask for a scoop when the acting hand enters the drawn snow.
///
/// The pickup clip has no clip event (its hand speed is below the release
/// detector's threshold), so the action is recognised positionally: while the
/// walker is in `LocoMode::Mocap`, the acting hand (right by default;
/// `SNOW_DIG_HAND=left` for a mirrored clip) requests one brush where it is.
///
/// This system only decides *whether the hand is digging*. What the brush took is
/// answered at the apply point, which is also where the scoop gets credited — before,
/// the request assumed it would get the whole volume and simply hoped the dig
/// delivered it. Hand positions are already physics y-down, the same frame as the
/// grid.
fn dig_hands(
    layer: Option<Res<SnowLayer>>,
    ops: Option<Res<GroundOps>>,
    rigs: Query<(Entity, &WalkerRig, &Walker)>,
    particles: Query<&VelloParticle>,
    mut latches: Local<HashMap<(Entity, usize), DigLatch>>,
) {
    let (Some(layer), Some(ops)) = (layer, ops) else {
        return;
    };
    let (radius, volume) = (layer.dig_radius, layer.dig_volume);
    for (entity, rig, walker) in &rigs {
        if walker.state.mode != LocoMode::Mocap {
            continue;
        }
        let Some((left, right)) = rig.arms else {
            continue;
        };
        let slot = layer.dig_hand;
        let arm = if slot == 0 { left } else { right };
        let Ok(p) = particles.get(arm.parts[3]) else {
            continue;
        };
        let hand = p.particle.pos;
        let inside = layer.snow.sample(hand).total() > DIG_ENTER_EPS;
        let latch = latches.entry((entity, slot)).or_default();
        if !latch.wants_dig(inside, hand.y) {
            continue;
        }
        // `wants_dig` already requires the hand to be in drawn snow, judged on the
        // field as the last tick left it. A fringe touch with nothing under the brush
        // does not consume the latch, so the hand can dig on a later frame — the
        // removal it turns out to have taken is answered at the apply point.
        latch.dug(hand.y);
        ops.push(
            GroundSource::Hand { slot },
            GroundOp::Dig {
                center: hand,
                radius,
                volume,
            },
        );
    }
}

/// One closed band for one ground block: the block surface on top, dropped to
/// `BAND_BELOW` below its lowest point, closed across the base. Mimics
/// `spawn_blob`'s local y-down frame and Bevy y-up bbox.
///
/// EVERY block is a collider — bare or snowed — so the map carries one ground
/// family with no slab/band seam. The element count is fixed by the block's
/// sample count (never by the snow), which is what keeps `(block, quad)` a
/// stable curve id for the guard anchor across rebuilds.
/// The collider and transform for one ground block: the closed band (surface profile,
/// a skirt below, closed across the bottom), positioned at its own centre.
fn block_band_collider(block: &GroundBlock) -> (VelloCollider, Transform) {
    let points = &block.points;
    let min_x = block.min_x;
    let max_x = block.max_x;
    let (min_y, max_y) = (block.bounds.min.y, block.bounds.max.y);
    let bottom = max_y + BAND_BELOW;
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + bottom);
    let local = |p: Vec2| kurbo::Point::new((p.x - cx) as f64, (p.y - cy) as f64);

    let mut path = kurbo::BezPath::new();
    path.move_to(local(points[0]));
    for q in &block.quads {
        path.quad_to(local(q[1]), local(q[2]));
    }
    let first = points[0];
    let last = points[points.len() - 1];
    path.line_to(kurbo::Point::new(
        (last.x - cx) as f64,
        (bottom - cy) as f64,
    ));
    path.line_to(kurbo::Point::new(
        (first.x - cx) as f64,
        (bottom - cy) as f64,
    ));
    path.close_path();

    let shape = path_to_ccw_quad_path(&path);
    let bbox = kurbo::Rect::new(
        (min_x - cx) as f64,
        (cy - bottom) as f64,
        (max_x - cx) as f64,
        (cy - min_y) as f64,
    );
    let transform = Transform::from_xyz(cx, -cy, 0.0);
    let collider = VelloCollider::new(
        &shape,
        None,
        &bbox,
        Vec2::ZERO,
        peniko::Brush::Solid(support_line_color()),
        0.0,
        false,
        None,
        None,
        None,
        bevy_vello::collision::CollisionLayer::Scenery,
        transform,
        VELLO_COLLISION_COOL_DOWN_TIME,
    );
    (collider, transform)
}

fn spawn_block_band(commands: &mut Commands, block: &GroundBlock) -> Entity {
    let (collider, transform) = block_band_collider(block);
    commands
        .spawn((
            VelloSceneBundle {
                transform,
                ..default()
            },
            collider,
            // The ground band is physics only; its debug mark is the red line
            // in `SupportView` (over the snowed part), not a collider fill.
            ColliderDebugHidden,
        ))
        .id()
}

fn pt(p: Vec2) -> kurbo::Point {
    kurbo::Point::new(p.x as f64, p.y as f64)
}

fn build_scene(snow: &Snow) -> VelloScene {
    let mut scene = VelloScene::default();
    let mut body = kurbo::BezPath::new();

    // A height-field outline is left-to-right and gets one connected band: the
    // snow stays joined across steps instead of being drawn as one island per
    // tread. Closed outlines (the `WALL_X` rectangle) have no single-valued top
    // profile, so they keep the per-run path.
    for samples in snow.terrain().outlines() {
        if is_open_heightfield(samples) {
            add_outline_band(&mut body, snow, samples);
        } else {
            add_run_bands(&mut body, snow, samples);
        }
    }

    if !body.elements().is_empty() {
        scene.fill(
            peniko::Fill::NonZero,
            kurbo::Affine::IDENTITY,
            snow_fill(),
            None,
            &body,
        );
    }

    scene
}

/// A left-to-right height-field outline: x never decreases. Its snow surface is
/// one profile, so it can be drawn as a single band.
fn is_open_heightfield(samples: &[walker_snow::OutlineSample]) -> bool {
    samples.len() >= 2 && samples.windows(2).all(|w| w[1].p.x >= w[0].p.x - 1e-3)
}

/// True when this sample's top stands clear of the terrain beneath it.
fn top_is_snow(top: Option<Vec2>, base: Vec2) -> bool {
    top.is_some_and(|t| (t - base).length() > DEPTH_EPS)
}

/// Inclusive index spans of a depth profile above [`DEPTH_EPS`].
fn snow_spans(depths: &[f32]) -> Vec<(usize, usize)> {
    let mut spans = Vec::new();
    let mut i = 0;
    while i < depths.len() {
        if depths[i] <= DEPTH_EPS {
            i += 1;
            continue;
        }
        let lo = i;
        while i + 1 < depths.len() && depths[i + 1] > DEPTH_EPS {
            i += 1;
        }
        spans.push((lo, i));
        i += 1;
    }
    spans
}

/// One band over a whole left-to-right height-field outline.
///
/// Every sample gets a top point. Floor-like snow spans use [`top_profile`]; a
/// non-floor span (a riser) between two snow tops is interpolated across; bare
/// samples stay on the terrain. Filling between the full outline and this
/// profile draws the field's union, so the snow is connected through a step
/// instead of ending in one island per tread. The cell field is genuinely
/// connected there whenever the layer is thicker than the riser; where both
/// sides are bare the profile stays on the ground and no bridge is drawn.
fn add_outline_band(
    body: &mut kurbo::BezPath,
    snow: &Snow,
    samples: &[walker_snow::OutlineSample],
) {
    let n = samples.len();
    let depths: Vec<f32> = samples.iter().map(|s| snow.column_depth(s.p)).collect();
    let mut top: Vec<Option<Vec2>> = vec![None; n];
    let mut drops: Vec<usize> = Vec::new();

    // 1. Floor-like snow spans, shaped by the same filter as the per-run path.
    let mut i = 0;
    while i < n {
        if !samples[i].floor_like {
            i += 1;
            continue;
        }
        let start = i;
        while i + 1 < n && samples[i + 1].floor_like {
            i += 1;
        }
        let end = i;
        let run = &samples[start..=end];
        let run_depths = &depths[start..=end];
        for (lo, hi) in snow_spans(run_depths) {
            let lo = lo.saturating_sub(1);
            let hi = (hi + 1).min(run.len() - 1);
            for (offset, p) in top_profile(&run[lo..=hi], &run_depths[lo..=hi])
                .into_iter()
                .enumerate()
            {
                top[start + lo + offset] = Some(p);
            }
        }
        i = end + 1;
    }

    // 2. Non-floor spans (risers) between two snow tops: drop the top at the
    //    same sample gap where the terrain itself drops, so the snow keeps the
    //    step's steep face instead of ramping across it. If either side is bare
    //    there is no field bridge, so leave the span on the terrain.
    let mut i = 0;
    while i < n {
        if samples[i].floor_like {
            i += 1;
            continue;
        }
        let start = i;
        while i < n && !samples[i].floor_like {
            i += 1;
        }
        let end = i - 1;
        if start > 0 && i < n {
            let left = top[start - 1].filter(|t| top_is_snow(Some(*t), samples[start - 1].p));
            let right = top[i].filter(|t| top_is_snow(Some(*t), samples[i].p));
            if let (Some(a), Some(b)) = (left, right) {
                // The base's largest y jump over this span is the riser.
                let mut drop = start;
                let mut biggest = 0.0;
                for k in start..=i {
                    let dy = (samples[k].p.y - samples[k - 1].p.y).abs();
                    if dy > biggest {
                        biggest = dy;
                        drop = k;
                    }
                }
                // Keep the riser sample's own x: copying the neighbour's whole
                // point would shift the riser, drawing the step face wider than
                // the terrain's own 2 px face.
                for idx in start..=end {
                    let y = if idx < drop { a.y } else { b.y };
                    top[idx] = Some(Vec2::new(samples[idx].p.x, y));
                }
                drops.push(drop);
            }
        }
    }

    // 3. One fill between the full outline and the shaped top. A bare sample's
    //    top is the terrain, so the profile pinches there instead of crossing a
    //    dug hole. The treads are smoothed independently and joined by a
    //    straight riser: smoothing across a drop would round the step into a
    //    ramp, visibly shallower than the terrain's own riser.
    let tops: Vec<Vec2> = (0..n)
        .map(|idx| top[idx].unwrap_or(samples[idx].p))
        .collect();
    let mut top_points: Vec<Vec2> = Vec::with_capacity(n);
    let mut seg_start = 0;
    for &drop in drops.iter().chain(std::iter::once(&n)) {
        let seg_end = drop.saturating_sub(1);
        if seg_start <= seg_end {
            top_points.extend(smooth_open(&tops[seg_start..=seg_end], 2));
        }
        seg_start = drop;
    }
    let Some(top_last) = top_points.last() else {
        return;
    };
    body.move_to(pt(samples[0].p));
    for s in &samples[1..] {
        body.line_to(pt(s.p));
    }
    body.line_to(pt(*top_last));
    for p in top_points.iter().rev() {
        body.line_to(pt(*p));
    }
    body.close_path();
}

/// Fallback for closed outlines: one band per run (floor-like or a face), and
/// per snow span inside it. Used for the `WALL_X` rectangle, whose top is not a
/// single-valued profile of x.
fn add_run_bands(body: &mut kurbo::BezPath, snow: &Snow, samples: &[walker_snow::OutlineSample]) {
    let mut i = 0;
    while i < samples.len() {
        let floor = samples[i].floor_like;
        let start = i;
        while i + 1 < samples.len() && samples[i + 1].floor_like == floor {
            i += 1;
        }
        let run = &samples[start..=i];
        // A floor run lifts by the column area (independent of where the cell
        // rows fall). A face run lifts along its own normal: wall snow sits
        // beside the solid, not above it, so its vertical column depth is zero.
        let depths: Vec<f32> = run
            .iter()
            .map(|s| {
                if floor {
                    snow.column_depth(s.p)
                } else {
                    snow.visible_depth(s.p, s.n)
                }
            })
            .collect();
        // Prints, digs and wall lumps change the depth cell by cell, so split
        // on bare samples and keep one on each side. The smoothed top then
        // lands on the bare surface at a lip instead of ending in mid-air.
        for (lo, hi) in snow_spans(&depths) {
            let lo = lo.saturating_sub(1);
            let hi = (hi + 1).min(run.len() - 1);
            add_snow_band(body, &run[lo..=hi], &depths[lo..=hi]);
        }
        i += 1;
    }
}

/// Add one curved snow band: the top is the outline sample lifted by its column
/// depth, Chaikin corner-cut and fitted to a C1 quad chain; the base follows the
/// exact terrain outline. `depths` runs parallel to `run`.
fn add_snow_band(body: &mut kurbo::BezPath, run: &[walker_snow::OutlineSample], depths: &[f32]) {
    let top = top_profile(run, depths);
    let smooth = smooth_open(&top, 2);
    let quads = walker_snow::fit::open(&smooth);
    if quads.is_empty() {
        return;
    }

    // Closed band: along the smooth top, down to the terrain, back along the
    // exact outline.
    body.move_to(pt(quads[0][0]));
    for q in &quads {
        body.quad_to(pt(q[1]), pt(q[2]));
    }
    body.line_to(pt(run[run.len() - 1].p));
    for s in run[..run.len() - 1].iter().rev() {
        body.line_to(pt(s.p));
    }
    body.close_path();
}

/// The shaped top of one snow span: each outline sample lifted along its
/// outward normal by the tent-filtered column depth.
fn top_profile(run: &[walker_snow::OutlineSample], depths: &[f32]) -> Vec<Vec2> {
    let softened = smooth_depths(depths, DEPTH_SMOOTH_RADIUS);
    run.iter()
        .zip(softened)
        .map(|(s, d)| s.p + s.n * d)
        .collect()
}

/// Tent-filter the depth profile over `±radius` samples, keeping the endpoints
/// pinned so a band still meets the bare ground at a dug lip. A tent (rather
/// than a box) weights the sample more than its neighbours, so print floors and
/// dug bottoms keep their depth while only the walls are ramped.
fn smooth_depths(values: &[f32], radius: usize) -> Vec<f32> {
    let n = values.len();
    let mut out = values.to_vec();
    if n < 3 || radius == 0 {
        return out;
    }
    for i in 1..n - 1 {
        let lo = i.saturating_sub(radius);
        let hi = (i + radius).min(n - 1);
        let mut sum = 0.0;
        let mut weight = 0.0;
        for k in lo..=hi {
            let w = (radius + 1 - i.abs_diff(k)) as f32;
            sum += values[k] * w;
            weight += w;
        }
        out[i] = sum / weight;
    }
    out
}

/// Chaikin corner cutting on an open polyline; the endpoints are kept.
fn smooth_open(points: &[Vec2], iterations: usize) -> Vec<Vec2> {
    let mut cur = points.to_vec();
    for _ in 0..iterations {
        if cur.len() < 3 {
            break;
        }
        let mut next = Vec::with_capacity(cur.len() * 2);
        next.push(cur[0]);
        for w in cur.windows(2) {
            next.push(0.75 * w[0] + 0.25 * w[1]);
            next.push(0.25 * w[0] + 0.75 * w[1]);
        }
        next.push(*cur.last().unwrap());
        cur = next;
    }
    cur
}

#[cfg(test)]
mod tests {
    use super::{smooth_depths, smooth_open, DigLatch};
    use bevy::prelude::Vec2;

    #[test]
    fn stair_top_steps_by_the_riser_height() {
        use walker_terrain::HeightMapSource;
        let map = crate::maps::SlopeStairs::default();
        let height = crate::maps::TerrainProvider::height_map(&map);
        let terrain = walker_snow::Terrain::heightfield(
            super::SNOW_BOUNDS,
            walker_snow::DEFAULT_CELL,
            super::OUTLINE_STEP,
            |x| height.height(x),
        );
        let mut snow = walker_snow::Snow::new(terrain);
        super::fill_layer(&mut snow, 60.0);
        snow.cap();
        let samples = &snow.terrain().outlines()[0];
        let find = |x: f32| {
            samples
                .iter()
                .find(|s| (s.p.x - x).abs() < 1e-3)
                .unwrap_or_else(|| panic!("no outline sample at x={x}"))
        };
        let (lower, riser, upper) = (find(498.0), find(500.0), find(502.0));
        assert!(
            lower.floor_like && upper.floor_like,
            "treads are floor-like"
        );
        assert!(!riser.floor_like, "the sample on the riser is not");
        let top = |s: &walker_snow::OutlineSample| s.p.y + s.n.y * snow.column_depth(s.p);
        let drop = top(lower) - top(upper);
        assert!((drop - 15.0).abs() < 0.5, "riser drop {drop}");
    }

    #[test]
    fn stair_snow_face_is_as_narrow_as_the_terrain_face() {
        use bevy_vello::vello::kurbo;
        use walker_terrain::HeightMapSource;
        let map = crate::maps::SlopeStairs::default();
        let height = crate::maps::TerrainProvider::height_map(&map);
        let terrain = walker_snow::Terrain::heightfield(
            super::SNOW_BOUNDS,
            walker_snow::DEFAULT_CELL,
            super::OUTLINE_STEP,
            |x| height.height(x),
        );
        let mut snow = walker_snow::Snow::new(terrain);
        super::fill_layer(&mut snow, 60.0);
        snow.cap();
        let samples = &snow.terrain().outlines()[0];
        let mut body = kurbo::BezPath::new();
        super::add_outline_band(&mut body, &snow, samples);

        // Every step face, the terrain's and the snow's, drops about one riser
        // over a single outline gap. Copying a neighbour's whole top point used
        // to place the snow's face one sample further along, twice as wide.
        let mut faces = 0;
        let mut prev = None;
        for el in body.elements() {
            match el {
                kurbo::PathEl::MoveTo(p) => prev = Some(p),
                kurbo::PathEl::LineTo(p) => {
                    if let Some(q) = prev {
                        let dy = (p.y - q.y) as f32;
                        if dy.abs() > 14.0 {
                            let dx = (p.x - q.x) as f32;
                            assert!(
                                dx.abs() <= super::OUTLINE_STEP + 0.25,
                                "step face {dx} px wide at x={}",
                                p.x
                            );
                            faces += 1;
                        }
                    }
                    prev = Some(p);
                }
                _ => {}
            }
        }
        assert!(
            faces > 4,
            "found the terrain's and the snow's faces: {faces}"
        );
    }

    #[test]
    fn wall_snow_is_drawn_beside_the_face() {
        use bevy_vello::vello::kurbo;
        let mut terrain = walker_snow::Terrain::heightfield(
            walker_snow::Bounds::new(Vec2::new(-100.0, 0.0), Vec2::new(100.0, 120.0)),
            walker_snow::DEFAULT_CELL,
            super::OUTLINE_STEP,
            |_| 100.0,
        );
        terrain.add_rect(
            walker_snow::Bounds::new(Vec2::new(0.0, 0.0), Vec2::new(40.0, 100.0)),
            super::OUTLINE_STEP,
        );
        let mut snow = walker_snow::Snow::new(terrain);
        snow.deposit(Vec2::new(0.0, 50.0), Vec2::new(-1.0, 0.0), 300.0);
        snow.cap();
        let wall = snow.terrain().outlines().last().unwrap();

        // The snow sits beside the face, so the vertical column depth there is
        // zero and the face's own normal ray is what sees it.
        let face = wall
            .iter()
            .find(|s| s.p.x.abs() < 1e-3 && (s.p.y - 50.0).abs() < 5.0)
            .expect("a left-face sample near the deposit");
        assert!(!face.floor_like, "the face is not floor-like");
        assert_eq!(snow.column_depth(face.p), 0.0, "no snow above the face");
        let depth = snow.visible_depth(face.p, face.n);
        assert!(depth > 0.5, "the face has snow beside it: {depth}");

        let mut body = kurbo::BezPath::new();
        super::add_run_bands(&mut body, &snow, wall);
        let mut drawn = false;
        for el in body.elements() {
            let p = match el {
                kurbo::PathEl::MoveTo(p)
                | kurbo::PathEl::LineTo(p)
                | kurbo::PathEl::QuadTo(_, p) => p,
                _ => continue,
            };
            if p.x < -0.5 {
                drawn = true;
            }
        }
        assert!(drawn, "the wall lump is drawn beside the face");
    }

    #[test]
    fn depth_blur_keeps_the_lips_and_softens_the_wall() {
        let depth = [0.0, 0.0, 0.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let s = smooth_depths(&depth, 2);
        assert_eq!(s[0], 0.0);
        assert_eq!(s[7], 10.0);
        assert!(s[3] > 0.0 && s[3] < 10.0, "{s:?}");
    }

    #[test]
    fn smoothing_keeps_the_ends_and_rounds_the_corner() {
        let pts = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            Vec2::new(10.0, 10.0),
        ];
        let s = smooth_open(&pts, 2);
        assert_eq!(s.first(), Some(&pts[0]));
        assert_eq!(s.last(), Some(&pts[2]));
        // The square corner is cut: a sample crosses into the inside of it.
        assert!(s.iter().any(|p| p.x < 9.9 && p.y > 0.1), "{s:?}");
        assert!(s.iter().all(|p| p.x <= 10.0 + 1e-4 && p.y <= 10.0 + 1e-4));
    }

    #[test]
    fn one_scoop_per_descent_and_a_risen_rearm() {
        let mut latch = DigLatch::default();
        assert!(latch.wants_dig(true, 300.0), "first entry digs");
        latch.dug(300.0);

        // Still inside (or in the hole it just made): no second scoop.
        assert!(!latch.wants_dig(true, 305.0));
        // Outside but only 19 px up: still disarmed.
        assert!(!latch.wants_dig(false, 281.0));
        // 20 px up and out: re-armed this tick, but not inside, so no dig.
        assert!(!latch.wants_dig(false, 280.0));
        // A new descent digs again.
        assert!(latch.wants_dig(true, 280.0));
    }

    #[test]
    fn a_rise_while_still_inside_does_not_rearm() {
        let mut latch = DigLatch::default();
        assert!(latch.wants_dig(true, 300.0));
        latch.dug(300.0);

        assert!(!latch.wants_dig(true, 270.0), "still buried");
        // Once out at the same height, the rise counts and re-arms.
        assert!(!latch.wants_dig(false, 270.0));
        assert!(latch.wants_dig(true, 270.0));
    }
}
