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
//! land (`burst::on_piece_hit` and the [`SnowDeposits`] queue).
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
//! Every support chunk deeper than 1.5 px becomes a closed, static collider band
//! (support top + the ground beneath). The visible shape and the support
//! colliders have separate dirty flags: deposit and the hand dig move the support
//! and rebuild both, while foot compaction settles the pressed columns to the
//! support (the print's surface meets the foot) with the compressed depth
//! invariant, and re-encodes only the visible shape. Both are rebuilt whole at this scale
//! (~0.2 ms for the 2400 px FBM map); chunked dirty-region rebuilds are a later
//! step.

use std::collections::HashMap;

use bevy::prelude::*;
use bevy::time::Fixed;
use bevy_vello::{
    collision::{
        path_to_ccw_quad_path, ColliderDebugHidden, CollisionEventBatch, VelloCollisionTrigger,
        VELLO_COLLISION_COOL_DOWN_TIME,
    },
    integrations::physics::{
        systems::{run_gpu_collision, update_constraint_world},
        VelloParticle,
    },
    vello::{kurbo, peniko},
    VelloCollider, VelloScene, VelloSceneBundle,
};
use walker_control::{control::LocoMode, plugin::WalkerRig, walker::Walker};

use walker_snow::{Bounds, Cell, Snow, Terrain, DEFAULT_CELL};

use crate::ball::{Ball, Phase};
use crate::maps::{FbmTerrain, FOOT_SURFACE_Y};
use walker_terrain::HeightMapSource;

/// Layer bounds in physics coordinates (y-down). Covers the QA play area and the
/// default wall height.
const SNOW_BOUNDS: Bounds = Bounds {
    min: Vec2::new(-1200.0, 40.0),
    max: Vec2::new(1200.0, 380.0),
};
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

/// One landing of snow, in physics coordinates (y down): where it met the
/// surface, the surface normal into the air, and the visible area it carries.
#[derive(Clone, Copy, Debug)]
pub struct SnowDeposit {
    pub pos: Vec2,
    pub normal: Vec2,
    pub area: f32,
}

/// Where the splash effect (which has no world access) queues the bits that
/// stick. [`apply_snow_deposits`] drains it once per fixed tick, so a whole
/// landing group costs one `cap` and one scene/support rebuild, not one each.
#[derive(Resource, Clone, Default)]
pub struct SnowDeposits(std::sync::Arc<std::sync::Mutex<Vec<SnowDeposit>>>);

impl SnowDeposits {
    pub fn push(&self, deposit: SnowDeposit) {
        if let Ok(mut queue) = self.0.lock() {
            queue.push(deposit);
        }
    }

    fn take(&self) -> Vec<SnowDeposit> {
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

impl SnowLayer {
    /// Place one landing in the grid. The caller settles with [`Self::settle`]
    /// after a batch; a single piece can settle immediately.
    fn place(&mut self, deposit: SnowDeposit) -> bool {
        if self
            .snow
            .deposit_rough(
                deposit.pos,
                deposit.normal,
                deposit.area,
                self.deposit_rough,
                landing_salt(deposit.pos, deposit.area.to_bits()),
            )
            .is_some()
        {
            self.visual_dirty = true;
            self.support_dirty = true;
            true
        } else {
            false
        }
    }

    /// Apply the soft cap after a batch of landings.
    fn settle(&mut self) {
        self.snow.cap();
    }

    /// Land a single piece and settle it at once (chunks are few, so this is
    /// cheaper than the batching the splash needs).
    pub(crate) fn land(&mut self, deposit: SnowDeposit) -> bool {
        let placed = self.place(deposit);
        if placed {
            self.settle();
        }
        placed
    }
}

#[derive(Resource)]
pub struct SnowLayer {
    snow: Snow,
    /// The visible shape needs re-encoding.
    visual_dirty: bool,
    /// The support surface moved: the static collider bands need rebuilding.
    /// Compaction never sets this (it preserves the compressed depth).
    support_dirty: bool,
    /// How irregularly a landing fills its cells (`SNOW_ROUGH`): 0 is the smooth
    /// nearest-first dome, 1 tilts each cell's rank by a whole cell and lets it
    /// take as little as half its room. The placed area never changes.
    deposit_rough: f32,
    /// Width of the disk a foot presses, px.
    foot_width: f32,
    /// Radius of a hand's dig brush, px.
    dig_radius: f32,
    /// Visible area a hand scoop removes, px².
    dig_volume: f32,
    /// Which arm digs: `0` left, `1` right. The pickup's acting hand is the
    /// right; `SNOW_DIG_HAND=left` switches it for a mirrored clip.
    dig_hand: usize,
    /// One deposit per ball entity; a ball that bounces again does not keep
    /// piling snow.
    last_ball: Option<Entity>,
    /// Static support collider entities, rebuilt with the support.
    colliders: Vec<Entity>,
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
        app.add_systems(Update, (rebuild_view, paint_snowball))
            // Landed splash bits are queued by the particle update; drain them
            // in a batch so one landing group settles and rebuilds once.
            .add_systems(
                FixedUpdate,
                apply_snow_deposits.before(compact_feet),
            )
            // Read last tick's collision batch before `run_gpu_collision`
            // clears it, the same detect→respond lag the walking observer uses.
            .add_systems(FixedUpdate, compact_feet.before(run_gpu_collision))
            // The hands act after this tick's walker pose is actuated, and the
            // dig lands before the collision snapshot.
            .add_systems(
                FixedUpdate,
                dig_hands
                    .after(update_constraint_world)
                    .before(run_gpu_collision),
            );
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
    let deposit_rough = crate::env::env_f32("SNOW_ROUGH")
        .unwrap_or(DEPOSIT_ROUGH)
        .clamp(0.0, 1.0);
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
    snow.cap();

    let visible = snow.total_area();
    let chunks = snow.support_chunks().iter().filter(|c| c.usable()).count();
    commands.insert_resource(SnowDeposits::default());
    commands.insert_resource(SnowLayer {
        snow,
        visual_dirty: true,
        support_dirty: true,
        deposit_rough,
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
        last_ball: None,
        colliders: Vec::new(),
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
        "snow: layer over '{}' ({} x {} px, {} soft layer, {:.0} px² visible, {} support chunks)",
        map.name(),
        SNOW_BOUNDS.width(),
        SNOW_BOUNDS.height(),
        if layer_px > 0.0 {
            format!("{layer_px:.0} px")
        } else {
            "test mounds".to_string()
        },
        visible,
        chunks
    );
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
    layer: Option<ResMut<SnowLayer>>,
) {
    let Some(mut layer) = layer else {
        return;
    };
    if ball.phase != Phase::Released {
        return;
    }
    let ev = trigger.event();
    if ball.vel.length() < MIN_HIT_SPEED {
        return;
    }
    // With the burst on, the hit is split into pieces and splash bits that
    // carry the ball's own area; depositing the whole ball here as well would
    // count the snow twice.
    if crate::burst::enabled() && ev.self_velocity.length() >= crate::burst::MIN_SPLIT_SPEED {
        return;
    }
    if layer.last_ball == ball.entity {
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
    let rough = layer.deposit_rough;
    let dirty = layer.snow.deposit_rough(
        contact,
        normal,
        area,
        rough,
        landing_salt(contact, area.to_bits() ^ ball.seed as u32),
    );
    layer.snow.cap();
    layer.last_ball = ball.entity;
    if dirty.is_some() {
        layer.visual_dirty = true;
        layer.support_dirty = true;
        info!(
            "snow: deposited {:.0} px² at ({:.0}, {:.0}), normal ({:.2}, {:.2})",
            area, contact.x, contact.y, normal.x, normal.y
        );
    }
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

/// Drain the bits the splash queued this tick, place them, then cap and mark
/// the scene/support once. A burst drops tens of bits on the same few frames;
/// settling each one separately would rebuild the whole layer each time.
fn apply_snow_deposits(
    mut layer: Option<ResMut<SnowLayer>>,
    queue: Option<Res<SnowDeposits>>,
) {
    let (Some(layer), Some(queue)) = (layer.as_mut(), queue) else {
        return;
    };
    let batch = queue.take();
    if batch.is_empty() {
        return;
    }
    let mut placed = 0.0;
    let mut placed_bits = 0;
    for deposit in batch {
        if layer.place(deposit) {
            placed += deposit.area;
            placed_bits += 1;
        }
    }
    if placed_bits > 0 {
        layer.settle();
        info!("snow: splash deposited {placed:.0} px² in {placed_bits} bits");
    }
}

fn rebuild_view(
    mut commands: Commands,
    mut layer: Option<ResMut<SnowLayer>>,
    mut view: Query<&mut VelloScene, (With<SnowView>, Without<SupportView>)>,
    mut support: Query<&mut VelloScene, (With<SupportView>, Without<SnowView>)>,
) {
    let Some(layer) = layer.as_mut() else {
        return;
    };
    if !layer.visual_dirty && !layer.support_dirty {
        return;
    }
    if layer.visual_dirty {
        layer.visual_dirty = false;
        let built = build_scene(&layer.snow);
        for mut target in &mut view {
            *target = built.clone();
        }
    }
    // Deposit and dig are the only operations that move the support.
    // Compaction repacks in place and leaves the compressed depth unchanged.
    if layer.support_dirty {
        layer.support_dirty = false;
        let old: Vec<Entity> = layer.colliders.drain(..).collect();
        for entity in old {
            commands.entity(entity).despawn();
        }
        layer.colliders = spawn_support_colliders(&mut commands, &layer.snow);
        // Debug view: one red line on the support surface, nothing else.
        let mut line = VelloScene::default();
        if support_debug_enabled() {
            let curve = support_curve(&layer.snow);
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
        for mut target in &mut support {
            *target = line.clone();
        }
    }
}

/// The support surface as a world-space (physics y-down) quad curve: one open
/// subpath per usable support chunk, matching the colliders' top edge.
fn support_curve(snow: &Snow) -> kurbo::BezPath {
    let mut path = kurbo::BezPath::new();
    for chunk in snow.support_chunks() {
        if !chunk.usable() || chunk.points.len() < 2 {
            continue;
        }
        path.move_to(pt(chunk.points[0]));
        for q in &chunk.quads {
            path.quad_to(pt(q[1]), pt(q[2]));
        }
    }
    path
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
fn compact_feet(
    batch: Option<Res<CollisionEventBatch>>,
    layer: Option<ResMut<SnowLayer>>,
    rigs: Query<&WalkerRig>,
    particles: Query<&VelloParticle>,
    time: Res<Time<Fixed>>,
    mut reported: Local<bool>,
) {
    let (Some(batch), Some(mut layer)) = (batch, layer) else {
        return;
    };
    let dt = time.delta_secs();
    if dt <= 0.0 {
        return;
    }
    let width = layer.foot_width;
    let mut changed = false;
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
                if !layer.colliders.contains(&other) {
                    continue; // base terrain / platforms do not press snow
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
            if layer.snow.compact(contact, normal, width, dt).is_some() {
                changed = true;
                if !*reported {
                    *reported = true;
                    info!(
                        "snow: foot compaction at ({:.0}, {:.0}), normal ({:.2}, {:.2}), width {:.0}",
                        contact.x, contact.y, normal.x, normal.y, width
                    );
                }
            }
        }
    }
    if changed {
        layer.visual_dirty = true;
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

/// Dig with the hand during the mocap squash-and-pick.
///
/// The pickup clip has no clip event (its hand speed is below the release
/// detector's threshold), so the action is recognised positionally: while the
/// walker is in `LocoMode::Mocap`, the acting hand (right by default;
/// `SNOW_DIG_HAND=left` for a mirrored clip) scoops one brush when it enters the
/// drawn snow (`Snow::dig`, soft first). The snow is removed directly — no
/// collapse, no pieces, no absorption yet.
///
/// A dig moves the support (hard removal especially), so both the visible shape
/// and the support colliders are rebuilt. Hand positions are already physics
/// y-down, the same frame as the snow grid.
fn dig_hands(
    layer: Option<ResMut<SnowLayer>>,
    mut scoop: Option<ResMut<crate::game::PickScoop>>,
    rigs: Query<(Entity, &WalkerRig, &Walker)>,
    particles: Query<&VelloParticle>,
    mut latches: Local<HashMap<(Entity, usize), DigLatch>>,
    time: Res<Time<Fixed>>,
) {
    let Some(mut layer) = layer else {
        return;
    };
    let (radius, volume) = (layer.dig_radius, layer.dig_volume);
    let mut changed = false;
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
        let before = layer.snow.sample(hand).total();
        let dig = layer.snow.dig(hand, radius, volume);
        if dig.removed <= 1e-3 {
            // Fringe/air touch: nothing to take; retry while still inside.
            continue;
        }
        latch.dug(hand.y);
        changed = true;
        // `GAME=1` only, and only while the pick-up clip is what is playing: the
        // scoop the hand took becomes the snowball's deposit budget.
        if let Some(s) = scoop.as_mut().filter(|s| s.window) {
            s.taken += dig.removed;
        }
        let after = layer.snow.sample(hand).total();
        info!(
            "snow: hand dig slot {} at t={:.2}: removed {:.0} px² at ({:.0}, {:.0}), \
             sample {:.2} -> {:.2}, radius {:.0}",
            slot,
            time.elapsed_secs(),
            dig.removed,
            hand.x,
            hand.y,
            before,
            after,
            radius
        );
    }
    if changed {
        layer.visual_dirty = true;
        layer.support_dirty = true;
    }
}

/// One closed support band per usable chunk: the support curve on top, dropped
/// to `BAND_BELOW` below its lowest point, closed across the base. Mimics
/// `spawn_blob`'s local y-down frame and Bevy y-up bbox.
fn spawn_support_colliders(commands: &mut Commands, snow: &Snow) -> Vec<Entity> {
    let mut out = Vec::new();
    for chunk in snow.support_chunks() {
        if !chunk.usable() || chunk.points.len() < 2 {
            continue;
        }
        let points = &chunk.points;
        let mut min_x = f32::INFINITY;
        let mut max_x = f32::NEG_INFINITY;
        let mut min_y = f32::INFINITY;
        let mut max_y = f32::NEG_INFINITY;
        for p in points {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        let bottom = max_y + BAND_BELOW;
        let cx = 0.5 * (min_x + max_x);
        let cy = 0.5 * (min_y + bottom);
        let local = |p: Vec2| kurbo::Point::new((p.x - cx) as f64, (p.y - cy) as f64);

        let mut path = kurbo::BezPath::new();
        path.move_to(local(points[0]));
        for q in &chunk.quads {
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
            0,
            transform,
            VELLO_COLLISION_COOL_DOWN_TIME,
        );
        out.push(
            commands
                .spawn((
                    VelloSceneBundle {
                        transform,
                        ..default()
                    },
                    collider,
                    // The support band is physics only; its debug mark is the
                    // red line in `SupportView`, not a collider fill.
                    ColliderDebugHidden,
                ))
                .id(),
        );
    }
    out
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
fn add_run_bands(
    body: &mut kurbo::BezPath,
    snow: &Snow,
    samples: &[walker_snow::OutlineSample],
) {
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
fn add_snow_band(
    body: &mut kurbo::BezPath,
    run: &[walker_snow::OutlineSample],
    depths: &[f32],
) {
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
        assert!(lower.floor_like && upper.floor_like, "treads are floor-like");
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
        assert!(faces > 4, "found the terrain's and the snow's faces: {faces}");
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
