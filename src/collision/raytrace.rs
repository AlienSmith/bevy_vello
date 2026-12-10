use bevy::prelude::*;

use crate::{
    collision::{
        GpuRayTraceRunner, RayTraceBatch, RayTraceBatchEntry, VelloCollisionBroadPhase,
        VelloRayTraceCommand, VELLO_COLLISION_WORLD_RATIO,
    },
    mat4_to_affine, VelloCollider,
};

/// Collects [`VelloRayTraceCommand`] events emitted since the last fixed step.
pub fn collect_raytrace_commands(
    mut commands: EventReader<VelloRayTraceCommand>,
    mut queue: ResMut<RayTraceCommandQueue>,
) {
    for cmd in commands.read() {
        queue.commands.push(cmd.clone());
    }
}

/// Temporary resource that buffers ray trace commands between
/// `collect_raytrace_commands` and `run_gpu_raytrace`.
#[derive(Resource, Default, Clone)]
pub struct RayTraceCommandQueue {
    pub commands: Vec<VelloRayTraceCommand>,
}

/// Number of cubics a collider shape contributes to the ray scene. The path
/// encoder emits exactly one cubic per line/quad/curve element (quads are the
/// collider convention), so this matches the GPU's segment-by-segment count —
/// used to maintain the global cubic base per encoded (ray, shape) pair.
fn cubic_count(path: &vello::kurbo::BezPath) -> u32 {
    path.elements()
        .iter()
        .filter(|el| {
            matches!(
                el,
                vello::kurbo::PathEl::LineTo(_)
                    | vello::kurbo::PathEl::QuadTo(..)
                    | vello::kurbo::PathEl::CurveTo(..)
            )
        })
        .count() as u32
}

/// Runs broad phase ray-AABB scan for each queued ray against all colliders,
/// builds a [`vello::RayTraceScene`], executes GPU ray tracing synchronously,
/// and populates [`RayTraceBatch`] with the closest hit per ray.
pub fn run_gpu_raytrace(
    ray_runner: Res<GpuRayTraceRunner>,
    broad_phase: Res<VelloCollisionBroadPhase>,
    mut queue: ResMut<RayTraceCommandQueue>,
    mut batch: ResMut<RayTraceBatch>,
    collider_query: Query<(Entity, &VelloCollider)>,
) {
    let commands = std::mem::take(&mut queue.commands);
    if commands.is_empty() {
        // No rays this tick ⇒ no results this tick. Clear LAST tick's entries so
        // a consumer that folds "the previous tick's batch" (the walker's terrain
        // grid) does not re-stamp stale hits — re-stamping would reset those
        // columns' sample age every tick and keep retired samples forever fresh,
        // defeating the demand-driven refresh (GRID_HOLD_TICKS).
        batch.entries.clear();
        return;
    }

    // For each ray, collect all collider AABB candidates with entry distances
    // via BVH traversal instead of O(n) linear scan.
    // Sorted by t so the closest is first.
    struct RayCandidates {
        cmd: VelloRayTraceCommand,
        candidates: Vec<(Entity, f32)>,
    }

    let mut ray_candidates: Vec<RayCandidates> = Vec::with_capacity(commands.len());

    for cmd in commands {
        // BVH is built in world space (compute_aabb_from_collider adds
        // soft_body_global_transform.translation), so the ray can be passed
        // directly in bevy world space.
        let mut candidates = broad_phase.ray_cast(cmd.origin, cmd.direction, cmd.max_distance);
        // Sort by entry distance (ascending)
        candidates.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
        ray_candidates.push(RayCandidates { cmd, candidates });
    }

    // Build the RayTraceScene: encode one (ray, shape) pair per candidate,
    // tracking which ray each pair belongs to for result reconstruction.
    //
    // The GPU reports `cubic_index` as a GLOBAL index into the concatenated
    // cubic buffer across every encoded shape (cubics[global_id.x] in the tile
    // stage) — NOT an index within the hit shape. So shape #N's results are
    // offset by the total segments of shapes 0..N-1, which are out of range for
    // the shape itself. Each path element encodes to exactly one cubic, so we
    // carry the running per-pair base and LATER subtract it, giving every
    // consumer a shape-local index. (Repro: `cargo run -p raytrace --bin
    // cubic_index_repro` — a 4-segment rect hit as the 2nd shape returned
    // `cubic_index=4` before this normalization.)
    let mut scene = vello::RayTraceScene::new();
    let mut pair_ray_indices: Vec<usize> = Vec::new();
    let mut pair_entities: Vec<Option<Entity>> = Vec::new();
    let mut pair_base: Vec<u32> = Vec::new();
    let mut base: u32 = 0;

    for (ray_idx, rc) in ray_candidates.iter().enumerate() {
        if rc.candidates.is_empty() {
            continue;
        }
        // Convert ray to vello space (y-down, scaled)
        let ray_origin_vello = vello::kurbo::Vec2::new(
            rc.cmd.origin.x as f64 * VELLO_COLLISION_WORLD_RATIO as f64,
            -(rc.cmd.origin.y as f64) * VELLO_COLLISION_WORLD_RATIO as f64,
        );
        let ray_dir_vello =
            vello::kurbo::Vec2::new(rc.cmd.direction.x as f64, -(rc.cmd.direction.y as f64));

        for &(entity, _t) in &rc.candidates {
            if let Ok((_, collider)) = collider_query.get(entity) {
                if let Some(g) = rc.cmd.ignore_collision_group {
                    if g != 0 && collider.collision_group == g {
                        // Same non-zero group never interacts — the collider-vs-
                        // collider rule, applied to ray candidates. Guard rays
                        // use this to skip the character's own boot/leg colliders.
                        continue;
                    }
                }
                let affine = mat4_to_affine(collider.soft_body_global_transform.compute_matrix())
                    .then_scale(VELLO_COLLISION_WORLD_RATIO as f64);
                scene.encode_ray_shape(ray_origin_vello, ray_dir_vello, &collider.shape, affine);
                pair_ray_indices.push(ray_idx);
                pair_entities.push(Some(entity));
                pair_base.push(base);
                base += cubic_count(&collider.shape);
            }
        }
    }

    // GPU execution
    let results = ray_runner.run_raytrace(&scene);

    // results.len() == number of encoded (ray, shape) pairs.
    // For each ray, pick the closest positive t.
    let num_rays = ray_candidates.len();
    let mut best_per_ray: Vec<Option<(f32, Entity, vello::RayTraceResult, u32)>> =
        vec![None; num_rays];

    for (pair_idx, result) in results.iter().enumerate() {
        if pair_idx >= pair_ray_indices.len() {
            break;
        }
        let ray_idx = pair_ray_indices[pair_idx];
        if ray_idx >= num_rays {
            continue;
        }
        // t >= 0 means a hit; take the smallest positive t
        if result.t >= 0.0 {
            let replace = match &best_per_ray[ray_idx] {
                None => true,
                Some((best_t, _, _, _)) => result.t < *best_t,
            };
            if replace {
                best_per_ray[ray_idx] =
                    pair_entities[pair_idx].map(|e| (result.t, e, *result, pair_base[pair_idx]));
            }
        }
    }

    // Populate batch; normalize each reported cubic_index to be SHAPE-LOCAL
    // (global index minus the shape's base in the scene).
    batch.entries.clear();
    for (ray_idx, rc) in ray_candidates.iter().enumerate() {
        let cmd = rc.cmd.clone();
        match &best_per_ray[ray_idx] {
            Some((_t, entity, result, base)) => {
                let mut local = *result;
                local.cubic_index = local.cubic_index.saturating_sub(*base);
                batch.entries.push(RayTraceBatchEntry {
                    command: cmd,
                    result: local,
                    hit_entity: Some(*entity),
                });
            }
            None => {
                // Miss: produce an entry with no hit
                batch.entries.push(RayTraceBatchEntry {
                    command: cmd,
                    result: vello::RayTraceResult {
                        cubic_index: 0,
                        t: -1.0,
                        point_x: 0.0,
                        point_y: 0.0,
                    },
                    hit_entity: None,
                });
            }
        }
    }
}
