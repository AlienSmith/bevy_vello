use bevy::prelude::*;

use crate::{
    collision::{
        alert_bump_failed, GpuRayTraceRunner, RayTraceBatch, RayTraceBatchEntry,
        VelloCollisionBroadPhase, VelloRayTraceCommand, VELLO_COLLISION_WORLD_RATIO,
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

/// An untouched raytrace result slot is all zeros, which every consumer reads
/// as a hit at `t=0, point=(0,0)`. A genuine hit there is impossible in this
/// pipeline (a t=0 hit carries the ray origin, never `(0,0)`), so this is the
/// exact signature of the GPU dropping a path — e.g. the per-path tile budget
/// overrunning on a huge collider (see
/// `plans/raytrace-cpu-compare-findings.md`). Detecting it costs two compares
/// and turns silent corruption into a miss plus a warning.
#[inline]
fn is_unwritten_slot(r: &vello::RayTraceResult) -> bool {
    r.t == 0.0 && r.point_x == 0.0 && r.point_y == 0.0
}

/// Vello raytrace tiles are 16 device px square, allocated over each path's full
/// device-space bbox. Emitted batches whose estimated tile footprint exceeds
/// this are at risk of the pipeline silently dropping paths (observed around
/// ~5e4); warn well before it.
const RAYTRACE_TILE_PX: f64 = 16.0;
const RAYTRACE_TILE_WARN: f64 = 40_000.0;

/// Rate-limited warning for the "spot the bug without luck" safety nets. Logs
/// the first few occurrences and then roughly once a minute at 60 Hz.
fn warn_ratelimited(key: u8, msg: &str) {
    use std::sync::atomic::{AtomicU32, Ordering};
    static COUNTS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
    let n = COUNTS[key as usize].fetch_add(1, Ordering::Relaxed) + 1;
    if n <= 5 || n % 3600 == 0 {
        eprintln!("[raytrace] WARNING ({n}): {msg}");
    }
}

/// Estimate the raytrace tile footprint of one encoded shape. The affine the
/// encoder receives already includes the x[`VELLO_COLLISION_WORLD_RATIO`] scale,
/// so its coefficients take local units straight to device pixels.
fn estimated_tiles(shape: &vello::kurbo::BezPath, affine: vello::kurbo::Affine) -> f64 {
    let bb = vello::kurbo::Shape::bounding_box(shape);
    let c = affine.as_coeffs();
    let w = bb.width() * (c[0].abs() + c[2].abs());
    let h = bb.height() * (c[1].abs() + c[3].abs());
    (w / RAYTRACE_TILE_PX).ceil().max(1.0) * (h / RAYTRACE_TILE_PX).ceil().max(1.0)
}

/// BVH candidates for one queued ray, sorted by AABB entry distance.
struct RayCandidates {
    cmd: VelloRayTraceCommand,
    candidates: Vec<(Entity, f32)>,
}

/// `RAYTRACE_DEBUG=1` enables a CPU trace of every encoded (ray, shape) pair,
/// compared pair-by-pair against the GPU result. The CPU side uses the EXACT
/// same affine placement the encoder hands the GPU, so any disagreement is an
/// attribution / index bug in the pipeline, never a transform mismatch.
fn raytrace_debug_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| {
        std::env::var("RAYTRACE_DEBUG")
            .map(|v| v.trim() == "1")
            .unwrap_or(false)
    })
}

/// Max `|t_gpu - t_cpu|` accepted as agreement, in vello space units (world px
/// × [`VELLO_COLLISION_WORLD_RATIO`]). The GPU flattens every cubic to chords of
/// ~0.25 units, so a small offset is expected; 0.5 only lets real
/// disagreements through.
const CPU_TRACE_T_TOL: f64 = 0.5;

/// Ray-vs-line-segment intersection in vello space, mirroring
/// `ray_segment_intersection` in `fine_raytrace.wgsl` (same sign conventions:
/// `t` is the ray parameter, `s` the segment parameter, both must pass).
/// Returns the ray parameter `t`, in the same units as the GPU's `t`.
fn ray_segment_t(
    ray_origin: (f64, f64),
    ray_dir: (f64, f64),
    seg_a: (f64, f64),
    seg_b: (f64, f64),
) -> Option<f64> {
    let (dx, dy) = (seg_b.0 - seg_a.0, seg_b.1 - seg_a.1);
    let det = ray_dir.0 * dy - ray_dir.1 * dx;
    if det.abs() < 1e-9 {
        return None;
    }
    let inv = 1.0 / det;
    let to_x = seg_a.0 - ray_origin.0;
    let to_y = seg_a.1 - ray_origin.1;
    let t = (to_x * dy - to_y * dx) * inv;
    let s = (to_x * ray_dir.1 - to_y * ray_dir.0) * inv;
    if t >= 0.0 && s >= 0.0 && s <= 1.0 {
        Some(t)
    } else {
        None
    }
}

/// CPU ground-truth trace: nearest hit of the ray against `shape` placed by
/// `affine` (the exact transform `encode_ray_shape` receives). The path is
/// flattened locally at a tolerance far below the GPU's, so for the collider
/// quads (line-derived `QuadTo`s) this is effectively exact. Returns
/// `(t, element_index)` where `element_index` counts geometric path elements
/// (Line/Quad/Curve) exactly like [`cubic_count`] — i.e. the same shape-local
/// `cubic_index` the batch exposes.
fn cpu_nearest_hit(
    ray_origin: vello::kurbo::Vec2,
    ray_dir: vello::kurbo::Vec2,
    shape: &vello::kurbo::BezPath,
    affine: vello::kurbo::Affine,
) -> Option<(f64, u32)> {
    use vello::kurbo::{PathEl, Point};

    const FLATTEN_TOL: f64 = 1e-4;

    fn consider(
        ro: (f64, f64),
        rd: (f64, f64),
        affine: vello::kurbo::Affine,
        a: Point,
        b: Point,
        element_index: u32,
        best: &mut Option<(f64, u32)>,
    ) {
        let pa = affine * a;
        let pb = affine * b;
        if let Some(t) = ray_segment_t(ro, rd, (pa.x, pa.y), (pb.x, pb.y)) {
            if best.map_or(true, |(bt, _)| t < bt) {
                *best = Some((t, element_index));
            }
        }
    }

    let ro = (ray_origin.x, ray_origin.y);
    let rd = (ray_dir.x, ray_dir.y);
    let mut best: Option<(f64, u32)> = None;
    let mut element_index: u32 = 0;
    let mut start: Option<Point> = None;
    let mut last: Option<Point> = None;

    for el in shape.elements() {
        match *el {
            PathEl::MoveTo(p) => {
                start = Some(p);
                last = Some(p);
            }
            PathEl::LineTo(p) => {
                if let Some(prev) = last {
                    consider(ro, rd, affine, prev, p, element_index, &mut best);
                }
                last = Some(p);
                element_index += 1;
            }
            PathEl::QuadTo(..) | PathEl::CurveTo(..) => {
                if let Some(prev) = last {
                    // Flatten just this element (anchored at its own start) so
                    // every emitted chord keeps this element's index.
                    let mut sub_last = Some(prev);
                    vello::kurbo::flatten([PathEl::MoveTo(prev), *el], FLATTEN_TOL, |fel| {
                        if let PathEl::LineTo(p) = fel {
                            if let Some(q) = sub_last {
                                consider(ro, rd, affine, q, p, element_index, &mut best);
                            }
                            sub_last = Some(p);
                        }
                    });
                }
                let end = match *el {
                    PathEl::QuadTo(_, p) | PathEl::CurveTo(_, _, p) => p,
                    _ => unreachable!(),
                };
                last = Some(end);
                element_index += 1;
            }
            PathEl::ClosePath => {
                // The path encoder closes a non-degenerate subpath with one
                // more cubic; its element index is the running count (the same
                // off-by-one that [`cubic_count`] undercounts by).
                if let (Some(prev), Some(first)) = (last, start) {
                    if (prev - first).hypot2() > 0.0 {
                        consider(ro, rd, affine, prev, first, element_index, &mut best);
                    }
                }
                last = start;
            }
        }
    }

    best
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
    time: Res<Time>,
) {
    let debug = raytrace_debug_enabled();
    if debug {
        use std::sync::atomic::{AtomicBool, Ordering};
        static ANNOUNCED: AtomicBool = AtomicBool::new(false);
        if !ANNOUNCED.swap(true, Ordering::Relaxed) {
            eprintln!("[raytrace-cmp] CPU reference trace enabled (RAYTRACE_DEBUG=1)");
        }
    }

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
    // CPU ground-truth hit per pair (debug only). Kept parallel to
    // `pair_ray_indices` so `pair_cpu_hits[pair_idx]` is directly comparable
    // with `results[pair_idx]`.
    let mut pair_cpu_hits: Vec<Option<(f64, u32)>> = Vec::new();
    let mut zero_segment_skips: usize = 0;
    let mut est_tiles_total: f64 = 0.0;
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
                // A ray has no response to give back: it simply asks which layers
                // it may hit. Guard rays ask for Scenery, so the character's own
                // boot/leg colliders (Player) are not candidates.
                if rc.cmd.trace_layers.0 & collider.layer.bit() == 0 {
                    continue;
                }
                let affine = mat4_to_affine(collider.soft_body_global_transform.compute_matrix())
                    .then_scale(VELLO_COLLISION_WORLD_RATIO as f64);
                let cubics = cubic_count(&collider.shape);
                let emitted = scene.encode_ray_shape(
                    ray_origin_vello,
                    ray_dir_vello,
                    &collider.shape,
                    affine,
                );
                if !emitted || cubics == 0 {
                    // A zero-segment shape allocates no GPU path, and
                    // `encode_ray_shape` only appends `ray_data` for real
                    // geometry. Pushing a pair slot for it would shift the
                    // result→ray attribution of every later pair by one.
                    zero_segment_skips += 1;
                    continue;
                }
                pair_ray_indices.push(ray_idx);
                pair_entities.push(Some(entity));
                pair_base.push(base);
                est_tiles_total += estimated_tiles(&collider.shape, affine);
                if debug {
                    pair_cpu_hits.push(cpu_nearest_hit(
                        ray_origin_vello,
                        ray_dir_vello,
                        &collider.shape,
                        affine,
                    ));
                    // One-shot dump of the exact (ray, shape, affine) encoding,
                    // so a failing batch can be reproduced in the standalone
                    // `study_vello/examples/raytrace` harnesses.
                    use std::sync::atomic::{AtomicBool, Ordering};
                    static DUMPED: AtomicBool = AtomicBool::new(false);
                    if !DUMPED.swap(true, Ordering::Relaxed) {
                        let c = affine.as_coeffs();
                        let bb = vello::kurbo::Shape::bounding_box(&collider.shape);
                        eprintln!(
                            "[raytrace-scene] pair={} entity={:?} ray={} aff=[{:.6},{:.6},{:.6},{:.6},{:.6},{:.6}] cubics={} bbox=({:.3},{:.3},{:.3},{:.3}) origin_vello=({:.3},{:.3}) dir_vello=({:.3},{:.3}) elems={:?}",
                            pair_ray_indices.len() - 1,
                            entity,
                            ray_idx,
                            c[0], c[1], c[2], c[3], c[4], c[5],
                            cubics,
                            bb.x0, bb.y0, bb.x1, bb.y1,
                            ray_origin_vello.x, ray_origin_vello.y,
                            ray_dir_vello.x, ray_dir_vello.y,
                            collider
                                .shape
                                .elements()
                                .iter()
                                .take(3)
                                .map(|e| format!("{:?}", e))
                                .collect::<Vec<_>>(),
                        );
                    }
                }
                base += cubics;
            }
        }
    }

    // Proactive budget warning: the GPU allocates tiles over each path's full
    // device-space bbox and silently drops paths past its budget. Flag a batch
    // whose estimated footprint is near that danger zone *before* the results
    // come back wrong (see `plans/raytrace-cpu-compare-findings.md`).
    if est_tiles_total > RAYTRACE_TILE_WARN && !pair_ray_indices.is_empty() {
        warn_ratelimited(
            1,
            &format!(
                "raytrace tile budget risk: {} paths x-estimate {:.0} tiles (> {:.0}); \
                 wide colliders + many rays can drop paths (chunk large colliders)",
                pair_ray_indices.len(),
                est_tiles_total,
                RAYTRACE_TILE_WARN
            ),
        );
    }

    // GPU execution. `bump.failed != 0` is the pipeline's own "I dropped
    // paths" signal — surface it loudly before trusting the results.
    let (results, bump) = ray_runner.run_raytrace(&scene);
    alert_bump_failed("raytrace", &bump);

    // ── CPU reference comparison (RAYTRACE_DEBUG=1) ───────────────────────
    // Trace every pair on the CPU against the exact same affine the encoder
    // received, then compare pair-by-pair with the GPU. The GPU remains the
    // production path; this exists only to localize attribution / index bugs
    // (e.g. a guard ray armed on another ray's hit).
    if debug {
        compare_cpu_and_gpu(
            &scene,
            &results,
            &ray_candidates,
            &pair_ray_indices,
            &pair_entities,
            &pair_base,
            &pair_cpu_hits,
            zero_segment_skips,
            time.elapsed_secs(),
        );
    }

    // results.len() == number of encoded (ray, shape) pairs.
    // For each ray, pick the closest positive t.
    let num_rays = ray_candidates.len();
    let mut best_per_ray: Vec<Option<(f32, Entity, vello::RayTraceResult, u32)>> =
        vec![None; num_rays];
    // Slots the GPU dropped (all-zero results); surfaced below.
    let mut unwritten_slots = 0usize;

    for (pair_idx, result) in results.iter().enumerate() {
        if pair_idx >= pair_ray_indices.len() {
            break;
        }
        let ray_idx = pair_ray_indices[pair_idx];
        if ray_idx >= num_rays {
            continue;
        }
        // t >= 0 means a hit; take the smallest positive t. A zeroed slot is
        // never a real hit: a dropped GPU path, rejected with a warning below.
        if is_unwritten_slot(result) {
            unwritten_slots += 1;
            continue;
        }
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

    if unwritten_slots > 0 {
        warn_ratelimited(
            0,
            &format!(
                "{} of {} submitted GPU paths returned all-zero (unwritten) results and were \
                 treated as misses. The raytrace pipeline dropped them (tile/segment budget?); \
                 run with RAYTRACE_DEBUG=1 for the CPU reference comparison.",
                unwritten_slots,
                pair_ray_indices.len()
            ),
        );
    }
}

/// Compare the GPU's per-pair results with the CPU reference trace and log every
/// disagreement (and a per-tick summary when anything is off). Debug only.
#[allow(clippy::too_many_arguments)]
fn compare_cpu_and_gpu(
    scene: &vello::RayTraceScene,
    results: &[vello::RayTraceResult],
    ray_candidates: &[RayCandidates],
    pair_ray_indices: &[usize],
    pair_entities: &[Option<Entity>],
    pair_base: &[u32],
    pair_cpu_hits: &[Option<(f64, u32)>],
    zero_segment_skips: usize,
    now: f32,
) {
    const MAX_DETAILS: usize = 16;
    let pair_count = pair_ray_indices.len();

    // Structural checks first: GPU path/ray counts must equal what we recorded,
    // or any per-pair comparison below is meaningless.
    let mut structural: Vec<String> = Vec::new();
    if scene.ray_count() != pair_count {
        structural.push(format!(
            "rays({})!=pairs({})",
            scene.ray_count(),
            pair_count
        ));
    }
    if scene.data().n_paths as usize != pair_count {
        structural.push(format!(
            "n_paths({})!=pairs({})",
            scene.data().n_paths,
            pair_count
        ));
    }
    if results.len() < pair_count {
        structural.push(format!("results({})<pairs({})", results.len(), pair_count));
    }

    let mut gpu_hits = 0usize;
    let mut cpu_hits = 0usize;
    let mut mismatches = 0usize;
    // Hits BOTH sides place beyond the ray's `max_distance`. Every consumer
    // rejects those (the guard's "len" reject, probe clamps), and the pipeline
    // quantises t coarsely over long ranges — a guard motion ray of ~2 px can
    // "hit" a face 50 px ahead where cpu/gpu t differ by a fraction of a pixel.
    // Comparing t there measures noise nobody reads; counted, not a mismatch.
    let mut beyond_len = 0usize;
    // Ray-TIP straddles: both sides agree on the SEGMENT (same idx) and place
    // the hit within `TIP_TOL` of `max_distance` on either side of it — the GPU
    // says the tip fell just short of the face, the exact CPU says just past
    // (or vice versa). One tile of quantisation decides hit-vs-miss there, and
    // consumers cannot tell the difference either (the guard rejects `len`,
    // probes clamp). Counted, not a mismatch. Kept NARROW: segment must agree,
    // and mid-ray `T`/`POINT` disagreement stays fatal.
    const TIP_TOL: f64 = 1.0; // vello units (0.25 bevy px)
    let mut tip_straddle = 0usize;
    // Index-only differences: the GPU's `cubic_index` is a bump-allocated cubic
    // id (arbitrary order across lanes), NOT a path-element index, so it cannot
    // be normalized on the CPU. Consumers resolve the segment from the hit POINT
    // (see `resolve_hit_plane`), so a differing index with an agreeing point is
    // informational, not a bug.
    let mut idx_only = 0usize;

    for pair_idx in 0..pair_count {
        let ray_idx = pair_ray_indices[pair_idx];
        let Some(rc) = ray_candidates.get(ray_idx) else {
            mismatches += 1;
            continue;
        };
        let cmd = &rc.cmd;
        let entity = pair_entities[pair_idx];
        let gpu = results.get(pair_idx).copied();
        let cpu = pair_cpu_hits.get(pair_idx).copied().flatten();

        let gpu_hit = gpu.map_or(false, |r| r.t >= 0.0);
        gpu_hits += gpu_hit as usize;
        cpu_hits += cpu.is_some() as usize;

        // An untouched result slot is all zeros, which the consumer reads as a
        // "hit at t=0, point=(0,0)". Name that signature explicitly — it means
        // the GPU never wrote this path's result, not that the ray hit the
        // origin.
        let zero_slot = gpu.map_or(false, |g| {
            g.t == 0.0 && g.point_x == 0.0 && g.point_y == 0.0
        });
        let gpu_desc = match gpu {
            Some(_) if zero_slot => String::from("ZERO-SLOT(t=0,pt=0)"),
            Some(g) if g.t >= 0.0 => format!(
                "t={:.2} idx={} pt=({:.1},{:.1})",
                g.t,
                (g.cubic_index as i64 - pair_base[pair_idx] as i64).max(0),
                g.point_x,
                g.point_y
            ),
            Some(_) => String::from("miss"),
            None => String::from("no-slot"),
        };
        let cpu_desc = match cpu {
            Some((t, idx)) => format!("t={:.2} idx={}", t, idx),
            None => String::from("miss"),
        };

        let reason = match (gpu, cpu) {
            (Some(_), _) if zero_slot => {
                Some(format!("ZERO-RESULT gpu-slot-untouched cpu={}", cpu_desc))
            }
            (Some(g), cpu_hit) => match (g.t >= 0.0, cpu_hit) {
                (true, Some((t_cpu, idx_cpu))) => {
                    let t_gpu = g.t as f64;
                    let maxd_v = cmd.max_distance as f64 * VELLO_COLLISION_WORLD_RATIO as f64;
                    if t_gpu > maxd_v && t_cpu > maxd_v {
                        beyond_len += 1;
                        None
                    } else {
                        let local_idx = g.cubic_index as i64 - pair_base[pair_idx] as i64;
                        if (t_gpu - maxd_v).abs() <= TIP_TOL
                            && (t_cpu - maxd_v).abs() <= TIP_TOL
                            && local_idx == idx_cpu as i64
                        {
                            tip_straddle += 1;
                            None
                        } else {
                            // Position agreement is the contract: recompute the CPU hit
                            // point and compare against the GPU's reported point.
                            let ox = cmd.origin.x as f64 * VELLO_COLLISION_WORLD_RATIO as f64;
                            let oy = -(cmd.origin.y as f64) * VELLO_COLLISION_WORLD_RATIO as f64;
                            let px = ox + cmd.direction.x as f64 * t_cpu;
                            let py = oy + -(cmd.direction.y as f64) * t_cpu;
                            let dp = ((px - g.point_x as f64).powi(2)
                                + (py - g.point_y as f64).powi(2))
                            .sqrt();
                            if dp <= CPU_TRACE_T_TOL {
                                if local_idx != idx_cpu as i64 {
                                    idx_only += 1;
                                }
                                None
                            } else if (t_gpu - t_cpu).abs() > CPU_TRACE_T_TOL {
                                Some(format!("T gpu={:.3} cpu={:.3}", t_gpu, t_cpu))
                            } else {
                                Some(format!(
                                    "POINT gpu=({:.2},{:.2}) cpu=({:.2},{:.2})",
                                    g.point_x, g.point_y, px, py
                                ))
                            }
                        }
                    }
                }
                (true, None) => {
                    // Mirror of the (false, Some) case below: a GPU hit beyond
                    // the ray's max_distance against a CPU miss is agreement.
                    let maxd_v = cmd.max_distance as f64 * VELLO_COLLISION_WORLD_RATIO as f64;
                    if g.t as f64 > maxd_v {
                        beyond_len += 1;
                        None
                    } else {
                        Some(String::from("gpu-hit/cpu-miss"))
                    }
                }
                (false, Some((t_cpu, _))) => {
                    // A CPU hit beyond the ray's max_distance next to a GPU
                    // miss is AGREEMENT: the GPU correctly reports nothing
                    // within range (or returns the miss sentinel), and no
                    // consumer reads a hit the ray never reached. An
                    // in-range CPU hit against a GPU miss stays fatal — that
                    // is the dropped-path signature this check exists for.
                    let maxd_v = cmd.max_distance as f64 * VELLO_COLLISION_WORLD_RATIO as f64;
                    if t_cpu > maxd_v {
                        beyond_len += 1;
                        None
                    } else {
                        Some(String::from("gpu-miss/cpu-hit"))
                    }
                }
                (false, None) => None,
            },
            _ => Some(String::from("missing-result-slot")),
        };

        let Some(reason) = reason else { continue };
        mismatches += 1;
        if mismatches <= MAX_DETAILS {
            let hit_len = gpu
                .filter(|g| g.t >= 0.0)
                .map(|g| g.t / VELLO_COLLISION_WORLD_RATIO)
                .unwrap_or(-1.0);
            eprintln!(
                "[raytrace-cmp] t={:.3}s src={:?} ray={} pair={} hit={:?} gpu[{}] cpu[{}] {} len={:.2}/{:.2} origin=({:.3},{:.3}) dir=({:.3},{:.3})",
                now,
                cmd.source_entity,
                ray_idx,
                pair_idx,
                entity,
                gpu_desc,
                cpu_desc,
                reason,
                hit_len,
                cmd.max_distance,
                cmd.origin.x,
                cmd.origin.y,
                cmd.direction.x,
                cmd.direction.y,
            );
        }
    }

    if mismatches > 0 || idx_only > 0 || !structural.is_empty() {
        eprintln!(
            "[raytrace-cmp] t={:.3}s rays={} pairs={} skips={} gpu_hits={} cpu_hits={} mismatches={} idx_only={} beyond={} tip={} results={}{}",
            now,
            ray_candidates.len(),
            pair_count,
            zero_segment_skips,
            gpu_hits,
            cpu_hits,
            mismatches,
            idx_only,
            beyond_len,
            tip_straddle,
            results.len(),
            if structural.is_empty() {
                String::new()
            } else {
                format!(" STRUCTURAL: {}", structural.join("; "))
            }
        );
    }
}
