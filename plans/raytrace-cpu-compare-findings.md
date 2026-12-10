# Raytrace CPU-vs-GPU comparison — findings and fix

## The bug (short version)

The raytrace pipeline allocates tiles over each encoded path's **full device-space
bbox** (device = world × `VELLO_COLLISION_WORLD_RATIO` = ×4). The QA floor was one
4800 px slab → 19200 px, i.e. ~1200×11 ≈ **13 k tiles per ray-path**. A terrain
probe burst adds ~14 such paths in one dispatch and blows the raytrace tile
budget. Paths past the budget get **unwritten result slots**, which are all zeros
and are read as *a hit at `t=0`, `point=(0,0)`* — "the ground is at the probe
origin". The terrain grid then believes the floor is at hip height and the walker
launches early (spurious airborne ≈1.57 s instead of the scripted jump ≈4 s).

Not the cause: the extra result slots (`results.len()=16` for 14 pairs) are just
download-buffer rounding, and the 2 rays with no BVH candidate were never
encoded. Prove with the standalone repro
[`../study_vello/examples/raytrace/src/bin/floor_scene_repro.rs`]: with the real
captured scene, ≤4 paths trace correctly and 5+ come back as zeros; the same
scene with a narrower floor works at 14 paths.

## Fix

Lay the QA floor as flush chunks instead of one wide slab
([`walker_qa/src/maps/mod.rs`]): `FLOOR_CHUNK_HALF_LEN = 300` (600 px chunks,
tiled by `spawn_floor`). Each probe's path is then ~75×11 ≈ 830 tiles, and the
BVH still culls a vertical probe to the single chunk under it. Applied to the
flat map and the floor of the platform/ramp maps. The walkable surface is
unchanged (flush tops).

Verified with
`tools/physics-qa/run_jump_during_walk.sh final JUMP_APEX=200.0 RAYTRACE_DEBUG=1`:

```
[raytrace-cmp] t=0.256s rays=16 pairs=14 gpu_hits=14 cpu_hits=14 mismatches=0
[raytrace-jump ] 4.08 s and 8.40 s flights (scripted), no 1.57 s launch
```

## The debug tool

`RAYTRACE_DEBUG=1` in [`run_gpu_raytrace`] traces every encoded (ray, shape)
pair on the CPU (`cpu_nearest_hit`, same affine as the encoder) and logs
per-pair disagreements: `ZERO-SLOT`/`ZERO-RESULT` (GPU never wrote the slot),
`T`/`POINT` (position disagrees), `gpu-hit/cpu-miss` and `gpu-miss/cpu-hit`, plus
a per-tick summary with structural checks. `idx_only` counts index differences
with an agreeing hit point — expected, see below.

## Residual note: `cubic_index` is not a path-element index

`pathseg_collision.wgsl` stores each cubic at `atomicAdd(&bump.cubics, 1)`, and
`path_coarse_raytrace.wgsl` reports `dash_modifier = global_id.x` (the bump id).
That order is arbitrary across GPU lanes, so the value cannot be mapped back to
"the Nth path element" on the CPU. `resolve_hit_plane` already ignores it and
resolves the segment by nearest distance to the hit **point**, which is why the
comparison treats a point-agreeing index difference as benign (`idx_only`).
If a path-element index is ever needed, `path_coarse_raytrace` can emit
`(cubic.tag_byte >> 2) - path_info[path_ix].dash_start` instead.

## Ray-based tile allocation (study_vello, implemented)

`tile_alloc_raytrace.wgsl` no longer allocates the path's full bbox. The ray for
that path (1:1 with the draw object) is intersected with the bbox via a slab
test; tiles are allocated only around the entry→exit segment (expanded by one
tile and clamped to the bbox). Edge cases: tile ranges are `floor(min)` /
`floor(max)+1` — half-open and asymmetric — so the slab test is done against
the bbox inflated by one tile on both sides, otherwise a ray lying exactly on
the max edge/corner loses its tiles (observed and fixed via the QA check). `render.rs` passes `ray_data` to the tile-alloc
dispatch, and `path_coarse`/`raytrace_reduce` already derive their tile ranges
from `path.bbox`, so the clipped rect flows through unchanged.

Evidence, `cargo run -p raytrace --bin floor_scene_repro` (see
[`../study_vello/examples/raytrace/README.md`]):

- vertical probes on the original 19200 px floor: **all 14..32 paths pass**
  (before: 5+ paths came back zeroed);
- floor widths 1200..19200 px with 14 rays: all pass.

Residual limitation, deliberately demonstrated by the horizontal sweep: a ray
running ALONG a very long collider still spans the whole bbox, so allocation is
O(ray length), not O(1). The repro's horizontal rays hit the top edge mid-floor
and still overrun the budget from **10 paths** (later slots zeroed,
`[oooooooo..]`). Chunking large colliders therefore remains necessary; the
walker QA floor stays chunked at 600 px.

## Catching it early (cheap safety nets)

We got lucky that a flat quad is easy to reason about; these make the failure
loud instead of lucky:

1. **Production, defensive**: an all-zero result is never a real hit, so
   `run_gpu_raytrace` rejects it as a miss (`is_unwritten_slot`) and logs a
   rate-limited warning. Verified by reverting the floor to one slab: the log
   shows `14 of 14 submitted GPU paths returned all-zero (unwritten) results
   and were treated as misses`, and the scripted 4.07 s jump still happens
   instead of a spurious launch.
2. **Pre-dispatch budget warning**: the batch's tile footprint is estimated up
   front from each shape's bbox at the encoder's affine (`estimated_tiles`).
   The same slab logs `raytrace tile budget risk: 14 paths x-estimate 168000
   tiles (> 40000)` *before* the GPU runs, so the cause is named at the source.
3. **`tools/physics-qa/run_raytrace_check.sh`**: runs the jump scenario with
   `RAYTRACE_DEBUG=1` and fails on any GPU/CPU disagreement (`ZERO-SLOT`, `T`,
   `POINT`, hit-vs-miss), on an empty comparison (so the check can never go
   vacuous), on early flight (airborne before 3.5 s), or when no scripted jump
   happened. Verified to fail on the single-slab regression and pass with the
   chunked floor.
4. **`cargo run -p raytrace --bin many_rays_repro`** is a hard canary: it exits
   non-zero if any path returns a zeroed/wrong result.

The general rule these encode: **a zeroed raytrace result is structurally
impossible, so assert on it** — plus a scene-independence check (CPU reference /
path-count sweep) that does not depend on the walker's controller or the
particular map.
