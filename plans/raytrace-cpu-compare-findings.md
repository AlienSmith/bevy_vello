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
