# Raytrace shared-batch attribution fix

## Problem

Two systems — the joint guard (foot CCD) and the walker terrain probe — share
**one** `RayTraceCommandQueue` → one `vello::RayTraceScene` → one GPU dispatch →
one `RayTraceBatch` per fixed tick (intended: one pipeline run per tick).

The GPU returns one `RayTraceResult` per encoded **path**, and the result→ray
mapping depends on the encoded order matching the CPU side. When a second
consumer (terrain probes) contributes rays to the shared scene, `encode_ray_shape`
**also appended a `ray_data` entry even for zero-segment shapes**, so the GPU's
`ray_data[path_ix]` shifted by one for every later shape — it tested geometry
against the **wrong ray**. The joint guard trusts the returned hit *point*
(`resolve_hit_plane`), so a misattributed hit arms a bogus contact plane on a
planted foot.

Symptom: with terrain probes on, the walker gets a spurious vertical launch at
**t≈1.57 s** (`v_before ≈ -19`, moving backward) while in `walking`, instead of
walking to the scripted jump at t≈4.0 s. The `dba8d8d7` baseline (no probes)
walks cleanly; `TERRAIN=none` reproduces it exactly — the probes' presence in the
GPU scene is what corrupts the guard rays.

## Fix — keep one GPU run, make its attribution exact

The **GPU path is the production solution**; the CPU intersection is only a
debug reference.

### vello side

`encode_ray_shape` ([`../study_vello/src/raytrace_scene.rs`]) only calls
`encode_ray` when the shape produced geometry, so `#rays == #paths` always holds —
no orphan `ray_data` entries.

### `run_gpu_raytrace` ([`src/collision/raytrace.rs`])

1. Skip zero-segment colliders **before** encoding.
2. Record `(ray_idx, entity, shape-cubic-base)` for each pair that
   `encode_ray_shape` actually emitted, so `#paths == #pair_*` is exact.
3. Run the GPU, then reconstruct each ray's best hit by mapping
   `gpu_results[i]` → `pair_ray_indices[i]` → ray — **never** a bare array
   position. Normalize `cubic_index` to shape-local via the recorded base.

### CPU reference (debug only)

`RAYTRACE_DEBUG=1` enables a CPU ray/shape intersection ([`cpu_nearest_hit`])
that computes the exact nearest hit per (ray, entity) and logs, per pair, any
disagreement with the GPU result plus any `#results` vs `#pairs` structural
mismatch. Off by default; the production batch is always GPU-driven.

## Supporting changes

- `RayTraceKind { Guard, TerrainProbe, Hitscan }` on `VelloRayTraceCommand`; each
  consumer filters by kind so they share the batch without cross-reading.
- `redistribute_raytrace_results` only fires `VelloRayTraceTrigger` for `Hitscan`.

## Verification

`tools/physics-qa/run_jump_during_walk.sh JUMP_APEX=200.0` (terrain probes ON,
GPU-driven batch):

```
0.01..0.03 standing     v=0
4.08..5.41 simple_jump  v=+106.5     # intended scripted jump
5.59..6.09 walking      v=+29.5
8.40..9.71 simple_jump  v=+117.1
```

Matches the `dba8d8d7` baseline; the spurious 1.57 s launch is gone.
`RAYTRACE_DEBUG=1` reports **0 GPU/CPU mismatches and no structural mismatch** —
the GPU attribution is exact.