# Terrain blobs packer — height map → horizontal collider blobs

Status: **design.** Nothing below is implemented yet. The in-process prototype in
`walker_qa/src/maps/fbm.rs` (uncommitted) is a proof that the geometry works; this
document replaces it with the proper split: a height-map **source trait**, a pure
**packer**, an offline **tool**, and a runtime that only spawns blobs.

Applies to: `walker_qa/src/maps/*` (the QA maps), the new `walker_terrain` crate,
`tools/` (the packer binary), and the walker's terrain grid
([`walker_control/src/terrain_grid.rs`](../walker_control/src/terrain_grid.rs:1)).

---

## 1. Why blobs, and why horizontal

The collider pipeline builds one GPU path per collider and allocates raytrace
tiles over that path's **full** device-space bbox (`VELLO_COLLISION_WORLD_RATIO =
4`). That is the lesson behind
[`FLOOR_CHUNK_HALF_LEN`](../walker_qa/src/maps/mod.rs:57): a 4800 px floor was
~13k tiles *per probe ray*, overran the budget, and came back as unwritten
`t=0` result slots — the early-launch bug.

So a terrain surface must never be one long path. It is cut into **horizontal
blobs**: contiguous x-spans of bounded world width, each with its own collider
path, its own tight local bbox, and its own transform. "Horizontal" is the whole
point — the cut is by x, not by quad count or by an accident of sampling, so a
blob is always a short horizontal piece the broad phase can cull.

The trade is entity count and seam handling, not surface quality: every blob's
top is sampled from the same height map and neighbouring blobs share the
boundary sample, so the walkable surface is unchanged by the cut.

Non-goals for V1: vertical cliffs, overhangs, caves, runtime destruction, or a
2-D height map. The source is a 1-D `y = f(x)` heightfield; that is exactly what
the walker's terrain grid can consume.

---

## 2. The height-map source trait

The packer never knows how heights are made. It takes anything that can answer
"what is the surface at x":

```rust
/// A 1-D height field the packer can turn into collider blobs.
///
/// Physics/Vello frame: **y-down**, so a *smaller* `height` is higher ground.
/// Implementations are pure and deterministic; the packer may query any x in
/// `domain()` in any order.
pub trait HeightMapSource {
    /// World x range covered, `(min, max)`.
    fn domain(&self) -> (f32, f32);

    /// Surface height at `x` (y-down). Must be finite for every x in `domain`.
    fn height(&self, x: f32) -> f32;

    /// The spacing this source wants to be sampled at, px. The packer uses a
    /// multiple of it, never less, so a source never exposes detail it does
    /// not have.
    fn sample_step(&self) -> f32;

    /// Short stable description for the blob manifest (`"fbm(seed=1337,...)"`),
    /// used to detect a stale asset.
    fn describe(&self) -> String;
}
```

Implementations planned:

| impl | purpose |
|---|---|
| `FbmHeightMap` | the procedural terrain: FastNoiseLite FBm, seed/freq/octaves/gain/lacunarity, amplitude fade-in pad around x = 0 |
| `FlatHeightMap` | tests and the `MAP=flat` equivalence case |
| `PieceHeightMap` | a list of `(x0, x1, y)` spans — stairs/ramps/platforms in tests, and a future authored map |
| `SampledHeightMap` | a dense row loaded from a file, for "we already have a height map" |

`FbmHeightMap` is the only one the tool must expose for now; the others exist so
the packer's audit tests can use cliffs, steps and flats without a noise seed.

---

## 3. Data model: what the tool writes

```rust
/// One packed terrain, ready to spawn. `source` is the provenance string.
pub struct TerrainBlobs {
    pub version: u32,          // 1
    pub source: String,        // FbmHeightMap::describe()
    pub step: f32,             // sampling spacing actually used, px
    pub half_t: f32,           // band thickness below the surface, px
    pub blobs: Vec<TerrainBlob>,
}

/// One horizontal collider blob.
pub struct TerrainBlob {
    /// World x span of the cut (the *nominal* span; see `seam_overlap`).
    pub x0: f32,
    pub x1: f32,
    /// Top polyline in world coordinates, y-down, left to right.
    /// Consecutive blobs may duplicate samples at the seam (overlap).
    pub top: Vec<[f32; 2]>,
}
```

Deliberately **not** stored: local bboxes, transforms, or Bezier segment lists.
Those are a *runtime* concern derived from `top` by one shared function, which
keeps the file small and human-readable and removes a whole class of
"transform and shape disagree" bugs. The runtime builds, per blob:

```
local frame:   cx = (min_x+max_x)/2 , cy = (min_top_y+max_top_y+half_t)/2
local point:   (x - cx, cy - y)                      // bevy y-up
transform:     Transform::from_xyz(cx, -cy, 0)
bbox:          Rect::new(min_x-cx, cy-(max_y+half_t), max_x-cx, cy-min_y)
path:          MoveTo(top[0]) → LineTo(mid(top[0],top[1]))
               → QuadTo(top[i], mid(top[i],top[i+1])) …
               → LineTo(top[n-1]) → down to a FLAT bottom at max(top)+half_t → back → ClosePath
               → path_to_ccw_quad_path(...)          // quads, CCW
```

The bottom must be flat, not `top − half_t` at each end: the surface can vary by
more than `half_t` across a blob, and a chord between two end-offset points then
crosses the wavy top, producing a **self-intersecting** collider. Measured
symptom of the wrong version: a probe hits the bottom chord ~10 px low and the
next probe misses entirely. A flat bottom below the deepest sample is always a
simple polygon, and the extra thickness under a valley is invisible to a static
collider.

The smooth-quad chain is C¹: the sampled points are the *control* points and the
segment ends are their midpoints, so the incoming and outgoing tangents at every
joint are the same vector. That is the "quad Bezier curves" half of the ask, and
it is why the file stores points rather than segments.

`serde` + `ron` for the file (`ron` is already a workspace dependency of the root
crate). A plain-text format is worth the size: a terrain blob file is a reviewable
asset, and a diff shows exactly which surface samples changed.

---

## 4. Packing algorithm

Inputs: a `HeightMapSource`, plus a `PackPolicy`:

```rust
pub struct PackPolicy {
    pub step: f32,          // sampling spacing; defaults to source.sample_step()
    pub blob_w: f32,        // max world width of one blob's nominal span
    pub seam_overlap: usize,// extra samples duplicated on each side (default 1)
    pub half_t: f32,        // band thickness
    pub max_slope: f32,     // |dy/dx| cap applied to the sampled profile
    pub max_quads: usize,   // hard cap per blob (tile/allocation budget)
}
```

1. **Sample.** `x_i = domain.0 + i·step` while `x_i ≤ domain.1`, `y_i =
   source.height(x_i)`. Non-finite ⇒ error with the offending x.
2. **Slope clamp.** Two sweeps (`left→right`, then `right→left`) limiting
   `|y_i − y_{i±1}| ≤ max_slope·step`. This is a *packing* decision, not a
   property of the source: the gait's grid samples every 5 px and its climb gate
   is ~14 px, so a profile steeper than `max_slope` is terrain the score is
   guaranteed to refuse. A future source that really wants cliffs sets
   `max_slope = f32::INFINITY`.
3. **Split horizontally.** Walk the samples and cut at the last index whose x is
   still within `blob_w` of the chunk's first index, so every nominal blob span
   is `≤ blob_w` and `> blob_w − step`. Boundary indices are shared.
4. **Overlap.** Expand each blob's sample slice by `seam_overlap` samples on
   both sides (clamped to the profile). Adjacent colliders then overlap by that
   much, so a point particle cannot slip through a seam; because both sides are
   the same curve, the overlap adds no bump. `x0/x1` stay the nominal cut for
   auditing.
5. **Emit** `TerrainBlob { x0, x1, top }` with `top` in world coordinates.

Nothing in this pipeline touches Bevy, ECS, or the GPU — it is ordinary
arithmetic over a `Vec`, and every step is unit-testable with a synthetic source.

---

## 5. Audits (the tool's real value)

The packer returns `Result<TerrainBlobs, Vec<PackError>>`. A blob set is only
written if **all** audits pass:

| audit | rule |
|---|---|
| domain coverage | the nominal spans tile `[domain.0, domain.1]` with no gap larger than `seam_overlap·step` |
| width | every nominal span `≤ blob_w`; no blob is a single point |
| quad budget | `top.len() − 1 + 3 ≤ max_quads` (surface quads + three closing edges) |
| seam continuity | the last sample of blob *n* and the first of blob *n+1* at the same x agree within `1e-3` px |
| slope | `max |Δy|/step ≤ max_slope + 1e-3` (only when `max_slope` is finite) |
| finite | no NaN/inf in any sample |
| tile estimate | per-blob device tile estimate (same formula as `raytrace::estimated_tiles`) stays under a configurable ceiling, reported in the tool output |

The tile estimate is the audit that would have caught the original collider bug
before it shipped; it belongs in the tool, not in a comment.

---

## 6. Where the code lives

```
walker_terrain/                 NEW pure crate (no bevy):  fastnoise-lite + serde/ron
├── src/lib.rs                  HeightMapSource, PackPolicy, TerrainBlobs, pack(), audits
├── src/fbm.rs                  FbmHeightMap (the only source the CLI needs)
├── src/flat.rs                 FlatHeightMap, PieceHeightMap (tests + authored maps)
└── src/bin/terrain_pack.rs     the tool

walker_qa/src/maps/fbm.rs       thin map: TerrainBlobs (file or in-memory) → colliders
walker_qa/src/maps/mod.rs       Map::Fbm, MAP=fbm env
```

`walker_terrain` is a **pure** crate (like `walker_math`) so the tool builds
without Bevy: `cargo run -p walker_terrain --bin terrain_pack -- …` is fast and
CI-friendly. `walker_qa` is then a thin ECS adapter and cannot accidentally own
packing logic.

### The tool

```
cargo run -p walker_terrain --bin terrain_pack -- \
    --seed 1337 --span 2400 --step 20 --amp 18 \
    --freq 0.00390625 --octaves 3 --gain 0.5 \
    --blob-w 256 --overlap 1 --max-slope 0.55 \
    --out assets/terrain/fbm_1337.terrain.ron
```

- writes the blob file and prints a table: per-blob width, samples, tile estimate;
- exits non-zero with the audit table on any failure;
- `--check` re-packs and compares against an existing file (CI can assert that a
  checked-in asset matches its parameters, so a seed/frequency change cannot
  silently diverge from the asset).

---

## 7. Runtime

`MAP=fbm` has two sources of blobs, one implementation:

| env | behaviour |
|---|---|
| `TERRAIN_BLOBS=path` | load that `.terrain.ron`, verify `source` matches the live FBM parameters, spawn |
| `PACK_TERRAIN=1` | call the same `pack()` in memory, log "packed in memory", spawn |
| neither | error: a QA run must know which terrain it is on |

A stale asset is a hard error, not a warning: the walker's whole point is that
the ground it measures is the ground it stands on.

Spawn per blob: `VelloSceneBundle` (fill the local path) + `VelloCollider::new`,
exactly as `spawn_polygon` does, one entity per blob. Blob entities are static
colliders, not soft bodies.

---

## 8. Staged implementation

- **S0 — `walker_terrain` pure crate.** Trait + `FlatHeightMap` / `PieceHeightMap`
  / `FbmHeightMap` + `pack()` + audits, with tests: flat, single step, cliff,
  seam continuity, width cap, slope clamp, tile estimate. No runtime change.
- **S1 — the tool.** `terrain_pack` bin, `--check`, deterministic output; commit
  one generated asset for the QA map.
- **S2 — runtime.** `Map::Fbm` loads the asset (or packs in memory), spawns one
  collider per blob. Gate: `MAP=fbm` walks the scripted route without a single
  raytrace tile-budget warning and without the character falling through a seam.
- **S3 — delete the prototype.** `walker_qa/src/maps/fbm.rs` loses its sampler
  and packer; it keeps only spawn + env wiring. The old single-band code is gone.
- **S4 — terrain-aware gait.** The y target / climb / clearance terms from
  [`terrain-foot-placement-scoring.md`](terrain-foot-placement-scoring.md): only
  now does the walk actually climb the hills instead of floating over them.

---

## 9. Open decisions

1. **`blob_w` default.** 256 px gives ~19 blobs over ±2400 px; 300 px gives ~16.
   Smaller blobs mean tighter bboxes but more entities and more seam overlaps.
2. **`seam_overlap`.** 1 sample is the safe default; 0 is exact-but-pointlike.
   Decide with the seam test at S2 (walk across a seam on a steep slope).
3. **File format.** RON now; a binary format only if load time ever matters
   (it will not at ~250 samples).
4. **Does the game need the height map at runtime** for AI/query, or only the
   blobs? If AI needs it, the trait stays in `walker_terrain` and the map loads a
   `SampledHeightMap` from the same file.
5. **Preview.** The tool could emit an SVG of the blob boundaries for eyeballing;
   useful for a reviewer, not required for correctness.

---

## 10. Verification gates

1. `cargo test -p walker_terrain` — all audit tests, flat is bit-identical to
   `FOOT_SURFACE_Y`, RON round-trips byte-for-byte.
2. `terrain_pack --check` is idempotent for a fixed parameter set.
3. `MAP=fbm TERRAIN_BLOBS=… SCRIPT=plans/jump_during_walk_script.json` with the
   tuned walk defaults: no raytrace `PIPELINE OVERFLOW` / tile-budget warning,
   no foot-through-seam event, script completes.

   **Known blocker (2026-12-10):** on FBM the terrain grid reports a hit that is
   not on the surface under the ray. Not the packer: the packed path matches the
   height map at every 5 px column (tested −1000..1000), and `MAP=ramp` reads its
   raised platform correctly (312 floor, 272 top). Not today's raytrace changes
   either: the same numbers reproduce on the pre-today raytrace (`9ca0e2a` plus
   only the diagnostics commit), and not the pair table: with ONE blob
   (`FBM_BLOB_W=100000`) every probe from x=160 to 205 returns
   `point=(ray_x, 298.63)` with `t=431.02` — the x is right, the y and t are a
   single constant equal to that path's global-minimum top sample. The runtime
   collider shape was dumped and is correct (closed CCW band, 4800 px flat
   bottom at local y=−23.47, both side walls, top chain carrying the profile),
   so the fine stage is intersecting a segment that is not the one under the
   ray. Four-segment rect colliders (the ramp slabs) are fine; the suspect is
   the tile→segment chain for long (~244-segment) paths:
   `tile_alloc_raytrace` → `tile.segments` → `fine_raytrace`, or the
   `path_coarse` segment chain it is built from.

   To fix: reproduce with `MAP=fbm FBM_BLOB_W=100000 RAYTRACE_DEBUG=1`, dump
   `tile.next_ix`, `ray.origin` and the first segment for the failing tiles, and
   check the chain built by `path_coarse`/`pathseg` for many-segment paths. Do
   not build the terrain-aware gait on the grid until the hit lands on the ray.
4. `MAP=fbm PACK_TERRAIN=1` produces the identical blob file to the tool
   (byte-for-byte), proving the runtime and tool share one packer.
