# Snow layer: a diggable, compressible snow skin on the terrain

Status: design agreed in discussion; step 1 (pure prototype + preview + invariant tests)
implemented in `walker_snow` on 2026-12-19. Steps 3-5 are partially integrated in
`walker_qa` (`SNOW=1`); steps 6-8 pending. See Build order. Written for the engineers
(and future us) who will build it; the decisions below were settled with the game's owner.

## Why

The snowball burst (`walker_fracture`, `walker_qa/src/burst.rs`, `splash.rs`) throws snow
around, but the snow does not *go* anywhere: bits are particles with a fixed-capacity
persistent buffer. We want snow that is **terrain**: thrown snow accumulates, a character
sinks into it and leaves footprints, it can be dug, and it is drawn as the engine's dynamic
Bezier shapes (the point of the engine). Three earlier ideas (paint particles, a snow shape
over the wall, recolouring the collider) are different systems; we are building the one that
subsumes them, directly.

## Model

Snow is **sticky**: it does not flow, slump or fall. State is only *where it is*.

- A world-aligned **grid, 5 px cells** (the walker's probe columns are 10 px, `GRID_SPACING`,
  so a probe column is two cells), stored sparsely (only cells with snow exist).
- Each cell holds two fractions of its area: **soft** `s` (compressible) and **hard** `h`
  (not). Hard snow is soft snow compacted at **10 : 1**: `COMPRESS = 10`, one constant.
- The **base terrain is immutable**: a solid mask rasterised once from the static collider
  paths, plus its outline sampled with normals. Digging never goes below it.

### Compression follows the load direction

For a load along direction `n` starting at a solid, the **compressed depth** is the sum of
`h + 0.1 s` along the ray from the solid, through snow, to the first air cell. It is a
closed-form sum, not a solve. It is *not* vertical-only: a ball pressed into a wall, a hand on
a ledge and a foot on a floor are all the same march along their own normal.

Two uses:
1. **Support outline (the collider feet stand on).** From every sample of the base terrain
   outline, march along the outline normal; the support outline is the terrain outline offset
   by the compressed depth, overlapping the terrain by a few px at the bottom so there is no
   seam where snow is dug to nothing. A snow roof over an air gap is not counted (the march
   stops at the gap), so caves fall out of the same rule.
2. **A single contact on demand** (hand, body, projectile): the same march along that
   contact's normal gives how deep it sinks. Nothing is stored for these.

The **visible surface** is the contour of total snow `s + h`, fitted to quadratic Beziers, so
the foot sinks through the soft top to the support surface, and the foot collider is only the
support. The character is drawn behind the snow layer so a sunk foot is covered.

### Operations (all local, none iterative)

| Operation | Rule |
|---|---|
| **Deposit** (ball hit, bits that come to rest) | Fill empty cells that touch solid or snow, in order of distance from the contact (stretched along the surface so lumps come out flatter), as *soft*, until the volume is used. On a wall this is a lump on the wall; on a floor a mound; in a corner it wraps both. |
| **Soft cap** | Above ~16 px of soft snow along a march, the excess settles to hard at 10 : 1 (own weight). Support depth is unchanged. |
| **Compact** (foot, hand, pressing contact) | Along the load ray, remove `ΔS` of soft, add `0.1 ΔS` of hard in the cell nearest the solid. **Compressed depth is invariant**, so trampling never moves the ground; the visible top drops by `0.9 ΔS` (footprints). Rate-limited over the whole contiguous run of each touched column (not only the cells at the contact), with residual `0`: the print reaches the support, so the visible surface meets the foot standing on it. Raise the residual to leave loose snow in a print. |
| **Dig** | A brush removes soft first, then hard. Support changes by 0.1 per px of soft removed, 1.0 per px of hard. Removed area becomes pieces through the existing `walker_fracture` code (hard chunks bigger). |
| **Collapse** | After a dig, flood fill from the terrain through snow, only from components next to the dug cells. Snow no longer connected to terrain is released as falling pieces. |

Only deposit and dig change the support outline, so colliders are rebuilt only for those.

## Derived data (rebuilt only for the dirty region)

- **Visible contour:** marching squares on the fractional total field over the dirty rectangle
  (with margin), fixed 2-3 smoothing passes, fitted to quads. The snow shape is extended a
  little *into* the terrain and the terrain is drawn over it, hiding the seam on curved
  ground; thin layers get sub-cell contours from the fractions.
- **Support outline:** the normal march per outline sample, fitted to quads, cut into ~50 px
  **chunks** (keeps each static collider small for the raytrace tile budget, and an edit
  rebuilds only a chunk and its neighbour). A chunk thinner than ~1.5 px loses its collider and
  keeps its visual.
- Support edges taper no steeper than the walkable slope (~7 px per 10 px) so a thin edge is a
  ramp, not a step.

## Layering and physics

- Foot probes and the walker see only the support collider. Soft snow above it is not
  collidable for feet, so a foot descends through it under gravity and stops on the support
  (no pop). Compaction and footprints are visual: the support never moves under a footstep.
- Projectiles and pieces rest on the support too (they sink visually into the soft snow, a
  small accepted cheat). The game code projects a contact up to the visible surface for splash
  and deposit. Giving the soft layer its own collider for projectiles needs a collision filter
  the engine does not have (same non-zero group never collides; the ball shares the
  character's group).
- Walker probes start `PROBE_RISE_ABOVE_HIP` (12 px) above the hip, so a roof higher than about
  hip + 12 is invisible to the foot: a tunnel needs ~100 px clearance, which means very tall
  banks. Caves are therefore an extension, not v1.

## Cost

No operation needs a solver: compression is a sum along a ray, deposit a bounded
priority-queue walk, dig a brush, collapse a linear flood fill, contour a fixed number of
passes. An edit touches ~60 x 60 px (about 150-400 cells), so tens of microseconds
(estimate, to be measured; the fracture planner measures ~150 us). The unknown cost is the
engine side: replacing or respawning a static collider chunk, and the raytrace tile budget with
the new chunks.

## Crate layout

- `walker_snow` (new, pure Rust, no Bevy, like `walker_fracture`): grid, terrain mask and
  outline samples, the operations above, contour and support builders, quad fitting. All unit
  tested, plus a plot tool.
- Game glue in `walker_qa` (later the game): contacts to edits, chunks to colliders, burst and
  splash to deposit/absorb, foot contact to compaction.
- Engine: possibly an in-place path replace for static colliders; per-collider friction if
  snow should differ from rock (unknown whether it exists).

## Build order

1. **Prototype crate and plot, no engine.** Rasterise the FBM hills map; deposit ball
   volumes, dig, compact; extract the contour and the support outline; plot over the
   terrain. Judge: ragged seams on curved terrain, thin-layer quality, the support outline on
   slopes and walls. An ignored `--release` timing test for deposit / dig / compaction /
   dirty-region rebuild.
2. Tests (invariants below).
3. Visual layer in `walker_qa`, filled by ball hits (replaces the splash's wall persistent
   buffer for the paint). *Started: flat/FBM/slope-stairs maps, ball-hit deposit, one scene
   above the character; with `BALL_BURST=1` the stuck splash bits deposit into the layer
   instead of painting, so the persistent paint buffer is bypassed when `SNOW` is on. Dirty
   rebuilds still pending.*
4. Support colliders in chunks; the walker standing and walking on a snow bump; hip and foot
   traces at 6, 15 and 30 px. *Superseded for the collider path by fixed-column **ground
   blocks** (`walker_snow::ground`): the arc-length chunk cut moved every boundary whenever
   snow landed anywhere, so no collider id survived a rebuild and a foot could be stranded on
   the wrong ground face. Blocks are cut at fixed world columns, bare ground is still a block
   (one family, no slab/band seam), and the block set / per-block quad count is a map-life
   invariant that the joint guard anchors `(block, quad, t)` into via `GroundRegistry`. The
   `support::chunks` outline is kept for the debug support line and other consumers;
   the 15/30 px layers and walking on discrete bumps are still pending.*
5. Compaction from foot contact. *Started: `compact` settles each pressed column's whole
   run from the solid outward (hard against the solid, soft above) with residual 0, so
   the print reaches the support and the surface meets the foot; `walker_qa` presses under
   each foot from the collision batch (`SNOW_FOOT_WIDTH`). The deeper layers and
   footprints on discrete mounds are still to be walked and judged.*
6. Dig tool; removed area through the fracture code; collapse. *Started: the
   squash-and-pick mocap action digs where a hand enters the drawn snow
   (`SNOW_DIG_RADIUS`/`SNOW_DIG_VOLUME`); the snow is removed directly and the support
   rebuilt. The QA view is two layers (drawn snow over the map's own terrain) with the
   collider debug pass suppressed; the only snow debug mark is a red support line
   (`SNOW_DEBUG=0` hides it). Collapse, `walker_fracture` pieces and an event-driven clip
   marker pending.*
7. Pieces at rest absorbed back into the layer (snow conserved). *Started: with `SNOW=1`
   the ball burst's fracture pieces deposit on their **first static contact** and the splash
   bits deposit when they stick, together carrying the ball's area (split by
   `BURST_SNOW_SPLAT`); the QA chose first-contact over at-rest for pieces. Dig pieces and
   at-rest absorption are still open.*
8. Later: caves (several solid intervals per column), snow friction, corner stitching.

If step 1 shows the contour is ragged against curved terrain at 5 px, the fallback is a column
model with exact terrain heights for floors plus a rotated row model for steep faces. We would
rather learn that in the prototype than after step 4.

## Prototype status (step 1)

Implemented 2026-12-19 in `walker_snow` (pure Rust, no Bevy): a dense 10 px grid of
soft/hard area fractions; exact height-field and rectangle outlines; deposit (sticky,
surface-stretched heap), compact (rate-limited to a per-cell residual), soft cap, dig and
collapse; the visible shape as a **bulk marching-squares contour** (cells at or above
iso, even-odd, two Chaikin passes, quadratic fit) **plus a PLIC pass** for every cell
below iso (`partial_cells`: a line placed so the clipped area equals the cell's fraction,
direction from the nearby solids/snow); support chunks from the normal-ray compressed
depth. The invariants below are unit tests. `examples/preview.rs` writes
`tmp/snow/preview-*.svg`.

Release timings on the 2400 px noise map, 10 px cells: deposit x20 46 µs, cap 14 µs,
full-map bulk contour 124 µs, full-map partial pass 18 µs, all support chunks 52 µs,
compact x100 10 µs. Full-map rebuilds are already cheap; dirty-AABB rebuilds will make
the engine step cheaper still.

**Soft-cap repack.** The cap settles the excess soft to hard and then repacks each vertical
column from the solid outward (hard against the solid, soft above), preserving both the
compressed sum and the visible drop. The first implementation converted soft to hard in
place in every cell; that kept the depth integral but left each cell a thin partial sliver,
which the visible reconstruction drew as a floating band with air gaps above the feet. The
in-place behavior remains only in `compact` (foot pressure), which the engine does not call
yet.

**Smooth visible surface on slopes.** The cell contour/top is quantised to the 10 px rows:
on the FBM map a column's whole stack sits on cell boundaries, so the drawn top is flat
until the terrain crosses a row and then drops a cell — continuous, but reading as
intentional terraces. `walker_qa` therefore draws the visible snow from the *exact terrain
outline*: each floor-like sample is lifted along its normal by `Snow::column_depth`, the
summed cell area of the contiguous run above the solid. The area is the same for every
column of a uniform layer and does not depend on the row alignment, so the surface follows
a sloped terrain continuously (prints and digs still show as local depth changes). The
depth profile is tent-filtered over ±8 px before the top is corner-cut and quad-fitted, so
a cell-sized print wall is drawn as a short slope rather than a step, while the middle of
a print or scoop keeps its depth. The cell contour + PLIC reconstruction stays in the
crate for consumers that draw the cell field directly.

**One band per height-field outline.** A staircase used to be drawn as one island per
tread: two runs that are cell-connected across a riser (the lower column's snow leans
against the step whenever the layer is thicker than the riser) were separate polygons with
vertical caps, which read as a seam. The open (left-to-right) height-field outline is now
drawn as a single band: floor-like samples take the shaped top above; across a riser the
top drops at the same sample gap where the terrain itself drops, so the snow keeps the
step's steep face (only the corners are rounded); bare samples stay on the terrain. The
riser sample keeps its own x and only borrows the tread's top height, so the drawn face
spans one outline gap (2 px) — as narrow as the terrain's exact outline — rather than
two gaps. Each tread is smoothed independently and the treads are joined by that straight
riser, so the corners are rounded without turning the step into a ramp.
The fill covers the whole outline, so the snow steps continuously down/up the stairs. When
either side of a riser is bare the span stays on the ground (no false bridge). Closed
outlines, such as the `WALL_X` rectangle, keep the per-run path because their top is not a
single-valued profile of x. Their non-floor runs are drawn too: a wall face is lifted along
its own normal by `Snow::visible_depth`, so a lump deposited on the wall is visible (the
vertical column depth there is zero — the snow sits beside the solid, not above it).

**Sub-cell finding and fix.** The first cut contoured the raw field at iso 0.5: an
interface cell with `total < 0.5` had no contour, and a compacted cell at the 0.3
residual (`total ≈ 0.37`) vanished, so a shallow footprint lost its centre
(`preview-2-footprint.svg`). The hybrid fixes it without touching the state or support:
the bulk contour treats those cells as empty, and `partial.rs` reconstructs each as an
area-exact polygon. The visible shape is the union of the two; the bulk stays smooth and
the fringe is piecewise linear per cell. The tests check that a uniform sub-half layer is
rebuilt cell-by-cell and that a compacted cell's polygon carries its whole area.

**Engine slice (plan steps 3-7, partial).** `walker_qa` with `SNOW=1` builds the layer
over the flat, FBM or slope-stairs map, adds `WALL_X`, draws the visible snow in one `z = 105` scene
above the character, spawns a closed static ground band per block
deposits a ball's area at its first hit after release (or, with `BALL_BURST=1`, deposits
the fracture pieces on their first static contact and the splash bits where they stick,
sharing the ball's area), and presses the
layer under each foot from the collision batch. Test mounds at
x = ±300 show the layer; a 4000 px² mound at the v10 feet (x ≈ 190) makes the walker stand
on the compressed support — measured feet rise from ~311.5 to 308.5 and hip from ~209 to
206 in the pitch run. A uniform layer (`SNOW_LAYER=60`, ~6 px compressed support under
~20 px visible) is walked across at the commanded speed with grounded 0.96 (feet ≈303,
hip ≈200). Foot compaction rebuilds only the visible shape (the support is invariant);
a deposit/dig now rebuilds **only the blocks** overlapping `Applied::dirty` and re-points
the registry at them, no longer the whole map, and the snow maps spawn no floor slab or
terrain blob — the block bands are the ground (the bare outline is drawn as a
collider-free picture entity). Still open: judging the footprints on
the deeper 15/30 px layers and on discrete mounds, other maps, and dig pieces/collapse.

The full list of approximations and missing integration is in
[`walker_snow/KNOWN_LIMITS.md`](../walker_snow/KNOWN_LIMITS.md). Prototype simplifications
to carry into the next step:

- the soft cap scans vertical columns (the QA terrain is a height field); generalise it to
  the same normal rays the support uses;
- compaction repacks vertical columns rather than the contact's own normal ray (the same
  limitation as the soft cap; exact on a floor, approximate on a slope);
- partial-cell polygons are straight within each cell (no curve fit on the fringe);
- contours, partial cells and support rebuild the whole map; every operation returns a
  dirty AABB and support chunks share endpoints, so the engine glue can rebuild locally.

## Invariants (tests)

- Compaction leaves compressed depth unchanged along its ray and lowers the visible top by
  `0.9 dS`.
- Deposit then total snow volume equals the deposited volume; dig removes exactly the brush
  volume (or all that exists); removed + remaining is conserved.
- The soft cap changes no support depth.
- Collapse frees only snow with no path to the terrain through snow.
- The support outline never goes below the base terrain and overlaps it where snow is zero.
- The contour is a closed, non-self-intersecting loop set whose area matches the grid total
  within tolerance.

## Open decisions

- Soft-cap thickness (~16 px) is a starting value to tune by eye. The residual soft
  under a foot is `0` (the print reaches the support, feet on the surface); raise it if
  prints should keep loose snow.
- Whether removed hard snow should yield proportionally smaller or larger chunks (start with
  equal visible area).
- Wall treatment is the same grid; whether walls get a collider at all (nothing walks on
  them) is decided at step 4: probably only floor-like outline samples get a support
  collider.
- Per-tile compress ratio (wet snow) later; start with one global constant.
