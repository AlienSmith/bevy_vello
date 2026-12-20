# Known limits — snow prototype

Step 1 of [`plans/snow-layer-design.md`](../plans/snow-layer-design.md) is implemented in
this crate. This document lists what is deliberately approximate, what is not built yet,
and what the next steps must add. It is the honest companion to the invariants in
`src/tests.rs`.

## Physics and state

- **The soft cap is vertical.** `Snow::cap` scans columns above solid cells. On a slope it
  measures vertical thickness, not thickness along the surface normal; on wall snow it does
  nothing. The plan wants the same normal-ray march the support uses.
- **Foot compaction repacks vertical columns, not the contact's normal ray.** The disk
  selects the pressed columns; each whole contiguous run above the solid (the load ray)
  loses soft at the rate limit and is repacked from the solid outward (hard first, soft
  above), which is the plan's "hard in the cell nearest the solid". `RESIDUAL_SOFT` is
  **0**, so the footprint settles all the way to the compressed support and the visible
  surface meets the foot standing on it. The visible run stays contiguous, the surface
  drops by `0.9 dS`, and the compressed sum (hence the support) is unchanged. The column
  is vertical rather than the contact's own normal, and "the solid" is the first solid
  below the pressed cell; on a slope this approximates the plan's normal-ray march (the
  same limit as the soft cap).
- **Compaction uses a contact disk, not a load ray.** `Snow::compact` affects every
  non-solid cell within `width / 2` of `contact + normal * cell / 2`; it does not walk the
  cells along the load ray. The rate and residual are per cell.
- **Deposit is bounded.** The heap grows through 4-connected non-solid neighbours and seeds
  within ±2 cells (or a short walk into the surface). A very large deposit can exhaust the
  reachable empty cells and silently drop the remainder; `deposit` does not report the
  placed amount.
- **Deposit does not call the soft cap.** Callers must call `Snow::cap` after a batch,
  otherwise fresh deposits can exceed the cap.
- **March depth is capped at `MAX_MARCH` (256 px).** Deeper snow is truncated; the support
  and visible heights saturate.
- **No caves or overhangs.** The march stops at the first air cell. A snow bridge is not
  supported, and a base sample under a cave reports the ground, not the snow roof.
- **Grid bounds are fixed.** Snow outside the `Bounds` given to `Terrain` is not
  represented. The layer must be sized to cover the play area.
- **One support value per base sample.** No multi-interval columns; caves are the extension
  in plan step 8.
- **Wall snow is visual only.** Only `floor_like` outline samples get support chunks.
  Projectiles stop on the base wall, not on the visible snow (the accepted cheat), and wall
  snow cannot be stood on. The QA view does draw it: a wall's face is a non-floor outline
  run, lifted along the face normal by `Snow::visible_depth` (the vertical column depth is
  zero there because the snow sits beside the solid).

## Visible shape

- **The visible shape is two pieces.** The bulk marching-squares contour treats cells below
  `CONTOUR_ISO` (0.5) as empty; `Snow::partial_cells` reconstructs each of those as an
  area-exact PLIC polygon. Consumers must draw both.
- **The QA scene draws a continuous band instead.** `walker_qa` renders the visible snow
  from the exact terrain outline: each floor-like sample lifted along its normal by
  `Snow::column_depth` (the run's summed cell area). That area does not depend on where
  the cell rows fall, so a sloped terrain gets a continuous surface rather than 10 px
  terraces. The band assumes a height-field floor: snow floating over a mid-layer hole is
  not drawn. Footprints and dug lips are still cell-quantised in the field, but the QA
  drawing tent-filters the depth profile (±8 px) and corner-cuts the top before the quad
  fit, so the cell-sized walls render as short slopes instead of steps while print floors
  keep their depth.
- **One band per open outline.** A left-to-right height-field outline is filled as one
  polygon: floor-like snow spans are lifted by the depth, the top drops across a riser at
  the same sample gap where the terrain drops (so the snow keeps a steep step face, with
  only the corners rounded), and bare samples stay on the terrain. The riser sample keeps
  its own x and only takes the tread's top height, so the face spans one outline gap (2 px),
  as narrow as the terrain's own outline; each tread is smoothed separately and the treads
  are joined by that straight riser. That keeps the snow
  joined across stairs (the cells are joined there whenever the layer is thicker than the
  riser) instead of drawing one island per tread. If either side of a riser is bare, the
  span is left on the ground. Closed outlines (the `WALL_X` rectangle) keep the per-run
  path.
- **The partial fringe is piecewise linear per cell.** Direction comes from a 5x5 solid
  window, eight snow neighbours and the snow gradient; the line is placed by binary-searching
  the clipped area. On a steep thin layer the fringe can show 10 px steps; it is not
  curve-fitted.
- **Contour winding is not normalised.** Fill the bulk loops with the even-odd rule. Draw
  the partial polygons as a separate union (the preview uses one SVG group with `opacity`,
  so overlaps do not darken).
- **Only the bulk contour is smoothed.** Two Chaikin passes plus quadratic fitting; the
  partial cells stay straight.
- **10 px quantisation.** Deposits and footprints are quantised to the grid; PLIC keeps the
  area and an approximate top, but features smaller than a cell are coarse.

## Derived data and performance

- **Full-map rebuilds (visible shape only).** `contours`, `partial_cells` and
  `support_chunks` scan the whole grid/outline, and the drawn layer is still rebuilt
  whole per change. The COLLIDER path narrowed: `ground::blocks_in(snow, rect, cols)`
  returns only the blocks intersecting `rect` with whole-map indices, and
  `walker_qa::apply_ground_changes` respawns just those. Release timings on the
  2400 px map: bulk contour 124 µs, partial 18 µs, support 52 µs (the map is now
  4800 px wide; per-block rebuilds are what keep the doubled grid affordable).
- **No visible chunking.** The bulk contour is one set of loops; the engine step should cut
  it into chunks so a footprint re-encodes a small patch, not the whole layer.
- **Support chunks are open curves.** They share endpoints and carry points/quads, but no
  closed collider band is built and no colliders are spawned yet (plan step 4).
- **The visible layer still rebuilds whole.** `Applied::dirty` scopes the collider
  rebuild now (blocks overlapping the box), but a deposit re-encodes the entire drawn
  shape; contour/partial `*_in(rect)` APIs are the remaining narrowing.

## Engine and integration

- **The engine integration is a first slice.** `walker_qa` with `SNOW=1` builds the layer
  over the **flat, FBM or slope-stairs** map, adds `WALL_X`, draws the visible shape at `z = 105`,
  spawns a support collider per usable chunk, deposits a ball's area once per ball on its
  first hit after release, compacts under each foot from last tick's collision batch
  (`SNOW_FOOT_WIDTH`, default 20 px), settling each print to the support so the visible
  surface meets the foot, and digs a handful where the acting hand enters the drawn snow
  during the mocap pick. `SNOW_LAYER=<soft px>` replaces the test mounds with
  a uniform layer for the walking test. Other maps log a warning and ignore `SNOW`. The
  standalone SVG preview remains the fast iteration path.
- **The QA ground is one block family, rebuilt per dirty region.** Every
  `ground_blocks_in(dirty)` block — usable or not — is a closed static band (block
  surface + 40 px skirt). A landing or dig respawns only the blocks its `Applied::dirty`
  box intersects and re-points `GroundRegistry` at them; a foot press rebuilds nothing
  (converting soft to hard in place leaves the surface a band presents unchanged). The
  rebuild happens at one point — the head of `FixedUpdate`, before constraint creation,
  guard arming and the step — so the contact batch, the collider list, the registry and
  the grid all describe the same frame; that gap used to be open, and a band list swapped
  mid-tick under a loaded foot is what stranded a foot on the wrong face of the ground.
  The maps snow supports spawn no slabs/blobs, so no slab/band seam remains. The joint
  guard anchors `(block, quad, t)` through the registry and re-resolves it every emission,
  so a rebuild under the foot moves the anchor with the ground instead of stranding it.
  Measured (`blocks_walk`, SNOW_LAYER=60, flat, 4800 px grid): 48 blocks, sim 89.9 Hz,
  grounded 0.99, feet ≈300, hip ≈196, **zero raytrace tile-budget warnings** (the ±1200
  map with bands+slabs logged 43k tiles > 40k before), zero CPU/GPU disagreements, 2
  shallow `plane-reject` misses (0.9 / 2.0 px), no `far-from-plane`.
- **Walking is tested on a uniform layer only.** `SNOW_LAYER=60` settles to ~6 px of
  compressed support; the walk crosses it at the commanded speed (feet ≈303 vs 311.5,
  hip ≈200 vs 209, grounded 0.96). The 15/30 px layers and walking onto/off discrete bumps
  are not tried yet.
- **The whole visual scene is rebuilt whenever it changes.** No dirty chunking in the
  engine yet; a deposit or one pressing foot re-encodes the whole layer (the colliders
  rebuild only for deposit/dig). Fine at this scale (~0.15 ms), but a footprint should
  re-encode one patch later.
- **The snow draws over the character, not under it.** The view is above the character root
  (z = 105). Terrain-over-snow is not used; the snow's small ground lobe is drawn over the
  terrain instead. The walker's feet are visually covered when it is inside a mound.
- **Support is a surface, not snow physics.** The walker stands on the compressed top but
  gets no friction, slowdown or gait change; soft snow above it is only visual (step 8).
- **A thrown ball becomes snow in one of two ways.** Without `BALL_BURST`, the first hard
  hit deposits the ball's area once; a ball that bounces again does not. With
  `BALL_BURST=1` the hit splits the ball: the fracture pieces deposit their share on their
  first contact with a static surface and the splash bits deposit when they stick, sharing
  the ball's area (`BURST_SNOW_SPLAT`, default 0.25, goes to the bits; the pieces are scaled
  by the rest). The splash's persistent paint buffer is only used when `SNOW` is off.
  Airborne bits that die before landing lose their share; the burst does not recover it.
- **Landing lumpiness is a fill-order trick, not a shape model.** `deposit_rough` tilts each
  candidate cell's rank by up to `roughness` cell lengths and lets it take as little as half
  its room, salted by the contact position. It is a plain integer hash, not FBM — a landing
  spans a handful of cells, and the crate keeps no noise dependency. Nothing about the mass,
  the cap or the support changes: the same area goes in, into different cells. There is no
  pile angle, so a big landing still spreads flat rather than forming a heap.
- **Dig is the mocap pick; collapse and pieces are not built.** With `SNOW=1`, while the
  walker is in `LocoMode::Mocap` the acting hand (right by default; `SNOW_DIG_HAND=left`
  switches it) digs one brush at the hand particle when it enters the drawn snow
  (`SNOW_DIG_RADIUS`, default 16 px; `SNOW_DIG_VOLUME`, default 400 px²).
  The snow is removed directly, the support colliders rebuild, and nothing falls. The
  trigger is positional (the pickup clip has no clip event); collapse,
  `walker_fracture` pieces and an event-driven marker are still open (steps 6-7).
  The QA view draws only the snow shape over the terrain; terrain and support colliders
  are excluded from the collider debug pass, and the support surface is a red debug line
  (`SNOW_DEBUG=0` hides it).
- **Pieces are absorbed on first contact, not at rest.** With `SNOW=1` a fracture piece is
  removed and deposited on its first static contact (the chosen QA behavior); it does not
  slide and settle first. A piece that never touches anything stays a collider. Dig pieces
  (step 6) are still to come, and the plan's at-rest absorption remains the alternative.
- **No snow physics beyond the future support surface.** No friction, slowdown or gait
  change (step 4/8).