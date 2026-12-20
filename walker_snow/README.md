# walker_snow

Diggable, compressible snow as terrain, pure Rust (no Bevy). Design and decisions:
[`plans/snow-layer-design.md`](../plans/snow-layer-design.md).

A cell stores two area fractions, `soft` and `hard`. Soft is loose; hard is the same
mass compacted 10:1. Derived quantities:

```
visible occupancy       soft + hard
mass (soft-equivalent)  soft + 10 hard
compressed height       hard + soft / 10
```

`Snow::march` walks a direction through the cells (2D DDA, skipping the solid under the
surface) and integrates those. The support is that integral along each exact terrain
normal.

`Snow::deposit` fills the nearest empty cells with `area` px² of soft snow, spreading along
the surface rather than stacking off it (an anisotropic distance, `DEPOSIT_TANGENT_WEIGHT`).
`Snow::deposit_rough` is the same fill with a per-cell tilt — a bounded hash jitters each
cell's rank and the share of its room the landing takes — so a thrown ball leaves an
irregular patch instead of the same symmetric dome every time. It reorders and subdivides
the same budget, so the placed area is exactly `area` either way.

A host that changes the field from several places should not have to remember, at each of
them, that the cap is owed and that the support may have moved. `GroundOp` is the three
actions as data — `Deposit`, `Dig`, `Compact` — and `Snow::apply_ops` applies a whole set in
the order given, settling once at the end. It answers with `Applied`: what each op did, the
union of the cells touched, and whether the support surface moved. Only a landing or a dig
moves the support; a press converts soft to hard in place, which is the invariant
`compact` exists to hold.

The visible shape is two pieces:

- `contour_quads`: the bulk marching-squares contour of cells at or above iso 0.5,
  Chaikin-smoothed and fitted to quadratic Beziers;
- `partial_cells`: one PLIC polygon per cell below iso, placed so its area is exactly the
  cell's fraction. This keeps thin layers and compacted footprints from vanishing.

## Run

From the repository root:

```bash
cargo test -p walker_snow
cargo run --release -p walker_snow --example preview
```

The preview builds the FBM noise map plus a wall, throws twelve 12 px balls (rough landings,
`ROUGHNESS` at the top of `examples/preview.rs`), caps the
drifts, presses a footprint, digs a hole, and writes:

```
tmp/snow/preview-0-start.svg
tmp/snow/preview-1-deposits.svg
tmp/snow/preview-2-footprint.svg
tmp/snow/preview-3-dig.svg
tmp/snow/preview.svg          (copy of the last frame)
```

Open an SVG in a browser. It draws the cell state (soft blue / hard grey), the visible
shape (bulk contour + partial-cell polygons), the terrain and wall over the snow, and the
support curve in red.

The timing test (deposit / cap / contour / partial / support / compact on the noise map):

```bash
cargo test -p walker_snow --release -- --ignored --nocapture
```

## Status

Step 1 of the plan is complete, and the engine slice (steps 3-7, partial) is in
`walker_qa` under `SNOW=1`: the visual layer, ball-hit deposits (a ball burst's pieces and
splash bits deposit on landing, sharing the ball's area), closed support collider bands the
walker stands on, a uniform `SNOW_LAYER` it can walk across, foot-contact compaction that
leaves footprints without moving the support, and a hand dig during the mocap
squash-and-pick (direct removal; no collapse or dig pieces yet). What is
deliberately approximate and what is not built yet is in [`KNOWN_LIMITS.md`](KNOWN_LIMITS.md).