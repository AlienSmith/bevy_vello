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
normal; the visible shape is a marching-squares contour of the field, smoothed and fitted
to quadratic Beziers.

## Run

From the repository root:

```bash
cargo test -p walker_snow
cargo run --release -p walker_snow --example preview
```

The preview builds the FBM noise map plus a wall, throws twelve 12 px balls, caps the
drifts, presses a footprint, digs a hole, and writes:

```
tmp/snow/preview-0-start.svg
tmp/snow/preview-1-deposits.svg
tmp/snow/preview-2-footprint.svg
tmp/snow/preview-3-dig.svg
tmp/snow/preview.svg          (copy of the last frame)
```

Open an SVG in a browser. It draws the cell state (soft blue / hard grey), the visible
contour, the terrain and wall over the snow, and the support curve in red.

The timing test (deposit / cap / contour / support / compact on the noise map):

```bash
cargo test -p walker_snow --release -- --ignored --nocapture
```

## Status

Step 1 of the plan. Step 2 is the remaining invariant work; the thin-layer finding and the
prototype simplifications are recorded in the plan's **Prototype status** section. The
engine glue (dirty chunks, colliders, character layering) is steps 3-4.