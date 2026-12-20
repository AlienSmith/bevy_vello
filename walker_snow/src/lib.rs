//! **Diggable, compressible snow — pure.**
//!
//! Design: [`plans/snow-layer-design.md`](../../plans/snow-layer-design.md).
//!
//! Snow is *terrain*, not a particle effect: a world-aligned grid of cells, each
//! holding a **soft** and a **hard** area fraction. Soft snow is loose; hard snow
//! is the same mass compacted 10:1. Everything else is derived:
//!
//! ```text
//! visible occupancy       soft + hard
//! mass (soft-equivalent)  soft + 10 hard
//! compressed height       hard + soft / 10      (integrated along a ray)
//! ```
//!
//! # The one primitive
//!
//! [`Snow::march`] walks from a point along a direction, reading the bilinear
//! field, and sums `soft + hard` (visible) and `hard + soft/10` (compressed)
//! until the first air sample. That is the whole compression model: no solver,
//! no load magnitude, no iteration to convergence. Multi-directional support is
//! just the same march along each terrain sample's own normal.
//!
//! # Two derived shapes, two sources
//!
//! - **Visible shape** ([`Snow::contour_quads`] + [`Snow::partial_cells`]): a
//!   bulk marching-squares contour for cells at or above the iso, plus an
//!   area-exact PLIC polygon for every cell below it. The union is the drawn
//!   boundary; the second part is what keeps thin layers and footprints visible.
//! - **Support outline** ([`Snow::support_chunks`]): the *static terrain
//!   outline*, displaced along each sample's normal by the compressed-depth
//!   integral. It is not a contour of snow cells and never scans the grid to
//!   find a boundary. This is the collider feet stand on.
//! - **Ground blocks** ([`Snow::ground_blocks`]): the same outline cut at
//!   *fixed world columns*, so the block set and each block's quad count never
//!   change — `(block, quad)` is a stable curve id even while snow moves the
//!   points inside it. This is what a map spawns colliders from.
//!
//! Both are fitted to quadratic Beziers ([`Quad`]) so the engine can consume
//! them directly.
//!
//! # Invariants
//!
//! Compaction converts soft to hard at 10:1 over each pressed column's whole
//! contiguous run above the solid; the soft cap does the same for its settled
//! excess. Both then repack from the solid outward (hard against the solid,
//! soft above). The compressed sum `hard + soft/10` is unchanged, so the
//! support cannot move under a footstep, while the removed soft lowers the
//! visible top by `0.9 dS` (the footprint). With [`RESIDUAL_SOFT`] at zero the
//! print reaches the support, so the visible surface meets the foot standing on
//! it. Deposit and dig are the only operations that change the support.
//! Digging never enters the base terrain.
//!
//! Coordinates are physics **y-down**.

use glam::Vec2;

/// Soft snow compacted to hard at this ratio (10 : 1).
pub const COMPRESS: f32 = 10.0;
/// Below this total fraction a sample counts as air.
pub const AIR_EPS: f32 = 1e-4;
/// Default cell size, px. The walker's probe columns are 10 px, and a 10 px
/// cell keeps a 12 px-radius snowball at ~4.5 cells of area.
pub const DEFAULT_CELL: f32 = 10.0;
/// Default spacing of exact terrain-outline samples, px.
pub const DEFAULT_OUTLINE_STEP: f32 = 2.0;
/// Soft snow deeper than this on a column settles to hard under its own weight.
pub const SOFT_CAP_DEPTH: f32 = 16.0;
/// A pressed cell never loses its last soft fraction below this; this is the
/// state floor that makes repeated contacts stop, with no per-foot history.
///
/// Zero: the footprint settles down to the compressed support the foot stands
/// on, so the visible snow surface meets the foot (the look chosen for the QA
/// walker). Raise it to leave loose snow in the print.
pub const RESIDUAL_SOFT: f32 = 0.0;
/// Maximum soft fraction converted per second by one pressing contact. Fast
/// enough that a full print settles within the first ~0.1 s of a stance.
pub const COMPACT_RATE: f32 = 10.0;
/// Support chunks are cut at this arc length, px.
pub const SUPPORT_CHUNK_LEN: f32 = 50.0;
/// A support chunk thinner than this is left to the base terrain collider.
pub const SUPPORT_MIN_DEPTH: f32 = 1.5;
/// Visible-contour iso value on the area-fraction field.
pub const CONTOUR_ISO: f32 = 0.5;
/// Chaikin passes applied to a visible contour before the Bezier fit.
pub const CONTOUR_SMOOTHING: usize = 2;
/// March step, px.
pub const MARCH_STEP: f32 = 1.0;
/// A march gives up after this long (guards a bad direction), px.
pub const MAX_MARCH: f32 = 256.0;
/// Tangential distance is weighted by this in the deposit heap; below 1.0 makes
/// lumps spread out along the surface instead of growing into a ball.
pub const DEPOSIT_TANGENT_WEIGHT: f32 = 0.5;
/// A terrain normal with a larger (less negative) y than this is not floor-like
/// and gets no support collider (walls, ceilings).
pub const FLOOR_LIKE_NY: f32 = -0.5;

/// One quadratic Bezier: start, control, end.
pub type Quad = [Vec2; 3];

pub mod contour;
pub mod fit;
pub mod grid;
pub mod ground;
pub mod march;
pub mod ops;
pub mod partial;
pub mod support;
pub mod terrain;

pub use ground::GroundBlock;
pub use grid::{Bounds, Cell, Grid};
pub use march::{march, March};
pub use ops::{Applied, Collapse, Dig, GroundOp, Outcome};
pub use support::SupportChunk;
pub use terrain::{OutlineSample, Terrain};

/// The snow layer over one static terrain.
#[derive(Clone, Debug)]
pub struct Snow {
    pub(crate) grid: Grid,
    pub(crate) terrain: Terrain,
    pub(crate) deposit_roughness: f32,
}

impl Snow {
    /// An empty layer over `terrain`. The grid shares the terrain's bounds and
    /// cell size, so mask lookups and snow sampling are always aligned.
    pub fn new(terrain: Terrain) -> Self {
        let grid = Grid::new(terrain.bounds(), terrain.cell());
        Self {
            grid,
            terrain,
            deposit_roughness: 0.0,
        }
    }

    /// How irregularly a landing fills its cells — the `roughness` [`Snow::deposit_rough`]
    /// will use for every [`ops::GroundOp::Deposit`] applied through
    /// [`Snow::apply_ops`] (`0` is the smooth nearest-first dome).
    ///
    /// It lives on the layer rather than on the request because it is a property of
    /// this snow, not of the thing that landed in it: a burst of twenty bits should
    /// fill alike however they were spawned.
    pub fn set_deposit_roughness(&mut self, roughness: f32) {
        self.deposit_roughness = roughness.clamp(0.0, 1.0);
    }

    /// The layer's current fill irregularity.
    pub fn deposit_roughness(&self) -> f32 {
        self.deposit_roughness
    }

    pub fn grid(&self) -> &Grid {
        &self.grid
    }

    pub fn terrain(&self) -> &Terrain {
        &self.terrain
    }

    pub fn bounds(&self) -> Bounds {
        self.grid.bounds()
    }

    pub fn cell(&self) -> f32 {
        self.grid.cell()
    }

    pub fn get_cell(&self, ix: i32, iy: i32) -> Cell {
        self.grid.get(ix, iy)
    }

    /// Low-level write, clamped to the cell's area. Used by tests and tooling;
    /// gameplay paths go through [`Snow::deposit`] and friends.
    pub fn set_cell(&mut self, ix: i32, iy: i32, cell: Cell) {
        self.grid.set(ix, iy, cell);
    }

    pub fn sample(&self, p: Vec2) -> Cell {
        self.grid.sample(p)
    }

    /// The compression primitive: march along `normal` until air.
    pub fn march(&self, p: Vec2, normal: Vec2) -> March {
        march::march(&self.grid, &self.terrain, p, normal)
    }

    pub fn compressed_depth(&self, p: Vec2, normal: Vec2) -> f32 {
        self.march(p, normal).compressed
    }

    pub fn visible_depth(&self, p: Vec2, normal: Vec2) -> f32 {
        self.march(p, normal).visible
    }

    /// Visible snow depth of the column through `p`, px.
    ///
    /// The depth is the **area** of the contiguous snow run just above the solid
    /// below `p`: `Σ (soft + hard) · cell`. Unlike [`Snow::visible_depth`] it does
    /// not depend on where the cell rows happen to fall, so a surface rendered
    /// at `p + n · column_depth` follows a sloped terrain continuously instead
    /// of stepping between cell-aligned tops.
    pub fn column_depth(&self, p: Vec2) -> f32 {
        let cell = self.grid.cell();
        let rows = self.grid.rows() as i32;
        let (ix, mut iy) = self.grid.cell_of(p);
        if !self.grid.in_bounds(ix, iy) {
            return 0.0;
        }
        // The first solid cell at or below `p` is the base of this column.
        while iy < rows && !self.terrain.is_solid_cell(ix, iy) {
            iy += 1;
        }
        if iy >= rows {
            return 0.0;
        }
        let mut depth = 0.0;
        let mut y = iy - 1;
        while y >= 0 && !self.terrain.is_solid_cell(ix, y) {
            let c = self.grid.get(ix, y);
            if c.total() <= AIR_EPS {
                break;
            }
            depth += c.total() * cell;
            y -= 1;
        }
        depth
    }

    pub fn total_area(&self) -> f32 {
        self.grid.total_area()
    }

    pub fn mass(&self) -> f32 {
        self.grid.mass()
    }

    /// Closed bulk contours (raw polylines): cells below [`CONTOUR_ISO`] are
    /// treated as empty and come back from [`Snow::partial_cells`] instead.
    pub fn contours(&self) -> Vec<Vec<Vec2>> {
        contour::bulk_contours(&self.grid, CONTOUR_ISO)
    }

    /// The bulk contours fitted to closed quadratic Bezier loops.
    pub fn contour_quads(&self) -> Vec<Vec<Quad>> {
        contour::bulk_contour_quads(&self.grid, CONTOUR_ISO)
    }

    /// Area-exact PLIC polygons for every cell with `0 < total < CONTOUR_ISO`.
    /// The visible shape is the union of these and [`Snow::contour_quads`].
    pub fn partial_cells(&self) -> Vec<Vec<Vec2>> {
        partial::cells(self)
    }

    /// All support chunks, built from the exact terrain outline.
    pub fn support_chunks(&self) -> Vec<SupportChunk> {
        support::chunks(self)
    }

    /// The whole ground block set: fixed x columns over the open terrain
    /// outline, floor samples lifted by compressed depth. See [`ground`].
    pub fn ground_blocks(&self, block_cols: usize) -> Vec<GroundBlock> {
        ground::blocks(self, block_cols)
    }

    /// Only the blocks whose x span intersects `rect`, with whole-map indices.
    pub fn ground_blocks_in(&self, rect: Bounds, block_cols: usize) -> Vec<GroundBlock> {
        ground::blocks_in(self, rect, block_cols)
    }
}

#[cfg(test)]
mod tests;
