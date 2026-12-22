//! Local, closed-form edits to the snow field.
//!
//! - deposit: fill empty cells that touch solid or snow, nearest the contact
//!   first, stretched along the surface;
//! - cover: uniform snowfall over an x span; every cell column under the span
//!   gets the same share at its own top, with no contact or nearest-cell choice;
//! - compact: convert soft to hard at a rate over the whole contiguous run of
//!   each pressed column (the load ray), down to a per-cell residual; the run
//!   is then repacked from the solid outward (hard first, soft above), so the
//!   compressed height is invariant and the surface meets the foot instead of
//!   leaving cells floating over a thinned contact cell;
//! - cap: settle the soft snow above `SOFT_CAP_DEPTH` to hard at 10:1, which
//!   also leaves the compressed height unchanged;
//! - dig: remove soft first, then hard, up to a brush volume;
//! - collapse: release snow that no longer connects to the terrain.
//!
//! Every operation returns the world box of the cells it changed, so the caller
//! can rebuild only the visible/support chunks that overlap it.
//!
//! A host that wants its field to change at one moment rather than whenever a
//! callback fired expresses the actions as [`GroundOp`]s and applies the batch with
//! [`Snow::apply_ops`], which returns the union of those boxes and whether the
//! support moved.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, HashMap, HashSet, VecDeque};

use glam::Vec2;

use crate::grid::{Bounds, Cell};
use crate::Snow;
use crate::{AIR_EPS, COMPRESS, SOFT_CAP_DEPTH};

/// A deposit heap entry; `Ord` is reversed so `BinaryHeap` pops the nearest.
#[derive(Clone, Copy, Debug)]
struct Node {
    d: f32,
    ix: i32,
    iy: i32,
}

impl PartialEq for Node {
    fn eq(&self, other: &Self) -> bool {
        self.d.total_cmp(&other.d) == Ordering::Equal && self.ix == other.ix && self.iy == other.iy
    }
}

impl Eq for Node {}

impl PartialOrd for Node {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Node {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .d
            .total_cmp(&self.d)
            .then_with(|| self.iy.cmp(&other.iy))
            .then_with(|| self.ix.cmp(&other.ix))
    }
}

/// What a dig removed.
#[derive(Clone, Copy, Debug, Default)]
pub struct Dig {
    pub dirty: Option<Bounds>,
    /// Removed visible area, px².
    pub removed: f32,
}

/// What a collapse released.
#[derive(Clone, Copy, Debug, Default)]
pub struct Collapse {
    pub dirty: Option<Bounds>,
    /// Released visible area, px².
    pub removed: f32,
}

/// One request to change the field, in physics coordinates (y down).
///
/// A host gathers these as things happen and hands the whole set to
/// [`Snow::apply_ops`] at one point of its fixed tick. Not for tidiness: a grid
/// that can change from any callback is a grid whose drawn shape, whose colliders
/// and whose contact reports each describe a different frame.
#[derive(Clone, Copy, Debug)]
pub enum GroundOp {
    /// `area` px² arriving at `pos` from the `normal` side. Filled with the
    /// layer's [`roughness`](Snow::set_deposit_roughness); `salt` makes two
    /// landings at the same contact differ while a replay stays identical.
    Deposit {
        pos: Vec2,
        normal: Vec2,
        area: f32,
        salt: u32,
    },
    /// `area` px² of snowfall spread uniformly over the columns whose centre lies
    /// in `[lo_x, hi_x)`. Each column places its share at its own topmost occupied
    /// cell (a roof or snow surface), filling that cell and spilling upward when
    /// full. This is precipitation, not a landing: no contact point, no normal,
    /// no nearest-cell choice and no roughness; [`Self::Deposit`] keeps those for
    /// local hits.
    Cover { lo_x: f32, hi_x: f32, area: f32 },
    /// Remove up to `volume` px² within `radius` of `center`, soft first.
    Dig {
        center: Vec2,
        radius: f32,
        volume: f32,
    },
    /// Repack the pressed columns around `contact` for `dt` seconds. Converts soft
    /// to hard in place, so it changes what is seen without moving the support.
    Compact {
        contact: Vec2,
        normal: Vec2,
        width: f32,
        dt: f32,
    },
}

impl GroundOp {
    /// Does this action move the support surface, and with it the colliders a foot
    /// stands on? A landing or a snow cover adds compressed depth and a dig takes
    /// it away; compaction repacks a column against the solid, which is exactly
    /// the operation that leaves that depth invariant.
    pub fn moves_support(&self) -> bool {
        matches!(
            self,
            Self::Deposit { .. } | Self::Cover { .. } | Self::Dig { .. }
        )
    }
}

/// What one [`GroundOp`] actually did.
#[derive(Clone, Copy, Debug, Default)]
pub struct Outcome {
    /// The cells touched, `None` when the op changed nothing.
    pub dirty: Option<Bounds>,
    /// px² placed by a landing, or removed by a dig. A compaction reports `0.0`:
    /// it converts in place, so its effect is measured by `dirty` alone.
    pub amount: f32,
}

/// The result of [`Snow::apply_ops`] — what moved and where, so a host rebuilds in
/// the same breath instead of raising a flag for someone else to notice later.
#[derive(Clone, Debug, Default)]
pub struct Applied {
    /// One entry per op, in the order they were given.
    pub outcomes: Vec<Outcome>,
    /// Union of every cell the batch touched, settling included.
    pub dirty: Option<Bounds>,
    /// A landing or a dig changed cells, so the support surface moved.
    pub support_moved: bool,
}

impl Applied {
    /// Nothing changed.
    pub fn is_clean(&self) -> bool {
        self.dirty.is_none()
    }
}

impl Snow {
    /// Apply a batch of ground actions, in the order they arrived.
    ///
    /// Settling belongs to the landing rather than to the caller: soft snow above
    /// [`SOFT_CAP_DEPTH`] should not survive the tick, and today every site that can
    /// place snow has to remember that. Here a batch settles ONCE, at the end,
    /// because `cap` repacks whole columns — doing it per landing would reorder the
    /// same snow once for every bit of a burst. A dig needs no settling (it removes)
    /// and a compaction neither (it already writes the ranks it wants).
    ///
    /// Nothing here decides *when* a batch runs; that is the host's fixed tick. This
    /// is only what a set of actions does to the field, and what it therefore
    /// dirtied.
    pub fn apply_ops(&mut self, ops: &[GroundOp]) -> Applied {
        let mut applied = Applied {
            outcomes: Vec::with_capacity(ops.len()),
            ..Default::default()
        };
        let mut landed = false;
        for op in ops {
            let out = match *op {
                GroundOp::Deposit {
                    pos,
                    normal,
                    area,
                    salt,
                } => {
                    let dirty =
                        self.deposit_rough(pos, normal, area, self.deposit_roughness, salt);
                    landed |= dirty.is_some();
                    Outcome {
                        dirty,
                        amount: if dirty.is_some() { area } else { 0.0 },
                    }
                }
                GroundOp::Cover { lo_x, hi_x, area } => {
                    let out = self.cover(lo_x, hi_x, area);
                    landed |= out.dirty.is_some();
                    out
                }
                GroundOp::Dig {
                    center,
                    radius,
                    volume,
                } => {
                    let dig = self.dig(center, radius, volume);
                    Outcome {
                        dirty: dig.dirty,
                        amount: dig.removed,
                    }
                }
                GroundOp::Compact {
                    contact,
                    normal,
                    width,
                    dt,
                } => Outcome {
                    dirty: self.compact(contact, normal, width, dt),
                    amount: 0.0,
                },
            };
            applied.support_moved |= out.dirty.is_some() && op.moves_support();
            let dirty = out.dirty;
            applied.outcomes.push(out);
            if let Some(bounds) = dirty {
                applied.dirty = Some(match applied.dirty.take() {
                    Some(prev) => prev.union(bounds),
                    None => bounds,
                });
            }
        }
        if landed {
            // Repacking tall soft snow into hard snow of the same compressed height
            // moves the visible shape but not the support, so it must not raise
            // `support_moved` on a batch of its own.
            if let Some(bounds) = self.cap() {
                applied.dirty = Some(match applied.dirty.take() {
                    Some(prev) => prev.union(bounds),
                    None => bounds,
                });
            }
        }
        applied
    }

    /// Fill empty cells near `contact`, spreading along the surface, until
    /// `area` px² of soft snow has been placed.
    ///
    /// The normal points out of the surface (away from the solid). The deposit
    /// never enters a solid cell and never exceeds a cell's area.
    pub fn deposit(&mut self, contact: Vec2, normal: Vec2, area: f32) -> Option<Bounds> {
        self.deposit_rough(contact, normal, area, 0.0, 0)
    }

    /// [`Self::deposit`] with an irregular fill.
    ///
    /// `roughness` in `0..=1` tilts two things per candidate cell (`0` is exactly
    /// [`Self::deposit`], bit for bit): how far it *counts* in the nearest-first
    /// order, and what share of its room this landing takes — so a landing leans
    /// and leaves some cells only partly filled instead of a neat row of whole
    /// ones. `salt` makes two landings at the same contact differ.
    ///
    /// The placed total is still exactly `area`: the tilt only reorders and
    /// subdivides the same budget, and an underfilled cell hands the rest to the
    /// next cells in the queue, so volume conservation and the compressed-depth
    /// invariant are untouched.
    pub fn deposit_rough(
        &mut self,
        contact: Vec2,
        normal: Vec2,
        area: f32,
        roughness: f32,
        salt: u32,
    ) -> Option<Bounds> {
        if area <= 0.0 {
            return None;
        }
        let n = normal.try_normalize().unwrap_or(Vec2::NEG_Y);
        let tangent = Vec2::new(-n.y, n.x);
        let cell = self.grid.cell();
        let cell_area = cell * cell;
        let mut remaining = area;
        let mut heap: BinaryHeap<Node> = BinaryHeap::new();
        let mut best: HashMap<(i32, i32), f32> = HashMap::new();
        let mut done: HashSet<(i32, i32)> = HashSet::new();
        let mut dirty: Option<Bounds> = None;

        let ctx = DepositCtx {
            contact,
            n,
            tangent,
            roughness: roughness.clamp(0.0, 1.0),
            salt,
        };

        // Seed a small window around the contact; fall back to walking into the
        // surface if the contact sits a little off it.
        let (cix, ciy) = self.grid.cell_of(contact);
        for dy in -2..=2 {
            for dx in -2..=2 {
                let (ix, iy) = (cix + dx, ciy + dy);
                if self.eligible(ix, iy) {
                    push_node(&self.grid, &ctx, &mut heap, &mut best, ix, iy);
                }
            }
        }
        if heap.is_empty() {
            for k in 1..=8 {
                let p = contact - n * (k as f32 * cell);
                let (cx, cy) = self.grid.cell_of(p);
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let (ix, iy) = (cx + dx, cy + dy);
                        if self.eligible(ix, iy) {
                            push_node(&self.grid, &ctx, &mut heap, &mut best, ix, iy);
                        }
                    }
                }
                if !heap.is_empty() {
                    break;
                }
            }
        }

        while let Some(Node { d: _, ix, iy }) = heap.pop() {
            if done.contains(&(ix, iy)) {
                continue;
            }
            if !self.eligible(ix, iy) {
                done.insert((ix, iy));
                continue;
            }
            done.insert((ix, iy));
            let c = self.grid.get(ix, iy);
            let capacity = c.capacity() * cell_area;
            if capacity <= 1e-5 {
                continue;
            }
            // Take a per-cell share of the room on offer. Without this a landing
            // fills whole cells in a neat row and only the last one is partial, so
            // the surface is a straight line; leaving some cells underfilled breaks
            // that up. The share is a *fraction of what this cell could take*, so it
            // never places more than the smooth deposit would and the total is still
            // exactly `area` — the rest simply goes to the next cells in the queue.
            let lean = 1.0 - ctx.roughness * 0.5 * (0.5 + 0.5 * jitter(ix, iy, ctx.salt));
            // The last partial bit goes in whole: underfilling it would smear a few
            // px² over yet more cells without changing the look.
            let share = if remaining < capacity { 1.0 } else { lean };
            let take = remaining.min(capacity * share);
            if take <= 1e-6 {
                break;
            }
            let frac = take / cell_area;
            self.grid.set(ix, iy, Cell::new(c.soft + frac, c.hard));
            remaining -= take;
            grow(&mut dirty, cell_box(self, ix, iy));
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (nx, ny) = (ix + dx, iy + dy);
                if !self.grid.in_bounds(nx, ny) || self.terrain.is_solid_cell(nx, ny) {
                    continue;
                }
                if !done.contains(&(nx, ny)) {
                    push_node(&self.grid, &ctx, &mut heap, &mut best, nx, ny);
                }
            }
            if remaining <= 1e-5 {
                break;
            }
        }
        dirty
    }

    /// Cover the ground under `[lo_x, hi_x]` with `area` px² of fresh snow.
    ///
    /// This is the horizontal snowfall flux: the in-bounds cell columns whose centre
    /// lies in `[lo_x, hi_x)` each get the same `area / n` px² share. A share is
    /// placed at that column's **own top**: scan the 2D column from the top for the
    /// first cell that is solid or already holds snow, fill a partial snow cell's
    /// room first, and spill upward into the cells above as cells fill. A column
    /// with no solid or snow anywhere loses its share (there is no surface to catch
    /// it).
    ///
    /// No contact, normal, heap or jitter: this is the continuous fall path, where
    /// [`Self::deposit_rough`] is the local landing path. Shares are soft snow, so
    /// the compressed support rises by `share / (cell · COMPRESS)` per column and
    /// [`Snow::apply_ops`] settles the batch with one [`Self::cap`] afterwards.
    ///
    /// Returns the touched box and the area actually placed (less than `area` only
    /// when a column has no surface or the grid's top is reached).
    pub fn cover(&mut self, lo_x: f32, hi_x: f32, area: f32) -> Outcome {
        let mut out = Outcome::default();
        if !(area > 0.0) || !lo_x.is_finite() || !hi_x.is_finite() {
            return out;
        }
        let (lo, hi) = if lo_x <= hi_x {
            (lo_x, hi_x)
        } else {
            (hi_x, lo_x)
        };
        let cell = self.grid.cell();
        let cell_area = cell * cell;
        let cols = self.grid.cols() as i32;
        let rows = self.grid.rows() as i32;
        let origin_x = self.grid.origin().x;
        // Cell columns whose centre `origin + (ix + 0.5) * cell` lies in [lo, hi).
        let first = (((lo - origin_x) / cell) - 0.5).ceil() as i32;
        let last = (((hi - origin_x) / cell) - 0.5).ceil() as i32 - 1;
        let first = first.max(0);
        let last = last.min(cols - 1);
        if last < first {
            return out;
        }
        let share = area / (last - first + 1) as f32;
        let mut dirty: Option<Bounds> = None;
        let mut placed = 0.0f32;
        for ix in first..=last {
            // The first surface a falling flake meets in this 2D column.
            let mut top = None;
            for iy in 0..rows {
                if self.terrain.is_solid_cell(ix, iy)
                    || self.grid.get(ix, iy).total() > AIR_EPS
                {
                    top = Some(iy);
                    break;
                }
            }
            let Some(top) = top else {
                continue; // no surface in this column: the share falls out of the world
            };
            let mut remaining = share;
            // A snow cell is filled from its own partial top; a solid cell means
            // the snow-free air cell above it is the first place snow can sit.
            let mut iy = if self.terrain.is_solid_cell(ix, top) {
                top - 1
            } else {
                top
            };
            while remaining > 1e-6 && iy >= 0 {
                if self.terrain.is_solid_cell(ix, iy) {
                    break;
                }
                let c = self.grid.get(ix, iy);
                let room = (1.0 - c.total()).max(0.0) * cell_area;
                if room <= 1e-6 {
                    iy -= 1;
                    continue;
                }
                let take = remaining.min(room);
                let frac = take / cell_area;
                self.grid.set(ix, iy, Cell::new(c.soft + frac, c.hard));
                remaining -= take;
                placed += take;
                grow(&mut dirty, cell_box(self, ix, iy));
                iy -= 1;
            }
        }
        out.dirty = dirty;
        out.amount = placed;
        out
    }

    /// Is `(ix, iy)` an empty-enough non-solid cell touching solid or snow?
    fn eligible(&self, ix: i32, iy: i32) -> bool {
        if !self.grid.in_bounds(ix, iy) || self.terrain.is_solid_cell(ix, iy) {
            return false;
        }
        if self.grid.get(ix, iy).capacity() <= 1e-4 {
            return false;
        }
        for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            let (nx, ny) = (ix + dx, iy + dy);
            if self.terrain.is_solid_cell(nx, ny) {
                return true;
            }
            if self.grid.get(nx, ny).total() > AIR_EPS {
                return true;
            }
        }
        false
    }

    /// Compact the snow in a disk of `width` around `contact`, moving a
    /// rate-limited amount of soft to hard. Stops at [`crate::RESIDUAL_SOFT`] per
    /// cell, so repeated contacts converge and do nothing further.
    ///
    /// The disk selects the pressed **columns**; inside each one the **whole
    /// contiguous snow run above the solid** (the load ray) loses soft at the
    /// rate limit. Settling the full run — not only the cells nearest the
    /// contact — is what lets the footprint reach the compressed support the
    /// foot stands on: with no residual soft left above it, the visible top
    /// meets the foot instead of burying it. The removed soft becomes hard at
    /// 1/10 against the solid, so the compressed depth and the support collider
    /// never move; the visible top drops by `0.9 dS`.
    pub fn compact(&mut self, contact: Vec2, normal: Vec2, width: f32, dt: f32) -> Option<Bounds> {
        if dt <= 0.0 {
            return None;
        }
        let n = normal.try_normalize().unwrap_or(Vec2::NEG_Y);
        let cell = self.grid.cell();
        let radius = (width.max(cell) * 0.5).max(cell * 0.5);
        // Sit just outside the contact so a foot on the support reaches the soft
        // snow above it rather than a solid cell below.
        let center = contact + n * (cell * 0.5);
        let (cix, ciy) = self.grid.cell_of(center);
        let rc = (radius / cell).ceil() as i32 + 1;

        // The disk chooses which columns take the load.
        let mut bases: HashSet<(i32, i32)> = HashSet::new();
        for dy in -rc..=rc {
            for dx in -rc..=rc {
                let (ix, iy) = (cix + dx, ciy + dy);
                if !self.grid.in_bounds(ix, iy) || self.terrain.is_solid_cell(ix, iy) {
                    continue;
                }
                if (self.grid.center(ix, iy) - center).length() > radius {
                    continue;
                }
                if let Some(base) = self.column_base(ix, iy) {
                    bases.insert((ix, base));
                }
            }
        }
        if bases.is_empty() {
            return None;
        }

        let ds_max = (crate::COMPACT_RATE * dt).max(0.0);
        let mut dirty = None;
        let mut converted = false;
        for (ix, base) in bases {
            // The contiguous snow run above the solid is the load ray.
            let mut run = Vec::new();
            let mut y = base - 1;
            while y >= 0 && !self.terrain.is_solid_cell(ix, y) {
                if self.grid.get(ix, y).total() <= AIR_EPS {
                    break;
                }
                run.push(y);
                y -= 1;
            }
            if run.is_empty() {
                continue;
            }
            let mut any = false;
            for &sy in &run {
                let c = self.grid.get(ix, sy);
                if c.soft <= crate::RESIDUAL_SOFT + 1e-5 {
                    continue;
                }
                let ds = ds_max.min(c.soft - crate::RESIDUAL_SOFT);
                if ds <= 1e-6 {
                    continue;
                }
                self.grid
                    .set(ix, sy, Cell::new(c.soft - ds, c.hard + ds / COMPRESS));
                grow(&mut dirty, cell_box(self, ix, sy));
                any = true;
            }
            if !any {
                continue;
            }
            converted = true;
            // Hard against the solid, soft above; both sums preserved, so the
            // run stays contiguous and the lost occupancy comes off the top.
            let hard_depth: f32 = run
                .iter()
                .map(|&sy| self.grid.get(ix, sy).hard * cell)
                .sum();
            let soft_depth: f32 = run
                .iter()
                .map(|&sy| self.grid.get(ix, sy).soft * cell)
                .sum();
            if let Some(b) = self.pack_run(ix, &run, hard_depth, soft_depth) {
                grow(&mut dirty, b);
            }
        }
        if converted {
            dirty
        } else {
            None
        }
    }

    /// The solid cell under the contiguous snow run containing `(ix, iy)`, or
    /// `None` when the run does not reach the ground (floating snow).
    fn column_base(&self, ix: i32, iy: i32) -> Option<i32> {
        let rows = self.grid.rows() as i32;
        let mut y = iy;
        while y + 1 < rows {
            let below = y + 1;
            if self.terrain.is_solid_cell(ix, below) {
                return Some(below);
            }
            if self.grid.get(ix, below).total() <= AIR_EPS {
                return None;
            }
            y = below;
        }
        None
    }

    /// Write `rem_hard` px of hard and `rem_soft` px of soft into `run`
    /// (bottom-first) from the solid outward: hard first, then soft in the
    /// remaining space of each cell.
    fn pack_run(
        &mut self,
        ix: i32,
        run: &[i32],
        mut rem_hard: f32,
        mut rem_soft: f32,
    ) -> Option<Bounds> {
        let cell = self.grid.cell();
        let mut dirty = None;
        for &sy in run {
            let h = rem_hard.min(cell).max(0.0);
            rem_hard -= h;
            let s = rem_soft.min(cell - h).max(0.0);
            rem_soft -= s;
            let packed = Cell::new(s / cell, h / cell);
            let old = self.grid.get(ix, sy);
            if (old.soft - packed.soft).abs() > 1e-6 || (old.hard - packed.hard).abs() > 1e-6 {
                self.grid.set(ix, sy, packed);
                grow(&mut dirty, cell_box(self, ix, sy));
            }
        }
        dirty
    }

    /// Settle soft snow deeper than [`SOFT_CAP_DEPTH`] along each vertical
    /// column above a solid cell. The excess becomes hard at 10:1, and the
    /// column is **repacked from the solid outward** (hard against the solid,
    /// soft above), so the visible snow stays contiguous; the top
    /// `SOFT_CAP_DEPTH` px remain soft.
    ///
    /// Prototype: vertical columns (the QA terrain is a height field). The
    /// engine step generalises this to the normal rays used by support.
    pub fn cap(&mut self) -> Option<Bounds> {
        let cell = self.grid.cell();
        let cols = self.grid.cols() as i32;
        let rows = self.grid.rows() as i32;
        let mut dirty = None;
        for ix in 0..cols {
            for iy in 0..rows {
                if !self.terrain.is_solid_cell(ix, iy) {
                    continue;
                }
                let above = iy - 1;
                if above < 0 || self.terrain.is_solid_cell(ix, above) {
                    continue;
                }
                if self.grid.get(ix, above).total() <= AIR_EPS {
                    continue;
                }
                // Contiguous snow from the solid upward.
                let mut run = Vec::new();
                let mut y = above;
                while y >= 0 && !self.terrain.is_solid_cell(ix, y) {
                    if self.grid.get(ix, y).total() <= AIR_EPS {
                        break;
                    }
                    run.push(y);
                    y -= 1;
                }
                let hard_depth: f32 = run
                    .iter()
                    .map(|&sy| self.grid.get(ix, sy).hard * cell)
                    .sum();
                let soft_depth: f32 = run
                    .iter()
                    .map(|&sy| self.grid.get(ix, sy).soft * cell)
                    .sum();
                if soft_depth <= SOFT_CAP_DEPTH + 1e-3 {
                    continue;
                }
                // Settle the excess to hard, then **repack the column from the
                // solid outward**: hard against the solid, soft above. Converting
                // each cell in place leaves hard and soft each partial in every
                // cell, and the visible reconstruction then has air gaps between
                // the hard slivers. Repacking keeps the visible column
                // contiguous and keeps the compressed sum the same.
                let excess = soft_depth - SOFT_CAP_DEPTH;
                if let Some(b) =
                    self.pack_run(ix, &run, hard_depth + excess / COMPRESS, SOFT_CAP_DEPTH)
                {
                    grow(&mut dirty, b);
                }
            }
        }
        dirty
    }

    /// Remove snow inside a disk, soft first and then hard, up to `volume` px²
    /// (or all that exists when `volume` is infinite). Never enters solid cells.
    pub fn dig(&mut self, center: Vec2, radius: f32, volume: f32) -> Dig {
        let cell = self.grid.cell();
        let cell_area = cell * cell;
        let (cix, ciy) = self.grid.cell_of(center);
        let rc = (radius / cell).ceil() as i32 + 1;
        let mut cells = Vec::new();
        for dy in -rc..=rc {
            for dx in -rc..=rc {
                let (ix, iy) = (cix + dx, ciy + dy);
                if !self.grid.in_bounds(ix, iy) || self.terrain.is_solid_cell(ix, iy) {
                    continue;
                }
                let p = self.grid.center(ix, iy);
                let d2 = (p - center).length_squared();
                if d2 > radius * radius {
                    continue;
                }
                if self.grid.get(ix, iy).total() <= AIR_EPS {
                    continue;
                }
                cells.push((d2, ix, iy));
            }
        }
        cells.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut remaining = if volume.is_finite() {
            volume.max(0.0)
        } else {
            volume
        };
        let mut removed = 0.0;
        let mut dirty = None;
        for (_, ix, iy) in cells {
            if remaining <= 1e-6 {
                break;
            }
            let mut c = self.grid.get(ix, iy);
            let soft_area = c.soft * cell_area;
            let take = remaining.min(soft_area);
            c.soft -= take / cell_area;
            remaining -= take;
            removed += take;
            if remaining > 1e-6 {
                let hard_area = c.hard * cell_area;
                let take = remaining.min(hard_area);
                c.hard -= take / cell_area;
                remaining -= take;
                removed += take;
            }
            self.grid.set(ix, iy, c);
            grow(&mut dirty, cell_box(self, ix, iy));
        }
        Dig { dirty, removed }
    }

    /// Release snow that has no 4-connected path to a solid cell. Everything
    /// released is cleared from the grid and reported in `removed`.
    pub fn collapse(&mut self) -> Collapse {
        let cols = self.grid.cols() as i32;
        let rows = self.grid.rows() as i32;
        let idx = |ix: i32, iy: i32| iy as usize * cols as usize + ix as usize;
        let mut supported = vec![false; (cols * rows) as usize];
        let mut queue = VecDeque::new();
        for iy in 0..rows {
            for ix in 0..cols {
                let c = self.grid.get(ix, iy);
                if c.total() <= AIR_EPS {
                    continue;
                }
                let touches_solid = [(1, 0), (-1, 0), (0, 1), (0, -1)]
                    .iter()
                    .any(|(dx, dy)| self.terrain.is_solid_cell(ix + dx, iy + dy));
                if touches_solid {
                    supported[idx(ix, iy)] = true;
                    queue.push_back((ix, iy));
                }
            }
        }
        while let Some((ix, iy)) = queue.pop_front() {
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                let (nx, ny) = (ix + dx, iy + dy);
                if !self.grid.in_bounds(nx, ny) || supported[idx(nx, ny)] {
                    continue;
                }
                if self.grid.get(nx, ny).total() <= AIR_EPS {
                    continue;
                }
                supported[idx(nx, ny)] = true;
                queue.push_back((nx, ny));
            }
        }
        let cell_area = self.grid.cell() * self.grid.cell();
        let mut dirty = None;
        let mut removed = 0.0;
        for iy in 0..rows {
            for ix in 0..cols {
                let c = self.grid.get(ix, iy);
                if c.total() <= AIR_EPS || supported[idx(ix, iy)] {
                    continue;
                }
                removed += c.total() * cell_area;
                self.grid.set(ix, iy, Cell::default());
                grow(&mut dirty, cell_box(self, ix, iy));
            }
        }
        Collapse { dirty, removed }
    }
}

struct DepositCtx {
    contact: Vec2,
    n: Vec2,
    tangent: Vec2,
    /// How far the fill is tilted per cell: `0` fills strictly nearest-first and
    /// fills each cell before moving on (a symmetric dome of whole cells), `1`
    /// tilts a cell's rank by up to a whole cell length and lets it take as
    /// little as half its room.
    roughness: f32,
    /// Per-landing salt, so two hits at the same spot do not stack identical
    /// domes on top of each other.
    salt: u32,
}

/// A stable per-cell jitter in `[-1, 1]`.
///
/// Deliberately a plain integer hash, not the terrain's FBM: the deposit spans a
/// handful of cells, so there is no room for a smooth feature to develop, and the
/// crate stays free of a noise dependency. Same cell + same salt ⇒ same number,
/// which keeps a run replayable.
fn jitter(ix: i32, iy: i32, salt: u32) -> f32 {
    let mut h = (ix as u32).wrapping_mul(0x27d4_eb2d)
        ^ (iy as u32).wrapping_mul(0x1656_67b1)
        ^ salt.rotate_left(7);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2c1b_3c6d);
    h ^= h >> 12;
    (h as f32 / u32::MAX as f32) * 2.0 - 1.0
}

fn push_node(
    grid: &crate::grid::Grid,
    ctx: &DepositCtx,
    heap: &mut BinaryHeap<Node>,
    best: &mut HashMap<(i32, i32), f32>,
    ix: i32,
    iy: i32,
) {
    let rel = grid.center(ix, iy) - ctx.contact;
    let dn = rel.dot(ctx.n);
    let dt = rel.dot(ctx.tangent);
    // Anisotropic distance: spreading along the surface is cheaper than stacking
    // off it, so a landing is a low wide dome.
    let dist = ((dt * crate::DEPOSIT_TANGENT_WEIGHT).powi(2) + dn * dn).sqrt();
    // Tilt the ranking by up to `roughness` cell lengths rather than replace it.
    // A fixed *length* matters: scaling the distance instead lets a far cell win
    // by a far bigger margin, which widens the mound instead of lumping it.
    // Squaring back keeps the ordering the plain deposit produces at 0.
    let d = (dist + ctx.roughness * jitter(ix, iy, ctx.salt) * grid.cell())
        .max(0.0)
        .powi(2);
    let key = (ix, iy);
    if best.get(&key).is_none_or(|&b| d < b - 1e-6) {
        best.insert(key, d);
        heap.push(Node { d, ix, iy });
    }
}

fn grow(dirty: &mut Option<Bounds>, b: Bounds) {
    *dirty = Some(dirty.map_or(b, |d| d.union(b)));
}

fn cell_box(snow: &Snow, ix: i32, iy: i32) -> Bounds {
    Bounds::of_cells(&snow.grid, ix, iy, ix, iy)
}
