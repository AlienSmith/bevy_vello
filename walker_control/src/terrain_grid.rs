//! **World-aligned terrain height grid** — the measurement the terrain gait will
//! be planned on ([`plans/terrain-walk-foot-plan.md`](../../plans/terrain-walk-foot-plan.md)).
//!
//! # Why world-aligned
//!
//! Columns sit at fixed world x's, `k · `[`GRID_SPACING`], never at "5 px ahead of
//! wherever the hip happens to be". Two consequences, both load-bearing:
//!
//! - a stair's tread edge lives in **one** column for the whole approach, so the
//!   same edge cannot be re-sampled at a slightly different x every tick and
//!   flip between "tread" and "riser";
//! - the data is a *world* fact, like the plants it will be compared against
//!   (`pin_x` is a world latch too — `control::walk`), so a column's y is
//!   directly usable as a foot target without a frame conversion.
//!
//! # Cells and traces — 25 cells, 26 traces
//!
//! A downward line trace samples a *column* (`x = k·SPACING`). The scored unit
//! is the **cell** *between* two columns, because that is what a foot stands in,
//! and because a cell's two bounding samples are what tell a tread from a riser:
//!
//! ```text
//!  trace:   k−6  …  k−1   k   k+1  …            k+19              (26 columns)
//!  cell:        └─ … ─┴─[k−1]─┴─[k]─┴─[k+1]─ … ─┘                 (25 cells)
//!                          ▲
//!                        hip cell
//! ```
//!
//! So [`GRID_CELLS`] `= 25` scored intervals need [`GRID_TRACES`] `= 26`
//! maintained samples. Cell `c` spans `[c·SPACING, (c+1)·SPACING)`; a *flat*
//! cell is one whose two traces agree within [`Cell::is_flat`]'s `eps`, a
//! *riser* is one where they disagree.
//!
//! # Window
//!
//! [`GRID_BEHIND`] cells behind the hip's cell, the hip's cell, and
//! [`GRID_AHEAD`] cells ahead: 6 + 1 + 18.
//!
//! The ahead half is what sets the walking speed ceiling. The pose score asks
//! for a plant at `2·(hip + v·T) − pin`; at lift-off (`T = swing_ts`) and a
//! near-under-foot pin the demanded plant sits `2·v·T` ahead of the hip — e.g.
//! 240 px at 240 px/s with a 0.5 s swing. A 6-cell (60 px) window clamps every
//! aim to its far edge (measured: 55 % of swing ticks on the edge, 61 px/s
//! against a 240 px/s command) and the stride can never grow past the edge, so
//! the gait crawls and starts slowly. With the plant also bounded by the leg
//! reach (`x_p − pin ≤ 2·max_dx ≈ 120 px`), an ahead window of ~18 cells lets
//! the score express the full reach-limited stride while the body accelerates.
//! Raise [`GRID_AHEAD`] further only if the reach envelope itself is raised.
//!
//! As the hip crosses a column the view slides one cell; the world data stays
//! put (unless the slide pushed a column out of the window).
//!
//! # What it cannot see
//!
//! This is a 1-D heightfield: it sees treads, floors, ramps and the tops of
//! boxes. It cannot see an overhang or a ceiling above a column's surface, and a
//! vertical trace can graze a riser's face and report a point between the two
//! treads — which is exactly why the *cell* (two traces) is the scoring unit and
//! a single trace is never used alone.
//!
//! # Ownership
//!
//! This module is **pure**: no ECS, no rays. The adapter fills it: the probe
//! stage asks [`TerrainGrid::probes`] for **every** missing column and casts one
//! ray per column, and the observe stage stamps each answer with
//! [`TerrainGrid::sample`] (Law 2: observe measures, control decides). Filling
//! *all* missing columns in a single tick — rather than one per tick — is what
//! lets the window keep up when the hip crosses several cells at once (fast
//! travel, a boost, or a teleport); a one-per-tick sampler would be outrun and
//! the ahead columns the gait plans on would never be sampled.

// ---------------------------------------------------------------------------
// Grid geometry
// ---------------------------------------------------------------------------

/// World spacing of the columns, px. The plan's "no feature smaller than 10 px"
/// means every tread and every riser spans at least one cell, so a run/step is
/// unambiguous even with a trace that lands on an edge.
///
/// **10 px** (was 5): the lookahead distance is `GRID_AHEAD · GRID_SPACING`, so
/// doubling the spacing doubles how far ahead the gait can see. At 5 px the
/// 6-cell ahead window reached only 30 px — one riser short of the stairs map's
/// first step (x = 455) from where the walker stalled, so the step was never a
/// candidate. At 10 px the window reaches 60 px, covering a stride plus a riser.
pub const GRID_SPACING: f32 = 10.0;

/// Cells kept behind the hip's cell. The stance foot sits behind the hip, so
/// this half is the ground the body is actually standing on.
pub const GRID_BEHIND: usize = 6;

/// Cells kept ahead of the hip's cell. See the module docs for the speed range
/// this covers.
///
/// **18 cells (180 px)** — was 6 (60 px). The swing aim is `2·(hip + v·T) − pin`
/// and at lift-off sits up to `2·v·T` ahead of the hip, so a 60 px window pinned
/// the chosen column to its far edge at any real command speed (measured: the
/// stance/plant stride could not exceed ~70 px → ~60 px/s while the command was
/// 240). The window has to be wide enough to hold the reach-limited plant
/// (`x_p − pin ≤ 2·max_dx ≈ 120 px`), not just one nominal step.
pub const GRID_AHEAD: usize = 18;

/// Scored intervals in the window, the hip's cell included: **25**.
pub const GRID_CELLS: usize = GRID_BEHIND + 1 + GRID_AHEAD;

/// Maintained line traces: one more than the cells, since each cell is bounded
/// by two columns: **26**.
pub const GRID_TRACES: usize = GRID_CELLS + 1;

/// Ticks a sample stays fresh (90 Hz: 45 ≈ 0.5 s). Once a trace is older than
/// this it becomes **stale**: the last value is still served (a stale height is
/// far better than a hole for a plant decision), and [`TerrainGrid::probes`]
/// offers the column for a re-trace. This refresh is the only mechanism: a trace
/// is cast when a column is missing or stale, never on a timer.
pub const GRID_HOLD_TICKS: u8 = 45;

/// Most **stale** (already-sampled) columns one [`TerrainGrid::probes`] call
/// offers for refresh. Freshly-exposed never-sampled columns are still offered
/// all at once so a fast hip can refill the front in one tick; stale ones are
/// spread over ticks so a big expiry burst cannot overrun the raytrace tile
/// budget. The stale values stay usable while they wait.
pub const MAX_STALE_PROBES: usize = 6;

/// Columns on each side compared by [`TerrainGrid::plant_class`] — the window
/// that decides whether a column protrudes, is blocked, or is neutral.
///
/// Two on each side (a `±20 px` window at `GRID_SPACING = 10`) is enough to see
/// a stair riser *and* the tread top beyond it, while staying local enough that
/// a normal tread middle does not see the next riser two steps away.
pub const PLANT_WINDOW: usize = 2;

/// How far **above the hip** the probe ray starts, px.
///
/// Raised from `12` to `120` for the terrain-grid miss investigation: on a
/// staircase the walker can be airborne/climbing with its hip ~100+ px above
/// the tread ahead, and a ray that starts only a few px above the hip (or, when
/// the hip is low, starts *inside* a snow support block) either starts inside
/// the collider or runs out of reach before reaching the deeper tread. Starting
/// well above the hip gives the trace a clean entry from above any local
/// geometry.
pub const PROBE_RISE_ABOVE_HIP: f32 = 120.0;

/// Probe span below the hip, as a fraction of the leg reach. Extended from `1.0`
/// to `3.0` so a probe cast while the hip is high above deeper terrain still
/// reaches the surface; at `reach = 110 px` the total ray is `120 + 330 = 450`
/// px, comfortably covering the measured ~200 px hip-to-tread gaps on
/// `slope_stairs`.
pub const PROBE_DROP_FRAC: f32 = 3.0;

// ---------------------------------------------------------------------------
// One trace
// ---------------------------------------------------------------------------

/// What the last trace through a column found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CellState {
    /// Never sampled. (An aged sample keeps its last state and is re-traced
    /// while stale — see [`GRID_HOLD_TICKS`].)
    #[default]
    Unknown,
    /// A surface was hit; [`TerrainCell::y`] is its height.
    Solid,
    /// The trace hit nothing (a pit, or geometry the self-filter removed).
    Miss,
}

impl CellState {
    /// True when `y` is a real surface height.
    #[inline]
    pub fn is_solid(self) -> bool {
        matches!(self, CellState::Solid)
    }
}

/// One column's most recent measurement.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TerrainCell {
    /// Surface y (Vello y-down: **larger = lower**). Meaningful only when
    /// `state == Solid`.
    pub y: f32,
    /// Ticks since the sample was taken (`0` = the tick it arrived).
    pub age: u8,
    /// What the sample was.
    pub state: CellState,
}

impl TerrainCell {
    /// A fresh solid sample.
    #[inline]
    pub fn solid(y: f32) -> Self {
        Self {
            y,
            age: 0,
            state: CellState::Solid,
        }
    }

    /// A fresh miss.
    #[inline]
    pub fn miss() -> Self {
        Self {
            y: 0.0,
            age: 0,
            state: CellState::Miss,
        }
    }

    /// The surface, if this column has a usable one.
    #[inline]
    pub fn surface(self) -> Option<f32> {
        self.state.is_solid().then_some(self.y)
    }

    /// True when this column needs a trace: it has never been sampled, or its
    /// sample aged past [`GRID_HOLD_TICKS`] (stale). A fresh sample never
    /// re-probes; a stale one keeps serving its last value until refreshed.
    #[inline]
    pub fn wants_probe(self) -> bool {
        self.state == CellState::Unknown || self.age >= GRID_HOLD_TICKS
    }
}

// ---------------------------------------------------------------------------
// One scored cell (two traces)
// ---------------------------------------------------------------------------

/// One scored interval `[k·SPACING, (k+1)·SPACING)` and the two traces that
/// bound it. The scoring pass will rank these; this type only answers "what
/// ground does this interval offer".
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cell {
    /// World cell index.
    pub k: i32,
    /// Trace at the cell's left edge.
    pub lo: TerrainCell,
    /// Trace at the cell's right edge.
    pub hi: TerrainCell,
}

impl Cell {
    /// World x of the cell's left edge.
    #[inline]
    pub fn x_lo(&self) -> f32 {
        TerrainGrid::column_x(self.k)
    }

    /// World x of the cell's right edge.
    #[inline]
    pub fn x_hi(&self) -> f32 {
        TerrainGrid::column_x(self.k + 1)
    }

    /// World x of the cell centre — the natural foot-aim x for this cell.
    #[inline]
    pub fn x_mid(&self) -> f32 {
        0.5 * (self.x_lo() + self.x_hi())
    }

    /// Mean surface of the two bounding traces, if both are solid.
    #[inline]
    pub fn surface(&self) -> Option<f32> {
        match (self.lo.surface(), self.hi.surface()) {
            (Some(a), Some(b)) => Some(0.5 * (a + b)),
            _ => None,
        }
    }

    /// Signed slope across the cell, px (Vello y-down): `0` on a flat tread,
    /// `+` when the right edge is **lower**, `−` when the right edge is
    /// **higher** (a step up in the travel direction).
    #[inline]
    pub fn slope(&self) -> Option<f32> {
        match (self.lo.surface(), self.hi.surface()) {
            (Some(a), Some(b)) => Some(b - a),
            _ => None,
        }
    }

    /// True when both traces are solid and agree within `eps` px — a tread.
    #[inline]
    pub fn is_flat(&self, eps: f32) -> bool {
        matches!(self.slope(), Some(s) if s.abs() <= eps)
    }

    /// The usable surface of a flat cell; `None` for a riser, a miss, or an
    /// unknown edge.
    #[inline]
    pub fn ground(&self, eps: f32) -> Option<f32> {
        if self.is_flat(eps) {
            self.surface()
        } else {
            None
        }
    }
}

// ---------------------------------------------------------------------------
// The window
// ---------------------------------------------------------------------------

/// A world-aligned height grid viewed through a [`GRID_CELLS`]-cell window on
/// the hip, sampled by [`GRID_TRACES`] traces.
///
/// `Copy` by design: it is meant to ride in `observe::Fiction` as measured
/// input, so the controller never has to reach for a resource (Law 2), and
/// telemetry can snapshot it for free.
/// How a column relates to the ground in a small window around it — the verdict
/// of [`TerrainGrid::plant_class`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlantClass {
    /// The ground around this column is within the threshold of it — flat, a
    /// ramp, or gentle noise. Safe to stand on; the ordinary plant law.
    Neutral,
    /// Nothing in the window is much higher than this column, and something is
    /// much lower: this column **sticks out** of the terrain. On stairs these
    /// are the tread corners at the top of each riser, and they are the best
    /// places to plant — the leg has open air around the foot.
    Protruding,
    /// Something in the window is much higher than this column. The foot would
    /// sit in the shadow of a wall or a riser, which is exactly the geometry
    /// that rakes the shin through the steps. Avoid.
    Blocked,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TerrainGrid {
    /// Grid index of the cell containing the hip: `floor(hip_x / SPACING)`.
    pub anchor: i32,
    /// The window's traces, `traces[i]` is the column at
    /// `(anchor − GRID_BEHIND + i) · SPACING`.
    pub traces: [TerrainCell; GRID_TRACES],
}

impl Default for TerrainGrid {
    fn default() -> Self {
        Self {
            anchor: 0,
            traces: [TerrainCell::default(); GRID_TRACES],
        }
    }
}

impl TerrainGrid {
    /// A grid centred on `hip_x`, every trace unknown.
    pub fn new(hip_x: f32) -> Self {
        Self {
            anchor: Self::anchor_of(hip_x),
            traces: [TerrainCell::default(); GRID_TRACES],
        }
    }

    // ---- index arithmetic -------------------------------------------------

    /// The world cell containing `x` (`floor`: cells are half-open intervals,
    /// so a boundary belongs to the cell on its right).
    #[inline]
    pub fn anchor_of(x: f32) -> i32 {
        (x / GRID_SPACING).floor() as i32
    }

    /// World x of the trace column for grid index `k`.
    #[inline]
    pub fn column_x(k: i32) -> f32 {
        k as f32 * GRID_SPACING
    }

    /// Grid index of the trace held in window slot `i`.
    #[inline]
    pub fn trace_index(&self, i: usize) -> i32 {
        self.anchor
            .saturating_sub(GRID_BEHIND as i32)
            .saturating_add(i as i32)
    }

    /// Window slot holding the trace at grid index `k`, if inside the window.
    #[inline]
    pub fn slot_of(&self, k: i32) -> Option<usize> {
        // saturating: a blow-up hip can cast to i32::MIN/MAX; the window query
        // must answer "outside", not overflow.
        let i = k.saturating_sub(self.trace_index(0));
        (0..GRID_TRACES as i32).contains(&i).then_some(i as usize)
    }

    /// Window slot holding the left trace of cell `c`, if the cell is inside the
    /// window. The cell's right trace is the next slot.
    #[inline]
    pub fn cell_slot(&self, c: i32) -> Option<usize> {
        let i = c.saturating_sub(self.trace_index(0));
        (0..GRID_CELLS as i32).contains(&i).then_some(i as usize)
    }

    /// Window slot of the hip's cell (always present).
    #[inline]
    pub fn hip_cell_slot(&self) -> usize {
        GRID_BEHIND
    }

    // ---- reads ------------------------------------------------------------

    /// The trace at grid index `k`.
    #[inline]
    pub fn trace(&self, k: i32) -> Option<TerrainCell> {
        self.slot_of(k).map(|i| self.traces[i])
    }

    /// The surface at grid index `k`, if that column is solid.
    #[inline]
    pub fn surface(&self, k: i32) -> Option<f32> {
        self.trace(k).and_then(TerrainCell::surface)
    }

    /// The surface of the column nearest to `x` — the natural "ground at this
    /// aim" query. Snapping (rather than interpolating) keeps a riser a riser:
    /// a query between two different heights resolves to the nearer one.
    pub fn surface_near(&self, x: f32) -> Option<f32> {
        let k = (x / GRID_SPACING).round() as i32;
        self.surface(k)
    }

    /// World x of the nearest **cliff lip** in the direction of travel
    /// (`travel_sign`, `>0` = +x, `<0` = −x): the last solid column before the
    /// surface drops by more than `drop_min` (y-down, so a larger y is lower) or
    /// a traced `Miss`.
    ///
    /// The visible window is scanned in travel order, so it works for both
    /// travel directions. A lip behind the hip by more than `past_margin` is
    /// ignored, so a caller that hands off just *past* the lip can still see it.
    /// Returns `None` when the ground ahead is continuous.
    pub fn cliff_lip_ahead(
        &self,
        hip_x: f32,
        travel_sign: f32,
        drop_min: f32,
        past_margin: f32,
    ) -> Option<f32> {
        let s = if travel_sign < 0.0 { -1.0 } else { 1.0 };
        let mut order = [0usize; GRID_TRACES];
        for (i, slot) in order.iter_mut().enumerate() {
            *slot = i;
        }
        if s < 0.0 {
            order.reverse();
        }
        let mut prev: Option<(f32, f32)> = None; // (x, y) of the last solid
        for i in order {
            let k = self.trace_index(i);
            let x = Self::column_x(k);
            let Some(cell) = self.trace(k) else {
                continue;
            };
            match cell.state {
                CellState::Solid => {
                    if let Some((lx, ly)) = prev {
                        if cell.y - ly > drop_min && (lx - hip_x) * s >= -past_margin {
                            return Some(lx);
                        }
                    }
                    prev = Some((x, cell.y));
                }
                CellState::Miss => {
                    if let Some((lx, _)) = prev {
                        if (lx - hip_x) * s >= -past_margin {
                            return Some(lx);
                        }
                    }
                    prev = None;
                }
                CellState::Unknown => {}
            }
        }
        None
    }

    /// The scored cell at grid index `c`, with both bounding traces.
    pub fn cell(&self, c: i32) -> Option<Cell> {
        let i = self.cell_slot(c)?;
        Some(Cell {
            k: c,
            lo: self.traces[i],
            hi: self.traces[i + 1],
        })
    }

    /// The cell containing `x`.
    pub fn cell_at(&self, x: f32) -> Option<Cell> {
        self.cell(Self::anchor_of(x))
    }

    /// Every cell in the window, left to right — the scoring pass's input:
    /// `GRID_CELLS` items from the farthest-behind to the farthest-ahead.
    pub fn cells(&self) -> impl Iterator<Item = Cell> + '_ {
        (0..GRID_CELLS).map(move |i| {
            self.cell(self.trace_index(0).saturating_add(i as i32))
                .expect("in window")
        })
    }

    /// Classify the column at grid index `k` against its neighbours, comparing
    /// heights directly — a standalone rule that needs no slope model.
    ///
    /// # The rule
    ///
    /// Look at the [`PLANT_WINDOW`] columns on each side. In a y-down field a
    /// *smaller* `y` is higher ground, so:
    ///
    /// - **Blocked** if any neighbour is higher than us by more than `threshold`
    ///   (`neighbour.y < here.y − threshold`) — there is a step/riser right above
    ///   this spot, so a foot here sits under an overhang of terrain.
    /// - **Protruding** if none is higher and at least one is lower by more than
    ///   `threshold` (`neighbour.y > here.y + threshold`) — we are the top of a
    ///   step, standing proud of the ground around us.
    /// - **Neutral** otherwise.
    ///
    /// # Why this is safe on continuous terrain
    ///
    /// The threshold is a *height* comparison, so a surface that changes only a
    /// few px per column (flat, ramp, FBM) never trips it:
    ///
    /// - **flat** — every neighbour equals us ⇒ `Neutral` everywhere;
    /// - **ramp** — a 10 px column rises `slope·10` (e.g. `3.75 px`), far under
    ///   any sane threshold ⇒ `Neutral` everywhere;
    /// - **stairs** — a riser is one whole step in a single column, so the tread
    ///   above a riser reads `Protruding` and the last columns below it read
    ///   `Blocked`, and the tread middles read `Neutral`.
    ///
    /// Returns `Neutral` when the window is not fully measured — an unknown
    /// neighbour is not evidence of a step.
    pub fn plant_class(&self, k: i32, threshold: f32) -> PlantClass {
        let Some(here) = self.surface(k) else {
            return PlantClass::Neutral;
        };
        let mut lower = false;
        for d in 1..=PLANT_WINDOW {
            for kk in [k - d as i32, k + d as i32] {
                let Some(y) = self.surface(kk) else {
                    // Unknown neighbour: not evidence of anything.
                    continue;
                };
                if y < here - threshold {
                    return PlantClass::Blocked;
                }
                if y > here + threshold {
                    lower = true;
                }
            }
        }
        if lower {
            PlantClass::Protruding
        } else {
            PlantClass::Neutral
        }
    }

    /// The typical distance between consecutive **noses** (protruding columns)
    /// in this window, px — the staircase's tread, as measured rather than
    /// assumed.
    ///
    /// # Why the gait needs this
    ///
    /// The swing clock `T` sets how far the body advances in one swing
    /// (`v·T`), and the tread sets how far it *should* advance to put the next
    /// foot on a nose. Those two must agree, or the plants and the noses drift
    /// apart: the foot lands `nose + δ`, `δ` accumulates every swing, and the
    /// gait ends up alternating "take two treads, then one" (measured on a 40 px
    /// tread with `v·T = 33.6`: `L own stride 60 px = 1.5 treads`).
    ///
    /// So the controller asks the terrain for its tread and derives
    /// `T = tread / v` instead of being handed a `T` and hoping a staircase
    /// exists whose tread happens to match it. That inverts the dependency the
    /// whole stairs discussion is about: the swing time fits the stairs, not the
    /// stairs the swing time.
    ///
    /// # Definition
    ///
    /// Returns the **median** gap between consecutive `Protruding` columns whose
    /// height differs by more than `threshold` — i.e. real riser noses, not two
    /// adjacent columns of the same tread that both happen to protrude. The
    /// median is used because a window can straddle a corner at either end and
    /// yield one short "gap"; the middle value ignores those edges.
    ///
    /// `None` when the window shows fewer than two distinct noses: with no
    /// repeatable spacing there is nothing to fit, and the caller must keep its
    /// configured swing time (flat ground, the ramp, FBM, and the very first step
    /// of a flight all take that path).
    pub fn nose_spacing(&self, threshold: f32) -> Option<f32> {
        let mut noses: Vec<(f32, f32)> = Vec::new(); // (x, y)
        for i in 0..GRID_TRACES {
            let k = self.trace_index(i);
            if self.plant_class(k, threshold) != PlantClass::Protruding {
                continue;
            }
            let Some(y) = self.surface(k) else { continue };
            // Keep one entry per tread: a second column of the same tread is the
            // same nose, not a new one.
            if let Some(&(_, ly)) = noses.last() {
                if (y - ly).abs() <= threshold {
                    continue;
                }
            }
            noses.push((Self::column_x(k), y));
        }
        if noses.len() < 2 {
            return None;
        }
        let mut gaps: Vec<f32> = noses
            .windows(2)
            .map(|w| (w[1].0 - w[0].0).abs())
            .filter(|g| *g > 0.0)
            .collect();
        if gaps.is_empty() {
            return None;
        }
        gaps.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        Some(gaps[gaps.len() / 2])
    }

    /// Whether **any** measured column in the window shows a step — i.e. the
    /// profile is discontinuous somewhere we can see.
    ///
    /// This is the gate for the corner rule. On stairs the rule should be
    /// absolute (never stand under a riser, stand on the nose); on flat, ramp and
    /// FBM terrain it should be *completely* inert, not merely out-voted. Asking
    /// "is there a step at all?" is exactly that test, and it costs one pass over
    /// the window instead of relying on a penalty that happens to cancel.
    ///
    /// Returns `false` when the window is not fully measured: a partial window is
    /// not evidence that a step exists, and the ordinary plant law is always safe
    /// on unknown ground. Use [`plant_class`](Self::plant_class) for the per-column
    /// verdict.
    ///
    /// # Why this keeps the rule inert on continuous terrain
    ///
    /// `Neutral` everywhere ⇒ this is `false`, so no candidate is ever penalised
    /// and the chosen column is bit-identical to the pre-corner law. The columns
    /// that read `Protruding` are exactly the riser noses, which is where the
    /// shin has open air around the foot; the columns that read `Blocked` are the
    /// tread cells whose window reaches the next riser, which is the geometry that
    /// rakes the shin through the steps.
    pub fn has_steps(&self, threshold: f32) -> bool {
        // The window is anchored at `trace_index(0)`, NOT at column 0 — walking
        // `0..GRID_TRACES` would query columns far behind the window, all of which
        // read `None`/`Neutral` and quietly report "no steps anywhere".
        (0..GRID_TRACES)
            .map(|i| self.plant_class(self.trace_index(i), threshold))
            .any(|c| c != PlantClass::Neutral)
    }

    /// The highest (smallest y) surface among solid traces in `[lo_x, hi_x]` —
    /// the clearance reference for a swing arc.
    pub fn max_ground_between(&self, lo_x: f32, hi_x: f32) -> Option<f32> {
        let (lo_x, hi_x) = if lo_x <= hi_x {
            (lo_x, hi_x)
        } else {
            (hi_x, lo_x)
        };
        let mut best: Option<f32> = None;
        for i in 0..GRID_TRACES {
            let Some(y) = self.traces[i].surface() else {
                continue;
            };
            let x = Self::column_x(self.trace_index(i));
            if x >= lo_x && x <= hi_x && best.map_or(true, |b| y < b) {
                best = Some(y);
            }
        }
        best
    }

    /// True when every trace in the window has a sample (of any kind).
    pub fn is_complete(&self) -> bool {
        self.traces.iter().all(|t| t.state != CellState::Unknown)
    }

    // ---- writes -----------------------------------------------------------

    /// Stamp one trace result. `x` is the column the ray was cast at; it snaps
    /// to the nearest column, and a sample whose column is outside the window
    /// (the hip moved between emit and read) is dropped.
    ///
    /// Returns whether the sample was stored.
    pub fn sample(&mut self, x: f32, y: Option<f32>) -> bool {
        let k = (x / GRID_SPACING).round() as i32;
        let Some(i) = self.slot_of(k) else {
            return false;
        };
        self.traces[i] = match y {
            Some(y) if y.is_finite() => TerrainCell::solid(y),
            _ => TerrainCell::miss(),
        };
        true
    }

    /// Slide the window onto `hip_x` and age every sample by one tick. Call
    /// **once per fixed tick**, before [`Self::next_probe`].
    ///
    /// The slide is a world-preserving memmove: a column that stays inside the
    /// window keeps its sample (and its world x, because the index is unchanged).
    /// A jump larger than the whole window (a teleport) clears everything.
    ///
    /// Aging never erases a measured value: an aged trace is merely flagged for
    /// refresh (`age >= GRID_HOLD_TICKS`), so one tick's probe latency never
    /// leaves the grid empty. Only a slide that pushes a column out of the
    /// window (or a teleport) forgets it.
    pub fn maintain(&mut self, hip_x: f32) {
        // A non-finite hip (a solver blow-up) must not poison the window: the
        // anchor cast of NaN is UB-adjacent and the subtraction below can
        // overflow i32. Hold the last good window instead.
        if !hip_x.is_finite() {
            return;
        }
        let new_anchor = Self::anchor_of(hip_x);
        let d = new_anchor
            .saturating_sub(self.anchor)
            .clamp(-(GRID_TRACES as i32), GRID_TRACES as i32);
        if d != 0 {
            let n = d.unsigned_abs() as usize;
            if n >= GRID_TRACES {
                self.traces = [TerrainCell::default(); GRID_TRACES];
            } else if d > 0 {
                // Hip moved forward: the window gains columns at the front.
                self.traces.copy_within(n..GRID_TRACES, 0);
                for t in &mut self.traces[GRID_TRACES - n..] {
                    *t = TerrainCell::default();
                }
            } else {
                // Hip moved backward: the window gains columns at the back.
                self.traces.copy_within(0..GRID_TRACES - n, n);
                for t in &mut self.traces[..n] {
                    *t = TerrainCell::default();
                }
            }
            self.anchor = new_anchor;
        }

        for t in &mut self.traces {
            if t.state == CellState::Unknown {
                continue;
            }
            t.age = t.age.saturating_add(1);
        }
    }

    /// Every column that needs a trace this tick, most urgent first, or an empty
    /// iterator when **nothing is missing**.
    ///
    /// A trace is cast only for a column whose sample is absent or stale
    /// ([`TerrainCell::wants_probe`]). Within each kind the order is the nearest
    /// column first, with a column ahead of the hip beating one behind it at
    /// equal distance (the ahead half is what the next plant is chosen from).
    ///
    /// Returning **every** never-sampled column — not just the nearest — is what
    /// keeps the window correct when the hip crosses several cells in one tick.
    /// Fast travel, a boost push, or a teleport make [`Self::maintain`] slide the
    /// window by `n` cells and blank `n` columns; a one-ray-per-tick sampler that
    /// only ever offered the nearest would be outrun whenever the hip moves
    /// faster than one column per tick, leaving the ahead columns (the ones the
    /// gait plans on) permanently [`CellState::Unknown`]. The adapter therefore
    /// casts one ray per item here, refilling the whole exposed front in a single
    /// tick.
    ///
    /// Stale (already-sampled) columns keep serving their last value, so their
    /// refresh is capped to [`MAX_STALE_PROBES`] per call and spread over ticks
    /// instead of bursting the whole window at once.
    pub fn probes(&self, hip_x: f32) -> impl Iterator<Item = f32> + '_ {
        // (behind-rank, dist, x) for each kind; never-sampled columns are urgent
        // (all offered), stale ones are capped so a mass expiry is spread over
        // ticks rather than issued as one burst.
        let mut unknown: Vec<(u8, f32, f32)> = Vec::new();
        let mut stale: Vec<(u8, f32, f32)> = Vec::new();
        for i in 0..GRID_TRACES {
            let t = self.traces[i];
            if !t.wants_probe() {
                continue;
            }
            let x = Self::column_x(self.trace_index(i));
            let behind = if x + 1e-3 < hip_x { 1u8 } else { 0u8 };
            let dist = (x - hip_x).abs();
            if t.state == CellState::Unknown {
                unknown.push((behind, dist, x));
            } else {
                stale.push((behind, dist, x));
            }
        }
        let order = |a: &(u8, f32, f32), b: &(u8, f32, f32)| {
            a.0.cmp(&b.0)
                .then(a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
        };
        unknown.sort_by(order);
        stale.sort_by(order);
        unknown
            .into_iter()
            .chain(stale.into_iter().take(MAX_STALE_PROBES))
            .map(|(_, _, x)| x)
    }

    /// The single most urgent column to trace this tick, or `None` when nothing
    /// is missing. Convenience over [`Self::probes`]; the adapter casts a ray for
    /// **each** missing column, not only this one.
    pub fn next_probe(&self, hip_x: f32) -> Option<f32> {
        self.probes(hip_x).next()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Ground at `x`, for a synthetic flat world at `y`.
    fn fill_flat(g: &mut TerrainGrid, y: f32) {
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(y));
        }
    }

    #[test]
    fn the_window_is_25_cells_bounded_by_26_traces() {
        assert_eq!(GRID_AHEAD, 18);
        assert_eq!(GRID_CELLS, GRID_BEHIND + 1 + GRID_AHEAD);
        assert_eq!(GRID_CELLS, 25);
        assert_eq!(GRID_TRACES, 26);
        assert_eq!(GRID_TRACES, GRID_CELLS + 1);
    }

    #[test]
    fn cells_are_half_open_intervals_and_hold_the_hip() {
        // x = 1.5·GRID_SPACING ⇒ anchor cell 1 ([S, 2S)); the trace window
        // starts `GRID_BEHIND` cells behind it.
        let s = GRID_SPACING;
        let g = TerrainGrid::new(1.5 * s);
        assert_eq!(g.anchor, 1);
        assert_eq!(g.trace_index(0), 1 - GRID_BEHIND as i32);
        assert_eq!(
            TerrainGrid::column_x(g.trace_index(0)),
            (1 - GRID_BEHIND as i32) as f32 * s
        );
        let hip_cell = g.cell(g.anchor).expect("the hip's cell is in the window");
        assert_eq!(hip_cell.x_lo(), s);
        assert_eq!(hip_cell.x_hi(), 2.0 * s);
        assert!((s..2.0 * s).contains(&(1.5 * s)));
        // A boundary belongs to the cell on its right.
        assert_eq!(TerrainGrid::anchor_of(2.0 * s), 2);
        assert_eq!(TerrainGrid::anchor_of(-0.4 * s), -1);
    }

    #[test]
    fn the_window_covers_the_hip_cell_and_both_halves() {
        let g = TerrainGrid::new(0.0);
        let first = g.cells().next().unwrap();
        let last = g.cells().last().unwrap();
        assert_eq!(g.cells().count(), GRID_CELLS);
        assert_eq!(first.k, g.anchor - GRID_BEHIND as i32);
        assert_eq!(last.k, g.anchor + GRID_AHEAD as i32);
    }

    #[test]
    fn a_sample_lands_on_the_column_it_was_cast_at() {
        let s = GRID_SPACING;
        let mut g = TerrainGrid::new(0.0);
        assert!(g.sample(s, Some(312.0)));
        assert_eq!(g.surface(1), Some(312.0));
        assert_eq!(g.surface_near(1.05 * s), Some(312.0));
        assert_eq!(
            g.surface_near(1.55 * s),
            None,
            "a query nearer column 2 does not read column 1"
        );
        // A miss is a fact, not an absence.
        assert!(g.sample(-2.0 * s, None));
        assert_eq!(g.trace(-2).unwrap().state, CellState::Miss);
    }

    #[test]
    fn a_sample_outside_the_window_is_dropped() {
        let mut g = TerrainGrid::new(0.0);
        assert!(!g.sample(500.0, Some(312.0)));
    }

    #[test]
    fn sliding_the_window_preserves_world_data() {
        let s = GRID_SPACING;
        let mut g = TerrainGrid::new(0.0);
        fill_flat(&mut g, 312.0);
        // Mark one column so the slide can be followed.
        assert!(g.sample(2.0 * s, Some(300.0)));
        let k = 2;

        g.maintain(GRID_SPACING); // hip enters cell 1: the window slides one column
        assert_eq!(g.anchor, 1);
        assert_eq!(
            g.surface(k),
            Some(300.0),
            "the column keeps its value and its world index"
        );
        assert_eq!(
            g.surface_near(2.0 * s),
            Some(300.0),
            "world alignment preserved"
        );
        // The newly exposed far-end column is unknown.
        let far = g.trace_index(GRID_TRACES - 1);
        assert_eq!(g.trace(far).unwrap().state, CellState::Unknown);
    }

    #[test]
    fn ageing_flags_a_sample_stale_but_keeps_its_value() {
        let mut g = TerrainGrid::new(0.0);
        fill_flat(&mut g, 312.0);
        for _ in 0..GRID_HOLD_TICKS - 1 {
            g.maintain(0.0);
        }
        assert_eq!(g.trace(0).unwrap().surface(), Some(312.0));
        assert!(
            !g.trace(0).unwrap().wants_probe(),
            "a fresh sample is not re-probed"
        );
        // The hold expires: the column wants a refresh, but the last value stays
        // readable until the re-trace lands (no one-tick hole in the ground).
        g.maintain(0.0);
        assert_eq!(g.trace(0).unwrap().surface(), Some(312.0));
        assert!(g.trace(0).unwrap().wants_probe());
        // A fresh trace replaces it and clears the refresh request.
        assert!(g.sample(TerrainGrid::column_x(0), Some(300.0)));
        assert_eq!(g.trace(0).unwrap().surface(), Some(300.0));
        assert!(!g.trace(0).unwrap().wants_probe());
    }

    #[test]
    fn stale_refreshes_are_offered_in_bounded_batches() {
        let mut g = TerrainGrid::new(0.0);
        fill_flat(&mut g, 312.0);
        for _ in 0..GRID_HOLD_TICKS {
            g.maintain(0.0);
        }
        let first: Vec<f32> = g.probes(0.0).collect();
        assert_eq!(
            first.len(),
            MAX_STALE_PROBES,
            "a mass expiry is spread over ticks"
        );
        for &x in &first {
            assert!(g.sample(x, Some(312.0)));
        }
        let second: Vec<f32> = g.probes(0.0).collect();
        assert_eq!(second.len(), MAX_STALE_PROBES);
        assert!(
            second.iter().all(|x| !first.contains(x)),
            "the next batch refreshes different columns: {second:?} vs {first:?}"
        );
    }

    #[test]
    fn a_teleport_clears_the_window() {
        let mut g = TerrainGrid::new(0.0);
        fill_flat(&mut g, 312.0);
        g.maintain(1000.0);
        assert_eq!(g.anchor, TerrainGrid::anchor_of(1000.0));
        assert!(!g.traces.iter().any(|t| t.state != CellState::Unknown));
    }

    #[test]
    fn probing_fills_the_window_then_refreshes_the_oldest() {
        let mut g = TerrainGrid::new(0.0);
        let mut seen = 0;
        // 14 ticks of one-ray-per-tick fill the whole window.
        for _ in 0..GRID_TRACES {
            let Some(x) = g.next_probe(0.0) else { break };
            assert!(g.sample(x, Some(312.0)));
            seen += 1;
        }
        assert_eq!(seen, GRID_TRACES);
        assert!(g.is_complete());
        // Fresh columns are not re-probed.
        assert_eq!(g.next_probe(0.0), None);
        // Nothing is missing, so nothing is traced until the samples go stale.
        for _ in 0..GRID_HOLD_TICKS {
            g.maintain(0.0);
        }
        assert!(
            g.next_probe(0.0).is_some(),
            "stale samples are offered for refresh (demand-driven)"
        );
    }

    #[test]
    fn probing_prefers_ahead_of_the_hip() {
        let mut g = TerrainGrid::new(0.0);
        // Sample only the column exactly at the hip: the next offer must be a
        // column ahead (the behind side loses the distance tie on purpose).
        assert!(g.sample(0.0, Some(312.0)));
        let x = g.next_probe(0.0).expect("the window is not full yet");
        assert_eq!(
            x, GRID_SPACING,
            "the nearest un-sampled column ahead is offered"
        );
        // The plural API agrees with the singular one.
        assert_eq!(g.probes(0.0).next(), Some(GRID_SPACING));
    }

    #[test]
    fn probes_returns_every_missing_column_after_a_multi_cell_jump() {
        // A fast hip crosses several grid cells in one tick. `maintain` slides
        // the window by `n` cells and blanks `n` columns; `probes` must offer
        // **all** of them so the adapter can refill the front in a single tick.
        let s = GRID_SPACING;
        let mut g = TerrainGrid::new(0.0);
        fill_flat(&mut g, 312.0);
        assert_eq!(g.probes(0.0).count(), 0, "nothing missing while fresh");

        // Cross 3 cells in one tick.
        g.maintain(3.0 * s);
        let missing: Vec<f32> = g.probes(3.0 * s).collect();
        assert_eq!(missing.len(), 3, "three newly-exposed columns: {missing:?}");
        // They are the window's leading (farthest-ahead) columns.
        let front = TerrainGrid::column_x(g.trace_index(GRID_TRACES - 1));
        assert!(missing.contains(&front), "the front column must be offered");

        // Filling every offered column completes the window in ONE pass; a
        // one-ray-per-tick sampler would still be three ticks behind.
        for x in missing {
            assert!(g.sample(x, Some(312.0)));
        }
        assert!(g.is_complete());
        assert_eq!(g.probes(3.0 * s).count(), 0, "window refilled in one tick");
    }

    #[test]
    fn a_cell_is_a_tread_only_when_its_two_traces_agree() {
        let s = GRID_SPACING;
        let mut g = TerrainGrid::new(0.0);
        // A 20 px step at x = 2S: lower ground (y = 312) to the left, tread
        // (y = 292) to the right. Cell 1 spans [S, 2S) and is the riser.
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(if x < 2.0 * s { 312.0 } else { 292.0 }));
        }
        let riser = g.cell(1).expect("cell [S, 2S) spans the step");
        assert!(!riser.is_flat(1.0));
        assert_eq!(riser.ground(1.0), None);
        assert_eq!(riser.slope(), Some(-20.0), "right edge is higher");
        let tread = g.cell(3).expect("cell [3S, 4S) is on the upper tread");
        assert!(tread.is_flat(1.0));
        assert_eq!(tread.ground(1.0), Some(292.0));
    }

    /// `plant_class` marks the tread tops `Protruding`, the columns under a
    /// riser `Blocked`, the tread middles `Neutral` — and is `Neutral`
    /// everywhere on continuous ground.
    #[test]
    fn plant_class_marks_only_real_steps() {
        let s = GRID_SPACING;
        const TH: f32 = 20.0; // the map author's "much higher" threshold
                              // Stairs sampled on the grid: treads of 50 px (5 cells), risers of 40 px,
                              // so the sampled profile is 312 (k≤6) | 272 (7..11) | 232 (12..16) | 192.
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            let step = if x < 7.0 * s {
                0.0
            } else {
                ((x - 7.0 * s) / (5.0 * s)).floor() + 1.0
            };
            g.sample(x, Some(312.0 - 40.0 * step));
        }
        // The top of the first riser sticks out.
        assert_eq!(g.plant_class(7, TH), PlantClass::Protruding);
        assert_eq!(g.plant_class(12, TH), PlantClass::Protruding);
        // Mid-tread is neutral: no step within the window on either side.
        assert_eq!(g.plant_class(9, TH), PlantClass::Neutral);
        // The last columns under the next riser are blocked by it.
        assert_eq!(g.plant_class(10, TH), PlantClass::Blocked);
        assert_eq!(g.plant_class(6, TH), PlantClass::Blocked);
        // Stairs: the window does show steps, so the corner rule is armed.
        assert!(g.has_steps(TH), "a staircase must arm the corner rule");

        // Continuous ground is Neutral EVERYWHERE — the rule must be inert.
        let mut flat = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(flat.trace_index(i));
            flat.sample(x, Some(312.0));
        }
        assert!(
            (0..GRID_TRACES as i32).all(|k| flat.plant_class(k, TH) == PlantClass::Neutral),
            "flat ground must be neutral everywhere"
        );
        assert!(
            !flat.has_steps(TH),
            "flat ground must NOT arm the corner rule"
        );

        // A ramp changes only `slope·window` (≈3.8 px over 20 px here) — far under
        // any stair threshold, so it never trips the rule.
        let mut ramp = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(ramp.trace_index(i));
            ramp.sample(x, Some(312.0 - 0.375 * x));
        }
        assert!(
            (0..GRID_TRACES as i32).all(|k| ramp.plant_class(k, TH) == PlantClass::Neutral),
            "a ramp must be neutral everywhere"
        );
        assert!(!ramp.has_steps(TH), "a ramp must NOT arm the corner rule");
    }

    /// `nose_spacing` reports the tread of a staircase, and nothing on continuous
    /// ground — which is the whole reason the swing clock can trust it.
    #[test]
    fn nose_spacing_reads_the_tread_and_is_absent_on_continuous_ground() {
        let s = GRID_SPACING;
        const TH: f32 = 10.0;
        // Stairs: tread 40 (4 cells), rise 15 — the slope-matched flight.
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            let step = if x <= 0.0 {
                0.0
            } else {
                ((x - 1e-3) / (4.0 * s)).floor() + 1.0
            };
            g.sample(x, Some(312.0 - 15.0 * step));
        }
        assert_eq!(
            g.nose_spacing(TH),
            Some(40.0),
            "the measured tread must be one 40 px step"
        );

        // Flat and ramp have no repeated noses, so there is nothing to fit and
        // the configured swing clock must stand.
        let mut flat = TerrainGrid::new(0.0);
        let mut ramp = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(flat.trace_index(i));
            flat.sample(x, Some(312.0));
            ramp.sample(x, Some(312.0 - 0.375 * x));
        }
        assert_eq!(flat.nose_spacing(TH), None);
        assert_eq!(ramp.nose_spacing(TH), None);

        // A single step is one nose, not a repeatable tread.
        let mut one = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(one.trace_index(i));
            one.sample(x, Some(if x > 100.0 { 297.0 } else { 312.0 }));
        }
        assert_eq!(one.nose_spacing(TH), None);
    }

    #[test]
    fn max_ground_between_returns_the_highest_surface_in_the_span() {
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            // 292 on the far side of the step, 312 elsewhere.
            g.sample(x, Some(if x > 15.0 { 292.0 } else { 312.0 }));
        }
        assert_eq!(g.max_ground_between(-10.0, 20.0), Some(292.0));
        assert_eq!(g.max_ground_between(-10.0, 10.0), Some(312.0));
        // Beyond the far trace of the window (anchor + GRID_AHEAD + 1 = 190).
        assert_eq!(g.max_ground_between(200.0, 220.0), None);
    }
}
