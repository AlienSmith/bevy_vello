//! **Terrain-grid telemetry** — a *separate* stream from the per-tick walk CSV.
//!
//! The world-aligned terrain grid ([`crate::terrain_grid`]) is filled on demand:
//! a column is traced when it is missing, ages out after
//! [`crate::terrain_grid::GRID_HOLD_TICKS`], and is traced **again** later — the
//! same world position is "discovered" many times over a run. Dumping the whole
//! 14-column window every tick would drown the interesting events in duplicate
//! rows and couple terrain logging to the walk clock.
//!
//! So this is an **event log keyed by world column**, written to its own file
//! (`tmp/walker_qa/terrain.csv` in the QA harness):
//!
//! - one row is appended the first time a world column `k` becomes `Solid` or
//!   `Miss`, and again only if a **later trace of that same `k` reports a
//!   different surface** (a moving platform, or a correction);
//! - a *re-discovery of the same position* (age-out → re-trace to the same
//!   `y`, or a second character measuring the same world column) is **not**
//!   recorded again. That is the whole point of the separate stream.
//!
//! Columns: `t,char,k,x,state,y` — physics time, character entity index, world
//! cell/column index, world x (px), `solid`/`miss`, and surface y (Vello y-down;
//! `nan` on a miss). A row per discovery, not per tick.

use std::collections::HashMap;

use bevy::prelude::*;
use bevy::time::Fixed;

use crate::terrain_grid::{CellState, TerrainGrid, GRID_TRACES};
use crate::walker::Walker;

/// Terrain CSV header, in emit order.
pub const TERRAIN_COLUMNS: [&str; 6] = ["t", "char", "k", "x", "state", "y"];

/// The complete terrain CSV header.
pub fn terrain_header() -> String {
    TERRAIN_COLUMNS.join(",")
}

/// Surface y is bucketed to this many px before the "changed?" comparison, so a
/// re-trace that differs only by float noise is treated as the same discovery.
const Y_QUANTUM: f32 = 0.5;

/// A separate CSV stream of terrain-grid discoveries, deduped by world column.
///
/// `header`/`rows` mirror [`crate::plugin::WalkerTelemetryBuffer`]; `seen` is
/// the dedupe memory that distinguishes a *new* discovery from the *rediscovery*
/// of a position already logged.
#[derive(Resource, Debug)]
pub struct TerrainTelemetryBuffer {
    /// Comma-separated [`TERRAIN_COLUMNS`], built once.
    pub header: String,
    /// One CSV row per newly discovered (or changed) world column.
    pub rows: Vec<String>,
    /// Last recorded `(state_code, quantized y)` per world column `k`. Present ⇒
    /// that position has been logged; a matching re-trace is suppressed.
    seen: HashMap<i32, (u8, i32)>,
}

impl TerrainTelemetryBuffer {
    pub fn new() -> Self {
        Self {
            header: terrain_header(),
            rows: Vec::new(),
            seen: HashMap::new(),
        }
    }

    /// Drop the rows **and** the dedupe memory (a new harness cell is fresh
    /// ground, so every column may be discovered once more).
    pub fn clear_rows(&mut self) {
        self.rows.clear();
        self.seen.clear();
    }

    /// Record one column's measurement, deduped by world index. Returns `true`
    /// when a row was appended (a genuinely new or changed discovery), `false`
    /// for an `Unknown` column or a re-discovery of the same surface.
    ///
    /// Dedupe unit: `(state, quantized y)` per world column `k`. A re-trace to
    /// the same surface is suppressed; a real change (different state, or a
    /// surface that moved by more than [`Y_QUANTUM`]) is recorded.
    pub fn record(
        &mut self,
        t: f32,
        char_id: u32,
        k: i32,
        x: f32,
        state: CellState,
        y: f32,
    ) -> bool {
        if state == CellState::Unknown {
            return false;
        }
        let code = match state {
            CellState::Solid => 1,
            CellState::Miss => 2,
            CellState::Unknown => return false,
        };
        let yq = if state.is_solid() {
            (y / Y_QUANTUM).round() as i32
        } else {
            0
        };
        if self.seen.get(&k) == Some(&(code, yq)) {
            return false; // rediscovery of a position already recorded
        }
        self.seen.insert(k, (code, yq));
        let state_name = if state.is_solid() { "solid" } else { "miss" };
        let y_txt = if state.is_solid() {
            format!("{y:.2}")
        } else {
            "nan".to_string()
        };
        self.rows
            .push(format!("{t:.4},{char_id},{k},{x:.2},{state_name},{y_txt}"));
        true
    }
}

impl Default for TerrainTelemetryBuffer {
    fn default() -> Self {
        Self::new()
    }
}

/// Append terrain discoveries for every walker this tick. Only columns new to
/// (or changed since) the last record produce a row, so the file is a
/// discovery log — never a per-tick window dump and never a re-discovery of a
/// position already seen.
///
/// Runs in the `Assemble` set, after the observe stage has folded probes into
/// the grid, so the window it reads is this tick's.
pub fn terrain_telemetry_system(
    time: Res<Time<Fixed>>,
    mut buf: ResMut<TerrainTelemetryBuffer>,
    walkers: Query<(Entity, &Walker)>,
) {
    let t = time.elapsed_secs();
    // Sorted entity order ⇒ deterministic row order for a multi-character scene.
    let mut ordered: Vec<(Entity, &Walker)> = walkers.iter().collect();
    ordered.sort_by_key(|(entity, _)| *entity);
    for (entity, walker) in ordered {
        let char_id = entity.index();
        let grid: &TerrainGrid = &walker.observer.terrain;
        for i in 0..GRID_TRACES {
            let cell = grid.traces[i];
            if cell.state == CellState::Unknown {
                continue;
            }
            let k = grid.trace_index(i);
            let x = TerrainGrid::column_x(k);
            buf.record(t, char_id, k, x, cell.state, cell.y);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_matches_the_columns() {
        assert_eq!(terrain_header(), "t,char,k,x,state,y");
        let buf = TerrainTelemetryBuffer::new();
        assert_eq!(buf.header, terrain_header());
        assert!(buf.rows.is_empty());
    }

    #[test]
    fn a_first_discovery_is_recorded() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(buf.record(1.0, 3, 10, 50.0, CellState::Solid, 312.0));
        assert_eq!(buf.rows.len(), 1);
        assert_eq!(buf.rows[0], "1.0000,3,10,50.00,solid,312.00");
    }

    #[test]
    fn a_miss_records_nan_and_a_distinct_state() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(buf.record(2.0, 0, 4, 20.0, CellState::Miss, 0.0));
        assert_eq!(buf.rows[0], "2.0000,0,4,20.00,miss,nan");
        // A solid at the same column is a *change* of state, not a rediscovery.
        assert!(buf.record(3.0, 0, 4, 20.0, CellState::Solid, 300.0));
        assert_eq!(buf.rows.len(), 2);
    }

    #[test]
    fn rediscovery_of_the_same_position_is_suppressed() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(buf.record(0.0, 0, 7, 35.0, CellState::Solid, 312.0));
        // Age-out + re-trace to the same surface (even with float noise < 0.5 px)
        // must NOT add a row — this is the "avoid record the rediscovery" rule.
        assert!(!buf.record(1.0, 0, 7, 35.0, CellState::Solid, 312.2));
        assert!(!buf.record(2.0, 0, 7, 35.0, CellState::Solid, 311.8));
        // Another character measuring the same world column is also suppressed.
        assert!(!buf.record(3.0, 9, 7, 35.0, CellState::Solid, 312.0));
        assert_eq!(buf.rows.len(), 1);
    }

    #[test]
    fn a_changed_surface_is_recorded_again() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(buf.record(0.0, 0, 7, 35.0, CellState::Solid, 312.0));
        // A real change (a moving platform, > 0.5 px) is a new discovery.
        assert!(buf.record(1.0, 0, 7, 35.0, CellState::Solid, 292.0));
        assert_eq!(buf.rows.len(), 2);
        // ...and re-measuring that new surface is suppressed again.
        assert!(!buf.record(2.0, 0, 7, 35.0, CellState::Solid, 292.1));
        assert_eq!(buf.rows.len(), 2);
    }

    #[test]
    fn unknown_columns_are_never_recorded() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(!buf.record(0.0, 0, 1, 5.0, CellState::Unknown, 0.0));
        assert!(buf.rows.is_empty());
    }

    #[test]
    fn clear_rows_forgets_the_rediscovery_memory() {
        let mut buf = TerrainTelemetryBuffer::new();
        assert!(buf.record(0.0, 0, 7, 35.0, CellState::Solid, 312.0));
        buf.clear_rows();
        assert!(buf.rows.is_empty());
        // After a reset the same column counts as a fresh discovery.
        assert!(buf.record(0.0, 0, 7, 35.0, CellState::Solid, 312.0));
    }
}
