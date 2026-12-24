//! Support selection and the **mutual pose**'s ground reference, shared by every
//! lower-body source.
//!
//! The mutual pose is a *shape on the local ground*, not a fixed offset from
//! the hip: the authored foot layout (left behind, right ahead) is constant,
//! each foot sits on **its own support surface**, and the hip sits
//! [`depth`] above the lower support. On flat ground this reduces exactly to
//! the standing rest offsets; on a ramp, a stair tread or snow it follows the
//! measured terrain instead of asking for `hip + 88` and driving a foot into
//! the floor.
//!
//! # The grid is a hint, contact is truth
//! [`choose_plant`] scores the measured terrain-grid cells by the hip→foot
//! vector it would produce (distance and direction to the desired foot),
//! preferring flat treads and reachable chords. Its answer only *shapes* a
//! swing and aims the descent: the foot becomes stance on actual contact and
//! takes its pin from the measured position. A column with no measured surface
//! yields `None` — nothing here invents a height.

use glam::Vec2;

use crate::terrain_grid::{TerrainGrid, GRID_SPACING};

use super::config::ControlConfig;
use super::standing::{rest_offsets, REST_LEFT_FOOT, REST_RIGHT_FOOT};

/// Penalty on a cell whose two bounding traces disagree (a riser face).
const SLOPE_WEIGHT: f32 = 4.0;
/// Penalty per squared pixel a candidate chord exceeds the leg's safe reach.
/// Strong enough that a modest reach overshoot loses to a farther but legal cell.
const REACH_WEIGHT: f32 = 20.0;
/// Slack on the reachability gate: one grid cell, covering the cell-centre
/// quantization and the few px between the desired foot y and the cell surface.
const REACH_SLACK: f32 = GRID_SPACING;

/// The **mutual pose**'s hip depth: the one height walking, standing and clips
/// share, px (Vello y-down — how far below the hip the support sits).
///
/// `walk_hip_height` is the gait's depth and the standing rest's depth (and the
/// host's `WALK_HIP_HEIGHT` sweep knob), so it wins when set;
/// `mocap_ready_height` is the clips' ready pose height and is the fallback.
/// The two are documented to be the same posture (the QA scenes set
/// `WALK_HIP_HEIGHT=88` against the 88 default) and collapse into one value
/// later. Both `<= 0` falls back to the hardcoded v10 rest depth.
pub(super) fn depth(cfg: &ControlConfig) -> f32 {
    if cfg.walk_hip_height > 0.0 {
        cfg.walk_hip_height
    } else if cfg.mocap_ready_height > 0.0 {
        cfg.mocap_ready_height
    } else {
        0.5 * (REST_LEFT_FOOT.y + REST_RIGHT_FOOT.y)
    }
}

/// The mutual pose's foot offsets from the hip, mirrored by `facing`
/// (`+1` faces `+x`, `-1` faces `-x`): the resting stance on flat ground.
///
/// The x spread is the v10 rest layout (left behind, right ahead — the layout
/// the clips were authored against) and the y is the rest depth: [`depth`] when
/// a depth is configured, else the hardcoded v10 offsets (fully extended)
/// unchanged, so the `walk_hip_height <= 0` safety net stays bit-identical to
/// [`rest_offsets`].
pub(super) fn mutual_offsets(cfg: &ControlConfig, facing: f32) -> [Vec2; 2] {
    let [l, r] = rest_offsets(cfg);
    let fwd = if facing < 0.0 { -1.0 } else { 1.0 };
    if cfg.walk_hip_height > 0.0 || cfg.mocap_ready_height > 0.0 {
        let d = depth(cfg);
        [Vec2::new(l.x * fwd, d), Vec2::new(r.x * fwd, d)]
    } else {
        [Vec2::new(l.x * fwd, l.y), Vec2::new(r.x * fwd, r.y)]
    }
}

/// The hip's world y in the mutual pose when its support is at `support_y`:
/// [`depth`] above the support (Vello y-down — smaller y is higher).
pub(super) fn ready_hip_y(support_y: f32, cfg: &ControlConfig) -> f32 {
    support_y - depth(cfg)
}

/// A support height at `x` for the hip law: the measured grid surface near that
/// column (snapped to the nearest trace, by design — a riser stays a riser), or
/// `fallback` when the column is unknown or a miss. Never invents a height.
pub(super) fn surface_ref(terrain: &TerrainGrid, x: f32, fallback: f32) -> f32 {
    terrain.surface_near(x).unwrap_or(fallback)
}

/// Pick the terrain support point whose hip→foot distance/direction is closest
/// to `desired`, preferring flat cells and reachable chords.
///
/// Candidates are the centres of the measured terrain-grid cells (`x_mid`,
/// `surface`), so a riser face is a sloped cell and a flat tread is a flat one.
/// Returns `None` when the window has no cell with two solid traces (the
/// all-unknown startup state), which lets the caller keep its fallback and
/// land by contact instead of on a phantom height.
pub(super) fn choose_plant(
    terrain: &TerrainGrid,
    hip: Vec2,
    desired: Vec2,
    max_chord: f32,
    flat_eps: f32,
) -> Option<Vec2> {
    if !hip.is_finite() || !desired.is_finite() || !max_chord.is_finite() {
        return None;
    }
    let want = desired - hip;
    let mut best: Option<(f32, Vec2)> = None;
    for cell in terrain.cells() {
        let Some(y) = cell.surface() else {
            continue;
        };
        let p = Vec2::new(cell.x_mid(), y);
        let cand = p - hip;
        // A support the leg cannot reach is not a candidate at all. Without this
        // a sparse/partially-measured grid can return a cell far outside reach
        // as the "closest" one (measured: a 66 px pin jump on landing).
        if cand.length() > max_chord + REACH_SLACK {
            continue;
        }
        // One term covers both distance and direction: the vector difference.
        let mut score = (cand - want).length_squared();
        let slope = cell.slope().unwrap_or(0.0);
        if slope.abs() > flat_eps {
            score += SLOPE_WEIGHT * slope * slope;
        }
        let over = (cand.length() - max_chord).max(0.0);
        score += REACH_WEIGHT * over * over;
        if best.map_or(true, |(b, _)| score < b) {
            best = Some((score, p));
        }
    }
    best.map(|(_, p)| p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::terrain_grid::{GRID_SPACING, GRID_TRACES};

    fn flat_grid_at(hip_x: f32, y: f32) -> TerrainGrid {
        // The window is centred on the hip, as `TerrainGrid::maintain` keeps it
        // in the sim: a window left behind the feet cannot see a plant.
        let mut g = TerrainGrid::new(hip_x);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            g.sample(x, Some(y));
        }
        g
    }

    fn flat_grid(y: f32) -> TerrainGrid {
        flat_grid_at(0.0, y)
    }

    #[test]
    fn the_mutual_layout_matches_the_standing_rest_on_flat_ground() {
        let cfg = ControlConfig::default();
        let off = mutual_offsets(&cfg, 1.0);
        let [rest_l, rest_r] = rest_offsets(&cfg);
        assert_eq!(off[0].x, rest_l.x, "left keeps the rest's fore-aft layout");
        assert_eq!(off[1].x, rest_r.x, "right keeps the rest's fore-aft layout");
        assert_eq!(off[0].y, depth(&cfg));
        assert_eq!(off[1].y, depth(&cfg));
    }

    #[test]
    fn the_mutual_layout_mirrors_with_facing() {
        let cfg = ControlConfig::default();
        let fwd = mutual_offsets(&cfg, 1.0);
        let back = mutual_offsets(&cfg, -1.0);
        assert_eq!(back[0].x, -fwd[0].x);
        assert_eq!(back[1].x, -fwd[1].x);
        assert_eq!(back[0].y, fwd[0].y);
    }

    #[test]
    fn the_depth_prefers_the_walk_depth_then_the_clip_ready_height() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_ready_height = 88.0;
        cfg.walk_hip_height = 92.0;
        assert_eq!(depth(&cfg), 92.0, "the standing rest / gait depth wins");
        cfg.walk_hip_height = 0.0;
        assert_eq!(depth(&cfg), 88.0, "the clip's ready height is the fallback");
        cfg.mocap_ready_height = 0.0;
        assert_eq!(depth(&cfg), 0.5 * (REST_LEFT_FOOT.y + REST_RIGHT_FOOT.y));
    }

    #[test]
    fn the_unset_depth_fallback_keeps_the_v10_rest_offsets() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_ready_height = 0.0;
        cfg.walk_hip_height = 0.0;
        assert_eq!(
            mutual_offsets(&cfg, 1.0),
            [REST_LEFT_FOOT, REST_RIGHT_FOOT],
            "with no configured depth the hardcoded rest is untouched"
        );
    }

    #[test]
    fn the_hip_sits_depth_above_the_support() {
        let cfg = ControlConfig::default();
        assert_eq!(ready_hip_y(312.0, &cfg), 312.0 - depth(&cfg));
    }

    #[test]
    fn surface_ref_falls_back_when_the_column_is_unknown() {
        let g = flat_grid(312.0);
        assert_eq!(surface_ref(&g, 5.0, 300.0), 312.0);
        let empty = TerrainGrid::new(0.0);
        assert_eq!(
            surface_ref(&empty, 5.0, 300.0),
            300.0,
            "an unknown grid must not invent a height"
        );
    }

    #[test]
    fn a_flat_floor_plants_the_mutual_layout_around_the_hip() {
        let cfg = ControlConfig::default();
        let hip = Vec2::new(200.0, 312.0 - depth(&cfg));
        let g = flat_grid_at(hip.x, 312.0);
        let off = mutual_offsets(&cfg, 1.0);
        let max = 111.0 * 0.97;
        let left =
            choose_plant(&g, hip, hip + off[0], max, 2.0).expect("flat terrain is measurable");
        let right =
            choose_plant(&g, hip, hip + off[1], max, 2.0).expect("flat terrain is measurable");
        assert!(
            (left.x - (hip.x + off[0].x)).abs() <= GRID_SPACING,
            "left plant quantized near the layout: {left:?}"
        );
        assert!(
            (right.x - (hip.x + off[1].x)).abs() <= GRID_SPACING,
            "right plant quantized near the layout: {right:?}"
        );
        assert_eq!(left.y, 312.0);
        assert_eq!(right.y, 312.0);
    }

    #[test]
    fn a_riser_cell_loses_to_a_flat_cell() {
        let mut g = TerrainGrid::new(0.0);
        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(g.trace_index(i));
            let y = if x >= 0.0 { -60.0 } else { -30.0 };
            g.sample(x, Some(y));
        }
        // Cell k=-1 (-10..0) has traces (-30, -60) => middle of a riser.
        // Desired (-5, -50) is closest to its centre (-5, -45), but the flat
        // cell at x=5, y=-60 must win the slope penalty.
        let p = choose_plant(
            &g,
            Vec2::new(0.0, -100.0),
            Vec2::new(-5.0, -50.0),
            110.0,
            2.0,
        )
        .expect("step terrain is measurable");
        assert_eq!(p, Vec2::new(5.0, -60.0));
    }

    #[test]
    fn an_out_of_reach_candidate_can_lose_to_a_reachable_one() {
        // Hip and floor on the same line keeps the geometry simple: chord = |x|.
        let g = flat_grid(-40.0);
        let p = choose_plant(&g, Vec2::new(0.0, -40.0), Vec2::new(50.0, -40.0), 15.0, 2.0)
            .expect("flat terrain is measurable");
        assert!(p.x.abs() <= 15.0, "picked an out-of-reach cell: {p:?}");
    }

    #[test]
    fn an_unknown_grid_returns_none() {
        let g = TerrainGrid::new(0.0);
        assert!(choose_plant(&g, Vec2::ZERO, Vec2::new(20.0, 10.0), 110.0, 2.0).is_none());
    }

    #[test]
    fn an_unreachable_support_is_rejected_instead_of_planted() {
        // Only one measured cell, far outside the leg's reach from the hip. A
        // sparse grid (e.g. mid-refresh) must yield None, not a far-away plant.
        let mut g = TerrainGrid::new(0.0);
        let k = (150.0 / GRID_SPACING) as i32;
        assert!(g.sample(k as f32 * GRID_SPACING, Some(-30.0)));
        assert!(g.sample((k + 1) as f32 * GRID_SPACING, Some(-30.0)));
        let p = choose_plant(
            &g,
            Vec2::new(0.0, -100.0),
            Vec2::new(30.0, -30.0),
            110.0,
            2.0,
        );
        assert!(p.is_none(), "a cell beyond reach must not win: {p:?}");
    }
}
