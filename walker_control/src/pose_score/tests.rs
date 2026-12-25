use super::*;
use crate::terrain_grid::{GRID_SPACING, GRID_TRACES};

/// A fully-measured flat floor at `y`, windowed on `hip_x`.
fn flat_grid(hip_x: f32, y: f32) -> TerrainGrid {
    let mut g = TerrainGrid::new(hip_x);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        g.sample(x, Some(y));
    }
    g
}

fn input(pin_x: f32, hip_x: f32, v: f32, t: f32) -> ScoreInput {
    ScoreInput {
        pin_x,
        pin_y: 311.0,
        hip_x,
        // Flat floor `y = 311`, depth 91, reach 110.
        depth: 91.0,
        v_ref_x: v,
        t_remaining: t,
        reach: 110.0,
        travel_sign: 1.0,
        // On flat the hip advance is purely horizontal and exactly one
        // command stride (`v·T`), which is what the old band used.
        hip_advance: Vec2::new(v * t.max(0.01), 0.0),
        // These fixtures exercise the TIME law (flat floor / single step),
        // so no measured tread and no stride override.
        stride_len: None,
    }
}

#[test]
fn picks_the_column_nearest_the_midpoint_hip() {
    // Steady state: pin is half a step ahead of the hip, and the predicted
    // landing hip is one full step ahead of `hip_x`.
    let hip = 100.0;
    let v = 40.0;
    let t = 0.28;
    let pin = hip + 0.5 * v * t; // 105.6
    let g = flat_grid(hip, 311.0);
    let chosen = choose(&g, &input(pin, hip, v, t)).expect("flat floor is feasible");

    // h_ach = hip + v·T = 111.2 ⇒ the ideal plant is 2·h_ach − pin = 116.8.
    let ideal = 2.0 * (hip + v * t) - pin;
    assert!(
        (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
        "chosen {} vs ideal {ideal}",
        chosen.x
    );
    // And it is on the lattice: a traced column, not an interpolated x.
    assert_eq!(chosen.x, TerrainGrid::column_x(chosen.column));
    // Its midpoint hip is within half a cell of the prediction.
    let h = 0.5 * (pin + chosen.x);
    assert!((h - (hip + v * t)).abs() <= 0.5 * GRID_SPACING + 1e-4);
}

#[test]
fn the_cost_is_zero_when_the_midpoint_lands_on_the_prediction() {
    // Pin behind the hip so the midpoint plant (2·hip − pin) is exactly a
    // traced column: hip 110, pin 100 ⇒ plant 120.
    let hip = 110.0;
    let pin = 100.0;
    let g = flat_grid(hip, 311.0);
    let chosen = choose(&g, &input(pin, hip, 0.0, 0.0)).expect("in reach");
    assert_eq!(chosen.x, 120.0);
    assert!(chosen.cost < 1e-6, "cost {}", chosen.cost);
}

#[test]
fn rejects_columns_beyond_the_leg_reach() {
    // Pin far behind the hip: every column ahead of the pin asks for a chord
    // longer than `0.96·reach`, so nothing is a feasible plant. The reach GATE
    // (`FeetReach`) is the only reach test.
    let g = flat_grid(0.0, 311.0);
    let far = input(-200.0, 0.0, 0.0, 0.0);
    assert!(choose(&g, &far).is_none());
}

#[test]
fn never_plans_behind_the_pin() {
    let hip = 100.0;
    let pin = 120.0; // planted ahead of the hip
    let g = flat_grid(hip, 311.0);
    // v = 120 ⇒ command stride 33.6, band [16.8, 50.4]: columns 140/150/160
    // are feasible, all ahead of the pin.
    let chosen = choose(&g, &input(pin, hip, 120.0, 0.1)).expect("some column ahead");
    assert!(
        chosen.x > pin,
        "plant {} must be ahead of the pin {pin}",
        chosen.x
    );
}

#[test]
fn ignores_unknown_columns() {
    // Only three in-window columns ahead of the pin are measured; the chosen
    // one must be one of them. With `GRID_SPACING = 10`, `hip = 100` and
    // `pin = 110`, the window is columns 4..=17 and candidates must be > 11.
    let hip = 100.0;
    let mut g = TerrainGrid::new(hip);
    for k in [13, 14, 15] {
        g.sample(TerrainGrid::column_x(k), Some(311.0));
    }
    let chosen = choose(&g, &input(hip + 10.0, hip, 0.0, 0.0)).expect("measured columns");
    assert!([13, 14, 15].contains(&chosen.column), "{chosen:?}");
}

#[test]
fn holds_when_nothing_is_measured() {
    // The all-unknown grid: no plant exists, and the caller must hold.
    let g = TerrainGrid::new(100.0);
    assert!(choose(&g, &input(110.0, 100.0, 0.0, 0.1)).is_none());
}

#[test]
fn backward_travel_is_the_mirror() {
    let hip = -100.0;
    let v = -40.0;
    let t = 0.28;
    let pin = hip + 0.5 * v * t;
    let g = flat_grid(hip, 311.0);
    let chosen = choose(
        &g,
        &ScoreInput {
            travel_sign: -1.0,
            ..input(pin, hip, v, t)
        },
    )
    .expect("flat floor is feasible");
    let ideal = 2.0 * (hip + v * t) - pin;
    assert!(
        (chosen.x - ideal).abs() <= 0.5 * GRID_SPACING + 1e-4,
        "chosen {} vs ideal {ideal}",
        chosen.x
    );
    assert!(chosen.x < pin);
}

#[test]
fn a_faster_command_aims_further_ahead() {
    // The stride anchor is command-led: a faster COMMAND orders a longer
    // stride (band [0.5, 1.5]·v_cmd·T), monotonically. The measured speed
    // no longer moves the aim — that self-reference was the (98, 0)
    // one-footed limit cycle.
    let hip = 0.0;
    let pin = 10.0;
    let g = flat_grid(hip, 311.0);
    let slow = choose(&g, &input(pin, hip, 60.0, 0.2)).unwrap();
    let fast = choose(&g, &input(pin, hip, 200.0, 0.2)).unwrap();
    assert!(
        fast.x >= slow.x,
        "fast {} must not aim behind slow {}",
        fast.x,
        slow.x
    );
    assert!(fast.x > slow.x, "some forward difference is expected");
}

#[test]
fn the_stride_anchor_rejects_the_one_footed_cycle() {
    // The degenerate (S₁, S₂) = (2·v·T, 0) pair satisfies the midpoint
    // contract but not the stride anchor: a zero-stride plant (the first
    // column ahead of the pin) is below the 0.5·v_cmd·T floor whenever the
    // command is moving, so the scorer must pick a real stride instead.
    let hip = 100.0;
    let pin = 100.0; // hip at the pin — the gap-0 branch's lift-off state
    let g = flat_grid(hip, 311.0);
    let chosen = choose(&g, &input(pin, hip, 120.0, 0.28)).expect("a strided plant");
    let ahead = chosen.x - pin;
    assert!(
        ahead >= 0.5 * 120.0 * 0.28,
        "plant {ahead} px ahead is below the stride floor — the one-footed branch"
    );
}

#[test]
fn the_velocity_cost_is_unchanged_by_the_reach_gate() {
    // The committed velocity law is the only soft term, so on poses the
    // reach gate accepts the summed cost equals the divergence alone.
    // This is the "identical to current code" guarantee.
    let hip = 100.0;
    let v = 40.0;
    let t = 0.28;
    let pin = hip + 0.5 * v * t;
    let g = flat_grid(hip, 311.0);
    let with_gate = choose(&g, &input(pin, hip, v, t)).expect("feasible");
    let divergence_only =
        choose_with(&g, &input(pin, hip, v, t), Scorer::HipVelocityDivergence).expect("feasible");
    assert_eq!(with_gate.x, divergence_only.x);
    assert!((with_gate.cost - divergence_only.cost).abs() < 1e-6);
}

#[test]
fn the_reach_gate_rejects_an_over_stretched_pose() {
    // A short reach limit makes every midpoint pose's chord exceed
    // `0.96·reach`, so the reach rule rejects all candidates and the score
    // returns None — the reach gate is live, not a no-op.
    let hip = 100.0;
    let pin = 100.0 - 5.0;
    let g = flat_grid(hip, 311.0);
    let tight = ScoreInput {
        reach: 60.0, // 0.96·60 = 57.6 < the ~92 px chord at this depth
        ..input(pin, hip, 0.0, 0.0)
    };
    assert!(choose(&g, &tight).is_none());
    // The divergence-only path does not look at reach, so it still plants.
    assert!(choose_with(&g, &tight, Scorer::HipVelocityDivergence).is_some());
}

#[test]
fn a_generous_reach_gate_does_not_change_the_chosen_column() {
    // With a real-size reach the gate passes and the choice matches the
    // divergence law exactly (the flat gate).
    let hip = 100.0;
    let pin = 105.6;
    let g = flat_grid(hip, 311.0);
    let both = choose(&g, &input(pin, hip, 40.0, 0.28)).expect("feasible");
    let div = choose_with(
        &g,
        &input(pin, hip, 40.0, 0.28),
        Scorer::HipVelocityDivergence,
    )
    .expect("feasible");
    assert_eq!(both.x, div.x);
}

/// A staircase with a riser at `riser_x`: `lower` on the left, `upper` on
/// the right, fully measured, windowed on `hip_x`.
fn stepped_grid(hip_x: f32, riser_x: f32, lower: f32, upper: f32) -> TerrainGrid {
    let mut g = TerrainGrid::new(hip_x);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        g.sample(x, Some(if x >= riser_x { upper } else { lower }));
    }
    g
}

#[test]
fn the_stride_law_picks_one_tread_from_the_pin() {
    // Stairs mode: with a measured tread the plant is a LENGTH from the pin
    // (`StrideLength`), not where the midpoint-hip prediction lands.
    let hip = 249.0;
    let pin = 240.0;
    let g = stepped_grid(hip, 280.0, 312.0, 272.0);
    let mut si = input(pin, hip, 0.0, 0.5);
    si.pin_y = 312.0;
    si.hip_advance = Vec2::ZERO;
    si.stride_len = Some(40.0);
    let chosen = choose(&g, &si).expect("the tread is reachable from here");
    assert_eq!(chosen.x, 280.0, "one tread (40 px) ahead of the pin");
    assert_eq!(chosen.y, 272.0);
}
