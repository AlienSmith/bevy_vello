use super::arc::vertical_ease_u;
use super::*;
use crate::control::test_support::*;

const DT: f32 = 1.0 / 90.0;

// ---- plain swing placement: hip-relative, velocity-independent ----

fn foot_pos(out: &ControlOut, leg: usize) -> Vec2 {
    if leg == 0 {
        out.pose.left_foot.pos
    } else {
        out.pose.right_foot.pos
    }
}

fn foot_is_stance(out: &ControlOut, leg: usize) -> bool {
    if leg == 0 {
        out.pose.left_foot.stance
    } else {
        out.pose.right_foot.stance
    }
}

/// Seed the plain gait and step until the controller's swing leg is in the
/// air, returning that first swing tick's output.
fn run_to_first_swing(c: &mut WalkingCtrl, fic: &Fiction, cfg: &ControlConfig) -> ControlOut {
    let mut out = c.step(&Command::walk(120.0), fic, cfg, DT, 1.0);
    for _ in 0..400 {
        if !foot_is_stance(&out, c.swing_leg) {
            return out;
        }
        out = c.step(&Command::walk(120.0), fic, cfg, DT, 1.0);
    }
    panic!("the gait never entered a swing");
}

/// A walking body whose hip is at `hip_x` and whose feet stay at the
/// seeded world plants `±a` (the stance is world-pinned). `v` is the
/// measured hip velocity handed to the controller.
fn moving_fic(hip_x: f32, a: f32, v: f32) -> Fiction {
    fiction(
        Vec2::new(hip_x, 220.0),
        [Vec2::new(-a, 311.0), Vec2::new(a, 311.0)],
        [true, true],
        0.0,
        Vec2::new(v, 0.0),
    )
}

#[test]
fn the_swing_plants_on_a_traced_column_ahead_of_the_stance_foot() {
    // The plant is now scored: it is one of the 14 traced columns, ahead of
    // the pin in the travel direction and inside the leg's half-stride.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut c = WalkingCtrl::new(&low);

    // Seed, then walk the hip forward at 120 px/s while the stance stays.
    let mut hip_x = 0.0;
    let mut out = c.step(
        &Command::walk(120.0),
        &moving_fic(hip_x, a, 120.0),
        &cfg,
        DT,
        1.0,
    );
    for _ in 0..400 {
        hip_x += 120.0 * DT;
        out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        if !foot_is_stance(&out, c.swing_leg) {
            break;
        }
    }
    let leg = c.swing_leg;
    // u = 0: the arc starts exactly at the measured foot.
    assert!(
        (foot_pos(&out, leg).x - (-a)).abs() < 1e-3,
        "the swing must start at the measured foot: {} vs {}",
        foot_pos(&out, leg).x,
        -a
    );

    let pin = c.pin_x[1 - leg];
    let mut last = out;
    for _ in 0..400 {
        hip_x += 120.0 * DT;
        let next = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        if foot_is_stance(&next, leg) {
            break;
        }
        last = next;
    }
    let plant = foot_pos(&last, leg).x;
    const G: f32 = crate::terrain_grid::GRID_SPACING;
    assert!(
        (plant / G - (plant / G).round()).abs() < 0.05,
        "the plant must be a traced column, got {plant}"
    );
    assert!(plant > pin, "plant {plant} must be ahead of the pin {pin}");
    let depth = cfg.walk_hip_height;
    let reach = low.thigh_len + low.calf_len;
    let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * reach;
    let reach_dx = (reach_safe * reach_safe - depth * depth).max(0.0).sqrt();
    assert!(
        0.5 * (plant - pin) <= reach_dx + 1.5,
        "half-stride {} exceeds the reach envelope {reach_dx}",
        0.5 * (plant - pin)
    );
}

#[test]
fn a_command_reversal_reseeds_the_pins_and_steps_backward() {
    // The QA reversal: walk forward, then flip the command backward. The
    // old world pins sit on the wrong side of the body, so without the
    // re-seed the reach gate and gap guard reject every candidate and the
    // gait freezes in double support re-submitting the stale world targets.
    // The flip must erase the pins (re-latch on the measured feet) and
    // start a step in the new (negative) direction.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let mut c = WalkingCtrl::new(&low);

    // Measured stance from the reversal frame: left (on the stair) ahead,
    // right behind, hip between them.
    let measured = [Vec2::new(502.0, 311.0), Vec2::new(443.0, 311.0)];
    let hip = Vec2::new(463.0, 220.0);
    let back = Command::Walk {
        dir: -1.0,
        speed: 120.0,
    };

    // Seed as a forward walker.
    let f_fwd = fiction(hip, measured, [true, true], 0.0, Vec2::new(120.0, 0.0));
    let _ = c.step(&Command::walk(120.0), &f_fwd, &cfg, DT, 1.0);
    assert_eq!(c.step_dir, 1.0, "seeded forward");

    // The reversal: the step direction flips, the old pins are erased and
    // re-latched from the measured feet, and the swing leg is re-picked
    // for the new travel direction.
    let f_back = fiction(hip, measured, [true, true], 0.0, Vec2::new(-120.0, 0.0));
    let mut out = c.step(&back, &f_back, &cfg, DT, 1.0);
    assert_eq!(
        c.step_dir, -1.0,
        "the step direction flipped with the command"
    );
    assert_eq!(
        c.pin_x[0], measured[0].x,
        "left pin re-latched on the measured foot"
    );
    assert_eq!(
        c.pin_x[1], measured[1].x,
        "right pin re-latched on the measured foot"
    );

    // Keep walking backward: the gait must leave double support (a swing
    // starts) with its aim BEHIND the stance pin in the new direction.
    let mut hip_x = hip.x;
    let mut swung = !foot_is_stance(&out, c.swing_leg);
    for _ in 0..300 {
        if swung {
            break;
        }
        hip_x -= 120.0 * DT;
        let fi = fiction(
            Vec2::new(hip_x, hip.y),
            measured,
            [true, true],
            0.0,
            Vec2::new(-120.0, 0.0),
        );
        out = c.step(&back, &fi, &cfg, DT, 1.0);
        if !foot_is_stance(&out, c.swing_leg) {
            swung = true;
        }
    }
    assert!(
        swung,
        "the gait must leave double support and step after the flip"
    );
    let stance_pin = c.pin_x[1 - c.swing_leg];
    assert!(
        (c.swing_aim_x - stance_pin) < 0.0,
        "the backward aim must be behind the stance pin: aim {} pin {}",
        c.swing_aim_x,
        stance_pin
    );
}

#[test]
fn a_depth_100_backward_step_off_the_stairs_finds_a_plant() {
    // The `WALK_HIP_HEIGHT=100` freeze (tmp.csv, i=390): the hip has walked
    // back past the first step (hip 343.4, stance pin 390, right leg to swing,
    // travel -x). The grid window is 280..530 — it still sees the stairs'
    // first nose (500) but not the second, so `nose_spacing` is None and the
    // corner rule invalidates every flat column in the first pass.
    // `FeetReach` at depth 100 only allows `√((0.96·110)² − 100²) = 33.9` px of
    // half-stride, so the reachable columns must come from the fallback pass.
    // The envelope that centres the gap guard must be that SAME one: with the
    // old looser `0.9·√(reach²−depth²)` clamp the window landed outside the
    // reachable band and the gait held in double support for 43 ticks.
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 100.0;
    let reach = low.thigh_len + low.calf_len;
    let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * reach;
    let reach_dx = (reach_safe * reach_safe - 100.0 * 100.0).max(0.0).sqrt();

    let hip = Vec2::new(343.4, 208.0);
    let pins = [Vec2::new(390.0, 308.0), Vec2::new(430.0, 308.0)];
    let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, -1.0);

    // Staircase from `slope_stairs`: flat floor to 490, one tread at 500
    // (y 293.95), the next at 540 (y 278.95).
    let mut terrain = crate::terrain_grid::TerrainGrid::new(hip.x);
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let x = crate::terrain_grid::TerrainGrid::column_x(terrain.trace_index(i));
        let y = if x >= 540.0 {
            278.95
        } else if x >= 500.0 {
            293.95
        } else {
            308.0
        };
        terrain.sample(x, Some(y));
    }
    let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(-120.0, 0.0));
    f.terrain = terrain;

    let back = Command::Walk {
        dir: -1.0,
        speed: 120.0,
    };
    let out = c.step(&back, &f, &cfg, DT, 1.0);
    assert!(
        !foot_is_stance(&out, 1),
        "the right leg must lift instead of holding in double support"
    );
    assert!(
        c.swing_aim_x < 390.0,
        "the plant must be ahead of the pin in travel (-x): {}",
        c.swing_aim_x
    );
    assert!(
        0.5 * (390.0 - c.swing_aim_x) <= reach_dx + 1.5,
        "the plant must sit inside the reach envelope {reach_dx}: aim {}",
        c.swing_aim_x
    );
}

#[test]
fn the_second_step_back_takes_a_visible_column_not_an_out_of_window_hold() {
    // The QA reversal's second step: the left foot has landed back at 410
    // and the body walked on to ~398 while the right stance pin is still at
    // 448. Travelling backward, the predicted plant (`2·pred − pin`) lands
    // more than GRID_BEHIND cells (60 px) behind the hip — the visible grid
    // window on hip 398 only reaches x = 330 — so the gap guard rejected
    // every visible column and the gait held in double support while the
    // stance pin stretched past the leg's reach (measured 131 px against a
    // 110 px reach). The liftoff must take the nearest visible reachable
    // column instead of holding.
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    let mut c = WalkingCtrl::new(&low);
    c.seeded = true;
    c.step_dir = -1.0;
    c.since = 10.0;
    c.entry_depth = 88.0;
    c.pose_y = 220.0;
    c.pose_y_from = 220.0;
    c.phase = WalkPhase::DoubleSupport;
    c.timer = 0.0;
    c.steps = 5;
    c.swing_leg = 1;
    c.pin_x = [410.0, 448.0];
    c.pin_y = [308.0, 308.0];
    c.swing_from_x = 448.0;
    c.swing_aim_x = 448.0;
    c.swing_aim_y = 308.0;
    c.swing_ts_eff = low.swing_duration_ts.max(0.05);
    c.reach = low.thigh_len + low.calf_len;

    let hip = Vec2::new(398.0, 220.0);
    let mut f = fiction(
        hip,
        [Vec2::new(401.0, 308.0), Vec2::new(448.0, 307.0)],
        [true, true],
        0.0,
        Vec2::new(-120.0, 0.0),
    );
    f.terrain = flat_terrain(hip.x, 308.0);
    let back_edge = crate::terrain_grid::TerrainGrid::column_x(f.terrain.trace_index(0));
    assert_eq!(back_edge, 330.0, "the grid's visible back edge");

    let back = Command::Walk {
        dir: -1.0,
        speed: 120.0,
    };
    let out = c.step(&back, &f, &cfg, DT, 1.0);
    assert!(
        !foot_is_stance(&out, 1),
        "the right leg must lift instead of holding in double support"
    );
    assert!(
        c.swing_aim_x >= back_edge,
        "the plant must be a column the grid can see: aim {} back edge {back_edge}",
        c.swing_aim_x
    );
}

/// A terrain grid with a step at `step_x`: `lower_y` on the `lower_right`
/// side of the step, `upper_y` on the other side.
fn drop_terrain(
    hip_x: f32,
    step_x: f32,
    upper_y: f32,
    lower_y: f32,
    lower_right: bool,
) -> crate::terrain_grid::TerrainGrid {
    use crate::terrain_grid::{TerrainGrid, GRID_TRACES};
    let mut g = TerrainGrid::new(hip_x);
    for i in 0..GRID_TRACES {
        let x = TerrainGrid::column_x(g.trace_index(i));
        let lower = if lower_right {
            x >= step_x
        } else {
            x <= step_x
        };
        g.sample(x, Some(if lower { lower_y } else { upper_y }));
    }
    g
}

/// A `WalkingCtrl` placed in a cruising double-support state (cliff tests).
fn cruise_ctrl(
    low: &LowerBodyConfig,
    cfg: &ControlConfig,
    hip: Vec2,
    pins: [Vec2; 2],
    swing_leg: usize,
    dir: f32,
) -> WalkingCtrl {
    let mut c = WalkingCtrl::new(low);
    c.seeded = true;
    c.step_dir = dir;
    c.since = 10.0;
    c.entry_depth = cfg.walk_hip_height;
    c.pose_y = hip.y;
    c.pose_y_from = hip.y;
    c.phase = WalkPhase::DoubleSupport;
    c.timer = 0.0;
    c.steps = 5;
    c.swing_leg = swing_leg;
    c.pin_x = [pins[0].x, pins[1].x];
    c.pin_y = [pins[0].y, pins[1].y];
    c.swing_from_x = pins[swing_leg].x;
    c.swing_aim_x = pins[swing_leg].x;
    c.swing_aim_y = pins[swing_leg].y;
    c.swing_ts_eff = low.swing_duration_ts.max(0.05);
    c.reach = low.thigh_len + low.calf_len;
    c
}

#[test]
fn a_cliff_ahead_is_not_planted_past_and_hands_off_at_the_margin() {
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    let (upper, lower) = (300.0, 360.0); // drop 60 > airborne_min_drop (48)
    let step_x = 100.0; // lower flat starts at 100 -> lip at column 90
    let depth = cfg.walk_hip_height;
    let pins = [Vec2::new(10.0, upper), Vec2::new(50.0, upper)];
    let hip = Vec2::new(40.0, upper - depth);
    let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, 1.0);
    let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(120.0, 0.0));
    f.terrain = drop_terrain(hip.x, step_x, upper, lower, true);

    let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
    assert!(
        c.take_handoff().is_none(),
        "far from the lip: no handoff yet"
    );
    assert!(
        !foot_is_stance(&out, 1),
        "the gait keeps stepping toward the cliff"
    );
    assert!(
        c.swing_aim_x <= 90.0,
        "the plant must stay on the near side of the lip (90), got {}",
        c.swing_aim_x
    );

    // The hip is now 10 px past the lip (x = 100): hand over to the fall.
    let hip2 = Vec2::new(100.0, upper - depth);
    let mut f2 = fiction(
        hip2,
        [Vec2::new(70.0, upper), Vec2::new(110.0, lower)],
        [true, true],
        0.0,
        Vec2::new(120.0, 0.0),
    );
    f2.terrain = drop_terrain(hip2.x, step_x, upper, lower, true);
    let _ = c.step(&Command::walk(120.0), &f2, &cfg, DT, 1.0);
    assert_eq!(
        c.take_handoff(),
        Some(Handoff {
            mode: LocoMode::Airborne,
            stepping_off: true,
        }),
        "the hip 10 px past the lip hands over to the fall"
    );
}

#[test]
fn a_cliff_behind_is_not_planted_past_and_hands_off_symmetrically() {
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    let (upper, lower) = (300.0, 360.0);
    let step_x = 0.0; // lower flat on the -x side -> lip at column 10
    let depth = cfg.walk_hip_height;
    let pins = [Vec2::new(90.0, upper), Vec2::new(70.0, upper)];
    let hip = Vec2::new(60.0, upper - depth);
    let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, -1.0);
    let back = Command::Walk {
        dir: -1.0,
        speed: 120.0,
    };
    let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(-120.0, 0.0));
    f.terrain = drop_terrain(hip.x, step_x, upper, lower, false);

    let out = c.step(&back, &f, &cfg, DT, 1.0);
    assert!(c.take_handoff().is_none());
    assert!(!foot_is_stance(&out, 1));
    assert!(
        c.swing_aim_x >= 10.0 - 1e-3,
        "the backward plant must stay on the near side of the lip (10), got {}",
        c.swing_aim_x
    );

    // Hip 10 px past the lip going -x (x = 0): hand over.
    let hip2 = Vec2::new(0.0, upper - depth);
    let mut f2 = fiction(
        hip2,
        [Vec2::new(10.0, upper), Vec2::new(-10.0, lower)],
        [true, true],
        0.0,
        Vec2::new(-120.0, 0.0),
    );
    f2.terrain = drop_terrain(hip2.x, step_x, upper, lower, false);
    let _ = c.step(&back, &f2, &cfg, DT, 1.0);
    assert_eq!(
        c.take_handoff(),
        Some(Handoff {
            mode: LocoMode::Airborne,
            stepping_off: true,
        }),
        "the backward hip 10 px past the lip hands over to the fall"
    );
}

#[test]
fn a_walkable_step_down_still_plants_on_the_lower_tread() {
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    let (upper, lower) = (300.0, 330.0); // drop 30 <= 48: walkable
    let step_x = 100.0;
    let depth = cfg.walk_hip_height;
    let pins = [Vec2::new(10.0, upper), Vec2::new(50.0, upper)];
    let hip = Vec2::new(40.0, upper - depth);
    let mut c = cruise_ctrl(&low, &cfg, hip, pins, 1, 1.0);
    let mut f = fiction(hip, pins, [true, true], 0.0, Vec2::new(120.0, 0.0));
    f.terrain = drop_terrain(hip.x, step_x, upper, lower, true);

    let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
    assert!(c.take_handoff().is_none(), "a walkable step is not a cliff");
    assert!(!foot_is_stance(&out, 1));
    assert!(
        c.swing_aim_x >= step_x,
        "the aim may land on the lower tread at the step, got {}",
        c.swing_aim_x
    );
    assert_eq!(
        c.swing_aim_y, lower,
        "the lower tread is the landing surface"
    );
}

#[test]
fn a_landing_handover_swings_the_airborne_foot_instead_of_pinning_it_to_the_floor() {
    // The jump landing handover (jump.csv): the left foot is grounded
    // (y 306) and the right foot is the jump's leap leg still ~56 px above
    // the floor (y 252, ahead of the hip). The old seed pinned BOTH feet to
    // the floor and swung the grounded left, commanding the airborne right
    // foot ~60 px down in one tick (the forward kick, then the pin yanked it
    // back). The airborne foot must become the swing leg and never be
    // commanded to a floor surface.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let hip = Vec2::new(619.0, 196.0);
    let feet = [Vec2::new(604.0, 306.0), Vec2::new(665.0, 252.0)];
    let mut f = fiction(hip, feet, [true, false], 0.0, Vec2::new(120.0, 0.0));
    f.terrain = flat_terrain(hip.x, 308.0);
    let mut c = WalkingCtrl::new(&low);
    let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

    assert_eq!(
        c.swing_leg, 1,
        "the airborne right foot must be the swing leg"
    );
    assert_eq!(
        c.pin_y[1], feet[1].y,
        "the airborne foot's pin keeps its measured y, not the floor"
    );
    assert_eq!(
        c.pin_y[0], 308.0,
        "the grounded left foot pins on the floor"
    );
    assert!(
        (out.pose.right_foot.pos.y - feet[1].y).abs() < 1e-3,
        "the airborne foot is not commanded to the floor: got {}",
        out.pose.right_foot.pos.y
    );
}
#[test]
fn the_swing_starts_from_the_measured_foot_not_the_stale_pin() {
    // The actuator holds the real foot a few px ahead of the stance pin.
    // The swing arc must start at the MEASURED foot, or the first ticks
    // command a step backwards (the observed 7 s swing).
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let seeded = fiction(
        Vec2::new(0.0, 220.0),
        [Vec2::new(-a, 311.0), Vec2::new(a, 311.0)],
        [true, true],
        0.0,
        Vec2::new(120.0, 0.0),
    );
    // From now on the real feet sit 5 px ahead of the seeded pins.
    let drifted = fiction(
        Vec2::new(0.0, 220.0),
        [Vec2::new(-a + 5.0, 311.0), Vec2::new(a + 5.0, 311.0)],
        [true, true],
        0.0,
        Vec2::new(120.0, 0.0),
    );

    let mut c = WalkingCtrl::new(&low);
    let _ = c.step(&Command::walk(120.0), &seeded, &cfg, DT, 1.0);
    let first = run_to_first_swing(&mut c, &drifted, &cfg);
    let leg = c.swing_leg;
    let start = foot_pos(&first, leg).x;
    assert!(
        (start - drifted.feet[leg].pos.x).abs() < 1e-3,
        "the arc must start at the measured foot ({start}), not the pin ({})",
        seeded.feet[leg].pos.x
    );
}

/// `moving_fic` with the terrain grid raised to a higher tread ahead of the
/// hip: all columns at `tread_y` (y-down, so smaller = higher).
fn raised_fic(hip_x: f32, a: f32, v: f32, tread_y: f32) -> Fiction {
    let mut f = moving_fic(hip_x, a, v);
    f.terrain = flat_terrain(hip_x, tread_y);
    f
}

#[test]
fn flat_ground_swing_rides_the_stance_line() {
    // Flat: the scored tread equals the stance pin's surface, so the swing
    // foot lands on the stance line (311 here) minus the lift bell — a
    // ground-anchored constant, NOT `hip.y + depth`, which would dip with
    // every hip sag. The flat case is the general law with equal surfaces.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    let mut out = c.step(
        &Command::walk(120.0),
        &moving_fic(hip_x, a, 120.0),
        &cfg,
        DT,
        1.0,
    );
    // Walk into mid-swing.
    for _ in 0..400 {
        hip_x += 120.0 * DT;
        out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        if !foot_is_stance(&out, c.swing_leg) && c.timer > 0.5 * c.swing_ts_eff {
            break;
        }
    }
    let leg = c.swing_leg;
    let foot = &out.pose.left_foot.pos;
    let foot = if leg == 0 {
        foot
    } else {
        &out.pose.right_foot.pos
    };
    let u = c.timer / c.swing_ts_eff;
    let stance_line = 311.0; // the fixture's traced surface / seeded plant
                             // The lift is terrain-DERIVED: flat has nothing to clear, so the
                             // arc is the swing clearance only (NOT the stair step_height, which
                             // the compliant foot cannot settle inside a 0.28 s swing).
    let bell = (std::f32::consts::PI * u).sin().powi(2);
    let expected_y = stance_line - cfg.swing_clearance * bell;
    assert!(
        (foot.y - expected_y).abs() < 1e-2,
        "flat swing must lift the clearance bell: {} vs {}",
        foot.y,
        expected_y
    );
}

#[test]
fn the_vertical_ease_leads_a_climb_and_not_a_descent() {
    // Climb (tread 30 px above the foot, y-down): the ease must run AHEAD
    // of the clock, so the foot is on the upper tread before its x reaches
    // the face. At u = 0.6 it has already finished.
    let climb = vertical_ease_u(0.6, 300.0, 270.0);
    assert!(climb >= 1.0 - 1e-6, "climb ease at u=0.6: {climb}");
    // Descent: no face to clear, so the ease rides the clock exactly.
    let descent = vertical_ease_u(0.6, 270.0, 300.0);
    assert!((descent - 0.6).abs() < 1e-6, "descent ease: {descent}");
    // Flat: the same as a descent (the lead would change nothing on flat
    // because `start_y == y_p`, but the ease is documented by u).
    assert!((vertical_ease_u(0.6, 300.0, 300.0) - 0.6).abs() < 1e-6);
    // Endpoints are untouched either way.
    assert!((vertical_ease_u(0.0, 300.0, 270.0)).abs() < 1e-6);
    assert!((vertical_ease_u(1.0, 300.0, 270.0) - 1.0).abs() < 1e-6);
}

#[test]
fn the_stance_foot_is_world_pinned_in_both_axes() {
    // The stance target must not move when the hip sags or the terrain
    // under the OTHER foot changes: it is the latched ground, verbatim.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut c = WalkingCtrl::new(&low);
    let mut fic = moving_fic(0.0, a, 120.0);
    let out0 = c.step(&Command::walk(120.0), &fic, &cfg, DT, 1.0);
    let stance_leg = 1 - c.swing_leg;
    let pinned = foot_pos(&out0, stance_leg);
    // Sag the hip 15 px and step many ticks (through swings of the OTHER
    // leg): the stance foot of the pinned leg must stay exactly put while
    // it remains in stance.
    for k in 0..60 {
        fic.hip.y += 15.0;
        fic.hip.x += 120.0 * DT;
        let out = c.step(&Command::walk(120.0), &fic, &cfg, DT, 1.0);
        if foot_is_stance(&out, stance_leg) {
            let p = foot_pos(&out, stance_leg);
            assert!(
                (p - pinned).length() < 1e-3,
                "stance foot moved at tick {k}: {p:?} vs {pinned:?}"
            );
        } else {
            break; // it became the swing leg — the pin was released by schedule
        }
    }
}

#[test]
fn a_higher_tread_pulls_the_swing_foot_to_the_tread_y() {
    // A tread 30 px above the flat floor. The swing foot's y must tend
    // toward the tread (smaller y) instead of `hip.y + depth`.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let flat_y = 311.0;
    let tread_y = 281.0; // 30 px higher
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    let _ = c.step(
        &Command::walk(120.0),
        &raised_fic(hip_x, a, 120.0, flat_y),
        &cfg,
        DT,
        1.0,
    );
    // Wait until a swing starts and its aim is latched from the raised grid.
    let mut out = None;
    for _ in 0..600 {
        hip_x += 120.0 * DT;
        let o = c.step(
            &Command::walk(120.0),
            &raised_fic(hip_x, a, 120.0, tread_y),
            &cfg,
            DT,
            1.0,
        );
        if !foot_is_stance(&o, c.swing_leg) && c.timer > 0.6 * c.swing_ts_eff {
            out = Some(o);
            break;
        }
    }
    let out = out.expect("never reached a terrain swing");
    let leg = c.swing_leg;
    let foot_y = if leg == 0 {
        out.pose.left_foot.pos.y
    } else {
        out.pose.right_foot.pos.y
    };
    // It must be clearly above the flat plant line and heading to the tread.
    let flat_line = out.pose.hip.y + cfg.walk_hip_height;
    assert!(
        foot_y < flat_line - 5.0,
        "the climb swing must lift toward the tread ({tread_y}), got {foot_y} vs flat {flat_line}"
    );
}

/// A walking body whose hip starts LOW (`hip_y`) with both feet planted on a
/// tread at `tread_y` (y-down): the height law must pull the hip DOWN to
/// depth below that tread. Used for the stair/climb ease.
fn clambering_fic(hip_x: f32, a: f32, v: f32, hip_y: f32, tread_y: f32) -> Fiction {
    fiction(
        Vec2::new(hip_x, hip_y),
        [Vec2::new(-a, tread_y), Vec2::new(a, tread_y)],
        [true, true],
        0.0,
        Vec2::new(v, 0.0),
    )
}

#[test]
fn a_climb_lifts_the_pose_hip_instead_of_pushing_it() {
    // The height law is the POSE now: up a tread the emitted hip must move
    // toward `tread − depth`, and the impulse must carry NO vertical part
    // (a `PlanVel` y was a second authority fighting the strut).
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let tread = 281.0; // 30 px above the 311 flat floor
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    // Start the hip at the FLAT depth while both feet already stand on the
    // higher tread — the 30 px error the ease has to close.
    let mut out = c.step(
        &Command::walk(120.0),
        &clambering_fic(hip_x, a, 120.0, tread - 60.0, tread),
        &cfg,
        DT,
        1.0,
    );
    let start_y = out.pose.hip.y;
    let mut max_tick_dy = 0.0_f32;
    let mut last_y = start_y;
    let mut saw_impulse_y = false;
    for _ in 0..900 {
        hip_x += 120.0 * DT;
        out = c.step(
            &Command::walk(120.0),
            &clambering_fic(hip_x, a, 120.0, tread - 60.0, tread),
            &cfg,
            DT,
            1.0,
        );
        let y = out.pose.hip.y;
        max_tick_dy = max_tick_dy.max((y - last_y).abs());
        last_y = y;
        if let Some(super::super::Impulse::PlanVel(v)) = out.impulse {
            if v.y.abs() > 1e-3 {
                saw_impulse_y = true;
            }
        }
    }
    let want = tread - cfg.walk_hip_height;
    // The pose hip drops to the commanded depth below the tread (y-down).
    assert!(
        (last_y - want).abs() < 2.0,
        "the pose hip must follow the tread depth: got {last_y} want {want}"
    );
    // ... and it is eased, not stepped: no single tick moves a stair.
    assert!(
        max_tick_dy <= cfg.climb_v_max * DT + 1e-3,
        "the height ease must respect the per-tick limit: {max_tick_dy} px/tick"
    );
    // The vertical servo rides ALONG with the pose fold: if height were
    // pose-only the stance foot would resolve the shorter chord by lifting
    // off the ground. It is only meaningful while grounded.
    assert!(
        saw_impulse_y,
        "the height servo must reach the body, not just the pose"
    );
}

// Stepping off a ledge is no longer this controller's job: it is
// `AirborneCtrl` (see `airborne.rs` for the pose tests) plus the mode
// machine's `Walking -> Airborne -> Walking` handoff (see
// `machine.rs::losing_the_ground_hands_over_to_the_fall`).

#[test]
fn a_flat_swing_holds_the_commanded_depth() {
    // Flat: the lower plant surface never moves, so the height law asks for
    // a constant `surface − walk_hip_height`. The pose hip must converge to
    // it (the old bug: the pose hip was the MEASURED hip, so the law had no
    // authority and the body vaulted to full reach).
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    let floor = 311.0;
    let mut out = c.step(
        &Command::walk(120.0),
        &moving_fic(hip_x, a, 120.0),
        &cfg,
        DT,
        1.0,
    );
    for _ in 0..900 {
        hip_x += 120.0 * DT;
        out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
    }
    let want = floor - cfg.walk_hip_height;
    assert!(
        (out.pose.hip.y - want).abs() < 2.0,
        "the pose hip must sit at the commanded depth: got {} want {want}",
        out.pose.hip.y
    );
}

#[test]
fn the_first_step_of_a_staircase_is_still_a_horizontal_stride() {
    // The user's point, encoded: the height law takes the LOWER of the two
    // plants. On the step that FIRST reaches a riser both stance pins are
    // still on the old tread, so `low_y` is that tread, `hip_target_y` is
    // level with the pose hip, and the stride budget must stay fully
    // horizontal — the climb starts on the SECOND step, when one pin has
    // moved up. Nothing special-cases it; it falls out of the law.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let tread = 311.0;
    let mut c = WalkingCtrl::new(&low);
    // Both feet on `tread`, hip already at the commanded depth below it.
    let hip_y = tread - cfg.walk_hip_height;
    c.step(
        &Command::walk(120.0),
        &clambering_fic(0.0, 20.0, 120.0, hip_y, tread),
        &cfg,
        DT,
        1.0,
    );
    // The liftoff stride budget is recomputed internally; assert via the
    // observable consequence: `pose_y_from` and the target agree, so the
    // projected `dx` must be the full path length. The cleanest observable
    // is that the pose hip does NOT move vertically over the swing.
    let mut hip_x = 0.0;
    let mut ys = Vec::new();
    for _ in 0..120 {
        hip_x += 120.0 * DT;
        let o = c.step(
            &Command::walk(120.0),
            &clambering_fic(hip_x, 20.0, 120.0, hip_y, tread),
            &cfg,
            DT,
            1.0,
        );
        ys.push(o.pose.hip.y);
    }
    let span =
        ys.iter().cloned().fold(f32::MIN, f32::max) - ys.iter().cloned().fold(f32::MAX, f32::min);
    assert!(
        span < 2.0,
        "a level first step must not change the hip height, span {span}"
    );
}

#[test]
fn the_swing_foot_clears_the_riser_it_crosses() {
    // The kicking bug: the foot target used to be a straight line from tread
    // to tread, so on a climb it rested ON the lower tread right up to the
    // riser face and then wrote a whole riser in one tick. The commanded
    // foot must instead be lifted over the highest surface between where it
    // lifted off and where it is now.
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    // Riser at x = 40: floor `311` to the left, tread `271` to the right.
    let mut g = crate::terrain_grid::TerrainGrid::new(0.0);
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let x = crate::terrain_grid::TerrainGrid::column_x(g.trace_index(i));
        let y = if x >= 40.0 { 271.0 } else { 311.0 };
        g.sample(x, Some(y));
    }
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let make = |hip_x: f32| {
        let mut fic = moving_fic(hip_x, a, 120.0);
        fic.terrain = g.clone();
        fic
    };
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
    // Run one whole swing and record the commanded swing foot each tick.
    let mut worst_penetration = f32::MIN;
    let mut saw_swing = false;
    for _ in 0..200 {
        hip_x += 120.0 * DT;
        let o = c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
        let leg = c.swing_leg;
        if foot_is_stance(&o, leg) || c.timer <= 0.05 {
            continue;
        }
        saw_swing = true;
        let foot = foot_pos(&o, leg);
        // Ground under the commanded foot x.
        let ground = if foot.x >= 40.0 { 271.0 } else { 311.0 };
        // y-down: penetration = commanded y BELOW the surface (larger y).
        worst_penetration = worst_penetration.max(foot.y - ground);
    }
    assert!(saw_swing, "never observed a swing tick");
    // A few px of tolerance: the clamp's margin fades to 0 at touchdown.
    assert!(
        worst_penetration <= 3.0,
        "the swing foot was commanded {worst_penetration} px into the ground"
    );
}

#[test]
fn the_swing_plan_is_locked_at_lift_off_and_sweeps_forward() {
    // Two coupled guarantees the stairs need:
    //
    // 1. The chosen plan does not change inside a swing. Re-scoring every
    //    tick made the column flip cell-to-cell (measured: aim x oscillated
    //    570↔580 and 610↔600 within one swing), so the foot parked at
    //    whichever tread was last chosen and then wrote a whole riser in a
    //    single tick — the kick.
    // 2. The commanded foot x is MONOTONE. The ease used to run on the
    //    hip-relative offset, whose endpoint shrinks as the hip advances, so
    //    the foot stepped backwards mid-swing (measured: 24 backsteps in 12
    //    swings).
    let low = LowerBodyConfig::default();
    let cfg = ControlConfig::default();
    let mut g = crate::terrain_grid::TerrainGrid::new(0.0);
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let x = crate::terrain_grid::TerrainGrid::column_x(g.trace_index(i));
        let y = if x >= 40.0 { 271.0 } else { 311.0 };
        g.sample(x, Some(y));
    }
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let make = |hip_x: f32| {
        let mut fic = moving_fic(hip_x, a, 120.0);
        fic.terrain = g.clone();
        fic
    };
    let mut c = WalkingCtrl::new(&low);
    let mut hip_x = 0.0;
    c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
    let mut aim: Option<f32> = None;
    let mut xs = Vec::new();
    let mut observed = 0;
    for _ in 0..240 {
        hip_x += 120.0 * DT;
        let o = c.step(&Command::walk(120.0), &make(hip_x), &cfg, DT, 1.0);
        let leg = c.swing_leg;
        if foot_is_stance(&o, leg) || c.timer <= 0.05 {
            // A new swing scores its own plan and lifts the other foot:
            // only compare within one swing.
            if xs.len() > 5 {
                let back = xs.windows(2).filter(|w| w[1] - w[0] < -1.0).count();
                assert_eq!(back, 0, "the commanded foot stepped backwards: {xs:?}");
                observed += 1;
            }
            aim = None;
            xs.clear();
            continue;
        }
        match aim {
            Some(x0) => assert!(
                (c.swing_aim_x - x0).abs() < 1e-3,
                "the plan moved mid-swing: {x0} -> {}",
                c.swing_aim_x
            ),
            None => aim = Some(c.swing_aim_x),
        }
        xs.push(foot_pos(&o, leg).x);
    }
    assert!(observed > 0, "never observed a full swing");
}

#[test]
fn the_stride_law_clamps_the_length_and_derives_the_clock() {
    // Rule 1 is a LENGTH: the configured stride on continuous ground, clamped to
    // `2·SWING_STRIDE_SAFE·reach_dx` so the whole step fits the reach envelope.
    // The clock is derived (`T = stride / |v_plan|`), so a fast command shortens
    // the swing instead of outrunning a fixed timer.
    let c = WalkingCtrl::new(&LowerBodyConfig::default());
    let reach_dx = 55.0;
    let stride_max = 2.0 * SWING_STRIDE_SAFE * reach_dx;

    // The stride is the configured length; the clock follows the command speed.
    let slow = c.stride_law(40.0, 30.0, reach_dx, None);
    assert!((slow.stride - 40.0).abs() < 1e-4, "stride {}", slow.stride);
    assert!((slow.v_plan - 30.0).abs() < 1e-4, "v {}", slow.v_plan);
    assert!((slow.t - 40.0 / 30.0).abs() < 1e-4, "t {}", slow.t);

    let fast = c.stride_law(40.0, 240.0, reach_dx, None);
    assert!((fast.stride - 40.0).abs() < 1e-4, "stride {}", fast.stride);
    assert!(
        (fast.t - 40.0 / 240.0).abs() < 1e-4,
        "a fast command must shorten the swing: t {}",
        fast.t
    );
    assert!(
        (fast.v_plan * fast.t - fast.stride).abs() < 1e-2,
        "|v_plan| · T must be the stride: v {} t {} stride {}",
        fast.v_plan,
        fast.t,
        fast.stride
    );

    // A stride longer than the reach bound is clamped to what the leg can span.
    let long = c.stride_law(200.0, 120.0, reach_dx, None);
    assert!(
        (long.stride - stride_max).abs() < 1e-3,
        "stride {}",
        long.stride
    );

    // A command past the cadence floor is capped: the hip may not advance
    // faster than the legs can replant.
    let capped = c.stride_law(40.0, 5000.0, reach_dx, None);
    assert!(
        capped.v_plan < 5000.0,
        "the plan speed must be capped: {}",
        capped.v_plan
    );
    assert!(capped.t >= MIN_SWING_TS - 1e-6, "t {}", capped.t);
    assert!(
        (capped.v_plan * capped.t - capped.stride).abs() < 1e-2,
        "the cap keeps |v_plan| · T == stride: v {} t {} stride {}",
        capped.v_plan,
        capped.t,
        capped.stride
    );

    // A zero command has no stride to spend (the division guard).
    let stop = c.stride_law(40.0, 0.0, reach_dx, None);
    assert_eq!(stop.stride, 0.0);
    assert_eq!(stop.v_plan, 0.0);
    assert!((stop.t - MIN_SWING_TS).abs() < 1e-6, "t {}", stop.t);
}

#[test]
fn a_measured_tread_is_the_stride_and_the_clock_follows() {
    let c = WalkingCtrl::new(&LowerBodyConfig::default());
    let reach_dx = 55.0;
    let stride_max = 2.0 * SWING_STRIDE_SAFE * reach_dx;

    // A 40 px tread at 120 px/s ⇒ T = 40/120 = 0.333 s per swing: the body
    // advances exactly one tread, which puts the next foot on the nose.
    let law = c.stride_law(34.0, 120.0, reach_dx, Some(40.0));
    assert!((law.stride - 40.0).abs() < 1e-4, "stride {}", law.stride);
    assert!((law.t - 40.0 / 120.0).abs() < 1e-5, "T {}", law.t);

    // Direction does not matter — the stride carries the sign of the command.
    let back = c.stride_law(34.0, -120.0, reach_dx, Some(40.0));
    assert!((back.stride + 40.0).abs() < 1e-4, "stride {}", back.stride);
    assert!((back.t - law.t).abs() < 1e-5, "T {}", back.t);

    // A tread longer than the reach bound is clamped to what the leg can span.
    let long = c.stride_law(34.0, 120.0, reach_dx, Some(200.0));
    assert!(
        (long.stride - stride_max).abs() < 1e-3,
        "stride {}",
        long.stride
    );

    // Nothing measured / a zero tread ⇒ the continuous-floor law stands.
    let none = c.stride_law(34.0, 120.0, reach_dx, None);
    assert!((none.stride - 34.0).abs() < 1e-4, "stride {}", none.stride);
    let zero = c.stride_law(34.0, 120.0, reach_dx, Some(0.0));
    assert!(
        (zero.stride - none.stride).abs() < 1e-4,
        "stride {}",
        zero.stride
    );

    // Standing still on a staircase: no stride to spend.
    let still = c.stride_law(34.0, 0.0, reach_dx, Some(40.0));
    assert_eq!(still.v_plan, 0.0);
    assert_eq!(still.stride, 0.0);
    assert!((still.t - MIN_SWING_TS).abs() < 1e-6, "T {}", still.t);
}

#[test]
fn the_reach_corridor_keeps_the_hip_inside_both_discs() {
    // Rule 2's reach law: the hip sits `depth` above the lower plant, but never
    // so high that a stance pin leaves the leg's reach. At depth 100 the chord
    // leaves only sqrt(105.6² − 100²) = 33.9 px of horizontal room.
    let low = LowerBodyConfig::default();
    let reach = low.thigh_len + low.calf_len;
    let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * reach;
    let reach_dx = (reach_safe * reach_safe - 100.0 * 100.0).max(0.0).sqrt();
    assert!((reach_dx - 33.9).abs() < 0.2, "reach_dx {reach_dx}");

    let pin = Vec2::new(400.0, 308.0);
    let anchors = [pin];

    // A hip legally inside the stride (half a 40 px step off the pin, at depth
    // 100) is left alone.
    let ok = Vec2::new(420.0, 208.0);
    let kept = law::clamp_hip_corridor(ok, &anchors, reach_safe);
    assert!(
        (kept - ok).length() < 1e-3,
        "a legal hip must not move: {kept}"
    );

    // A hip that outran the step (60 px behind the pin at depth 100) is lowered
    // until the chord fits: 308 − sqrt(105.6² − 60²) ≈ 221.1.
    let over = Vec2::new(340.0, 208.0);
    let fixed = law::clamp_hip_corridor(over, &anchors, reach_safe);
    let want_y = pin.y - (reach_safe * reach_safe - 60.0 * 60.0).sqrt();
    assert!(
        (fixed.y - want_y).abs() < 0.5,
        "y {} want {want_y}",
        fixed.y
    );
    assert!(
        (fixed - pin).length() <= reach_safe + 1e-2,
        "chord {} exceeds the reach {reach_safe}",
        (fixed - pin).length()
    );

    // A hip too far FORWARD of the pin is pulled back onto the disc at its own
    // height (y = pin.y here, so the whole reach is horizontal).
    let ahead = Vec2::new(520.0, 308.0);
    let pulled = law::clamp_hip_corridor(ahead, &anchors, reach_safe);
    assert!(
        (pulled.x - (pin.x + reach_safe)).abs() < 0.5,
        "x {} want {}",
        pulled.x,
        pin.x + reach_safe
    );
    assert!(
        (pulled - pin).length() <= reach_safe + 1e-2,
        "chord {} exceeds the reach {reach_safe}",
        (pulled - pin).length()
    );
}

#[test]
fn a_depth_100_step_keeps_every_stance_chord_inside_the_reach() {
    // The whole-step invariant: a step runs between two both-feet-down poses,
    // and the stance pins are world anchors, so EVERY emitted pose must keep
    // them inside the leg's reach. At depth 100 the chord leaves only
    // sqrt((0.96·110)^2 − 100^2) = 33.9 px of horizontal room.
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 100.0;
    let reach = low.thigh_len + low.calf_len;
    let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * reach;
    let mut c = WalkingCtrl::new(&low);
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut hip_x = 0.0;
    let mut worst = 0.0_f32;
    let mut steps = 0;
    for _ in 0..900 {
        let out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        for leg in 0..2 {
            if foot_is_stance(&out, leg) {
                worst = worst.max((out.pose.hip - foot_pos(&out, leg)).length());
            }
        }
        hip_x += 120.0 * DT;
        steps = c.steps;
    }
    assert!(steps >= 10, "the gait must keep stepping, got {steps}");
    assert!(
        worst <= reach_safe + 1e-2,
        "a stance pin left the reach envelope: worst chord {worst} > {reach_safe}"
    );
}

#[test]
fn a_hip_that_outruns_the_step_is_clamped_inside_the_stance_reach() {
    // The controller owns the external force, so a body that runs ahead of the
    // plan (momentum, a shove, actuator lag) cannot stretch the stance pin: the
    // emitted pose hip is clamped into the reach disc around it. Here the body
    // surges at 200 px/s against the 120 px/s command at depth 100.
    let low = LowerBodyConfig::default();
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 100.0;
    let reach = low.thigh_len + low.calf_len;
    let reach_safe = crate::pose_score::REACH_SAFE_FRACTION * reach;
    let mut c = WalkingCtrl::new(&low);
    let a = 0.5 * 120.0 * low.swing_duration_ts;
    let mut hip_x = 0.0;
    // Walk in until a plant has latched and the pose is at the commanded depth.
    for _ in 0..200 {
        c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 120.0),
            &cfg,
            DT,
            1.0,
        );
        hip_x += 120.0 * DT;
    }
    let mut worst = 0.0_f32;
    for _ in 0..30 {
        hip_x += 200.0 * DT;
        let out = c.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 200.0),
            &cfg,
            DT,
            1.0,
        );
        for leg in 0..2 {
            if foot_is_stance(&out, leg) {
                worst = worst.max((out.pose.hip - foot_pos(&out, leg)).length());
            }
        }
    }
    assert!(
        worst <= reach_safe + 1e-2,
        "the pose hip left the stance reach: worst chord {worst} > {reach_safe}"
    );
}
