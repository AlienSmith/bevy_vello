//! Minimal walker scene: the existing character-assembly + physics + render
//! plugins, a level map (flat ground by default; `MAP=platforms` for two low
//! platforms), the v10 character spawned on top of it, and the `walker_control`
//! plugin attached to the root once the rig is assembled.
//!
//! The observer (reality) and actuator (constraints) are wired to the character
//! by [`WalkerControlPlugin`]; the keyboard only writes [`WalkerIntent`]. Run
//! with:
//!
//! ```sh
//! cargo run -p walker_qa
//! # the rig is resolved at startup (CharacterAssetPaths); force a specific one:
//! cargo run -p walker_qa -- --character path/to/v10.character.json
//! ```
//!
//! This opens a window like the tuning app. The character stands — the walking
//! controller is a stub until the gait seam lands (plan §12).
//!
//! Most scenes here are driven by `SCRIPT=path.json`, a fixed timeline. `GAME=1` is
//! the exception: no script, so [`keyboard_intent`] owns the walker and the two mocap
//! actions come from the keyboard — **E** picks up a snowball, **F** throws it at the
//! mouse. See [`game`]. `RECORD=path.json` in that scene writes the keyboard session
//! back out as a script (`RECORD` is ignored while `SCRIPT` is set); see [`record`].

use bevy::{
    asset::AssetMetaCheck,
    input::keyboard::KeyCode,
    prelude::*,
    window::{PresentMode, PrimaryWindow},
};
use bevy_vello::{
    collision::VelloCollisionWorld,
    integrations::physics::VelloConstraintWorld,
    prelude::*,
    vello::{kurbo, peniko},
    VelloCollider, VelloCollisionResponsePlugin, VelloPlugin,
};
use game_lib::{
    character_asset::{
        paths::CharacterAssetPaths, BlueprintCharacterAsset, BlueprintCharacterAssetManager,
        BlueprintCharacterAssetMetaData, SvgCharacterAsset, SvgCharacterAssetManager,
        SvgCharacterAssetMetaData,
    },
    flush_rows, CharacterRoot, Connectivity, LeftArmController, LeftLegController,
    RightArmController, RightLegController, SpineController, SpineDriveEnabled,
    VelloCharacterPlugin,
};
use std::sync::{Arc, RwLock};

use walker_control::{
    emit::LegHandles,
    jump_residual::{JumpResidual, JumpResidualConfig},
    learned::{LearnMode, LearnedConfig, LearnedCtrl},
    observe::ObserveHandles,
    plugin::{
        AttachWalker, ScriptResource, WalkerControlPlugin, WalkerIntent, WalkerTelemetryBuffer,
    },
    script::ScriptTrack,
    terrain_telemetry::TerrainTelemetryBuffer,
    walker::{Walker, WalkerConfig},
};
use walker_nn::PolicyBundle;

mod ball;
mod burst;
mod env;
mod game;
mod hud;
mod maps;
mod record;
mod snow;
mod splash;

use crate::env::env_f32;
use crate::maps::Map;

// The character rig is resolved at startup by `CharacterAssetPaths` (default:
// `character/v10.character.*` under the repo's `examples/collision_detection/
// assets`). `--character`/`CHARACTER_JSON` makes QA open exactly the files
// the PPO trainer used. The blueprint must still bind the controller to the
// `left_leg`/`right_leg` particles and the `PLLL`/`PRLL` foot colliders.

/// Gravity magnitude (px/s²), Vello y-down. 100 px = 1 m ⇒ Earth-like. The
/// fixed clock (90 Hz) is owned by `VelloCollisionResponsePlugin` itself.
const GRAVITY: Vec2 = Vec2::new(0.0, 980.0);

/// Spawn pose. The root's scale is baked into the particle positions by
/// `assemble_character`, so the hip lands near world origin. The y-lift
/// matters: the foot collider wraps the knee→foot segment and reaches ~10 px
/// BELOW the foot particle, so spawning flush starts the colliders inside the
/// floor and the XPBD penetration kick topples the body. A small lift clears
/// that pre-penetration without a big impact speed; [`StandingCtrl`] spreads
/// the feet throughout the drop.
const SPAWN_TRANSLATION: Vec3 = Vec3::new(0.0, -30.0, 100.0);
const SPAWN_SCALE: Vec3 = Vec3::new(0.5, 0.5, 1.0);

/// Commanded speed for a held direction key (px/s).
const WALK_SPEED: f32 = 120.0;

/// Commanded magnitude for the jump-intent key (`Up`/`W`): reproduces the
/// training `Command::jump(speed)` exactly — `dir = (1,−1)` so `vx = speed`
/// passes the FSM move gate while `dir.y = −1` is the jump channel of the
/// observation (vello y-down ⇒ −y = up).
const JUMP_SPEED: f32 = 100.0;

/// Commanded speed when the boost key (Shift) is held with a direction.
const BOOST_SPEED: f32 = 120.0;

/// Swing-foot clearance for the snow QA scene, px (`SWING_CLEARANCE` overrides).
/// The controller's terrain grid sees the snow's *support*, and the visible soft snow
/// stands above it by at most `SOFT_CAP_DEPTH` (the settle turns anything deeper to
/// hard, which is already counted in the support). So that is how far the swing foot
/// has to rise to clear the drawn snow on a flat floor.
///
/// It is NOT a free knob: the lift is forced onto the body at the step rate, and the
/// upper-body wobble grows roughly with its square (flat floor, same walk script, chest
/// tilt rms: 6 px 0.7°, 14 px 0.8°, 16 px 1.0°, 20 px 1.9°, 28 px 4.9°, 44 px 9.0°; the
/// foot reaches about 70% of the commanded lift at every value). The old 44 made the
/// snow scene march and the chest swing ±15°.
const SNOW_SWING_CLEARANCE: f32 = walker_snow::SOFT_CAP_DEPTH;

/// Where the telemetry CSV lands (relative to the working directory; the
/// repo's QA tools read e.g. `python3 tools/physics-qa/plot_p3.py
/// tmp/walker_qa/walk.csv out.png`).
const CSV_PATH: &str = "tmp/walker_qa/walk.csv";
/// Terrain-grid **discovery** stream, kept in its own file: one row per world
/// column the sampler newly resolves (or whose surface changes), never a
/// per-tick window dump and never a re-discovery of an already-seen position.
const TERRAIN_CSV_PATH: &str = "tmp/walker_qa/terrain.csv";
/// Flush cadence: rewrite the whole buffer every ~1 s of ticks (90 Hz). The
/// app has no clean teardown hook in a windowed run, so up to the last flush
/// interval of rows may be dropped at close — acceptable for QA, and the
/// buffer stays whole while the app runs.
const FLUSH_EVERY_ROWS: usize = 90;

/// `WIN_HIDDEN=1` runs the full pipeline (render + physics + walker) with no
/// OS window — the same idiom as `visual_arm_pd`. Only the surface is
/// suppressed; every system still runs on the fixed clock.
fn win_hidden() -> bool {
    std::env::var("WIN_HIDDEN")
        .map(|v| !v.trim().is_empty() && v != "0")
        .unwrap_or(false)
}

// ---------------------------------------------------------------------------
// Perf meter — is the simulation keeping up?
// ---------------------------------------------------------------------------

/// Render FPS **and** the physics tick rate, side by side.
///
/// Render FPS alone cannot explain a stutter: the fixed clock targets 90 Hz,
/// so a 60 fps window with a 90 Hz physics clock runs 1.5 physics ticks per
/// rendered frame, which can make motion look patterned even when the
/// controller is fine. Conversely, `FixedUpdate` can run a burst of catch-up
/// ticks after a slow frame. The meter tracks:
///
/// - `fps` — `Update` iterations per wall second (what the window shows);
/// - `sim` — `FixedUpdate` iterations per wall second (target 90 Hz);
/// - `max` — worst frame interval in the last second (a hitch detector).
///
/// Shown in the window title (visible runs, no font asset needed) and logged
/// once a second.
#[derive(Resource)]
struct PerfMeter {
    last: std::time::Instant,
    frames: u32,
    sim_ticks: u32,
    fps: f32,
    sim: f32,
    max_frame_ms: f32,
    log_accum: f32,
}

impl Default for PerfMeter {
    fn default() -> Self {
        Self {
            last: std::time::Instant::now(),
            frames: 0,
            sim_ticks: 0,
            fps: 0.0,
            sim: 0.0,
            max_frame_ms: 0.0,
            log_accum: 0.0,
        }
    }
}

/// Count one physics tick. Lives in `FixedUpdate`, so it measures the scheduler
/// under load — not the render loop.
fn perf_count_sim(mut meter: ResMut<PerfMeter>) {
    meter.sim_ticks += 1;
}

/// Once a second: fold the counts into rates, show them in the window title, and
/// log them.
fn perf_report(mut meter: ResMut<PerfMeter>, mut windows: Query<&mut Window, With<PrimaryWindow>>) {
    let elapsed = meter.last.elapsed().as_secs_f32();
    meter.frames += 1;
    // Clamp the very first frame after asset loading; it is not a steady-state
    // hitch and would otherwise dominate the max-frame readout.
    meter.max_frame_ms = meter.max_frame_ms.max((elapsed * 1000.0).min(500.0));
    meter.log_accum += elapsed;
    meter.last = std::time::Instant::now();
    if meter.log_accum < 1.0 {
        return;
    }
    let secs = meter.log_accum;
    meter.fps = meter.frames as f32 / secs;
    meter.sim = meter.sim_ticks as f32 / secs;
    let (fps, sim, max_ms) = (meter.fps, meter.sim, meter.max_frame_ms);
    meter.frames = 0;
    meter.sim_ticks = 0;
    meter.max_frame_ms = 0.0;
    meter.log_accum = 0.0;

    if let Ok(mut window) = windows.single_mut() {
        window.title = format!("Walker QA | fps {fps:.0} | sim {sim:.0} Hz");
    }
    info!("perf: fps {fps:.1} | sim {sim:.1} Hz (target 90) | max frame {max_ms:.1} ms");
}

fn main() {
    // Resolve the rig before Bevy boots: the asset root and the `CharacterRoot`
    // ids come from one place, so QA and `walker_ppo` cannot drift onto
    // different files, and a missing file exits here instead of hanging in
    // `WalkerState::Loading` forever (Bevy 0.16 has no `AssetEvent::Failed`).
    let assets = match CharacterAssetPaths::from_env_and_args()
        .and_then(|paths| paths.validate().map(|()| paths))
    {
        Ok(paths) => paths,
        Err(err) => {
            eprintln!("walker_qa: {err}");
            std::process::exit(2);
        }
    };
    eprintln!(
        "walker_qa: character assets (shared with walker_ppo)\n{}",
        assets.describe()
    );

    let hidden = win_hidden();
    // Deploy path (plan §7): `POLICY=path.json` loads a trained bundle; the
    // attach system then wires a Deploy-mode `LearnedCtrl` behind the seam.
    // Absent ⇒ the authored gait, exactly as before.
    let policy = std::env::var("POLICY")
        .ok()
        .filter(|p| !p.trim().is_empty())
        .map(|p| match PolicyBundle::load_json(&p) {
            Ok(b) => {
                info!(
                    "walker_qa: policy '{p}' loaded (obs {}, action {})",
                    b.obs_dim(),
                    b.action_dim()
                );
                Some(Arc::new(RwLock::new(b)))
            }
            Err(e) => {
                warn!("walker_qa: POLICY '{p}' failed to load: {e}; using authored gait");
                None
            }
        })
        .flatten();
    App::default()
        .insert_resource(PolicySlot(policy))
        .init_resource::<PerfMeter>()
        // The level map: `MAP=flat|platforms` (legacy `PLATFORMS=1` also works).
        .insert_resource(Map::from_env())
        // `CAM_FOLLOW=xy|x|none` — `xy` (default) cancels a vertical hop on
        // screen; `x` keeps the hop at its true height while still panning.
        .insert_resource(CamFollowMode::from_env())
        .insert_resource(ClearColor(Color::BLACK))
        .add_plugins(
            DefaultPlugins
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Walker QA".into(),
                        present_mode: PresentMode::AutoNoVsync,
                        visible: !hidden,
                        ..default()
                    }),
                    ..default()
                })
                .set(AssetPlugin {
                    meta_check: AssetMetaCheck::Never,
                    file_path: assets.root_string(),
                    ..default()
                }),
        )
        // Existing character assembly + factories + input.
        .add_plugins(VelloCharacterPlugin::default())
        // The walk control: AttachWalker observer + the
        // Input→Observe→Control→Actuate→Assemble chain (before the solver).
        .add_plugins(WalkerControlPlugin)
        // `BALL=1`: a circle held in the throwing hand until the clip's release event.
        .add_plugins(ball::BallPlugin)
        .add_plugins(splash::SplashPlugin)
        // `SNOW=1`: the walker_snow layer over the flat/FBM map, filled by ball
        // hits (plan step 3).
        .add_plugins(snow::SnowPlugin)
        // `GAME=1`: E picks up, F throws, the mouse aims, and the ball in hand is
        // the snowball count. Needs `BALL=1 SNOW=1` and no `SCRIPT`.
        .add_plugins(game::GamePlugin)
        // `RECORD=path.json`: record the game scene's keyboard session as a
        // script (`SCRIPT=path.json` replays it).
        .add_plugins(record::RecordPlugin)
        // The snowball counter. Standalone: it only renders the `SnowballCount`
        // events the game sends (see `hud`). Add it with the game scene.
        .add_plugins(hud::HudPlugin)
        // Optional scripted command track: `SCRIPT=path.json` drives the state
        // machine through the JSON cells (boost/move/wait). Absent ⇒ keyboard.
        .init_resource::<ScriptSlot>()
        // Physics + collision (owns the XPBD step, GPU collision, 90 Hz clock).
        .add_plugins(VelloPlugin)
        .add_plugins(VelloCollisionResponsePlugin)
        // The walker drives the legs; the game-side spine drive must stay off so
        // it cannot fight the actuator (same rule as the hip-pin tuning app).
        .insert_resource(SpineDriveEnabled(false))
        .init_state::<WalkerState>()
        .insert_resource(assets)
        .add_systems(
            Startup,
            (setup_scene, snow::setup_snow, apply_gravity, pause_physics).chain(),
        )
        .add_systems(
            Update,
            (
                register_character_assets,
                mark_assets_loaded,
                check_character_loaded.run_if(in_state(WalkerState::Loading)),
                attach_walker,
                install_script,
                keyboard_intent,
                flush_telemetry,
                flush_terrain,
                script_exit,
                camera_follow,
                draw_terrain_grid,
            ),
        )
        .add_systems(Update, perf_report)
        .add_systems(FixedUpdate, (perf_count_sim, log_arms, log_foot_guards))
        .add_systems(OnEnter(WalkerState::Game), spawn_character)
        .run();
}

/// `TERRAIN_DEBUG=0` silences the terrain-grid overlay.
fn terrain_debug_enabled() -> bool {
    std::env::var("TERRAIN_DEBUG")
        .map(|v| v.trim() != "0")
        .unwrap_or(true)
}

/// Draw the terrain grid in world space (gizmos, y-up like the colliders):
///
/// - a **green cross** at every traced column's surface point — the "collision
///   point" of that column's downward line trace,
/// - a **dim blue bar** across every flat cell (a tread),
/// - an **orange vertical tick** where the cell's two columns disagree (a riser),
/// - a **red dash** for a column that was traced and hit nothing.
///
/// A column with no mark has not been traced yet: the sampler is demand-driven
/// (`TerrainGrid::next_probe` returns `None` while the window is fresh), so the
/// window fills in a burst as the hip walks into new ground.
fn draw_terrain_grid(walkers: Query<&Walker>, mut gizmos: Gizmos) {
    use walker_control::terrain_grid::{CellState, TerrainGrid, GRID_TRACES};

    if !terrain_debug_enabled() {
        return;
    }
    let solid = Color::srgb(0.20, 1.00, 0.45);
    let tread = Color::srgb(0.20, 0.45, 0.60);
    let riser = Color::srgb(1.00, 0.55, 0.10);
    let miss = Color::srgb(0.85, 0.15, 0.20);
    const FLAT_EPS: f32 = 1.5;

    for walker in walkers.iter() {
        let fiction = walker.fiction();
        let grid = &fiction.terrain;
        let hip = fiction.hip;

        // Cells first, so the column crosses draw over them.
        for cell in grid.cells() {
            match (cell.lo.surface(), cell.hi.surface()) {
                (Some(a), Some(b)) if (a - b).abs() <= FLAT_EPS => {
                    let y = 0.5 * (a + b);
                    gizmos.line_2d(
                        Vec2::new(cell.x_lo(), -y),
                        Vec2::new(cell.x_hi(), -y),
                        tread,
                    );
                }
                (Some(a), Some(b)) => {
                    // The step lives at the cell's left edge (Vello y-down ⇒ bevy y = -y).
                    gizmos.line_2d(
                        Vec2::new(cell.x_lo(), -a),
                        Vec2::new(cell.x_lo(), -b),
                        riser,
                    );
                }
                _ => {}
            }
        }

        for i in 0..GRID_TRACES {
            let x = TerrainGrid::column_x(grid.trace_index(i));
            let t = grid.traces[i];
            match t.surface() {
                Some(y) => {
                    let p = Vec2::new(x, -y);
                    gizmos.line_2d(p - Vec2::X * 3.0, p + Vec2::X * 3.0, solid);
                    gizmos.line_2d(p - Vec2::Y * 3.0, p + Vec2::Y * 3.0, solid);
                }
                None if t.state == CellState::Miss => {
                    // Traced, nothing under it: mark the column at hip height.
                    let p = Vec2::new(x, -hip.y);
                    gizmos.line_2d(p - Vec2::X * 2.0, p + Vec2::X * 2.0, miss);
                }
                _ => {}
            }
        }
    }
}

/// Tune the boost shape from env so a lean sweep can test how much stored
/// fall-energy the handover inherits. Unknown keys ignored.
fn apply_control_env(cfg: &mut walker_control::control::ControlConfig) {
    // Mocap clip playback levers (see `ControlConfig::mocap_*`).
    if let Some(v) = env_f32("MOCAP_X_FOLLOW") {
        cfg.mocap_x_follow = v;
    }
    if let Some(v) = env_f32("MOCAP_LEAN_GAIN") {
        cfg.mocap_lean_gain = v;
    }
    if let Some(v) = env_f32("MOCAP_SPEED") {
        cfg.mocap_speed = v;
    }
    if let Some(v) = env_f32("MOCAP_READY_HEIGHT") {
        cfg.mocap_ready_height = v;
    }
    if let Some(v) = env_f32("MOCAP_MIN_HEIGHT") {
        cfg.mocap_min_height = v;
    }
    // With a `BALL_TARGET` the throw is steered by the arm; an explicit
    // `MOCAP_THROW_ROT` (deg) overrides that.
    if let Some(r) = ball::throw_steer(GRAVITY.length()) {
        cfg.mocap_throw_rot = r;
        info!(
            "throw steer: hand path rotated {:.1} deg toward the floor",
            r.to_degrees()
        );
    }
    if let Some(v) = env_f32("MOCAP_THROW_ROT") {
        cfg.mocap_throw_rot = v.to_radians();
    }
    if let Some(v) = env_f32("MOCAP_THROW_IN") {
        cfg.mocap_throw_in = v;
    }
    if let Some(v) = env_f32("MOCAP_THROW_OUT") {
        cfg.mocap_throw_out = v;
    }
    if let Some(v) = env_f32("MOCAP_MAX_LIFT") {
        cfg.mocap_max_lift = v;
    }
    if let Some(v) = env_f32("MOCAP_FOOT_RAMP") {
        cfg.mocap_foot_ramp = v;
    }
    if let Some(v) = env_f32("MOCAP_BLEND_IN") {
        cfg.mocap_blend_in = v;
    }
    if let Some(v) = env_f32("MOCAP_BLEND_OUT") {
        cfg.mocap_blend_out = v;
    }
    if let Ok(v) = std::env::var("MOCAP_PIN") {
        cfg.mocap_pin = v.trim() != "0";
    }
    if let Ok(v) = std::env::var("MOCAP_HOLD") {
        cfg.mocap_hold = v.trim() != "0";
    }
    if let Ok(v) = std::env::var("MOCAP_HANDS") {
        cfg.mocap_hands = v.trim() != "0";
    }
    if let Some(v) = env_f32("MOCAP_ARM_LEN") {
        cfg.mocap_arm_len = v;
    }
    if let Some(v) = env_f32("BOOST_GATHER_TS") {
        cfg.boost_gather_ts = v;
    }
    // Boost crouch ramp, s: how long the plant depths take to reach
    // `HIP_HEIGHT` (a step is a velocity kick — see `boost_crouch_ts`).
    if let Some(v) = env_f32("BOOST_CROUCH_TS") {
        cfg.boost_crouch_ts = v;
    }
    // Boost push-off along the BACK leg's chord, px (0 = off). Clamped to the
    // reach the leg has left, so it only does anything after a crouch.
    if let Some(v) = env_f32("BOOST_PUSH") {
        cfg.boost_push = v;
    }
    if let Some(v) = env_f32("BOOST_PUSH_TS") {
        cfg.boost_push_ts = v;
    }
    if let Some(v) = env_f32("ATT_KP") {
        cfg.att_closure_kp = v;
    }
    if let Some(v) = env_f32("ATT_KD") {
        cfg.att_closure_kd = v;
    }
    // Stance-foot press along the hip→foot chord, px (0 = off). See
    // `ControlConfig::stance_press_depth`.
    if let Some(v) = env_f32("STANCE_DEPTH") {
        cfg.stance_press_depth = v;
    }
    // Boost hip thrust, px/s² (0 = off): horizontal Δv on `P3` during the push.
    if let Some(v) = env_f32("BOOST_HIP_ACCEL") {
        cfg.boost_hip_accel = v;
    }
    // Stance pin (1 = on): hold the stance foot's world x for the whole stance
    // instead of letting the emitted target ride the measured hip.
    if let Some(v) = env_f32("STANCE_PIN") {
        cfg.stance_pin = v != 0.0;
    }
    // ---- Simple force-driven gait (the current WalkingCtrl) ----
    // Commanded hip→foot depth, px: below the old v10 standing ~104 px this
    // squats the body and gives the stance leg horizontal reach (110 px leg).
    // Standing now holds this same depth (see `standing::rest_offsets`), so a
    // sweep of WALK_HIP_HEIGHT also moves the quiet stance.
    if let Some(v) = env_f32("WALK_HIP_HEIGHT") {
        cfg.walk_hip_height = v;
    }
    // Stand-up handoff window, seconds. The walk/clip hands off a narrow stance;
    // this is how long it eases into the quiet rest. It is also how long a mocap
    // re-press must wait for the entry stance to repeat. Sweep on the throw scene.
    if let Some(v) = env_f32("STAND_SETTLE") {
        cfg.stand_settle_ts = v;
    }
    // Gate a mocap launch on the standing settle: a press waits until the body
    // has stood for STAND_SETTLE before the clip starts (removes the re-press
    // entry divergence). Off by default; `MOCAP_LAUNCH_GATE=1` on for a run.
    if let Some(v) = env_f32("MOCAP_LAUNCH_GATE") {
        cfg.mocap_launch_gate = v != 0.0;
    }
    if let Some(v) = env_f32("WALK_CROUCH_TS") {
        cfg.walk_crouch_ts = v;
    }
    if let Some(v) = env_f32("WALK_DOUBLE_TS") {
        cfg.walk_double_ts = v;
    }
    // Torso velocity servo: α = kp·(v_ref − v_hip), px/s², clamped.
    if let Some(v) = env_f32("WALK_FORCE_KP") {
        cfg.walk_force_kp = v;
    }
    if let Some(v) = env_f32("WALK_FORCE_MAX") {
        cfg.walk_force_accel_max = v;
    }
    if let Some(v) = env_f32("WALK_STOP_SPEED") {
        cfg.walk_stop_speed = v;
    }
    // Pose-prediction velocity blend (0 = trust the command, 1 = trust the
    // measurement). The weight is scheduled linearly over the swing from
    // SWING_VBLEND_START to SWING_VBLEND_END.
    if let Some(v) = env_f32("SWING_VBLEND_START") {
        cfg.swing_v_blend_start = v.clamp(0.0, 1.0);
    }
    if let Some(v) = env_f32("SWING_VBLEND_END") {
        cfg.swing_v_blend_end = v.clamp(0.0, 1.0);
    }
    if let Some(v) = env_f32("SWING_TARGET_VMAX") {
        cfg.swing_target_v_max = v.max(1.0);
    }
    // `SWING_CLEARANCE=<px>`: minimum swing-foot clearance above the support
    // surface. The controller's terrain grid sees the snow's *support* (the
    // compressed top), not the visible soft surface above it; over a deep layer
    // the flat 6 px leaves the swing foot inside the drawn snow. The snow scene
    // defaults to `SNOW_SWING_CLEARANCE` (a modest raise: 28 px reads as
    // marching and makes the foot miss its command); the env wins.
    if let Some(v) = env_f32("SWING_CLEARANCE") {
        cfg.swing_clearance = v.max(0.0);
    } else if crate::snow::enabled() {
        cfg.swing_clearance = cfg.swing_clearance.max(SNOW_SWING_CLEARANCE);
    }
    // Jump reproduction: seconds of linear stance-leg extension once a jump
    // command has waited for a stance foot directly under the hip.
    if let Some(v) = env_f32("JUMP_EXTEND_TS") {
        cfg.walk_jump_extend_ts = v;
    }
    // Vertical torso velocity servo at launch (pins the launch speed).
    if let Some(v) = env_f32("JUMP_TORSO_KP") {
        cfg.jump_torso_kp = v;
    }
    if let Some(v) = env_f32("JUMP_TORSO_ACCEL") {
        cfg.jump_torso_accel_max = v;
    }
    if let Some(v) = env_f32("JUMP_TORSO_TS") {
        cfg.jump_torso_ts = v;
    }
    // Literal target launch speed (px/s). > 0 overrides sqrt(2·g·jump_apex).
    if let Some(v) = env_f32("JUMP_TORSO_SPEED") {
        cfg.jump_torso_speed = v;
    }
    // Free-leg leap decoration: forward reach, lift, and ease time.
    if let Some(v) = env_f32("JUMP_SWING_FWD") {
        cfg.jump_swing_forward = v;
    }
    if let Some(v) = env_f32("JUMP_SWING_LIFT") {
        cfg.jump_swing_lift = v;
    }
    // Mirror `LowerBodyConfig::kinematic` (set in apply_lower_env) so the FSM
    // keeps jump intent inside the kinematic gait.
    if let Some(v) = env_f32("KINEMATIC") {
        cfg.kinematic = v != 0.0;
    }
}

/// Tune the gait cadence from env so a sweep can test whether a slower-moving
/// foot target (longer stance/swing) lets the leg catch up to its command.
/// Unknown keys ignored.
fn apply_lower_env(cfg: &mut walker_math::LowerBodyConfig) {
    // `HIP_HEIGHT=<px>`: the planner's assumed hip height above the floor. The
    // attach path pins it to 104, but the body actually stands 108–112 px above
    // the foot, and with 111 px legs that leaves only `√(111² − 110²) ≈ 15 px`
    // of horizontal reach — far less than the `x_max ≈ 33 px` the law computes
    // from 104. Lowering this makes the commanded stance lower and restores a
    // real reach envelope (at 90 px: √(111² − 90²) ≈ 65 px).
    if let Some(v) = env_f32("HIP_HEIGHT") {
        cfg.hip_height = v;
    }
    // `JUMP_APEX=<px>`: target apex rise. With no literal `JUMP_TORSO_SPEED`
    // the jump torso drive derives its launch speed as sqrt(2·g·apex).
    if let Some(v) = env_f32("JUMP_APEX") {
        cfg.jump_apex = v;
    }
    // `KINEMATIC=1`: swap the deadbeat DCM gait for the standalone kinematic
    // walker (2x foot law). Needs the upright couple + welded feet to hold.
    if let Some(v) = env_f32("KINEMATIC") {
        cfg.kinematic = v != 0.0;
    }
    // `KIN_STRIDE=<px>`: same-foot stride for the kinematic walker (default 120).
    if let Some(v) = env_f32("KIN_STRIDE") {
        cfg.kin_stride = v;
    }
    // `KIN_SWING=<s>`: swing duration / cadence for the kinematic walker (0.5).
    if let Some(v) = env_f32("KIN_SWING") {
        cfg.kin_swing_time = v;
    }
    // `KIN_STANCE_RATIO=<f>`: stance/swing time ratio (1.0 = point-to-point).
    if let Some(v) = env_f32("KIN_STANCE_RATIO") {
        cfg.kin_stance_ratio = v;
    }
    if let Some(v) = env_f32("STANCE_TS") {
        cfg.stance_duration_ts = v;
    }
    // `K_P_APEX=<f>`: loop-2's per-hop displacement gain (default 0.5). The
    // `Δl` integrator's convergence rate.
    if let Some(v) = env_f32("K_P_APEX") {
        cfg.k_p_apex = v;
    }
    if let Some(v) = env_f32("SWING_TS") {
        cfg.swing_duration_ts = v;
    }
    // `STEP_HEIGHT=<px>`: swing arc apex above the plant line. The foot lift
    // must exceed a step's rise to clear its riser (a 40 px stair needs ~50+),
    // so this is the knob to sweep when testing climbs.
    if let Some(v) = env_f32("STEP_HEIGHT") {
        cfg.step_height = v.max(0.0);
    }
    // `K_L=<f>`: gain on the ALIPM angular-momentum term
    // (`Δξ = k_L · L / (z·ω₀)`, plan §5.7). `0` is the plain point-mass capture
    // point (bit-identical to before), `1.0` is the physical Pratt value; sweep
    // `0.25 … 1.5` to see how much the measured CoM spin should steer the aim.
    if let Some(v) = env_f32("K_L") {
        cfg.k_l = v;
    }
}

/// Tune the actuator stiffness from env so a sweep can test whether a
/// commanded foot tracks (vs. the leg simply folding). Unknown keys ignored.
fn apply_actuator_env(cfg: &mut walker_control::actuate::ActuatorConfig) {
    if let Some(v) = env_f32("HIP_COMPLIANCE") {
        cfg.hip_compliance = v;
    }
    if let Some(v) = env_f32("KNEE_COMPLIANCE") {
        cfg.knee_compliance = v;
    }
    if let Some(v) = env_f32("ZETA") {
        cfg.zeta = v;
    }
    if let Some(v) = env_f32("STRUT_ACTIVE") {
        cfg.strut_active = v;
    }
    if let Some(v) = env_f32("STRUT_IDLE") {
        cfg.strut_idle = v;
    }
    // `IDLE_ARMS=0` hands un-commanded arms back to their other owner (the older
    // behaviour: the blueprint's T-pose, swinging passively).
    if let Ok(v) = std::env::var("IDLE_ARMS") {
        if v.trim() == "0" {
            cfg.idle_hand = None;
        }
    }
}

#[derive(States, Debug, Default, Clone, Copy, PartialEq, Eq, Hash)]
enum WalkerState {
    #[default]
    Loading,
    Game,
}

/// The physics world boots at zero gravity; open it.
fn apply_gravity(mut world: ResMut<VelloConstraintWorld>) {
    world.set_gravity(GRAVITY);
}

/// Freeze the XPBD step until the walker is attached. Assembly takes a handful
/// of frames; without the pause the body falls (and the CSV's first row is a
/// few ticks into the fall) before the actuator loop ever opens. With it, the
/// very first physics tick is the first walker tick — row 1 is the spawn pose.
fn pause_physics(mut collision: ResMut<VelloCollisionWorld>) {
    collision.paused = true;
    // XPBD substeps per fixed tick. The resource derives Default (0 → clamped
    // to 1), so without this the whole sim runs ONE solver pass per frame.
    // `SUBSTEPS=n` (default 4, the engine's own config default) spreads the
    // impulse delivery and the constraint solve across the tick — with the
    // per-substep impulse persistence in vello_physics, a queued impulse now
    // delivers its full J·inv_mass·dt evenly instead of one frame-boundary kick.
    collision.substeps = std::env::var("SUBSTEPS")
        .ok()
        .and_then(|v| v.trim().parse::<u32>().ok())
        .unwrap_or(4)
        .max(1);
}

/// Marker: the script (if any) has been installed (or declined).
#[derive(Resource, Default)]
struct ScriptSlot {
    decided: bool,
}

/// The loaded policy bundle (or `None` — authored gait). Set once at startup
/// from `POLICY=path.json`; read by [`attach_walker`].
#[derive(Resource)]
struct PolicySlot(pub Option<Arc<RwLock<PolicyBundle>>>);

/// Install the `SCRIPT=path.json` command track once, before any walker tick
/// needs it. An unreadable/broken script logs and falls back to keyboard.
fn install_script(mut commands: Commands, mut slot: ResMut<ScriptSlot>) {
    if slot.decided {
        return;
    }
    slot.decided = true;
    let Some(path) = std::env::var("SCRIPT")
        .ok()
        .filter(|p| !p.trim().is_empty())
    else {
        info!("walker_qa: no SCRIPT set; keyboard intent drives the walker");
        return;
    };
    match ScriptTrack::from_path(&path) {
        Ok(track) => {
            info!("walker_qa: script '{}' loaded", path);
            commands.insert_resource(ScriptResource(track));
        }
        Err(e) => {
            warn!("walker_qa: SCRIPT '{e}'; falling back to keyboard intent");
        }
    }
}

fn setup_scene(mut commands: Commands, map: Res<Map>) {
    commands.spawn((
        Camera2d::default(),
        CamFollow {
            pos: Vec2::ZERO,
            vel: Vec2::ZERO,
            live: false,
        },
    ));

    // White backdrop at identity (covers the whole viewport).
    let mut bg = VelloScene::default();
    bg.fill(
        peniko::Fill::NonZero,
        kurbo::Affine::IDENTITY,
        peniko::Color::rgb(1.0, 1.0, 1.0),
        None,
        &kurbo::Rect::new(-2048.0, -2048.0, 2048.0, 2048.0),
    );
    commands.spawn(VelloSceneBundle {
        scene: bg,
        ..default()
    });

    // Static level geometry: one map, one `spawn`.
    map.spawn(&mut commands);
    crate::maps::spawn_wall_from_env(&mut commands);
    info!("map: {}", map.name());
}

/// Spawn the character root; the assembly factories do the rest (particles,
/// joints, colliders are inserted `Added` and picked up by the physics plugin).
fn spawn_character(mut commands: Commands, assets: Res<CharacterAssetPaths>) {
    commands.spawn((
        VelloSceneBundle {
            transform: Transform {
                // TEMPORARY `SPAWN_X=<px>` shifts the body along the floor;
                // `SPAWN_Y=<px>` RAISES it (Bevy y-up: positive adds height, so the
                // character falls onto the floor — used to reproduce free-fall
                // landings / over-penetration).
                translation: SPAWN_TRANSLATION
                    + Vec3::new(
                        env_f32("SPAWN_X").unwrap_or(0.0),
                        env_f32("SPAWN_Y").unwrap_or(0.0),
                        0.0,
                    ),
                scale: SPAWN_SCALE,
                ..default()
            },
            ..default()
        },
        CharacterRoot {
            svg_asset_id: assets.svg_id().to_owned(),
            blueprint_asset_id: assets.json_id().to_owned(),
            collision_group: bevy_vello::collision::CollisionLayer::Player,
        },
        WalkerIntent::default(),
    ));
    info!("character root spawned; waiting for assembly");
}

// ---------------------------------------------------------------------------
// Assets
// ---------------------------------------------------------------------------

fn register_character_assets(
    mut svg: ResMut<SvgCharacterAssetManager>,
    mut bp: ResMut<BlueprintCharacterAssetManager>,
    assets: Res<CharacterAssetPaths>,
    server: Res<AssetServer>,
    mut done: Local<bool>,
) {
    if *done {
        return;
    }
    *done = true;
    svg.push(
        server.load(assets.svg_path()),
        SvgCharacterAssetMetaData::default(),
        assets.svg_id(),
    );
    bp.push(
        server.load(assets.json_path()),
        BlueprintCharacterAssetMetaData::default(),
        assets.json_id(),
    );
    info!(
        "character assets: svg={} json={} (root {})",
        assets.svg_path(),
        assets.json_path(),
        assets.root().display()
    );
}

fn mark_assets_loaded(
    mut cs: EventReader<AssetEvent<SvgCharacterAsset>>,
    mut cb: EventReader<AssetEvent<BlueprintCharacterAsset>>,
    mut svg: ResMut<SvgCharacterAssetManager>,
    mut bp: ResMut<BlueprintCharacterAssetManager>,
) {
    for e in cs.read() {
        if let AssetEvent::LoadedWithDependencies { id } = e {
            svg.mark_as_loaded(id);
        }
    }
    for e in cb.read() {
        if let AssetEvent::LoadedWithDependencies { id } = e {
            bp.mark_as_loaded(id);
        }
    }
}

fn check_character_loaded(
    svg: Res<SvgCharacterAssetManager>,
    bp: Res<BlueprintCharacterAssetManager>,
    mut next: ResMut<NextState<WalkerState>>,
) {
    if svg.all_loaded() && bp.all_loaded() {
        next.set(WalkerState::Game);
    }
}

// ---------------------------------------------------------------------------
// Attach
// ---------------------------------------------------------------------------

/// When a freshly assembled character has both leg controllers (the blueprint
/// declares them), fire [`AttachWalker`] so the plugin inserts the component
/// pair. The leg controllers' `[P2, P3, knee, foot]` particle arrays map
/// straight onto [`LegHandles`]; the foot *collider* entities are found by
/// `Connectivity` name. Runs once per character (tracked in `attached`).
fn attach_walker(
    mut commands: Commands,
    policy: Res<PolicySlot>,
    mut collision: ResMut<VelloCollisionWorld>,
    joints: Query<(Entity, &bevy_vello::integrations::physics::VelloJoint)>,
    roots: Query<(
        Entity,
        &SpineController,
        &LeftLegController,
        &RightLegController,
        &LeftArmController,
        &RightArmController,
    )>,
    colliders: Query<(Entity, &Connectivity, &VelloCollider)>,
    walker_q: Query<(), With<walker_control::walker::Walker>>,
    mut attached: Local<std::collections::HashSet<Entity>>,
) {
    for (root, spine, left, right, left_arm, right_arm) in &roots {
        if attached.contains(&root) || walker_q.get(root).is_ok() {
            continue;
        }
        // Foot collider entities, keyed by the blueprint's PLLL/PRLL names.
        let mut foot_colliders: [Option<Entity>; 2] = [None, None];
        for (e, conn, _c) in &colliders {
            if conn.character != root {
                continue;
            }
            match &*conn.name {
                "PLLL" | "LLL" => foot_colliders[0] = Some(e),
                "PRLL" | "RLL" => foot_colliders[1] = Some(e),
                _ => {}
            }
        }
        let (Some(plll), Some(prll)) = (foot_colliders[0], foot_colliders[1]) else {
            // Feet not assembled yet — retry next frame.
            continue;
        };
        // The upright couple's proxy joint entity (the blueprint's `Upright/P3_P2`).
        let upright_joint = joints.iter().find_map(|(e, j)| {
            (j.root_entity == root
                && matches!(
                    j.init_config,
                    bevy_vello::integrations::physics::ConnectionConstraintInitConfig::Upright(..)
                ))
            .then_some(e)
        });
        let handles = ObserveHandles {
            hip: left.particles[1],
            waist: left.particles[0],
            feet: [left.particles[3], right.particles[3]],
            foot_colliders: [plll, prll],
        };
        // The two controllers are distinct component types, so build each leg's
        // handles explicitly rather than through one shared closure.
        let left_handles = LegHandles {
            parts: left.particles,
            hip_joint: left.joints[0],
            knee_joint: left.joints[1],
            strut: left.strut,
        };
        let right_handles = LegHandles {
            parts: right.particles,
            hip_joint: right.joints[0],
            knee_joint: right.joints[1],
            strut: right.strut,
        };
        // QA stiffness override: the default actuator compliance lets the
        // stance collapse under the body weight (measured: hip sinks to the
        // floor while feet hover ~60 px above it). Env levers let a sweep
        // tighten the leg/strut until a commanded foot actually tracks.
        let mut config = WalkerConfig::default();
        // `MOCAP_CLIP=path.anim2d.json` loads a converted mocap clip; a
        // `{"mocap": {"dur": N}}` script cell then plays it (LocoMode::Mocap).
        if let Some(path) = std::env::var("MOCAP_CLIP")
            .ok()
            .filter(|p| !p.trim().is_empty())
        {
            match walker_mocap::Anim2d::load(std::path::Path::new(&path)) {
                Ok(clip) => {
                    info!(
                        "walker_qa: mocap clip '{}' loaded ({} frames @ {} fps, {:.2} s)",
                        clip.name,
                        clip.frames.len(),
                        clip.fps,
                        clip.duration()
                    );
                    config.mocap = Some(Arc::new(clip));
                    config.control.mocap_available = true;
                }
                Err(e) => warn!("walker_qa: MOCAP_CLIP '{path}': {e}; mocap cells will be inert"),
            }
        }
        apply_actuator_env(&mut config.actuator);
        apply_control_env(&mut config.control);
        // Rig geometry for the gait math (v10 at scale 0.5): the bones
        // measure ~55 px (matching walker_math's defaults), but the STANDING
        // hip height is the measured hip→floor distance (~104 px: hip y≈203,
        // foot line ≈307), not the sandbox's crouched 90. The walking
        // controller's floor line is anchored from `hip_height`, so this must
        // match the rig or the commanded feet float above the ground.
        config.lower.hip_height = 104.0;
        apply_lower_env(&mut config.lower);
        // Deploy a loaded checkpoint behind the same `Step` seam (plan §7).
        //
        // WHICH controller the checkpoint drives is decided by its SHAPE, not by
        // assumption. `walker_ppo` trains the **JumpResidual** (obs 22 / act 5,
        // the polar jump action space); the older walking `LearnedCtrl` is
        // obs 16 / act 7. Wiring a jump checkpoint into `LearnedCtrl` used to
        // load cleanly and then hold **inert** (`learned.rs` guards on the obs
        // width), so the trained policy silently never ran. Route by dims and
        // say so out loud.
        if let Some(bundle) = policy.0.clone() {
            let (obs, act) = {
                let g = bundle.read().unwrap();
                (g.obs_dim(), g.action_dim())
            };
            let jcfg = JumpResidualConfig {
                hip_height: 104.0,
                ..JumpResidualConfig::default()
            };
            if obs == jcfg.obs_dim && act == jcfg.action_dim {
                // Jump checkpoint → residual on the authored stroke. Selected
                // for `LocoMode::Jumping` (`Command::jump` / `jump_vertical`).
                config.jump_residual = Some(JumpResidual::with_policy(
                    bundle,
                    LearnMode::Deploy,
                    jcfg,
                    &config.lower,
                ));
                info!(
                    "attached LEARNED JUMP residual to character {root:?} \
                     (obs {obs} / act {act})"
                );
            } else {
                let lcfg = LearnedConfig {
                    hip_height: 104.0,
                    ..Default::default()
                };
                if obs != lcfg.obs_dim || act != lcfg.action_dim {
                    warn!(
                        "policy shape (obs {obs} / act {act}) matches NEITHER the jump \
                         residual ({} / {}) nor the walk controller ({} / {}); attaching \
                         as walk, where it will hold inert",
                        jcfg.obs_dim, jcfg.action_dim, lcfg.obs_dim, lcfg.action_dim
                    );
                }
                config.control.use_learned = true;
                config.learned = Some(LearnedCtrl::with_policy(bundle, LearnMode::Deploy, lcfg));
                info!("attached LEARNED walk controller to character {root:?} (obs {obs} / act {act})");
            }
        }
        commands.trigger_targets(
            AttachWalker {
                config,
                facing: 1.0,
                handles,
                left: left_handles,
                right: right_handles,
                // The arms go through the actuator like the legs; the arm
                // controller itself stays disabled (`IkMode::Disabled`).
                torso: upright_joint.map(|u| walker_control::emit::TorsoHandles {
                    parts: [spine.particles[2], spine.particles[3], spine.particles[4]],
                    upright_joint: u,
                    spine_joint: spine.angulars[2],
                }),
                arms: Some((
                    walker_control::emit::ArmHandles {
                        parts: left_arm.particles,
                        shoulder_joint: left_arm.joints[0],
                        elbow_joint: left_arm.joints[1],
                    },
                    walker_control::emit::ArmHandles {
                        parts: right_arm.particles,
                        shoulder_joint: right_arm.joints[0],
                        elbow_joint: right_arm.joints[1],
                    },
                )),
            },
            root,
        );
        attached.insert(root);
        // Rig is complete — let physics run from the frozen spawn pose.
        collision.paused = false;
        info!("attached walker to character {root:?}");
    }
}

/// `ARM_LOG=1`: print each arm's shoulder, elbow and hand (world px, y-down) every
/// 6th fixed tick, as `ARM t=.. L sh=(..) el=(..) hd=(..) R ...`. The telemetry
/// CSV carries no arm columns, so this is how a run proves the arms moved.
fn log_arms(
    time: Res<Time<Fixed>>,
    mut tick: Local<u32>,
    on: Local<Option<bool>>,
    arms: Query<(&LeftArmController, &RightArmController)>,
    p_q: Query<&bevy_vello::integrations::physics::VelloParticle>,
) {
    let mut on = on;
    let enabled = *on.get_or_insert_with(|| std::env::var("ARM_LOG").map_or(false, |v| v == "1"));
    if !enabled {
        return;
    }
    *tick += 1;
    if *tick % 6 != 0 {
        return;
    }
    let pos = |e: Entity| p_q.get(e).ok().map(|p| p.particle.pos);
    for (l, r) in &arms {
        let fmt = |a: &[Entity; 4]| {
            let (Some(sh), Some(el), Some(hd)) = (pos(a[1]), pos(a[2]), pos(a[3])) else {
                return "n/a".to_string();
            };
            format!(
                "sh=({:.1},{:.1}) el=({:.1},{:.1}) hd=({:.1},{:.1})",
                sh.x, sh.y, el.x, el.y, hd.x, hd.y
            )
        };
        info!(
            "ARM t={:.3} L {} R {}",
            time.elapsed_secs(),
            fmt(&l.particles),
            fmt(&r.particles)
        );
    }
}

/// `GUARD_LOG=1`: print each foot's CCD state every 3rd fixed tick as
/// `GUARD t=.. L ccd=0/1 submitted=0/1 released=0/1 marked=0/1 R ...`.
/// `ccd` = the last detection tick resolved a contact hit for that foot;
/// `submitted` = the collision-resolve submission queued a joint contact
/// constraint for this tick; `released` = the controller suppressed submission
/// for this tick; `marked` = the static `contact_guarded` rig flag.
fn log_foot_guards(
    time: Res<Time<Fixed>>,
    mut tick: Local<u32>,
    on: Local<Option<bool>>,
    legs: Query<(&LeftLegController, &RightLegController)>,
    p_q: Query<&bevy_vello::integrations::physics::VelloParticle>,
) {
    let mut on = on;
    let enabled = *on.get_or_insert_with(|| std::env::var("GUARD_LOG").map_or(false, |v| v == "1"));
    if !enabled {
        return;
    }
    *tick += 1;
    if *tick % 3 != 0 {
        return;
    }
    for (l, r) in &legs {
        let st = |e: Entity| {
            p_q.get(e)
                .map(|p| {
                    (
                        p.ccd_hit as u8,
                        p.contact_submitted as u8,
                        p.release_collision as u8,
                        p.particle.contact_guarded as u8,
                    )
                })
                .unwrap_or((9, 9, 9, 9))
        };
        let (lc, ls, lr, lm) = st(l.particles[3]);
        let (rc, rs, rr, rm) = st(r.particles[3]);
        info!(
            "GUARD t={:.3} L ccd={lc} submitted={ls} released={lr} marked={lm} R ccd={rc} submitted={rs} released={rr} marked={rm}",
            time.elapsed_secs()
        );
    }
}

/// Write the telemetry CSV to disk. The buffer's header is the full legacy
/// format (`legacy_header()`), so the file loads directly in the existing
/// analysis tools.
fn flush_telemetry(buf: Res<WalkerTelemetryBuffer>, mut last: Local<usize>) {
    if buf.rows.len() >= *last + FLUSH_EVERY_ROWS {
        flush_rows(CSV_PATH, &buf.header, &buf.rows);
        *last = buf.rows.len();
    }
}

/// Write the terrain-discovery CSV. Unlike the per-tick walk stream, this one
/// only grows when a *new* world column is discovered or changed, so flush on
/// any growth — the rewrites are cheap and rare, and a windowed run never loses
/// discoveries at close.
fn flush_terrain(buf: Res<TerrainTelemetryBuffer>, mut last: Local<usize>) {
    if buf.rows.len() > *last {
        flush_rows(TERRAIN_CSV_PATH, &buf.header, &buf.rows);
        *last = buf.rows.len();
    }
}

/// The scripted run ends when the command track runs out: flush every row,
/// then close the app. Without a script this system never fires (the keyboard
/// run is interactive until the window closes).
fn script_exit(
    script: Option<Res<ScriptResource>>,
    buf: Res<WalkerTelemetryBuffer>,
    terrain: Res<TerrainTelemetryBuffer>,
    mut exit: EventWriter<AppExit>,
    mut done: Local<bool>,
) {
    if *done {
        return;
    }
    let Some(script) = script else { return };
    if script.0.done() {
        *done = true;
        flush_rows(CSV_PATH, &buf.header, &buf.rows);
        flush_rows(TERRAIN_CSV_PATH, &terrain.header, &terrain.rows);
        info!("walker_qa: script finished — exiting");
        exit.write(AppExit::Success);
    }
}

/// Key → intent. No keys ⇒ no command (standing).
///
/// Two distinct jump encodings, chosen by whether a direction is held:
///
/// - **Direction held + jump** (`D`+`W`): keep the horizontal command and set
///   `jump`. The state machine stays in the walking gait and `WalkingCtrl`
///   inserts the hop *inside* it, so the torso servo keeps the horizontal speed
///   through the jump — the walk is interrupted, not abandoned. `jump` is held
///   for as long as the key is, and the controller arms the hop on its rising
///   edge, so one press = one hop.
/// - **Jump alone** (`W`): the trained vertical intent `dir = (1,−1)` ⇒
///   `vx = speed` passes the FSM move gate and `dir.y = −1` is the jump channel
///   the trained policy reads, selecting `LocoMode::Jumping` from standing.
///
/// `Shift` marks a horizontal move as a boost launch; it is ignored while a hop
/// is requested (a hop is not a launch, and `BoostStart` has no jump handling).
/// This path is inert while a `ScriptResource` is installed (the plugin gates it).
fn keyboard_intent(keys: Res<ButtonInput<KeyCode>>, mut intents: Query<&mut WalkerIntent>) {
    for mut intent in &mut intents {
        let mut dir = Vec2::ZERO;
        if keys.pressed(KeyCode::ArrowRight) || keys.pressed(KeyCode::KeyD) {
            dir.x += 1.0;
        }
        if keys.pressed(KeyCode::ArrowLeft) || keys.pressed(KeyCode::KeyA) {
            dir.x -= 1.0;
        }
        let moving = dir.x != 0.0;
        let boost = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
        let jump = keys.pressed(KeyCode::ArrowUp) || keys.pressed(KeyCode::KeyW);

        // Jump with no direction: the trained in-place intent (unchanged).
        if jump && !moving {
            intent.dir = Vec2::new(1.0, -1.0);
            intent.speed = JUMP_SPEED;
            intent.boost = false;
            intent.jump = false;
            continue;
        }

        intent.dir = dir;
        intent.speed = if moving {
            if boost {
                BOOST_SPEED
            } else {
                WALK_SPEED
            }
        } else {
            0.0
        };
        // A hop chords better with the gait than with a launch: suppress boost.
        intent.boost = boost && moving && !jump;
        // Jump while moving → integrated hop inside the walk.
        intent.jump = jump && moving;
    }
}

/// Which axes the QA camera springs toward the hip.
///
/// `xy` (default) is the walking view: the body stays pinned to the centre, so
/// a **vertical hop is cancelled on screen** — the floor slides down instead of
/// the body rising, which makes a real 30 px hop look like a twitch. That is a
/// render artefact, not the policy: the measured rise is unaffected. For a jump
/// use `x` (pan horizontally, hold y) or `none` (freeze both after the first
/// snap). `walker_ppo`'s camera is fixed, which is why a hop reads at its true
/// height there.
#[derive(Clone, Copy, PartialEq, Eq, Resource)]
enum CamFollowMode {
    Xy,
    X,
    None,
}

impl CamFollowMode {
    fn from_env() -> Self {
        match std::env::var("CAM_FOLLOW")
            .unwrap_or_default()
            .trim()
            .to_ascii_lowercase()
            .as_str()
        {
            "x" => Self::X,
            "none" | "off" | "fixed" | "0" => Self::None,
            _ => Self::Xy,
        }
    }

    /// Does this mode chase the given axis (`vertical = false` ⇒ x)?
    fn follows(self, vertical: bool) -> bool {
        match (self, vertical) {
            (Self::Xy, _) => true,
            (Self::X, false) => true,
            _ => false,
        }
    }
}

/// Spring-follow camera state: position + velocity in Bevy world coords
/// (y-up; the walker's measured hip lives in physics y-down, negated here).
#[derive(Component)]
struct CamFollow {
    pos: Vec2,
    vel: Vec2,
    live: bool,
}

/// Keep the walker on screen: critically damped spring toward the measured
/// hip (`fiction().hip`, the same observation the controller reads). `live`
/// snaps the camera to the target on the first frame a Walker exists (the
/// spawn pose), then springs: `a = k·(target−pos) − 2√k·vel` settles in
/// ~0.3 s without overshoot, so a boost start pans smoothly instead of
/// racing the character off the window edge.
fn camera_follow(
    mut cam_q: Query<(&mut CamFollow, &mut Transform)>,
    walkers: Query<&Walker>,
    time: Res<Time>,
    mode: Res<CamFollowMode>,
) {
    let Some(walker) = walkers.iter().next() else {
        return;
    };
    // Physics y-down → Bevy y-up (what the render pass shows for the particle).
    let hip = walker.fiction().hip;
    let target = Vec2::new(hip.x, -hip.y);
    let (follow_x, follow_y) = (mode.follows(false), mode.follows(true));
    let dt = time.delta_secs().min(1.0 / 30.0);
    for (mut cam, mut transform) in cam_q.iter_mut() {
        if !cam.live {
            // First sight of the body: centre it once on both axes, so a frozen
            // axis is frozen at the spawn pose rather than at the origin.
            cam.pos = target;
            cam.vel = Vec2::ZERO;
            cam.live = true;
        } else {
            // A frozen axis has zero error ⇒ the spring leaves it alone.
            let goal = Vec2::new(
                if follow_x { target.x } else { cam.pos.x },
                if follow_y { target.y } else { cam.pos.y },
            );
            let k = 12.0f32; // spring stiffness (1/s²); damping = critical
            let (p0, v0) = (cam.pos, cam.vel);
            let accel = (goal - p0) * k - v0 * (2.0 * k.sqrt());
            let v1 = v0 + accel * dt;
            cam.pos = p0 + v1 * dt;
            cam.vel = v1;
        }
        transform.translation.x = cam.pos.x;
        transform.translation.y = cam.pos.y;
    }
}
