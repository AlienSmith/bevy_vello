//! `GAME=1`: the playable snow scene — walk, pick up a snowball, throw it at the
//! cursor.
//!
//! This is the one place in the harness where a mocap action comes from *input*
//! rather than a script timeline. Running without `SCRIPT` already leaves
//! [`WalkerIntent`] in charge (`intent_system` no-ops only while a `ScriptResource`
//! exists), so the scene needs three things: two clips loaded instead of one, two keys
//! that start them, and an inventory that decides whether there is a ball to be in the
//! hand.
//!
//! # The two actions
//!
//! - **E** plays the pickup clip. It digs where the hand enters the drawn snow
//!   ([`crate::snow::dig_hands`], unchanged) and, if that dig actually took snow,
//!   grants one snowball when the clip hands back.
//! - **F** plays the pitch clip, whose `release` event lets the held ball go — the
//!   same path the scripted throw uses ([`crate::ball::release_ball`]). It needs a
//!   ball in hand, and spends one.
//!
//! # Commands: keyboard and script share one enum
//!
//! [`walker_control::control::Command`] is an enum that carries its data
//! (`Walk { dir, speed }`, `Jump { speed }`, `Pick`, `Throw { aim }`, ...). The
//! keyboard's E/F keys become [`Command::Pick`] / [`Command::Throw`] in
//! [`keyboard_action`], the same commands a script's `pick` / `throw` cells
//! produce; `game_step` consumes one input type whichever path wrote it.
//!
//! # Why the launch is a one-tick command
//!
//! The state machine starts a clip on the **rising edge** of [`Command::Mocap`],
//! and only from a quiet stance (`control::machine`). A `Mocap` command held
//! across ticks costs one press and never re-arms: after the clip the held
//! command keeps the body in `Standing` with `mocap_prev` still true. So
//! [`game_step`] writes `Command::Mocap` on exactly one tick, from `Standing`
//! only, and the input path writes its own command again the next tick.
//!
//! Which clip plays is chosen by swapping `walker.config.mocap` on the launch tick:
//! the machine builds the mocap controller from that field exactly when it enters
//! `LocoMode::Mocap`, so two clips need no `walker_control` change at all.
//!
//! # The hand is the inventory display
//!
//! There is no HUD. A snowball in hand *is* the count: `snowballs > 0` keeps a ball
//! attached to the hand, `0` leaves it empty. During the pick-up animation the ball is
//! detached and despawned, so the reaching-down hand is visibly bare and the ball
//! reappears when the hand comes up. Detaching is two ticks: `CharacterPartEvent::
//! UnregisterPart` is consumed by an `Update` system, so the entity is only despawned
//! once its `Connectivity` is gone — despawning immediately would strand the joints.
//!
//! # Snow is conserved
//!
//! The scoop's removed area is stored on the ball ([`Ball::snow_area`]), so the
//! landing — the whole-ball deposit or the burst's piece-and-splash budget — gives
//! back what the dig took rather than the ball's own geometry.
//!
//! # Aiming
//!
//! While a ball is held, the cursor ([`MouseWorldPosition`], Bevy y-up) sets both the
//! arm steer and the ball-side trim. `mocap_throw_rot` is read live every tick
//! (`control_stage` passes `&w.config.control`), so a moving cursor needs no engine
//! change. The steer model is calibrated at one absolute release point, so the cursor
//! is mapped *relative to the ball in hand*: stand anywhere, aim the same way at the
//! same relative spot. With no cursor (headless, or before the pointer has entered the
//! window) the aim falls back to a fixed point ahead of the thrower, which reproduces
//! the scripted scene. `GAME_AIM=fix` forces the fallback.

use std::sync::Arc;

use bevy::prelude::*;
use bevy::window::PrimaryWindow;
use game_lib::{CharacterPartEvent, Connectivity, MouseWorldPosition};
use walker_control::control::Command;
use walker_control::plugin::{ScriptResource, WalkerControlSet};
use walker_control::walker::Walker;
use walker_mocap::Anim2d;

use crate::ball::{Ball, Phase};
use crate::env::{env_f32, env_flag};

pub const DEFAULT_PICK_CLIP: &str = "tmp/mocap/pickup_02_06.anim2d.json";
pub const DEFAULT_THROW_CLIP: &str = "tmp/mocap/pitch_124_01.anim2d.json";

/// How many snowballs the character can carry (`GAME_MAX_BALLS`).
const MAX_BALLS: u32 = 3;
/// The fallback aim, as an offset from the ball in hand, physics px (y down).
/// Chosen so a headless run throws like the scripted `BALL_TARGET=700,160` scene.
const FALLBACK_AIM: Vec2 = Vec2::new(513.0, 69.0);
/// How long (s) a queued action may wait for the body to stand still before it is
/// dropped, so a press during a fall is not held over the walker forever.
const LAUNCH_WAIT: f32 = 2.0;
/// A thrown ball that is not bursting is reaped once it stays slower than this for
/// [`REAP_SETTLE`] ticks, so the slot frees up for the next snowball.
const REAP_SPEED: f32 = 20.0;
const REAP_SETTLE: u32 = 30;

pub(crate) fn enabled() -> bool {
    env_flag("GAME")
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Action {
    Pick,
    Throw,
}

/// The two action clips, loaded at startup. `None` means the file was missing and
/// that action stays inert.
#[derive(Resource, Default)]
pub struct GameClips {
    pub pick: Option<Arc<Anim2d>>,
    pub throw: Option<Arc<Anim2d>>,
}

#[derive(Resource, Default)]
pub struct Game {
    /// Snowballs carried. `0` means an empty hand and an inert throw.
    pub snowballs: u32,
    /// Snow px² the next ball will carry, set by the scoop that made it.
    pub carried: f32,
    /// An action the player asked for that has not launched yet.
    pub pending: Option<Action>,
    /// The clip we started, so its completion knows what to grant.
    pub acting: Option<Action>,
    /// A held ball being detached: unregister first, despawn once the joints are
    /// gone. `None` when nothing is being detached.
    pub detaching: Option<Entity>,
    /// The thrown ball still in the world, waiting to be reaped.
    pub flying: Option<(Entity, u32)>,
    /// The bag still has snow and the next ball is owed to the hand. Set when the
    /// thrown entity is reaped — which can happen *before* the pitch clip has
    /// finished, since the ball bursts mid-follow-through — and consumed once the
    /// body is free, so a new ball never appears in a hand that is still swinging.
    pub refill: bool,
    /// Last tick's mode, to see the clip hand back (`mocap_finished` is not
    /// observable from outside the controller).
    pub was_mocap: bool,
    /// Seconds spent waiting for a quiet stance.
    pub wait: f32,
    /// The recorded throw aim offset (from a script's `throw` cell); `None`
    /// means the live cursor / `GAME_AIM=fix` owns the aim.
    pub aim: Option<Vec2>,
}

/// What the hand's dig took during the current pick-up clip. Written by
/// [`crate::snow::dig_hands`] only while the window is open, drained when the clip
/// ends. The window matters: the pitch wind-up also puts a hand in the snow, and
/// without it a throw would credit itself a scoop.
#[derive(Resource, Default)]
pub struct PickScoop {
    pub window: bool,
    pub taken: f32,
}

pub struct GamePlugin;

impl Plugin for GamePlugin {
    fn build(&self, app: &mut App) {
        if !enabled() {
            return;
        }
        if !env_flag("BALL") || !crate::snow::enabled() {
            error!("game: GAME=1 needs BALL=1 and SNOW=1; the scene is inert without them");
            return;
        }
        app.init_resource::<Game>()
            .init_resource::<PickScoop>()
            .init_resource::<GameClips>()
            .add_systems(Startup, load_game_clips)
            // After Input so the script / intent command writer has run, and
            // before Control so the action command and the clip swap land on the
            // same tick the machine reads them. `keyboard_action` turns E/F into
            // the same `Command` enum a script cell produces; `game_step` then
            // consumes the command and writes the one-tick `Command::Mocap`.
            .add_systems(
                FixedUpdate,
                (keyboard_action, game_step)
                    .chain()
                    .after(WalkerControlSet::Input)
                    .before(WalkerControlSet::Control),
            )
            .add_systems(FixedUpdate, aim_from_mouse.after(game_step))
            // Push the carried count to the HUD as an event (the HUD never reads
            // `Game`). Runs after `game_step` so it sees this tick's changes.
            .add_systems(FixedUpdate, publish_hud.after(game_step));
        info!(
            "game: E picks up, F throws (up to {} snowballs); aim from the mouse, \
             `GAME_AIM=fix` for the fixed point",
            max_balls()
        );
    }
}

/// Mirror the carried snowball count into the HUD as a [`crate::hud::SnowballCount`]
/// event. This is the whole game→HUD bridge: the HUD plugin stays ignorant of
/// `Game`, and the game stays ignorant of any UI type. A one-field diff avoids
/// sending an event every tick.
fn publish_hud(
    game: Res<Game>,
    mut writer: EventWriter<crate::hud::SnowballCount>,
    mut last: Local<Option<(u32, u32)>>,
) {
    let now = (game.snowballs, max_balls());
    if *last != Some(now) {
        *last = Some(now);
        writer.send(crate::hud::SnowballCount {
            have: now.0,
            max: now.1,
        });
    }
}

fn load_game_clips(mut clips: ResMut<GameClips>) {
    for (key, default, is_pick) in [
        ("GAME_CLIP_PICK", DEFAULT_PICK_CLIP, true),
        ("GAME_CLIP_THROW", DEFAULT_THROW_CLIP, false),
    ] {
        let path = std::env::var(key).unwrap_or_else(|_| default.to_string());
        match Anim2d::load(std::path::Path::new(&path)) {
            Ok(clip) => {
                info!(
                    "game: {key} '{}' ({} frames @ {} fps, {:.2} s, {} events)",
                    clip.name,
                    clip.frames.len(),
                    clip.fps,
                    clip.duration(),
                    clip.events.len()
                );
                let slot = if is_pick {
                    &mut clips.pick
                } else {
                    &mut clips.throw
                };
                *slot = Some(Arc::new(clip));
            }
            Err(e) => warn!("game: {key} '{path}': {e}; that action stays inert"),
        }
    }
}

fn max_balls() -> u32 {
    env_f32("GAME_MAX_BALLS")
        .map(|v| v.max(0.0) as u32)
        .unwrap_or(MAX_BALLS)
}

/// Whether the press may start. Pure, so the boundary cases are testable without the
/// engine.
fn action_allowed(
    action: Action,
    snowballs: u32,
    max: u32,
    phase: Phase,
    busy: bool,
    have_clip: bool,
) -> bool {
    // One action at a time, and never without the clip to play.
    if busy || !have_clip {
        return false;
    }
    match action {
        // A pick only needs room; the hand may already hold a ball.
        Action::Pick => snowballs < max,
        // A throw needs a ball actually attached and in hand. `Waiting`/`Spawned`
        // mean one is on its way, and `Empty` means there is nothing: throwing
        // either would desync the count from the hand.
        Action::Throw => snowballs > 0 && phase == Phase::Held,
    }
}

/// The cursor in physics coordinates (y down).
fn cursor_physics(cursor: Vec2) -> Vec2 {
    Vec2::new(cursor.x, -cursor.y)
}

/// Is the cursor a plausible position? `MouseWorldPosition` keeps its last value when
/// the pointer leaves the window and never updates at all headless, so the default
/// (world origin, behind and below the thrower) must not be read as an aim. The
/// window-side check lives in [`aim_from_mouse`], which owns the `Window` query.
fn cursor_live(cursor: Vec2) -> bool {
    cursor.length_squared() > 1.0
}

/// The point the arm should launch toward, in the steer model's calibrated frame.
fn steer_target(cursor: Option<Vec2>, from: Vec2) -> Vec2 {
    let rel = cursor.unwrap_or(FALLBACK_AIM) - from;
    crate::ball::NAT_POS + rel
}

/// A scripted press, for a headless run of an interactive scene.
///
/// `GAME_AUTO=3:pick,10:throw` presses E at 3 s of fixed time and F at 10 s;
/// `GAME_AUTO=1` is the default `3:pick,10:throw,17:pick,24:throw`. This is what makes
/// the whole pick → hold → throw → reap loop a regression test rather than something
/// only a person at the window can exercise.
fn auto_schedule() -> Vec<(f32, Action)> {
    let spec = std::env::var("GAME_AUTO").unwrap_or_default();
    if spec.trim().is_empty() || spec.trim() == "0" {
        return Vec::new();
    }
    let list = if spec.trim() == "1" {
        "3:pick,10:throw,17:pick,24:throw".to_string()
    } else {
        spec
    };
    list.split(',')
        .filter_map(|cell| {
            let (t, which) = cell.trim().split_once(':')?;
            Some((
                t.trim().parse::<f32>().ok()?,
                match which.trim() {
                    "pick" | "e" => Action::Pick,
                    "throw" | "f" => Action::Throw,
                    _ => return None,
                },
            ))
        })
        .collect()
}

/// Turn the action keys into the shared [`Command`] enum — the same commands a
/// script's `pick` / `throw` cells produce. Runs after the script / intent
/// command writer and before [`game_step`]; on a press tick it overrides the
/// movement command, because an action is not composed with locomotion.
pub(crate) fn keyboard_action(
    keys: Res<ButtonInput<KeyCode>>,
    script: Option<Res<ScriptResource>>,
    mut walkers: Query<&mut Walker>,
) {
    if script.is_some() {
        return; // the script owns the command
    }
    let action = if keys.pressed(KeyCode::KeyE) {
        Some(Command::Pick)
    } else if keys.pressed(KeyCode::KeyF) {
        Some(Command::Throw { aim: None })
    } else {
        None
    };
    let Some(action) = action else { return };
    for mut walker in &mut walkers {
        walker.command = Some(action);
    }
}

/// The action state machine, one pass per fixed tick.
///
/// It sits between `Input` and `Control` deliberately: the input path (the
/// script cells, or `intent_system` + [`keyboard_action`]) has already written
/// this tick's [`Command`], and the machine has not yet read it, so the clip
/// swap and the one-tick [`Command::Mocap`] launch land on the tick the machine
/// will act on.
pub(crate) fn game_step(
    mut game: ResMut<Game>,
    clips: Res<GameClips>,
    mut ball: ResMut<Ball>,
    mut walkers: Query<&mut Walker>,
    mut scoop: ResMut<PickScoop>,
    mut burst: ResMut<crate::burst::Burst>,
    mut commands: Commands,
    mut events: EventWriter<CharacterPartEvent>,
    parts: Query<&Connectivity>,
    alive: Query<Entity>,
    time: Res<Time<Fixed>>,
    mut schedule: Local<Vec<(f32, Action)>>,
    mut fired: Local<Vec<f32>>,
    mut read_env: Local<bool>,
) {
    let dt = time.delta_secs();
    if !*read_env {
        *schedule = auto_schedule();
        *read_env = true;
    }
    let mode = walkers
        .iter()
        .next()
        .map(|w| w.state.mode)
        .unwrap_or(walker_control::control::LocoMode::Standing);
    let standing = mode == walker_control::control::LocoMode::Standing;
    let in_clip = mode == walker_control::control::LocoMode::Mocap;
    // This tick's command from the input path: `Pick` / `Throw` are the action
    // press; the movement variants are the script / intent command.
    let command = walkers.iter().next().and_then(|w| w.command);

    // --- finish a detach. `handle_unregister_part` runs in `Update`, so the ball
    // entity goes only once its joints (and `Connectivity`) are gone; despawning in
    // the same tick would strand the joint entities.
    if let Some(entity) = game.detaching {
        if parts.get(entity).is_err() {
            if alive.get(entity).is_ok() {
                commands.entity(entity).despawn();
            }
            game.detaching = None;
            ball.withdraw();
            info!("game: the ball is out of the hand");
        }
    }

    // --- the clip ended: grant, or hand the slot back.
    let clip_ended = game.was_mocap && !in_clip && game.detaching.is_none();
    game.was_mocap = in_clip;
    if clip_ended {
        if let Some(action) = game.acting.take() {
            resolve(action, &mut game, &mut ball, &mut scoop);
        }
    }

    // --- a thrown ball is reaped once it is gone (the burst despawns it) or has
    // come to rest, because the hand cannot hold a second ball while the first is
    // still in the world.
    if let Some((entity, settled)) = game.flying {
        let here = alive.get(entity).is_ok();
        let settled_next = if ball.vel.length() < REAP_SPEED {
            settled + 1
        } else {
            0
        };
        if !here || settled_next >= REAP_SETTLE {
            debug!(
                "game: reaped the thrown ball (here {here}, settled {settled_next},                  phase {:?}, {} left)",
                ball.phase, game.snowballs
            );
            if here {
                commands.entity(entity).despawn();
            }
            game.flying = None;
            // The next ball needs a clean slot and a fresh burst latch.
            burst.reset_shot();
            game.refill = game.snowballs > 0;
            if game.snowballs == 0 {
                ball.withdraw();
            }
        } else {
            game.flying = Some((entity, settled_next));
        }
    }

    // --- hand the next ball over, once the body is done with the last action.
    if game.refill
        && game.acting.is_none()
        && game.pending.is_none()
        && game.detaching.is_none()
        && !in_clip
    {
        game.refill = false;
        ball.snow_area = game.carried;
        ball.rearm_for_next_throw();
        info!("game: the next snowball is in hand");
    }

    // --- the launch: wait for the detach, then from a quiet stance swap the clip
    // and write the one-tick `Command::Mocap`. The press itself was this tick's
    // `Command::Pick` / `Command::Throw` from the input path.
    let mut launch = false;
    if let Some(action) = game.pending {
        if game.detaching.is_some() {
            // Wait for the detach; the pick cannot start with a ball in the way.
        } else if in_clip {
            game.pending = None;
        } else if standing {
            let clip = match action {
                Action::Pick => clips.pick.clone(),
                Action::Throw => clips.throw.clone(),
            };
            match clip {
                Some(clip) => {
                    // Which action owns the clip: the pick's dig hand (the env
                    // override still wins, for a mirrored clip) or the pitch's
                    // release steer (the live `mocap_throw_rot`).
                    let kind = match action {
                        Action::Pick => walker_control::control::MocapAction::Pick(
                            walker_control::control::PickSpec {
                                hand: pick_hand(),
                                ..Default::default()
                            },
                        ),
                        Action::Throw => walker_control::control::MocapAction::Pitch(
                            walker_control::control::PitchSpec::default(),
                        ),
                    };
                    for mut walker in &mut walkers {
                        // Read by the machine the moment it enters `LocoMode::Mocap`.
                        walker.config.mocap = Some(clip.clone());
                        walker.config.mocap_action = kind.clone();
                        // The game loads its own clips, so it does not depend on the
                        // `MOCAP_CLIP` gate the scripted scenes use.
                        walker.config.control.mocap_available = true;
                    }
                    game.acting = Some(action);
                    game.pending = None;
                    game.wait = 0.0;
                    launch = true;
                    info!("game: {} clip launched", label(action));
                }
                None => {
                    warn!("game: no {} clip; the action is dropped", label(action));
                    game.pending = None;
                }
            }
        } else {
            game.wait += dt;
            if game.wait > LAUNCH_WAIT {
                info!("game: {} cancelled (never stood still)", label(action));
                game.pending = None;
                game.wait = 0.0;
            }
        }
    }
    if launch {
        // One-tick launch command; the input path writes its own command again
        // on the next tick.
        for mut walker in &mut walkers {
            walker.command = Some(Command::Mocap);
        }
    }

    // --- the presses: the tick's action command (a script cell or the keyboard
    // action system), plus any scripted `GAME_AUTO` ones that are due.
    let mut pressed: Vec<Action> = Vec::new();
    match command {
        Some(Command::Pick) => pressed.push(Action::Pick),
        Some(Command::Throw { aim }) => {
            game.aim = aim;
            pressed.push(Action::Throw);
        }
        _ => {}
    }
    let t = time.elapsed_secs();
    if !schedule.is_empty() {
        if fired.len() < schedule.len() {
            let (at, action) = schedule[fired.len()];
            if t >= at {
                fired.push(t);
                pressed.push(action);
                info!("game: AUTO {} at t={at:.1} s", label(action));
            }
        }
    }
    let busy = game.pending.is_some()
        || game.acting.is_some()
        || game.flying.is_some()
        || game.detaching.is_some();
    for action in pressed {
        let have_clip = match action {
            Action::Pick => clips.pick.is_some(),
            Action::Throw => clips.throw.is_some(),
        };
        if !action_allowed(
            action,
            game.snowballs,
            max_balls(),
            ball.phase,
            busy,
            have_clip,
        ) {
            debug!(
                "game: {} refused (busy {busy}, phase {:?}, {} snowballs)",
                label(action),
                ball.phase,
                game.snowballs
            );
            continue;
        }
        game.pending = Some(action);
        game.wait = 0.0;
        match action {
            Action::Pick => {
                // Only the pick may dig; closing and clearing also stops the pitch
                // wind-up from crediting itself a scoop.
                scoop.window = true;
                scoop.taken = 0.0;
                // The reaching hand must be empty. The count is untouched until
                // the scoop is known.
                if let Some(entity) = ball.entity {
                    if ball.phase == Phase::Held {
                        if let Some(character) = ball.character {
                            events.write(CharacterPartEvent::UnregisterPart {
                                character,
                                part: entity,
                            });
                        }
                        game.detaching = Some(entity);
                    } else {
                        commands.entity(entity).despawn();
                        ball.withdraw();
                    }
                }
                info!("game: picking up ({} snowballs)", game.snowballs);
            }
            Action::Throw => {
                game.snowballs -= 1;
                ball.snow_area = game.carried;
                game.flying = ball.entity.map(|e| (e, 0));
                info!(
                    "game: throwing ({} snowballs left, carrying {:.0} px²)",
                    game.snowballs, ball.snow_area
                );
            }
        }
    }
}

/// Which arm digs: the pickup's acting hand is the right; `SNOW_DIG_HAND=left`
/// switches it for a mirrored clip (the same env the snow layer reads).
fn pick_hand() -> usize {
    if std::env::var("SNOW_DIG_HAND")
        .map(|v| v.trim().eq_ignore_ascii_case("left"))
        .unwrap_or(false)
    {
        0
    } else {
        1
    }
}

fn label(action: Action) -> &'static str {
    match action {
        Action::Pick => "pick",
        Action::Throw => "throw",
    }
}

/// The clip played out: turn the animation into inventory.
fn resolve(action: Action, game: &mut Game, ball: &mut Ball, scoop: &mut PickScoop) {
    match action {
        Action::Pick => {
            scoop.window = false;
            let took = std::mem::take(&mut scoop.taken);
            if took > 0.0 {
                game.snowballs = (game.snowballs + 1).min(max_balls());
                game.carried = took;
                ball.snow_area = took;
                ball.rearm_for_next_throw();
                info!(
                    "game: picked up +{took:.0} px², {} snowball(s)",
                    game.snowballs
                );
            } else if game.snowballs > 0 {
                // Nothing to take, but the bag still has one: put it back.
                ball.snow_area = game.carried;
                ball.rearm_for_next_throw();
                info!("game: the hand found no snow");
            } else {
                ball.withdraw();
                info!("game: the hand found no snow");
            }
        }
        Action::Throw => {
            // Nothing to grant: the reaping of the thrown entity owns the latch
            // reset and the next ball. The recorded aim is spent.
            game.aim = None;
        }
    }
}

/// Aim the held ball: the recorded throw aim (a script's `throw` cell) wins;
/// otherwise the live cursor, and with no cursor the fixed fallback point.
fn aim_from_mouse(
    mouse: Res<MouseWorldPosition>,
    window: Query<&Window, With<PrimaryWindow>>,
    mut ball: ResMut<Ball>,
    mut walkers: Query<&mut Walker>,
    game: Res<Game>,
    world: Res<bevy_vello::integrations::physics::VelloConstraintWorld>,
) {
    let busy = game.acting.is_some() || game.pending.is_some() || game.detaching.is_some();
    let g = world.gravity().length();
    // A recorded aim (from a script's `throw` cell) is authoritative: apply it
    // even while the throw is pending or playing, so the ball target and the
    // release steer are set before the release event.
    if let Some(off) = game.aim {
        let target = ball.centre + off;
        ball.target = Some(target);
        if crate::ball::steer_switch_on() {
            let aim = steer_target(Some(target), ball.centre);
            if let Some(rot) = crate::ball::steer_for(g, aim) {
                for mut walker in &mut walkers {
                    walker.config.control.mocap_throw_rot = rot;
                }
            }
        }
        return;
    }
    if busy || ball.phase != Phase::Held {
        return;
    }
    let forced = std::env::var("GAME_AIM")
        .map(|v| v.trim() == "fix")
        .unwrap_or(false);
    let seen = window
        .iter()
        .next()
        .is_some_and(|w| w.cursor_position().is_some());
    let live = (!forced && seen && cursor_live(mouse.pos)).then(|| cursor_physics(mouse.pos));
    // The ball-side trim wants the real world point; the arm wants the calibrated one.
    ball.target = Some(live.unwrap_or(ball.centre + FALLBACK_AIM));
    if !crate::ball::steer_switch_on() {
        return;
    }
    let target = steer_target(live, ball.centre);
    if let Some(rot) = crate::ball::steer_for(g, target) {
        for mut walker in &mut walkers {
            walker.config.control.mocap_throw_rot = rot;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_throw_needs_a_ball_and_a_free_hand() {
        let clip = true;
        assert!(action_allowed(
            Action::Throw,
            1,
            3,
            Phase::Held,
            false,
            clip
        ));
        assert!(
            !action_allowed(Action::Throw, 0, 3, Phase::Empty, false, clip),
            "empty-handed throws nothing"
        );
        assert!(
            !action_allowed(Action::Throw, 2, 3, Phase::Waiting, false, clip),
            "a ball still on its way to the hand cannot be thrown"
        );
        assert!(
            !action_allowed(Action::Throw, 1, 3, Phase::Held, true, clip),
            "one action at a time"
        );
    }

    #[test]
    fn a_pick_needs_room() {
        assert!(action_allowed(
            Action::Pick,
            0,
            3,
            Phase::Empty,
            false,
            true
        ));
        assert!(action_allowed(Action::Pick, 2, 3, Phase::Held, false, true));
        assert!(
            !action_allowed(Action::Pick, 3, 3, Phase::Held, false, true),
            "the bag is full"
        );
        assert!(
            !action_allowed(Action::Pick, 0, 3, Phase::Empty, false, false),
            "no clip, no action"
        );
    }

    #[test]
    fn the_cursor_flips_into_physics_space() {
        // Bevy world (y up) above the floor -> physics (y down) with a positive y.
        assert_eq!(
            cursor_physics(Vec2::new(300.0, -120.0)),
            Vec2::new(300.0, 120.0)
        );
    }

    #[test]
    fn an_unseen_cursor_is_not_an_aim() {
        assert!(
            !cursor_live(Vec2::ZERO),
            "no pointer reported yet: the origin is not a cursor"
        );
        assert!(cursor_live(Vec2::new(400.0, 200.0)));
        assert!(
            !cursor_live(Vec2::new(0.5, 0.5)),
            "a rounding nudge is not a cursor"
        );
    }

    #[test]
    fn the_fallback_aim_is_the_scripted_scene_relative_line() {
        let at_hand = steer_target(None, Vec2::ZERO);
        assert_eq!(at_hand, crate::ball::NAT_POS + FALLBACK_AIM);
        // The aim follows the thrower, not the world.
        let moved = steer_target(None, Vec2::new(500.0, 0.0));
        assert_eq!(moved, at_hand - Vec2::new(500.0, 0.0));
    }

    #[test]
    fn the_scripted_press_list_parses_and_ignores_junk() {
        // `auto_schedule` reads the env, so drive it through a temp var.
        std::env::set_var("GAME_AUTO", "3:pick, 9 : throw, bogus, 12:x");
        let s = auto_schedule();
        std::env::remove_var("GAME_AUTO");
        assert_eq!(s, vec![(3.0, Action::Pick), (9.0, Action::Throw)]);
        std::env::set_var("GAME_AUTO", "0");
        assert!(auto_schedule().is_empty(), "off");
        std::env::remove_var("GAME_AUTO");
    }

    #[test]
    fn a_cursor_offset_from_the_hand_is_the_same_line_anywhere() {
        let here = Vec2::new(187.0, 91.0);
        let there = Vec2::new(1200.0, 91.0);
        let a = steer_target(Some(here + Vec2::new(300.0, -40.0)), here);
        let b = steer_target(Some(there + Vec2::new(300.0, -40.0)), there);
        assert_eq!(a, b, "the steer model only knows one release point");
    }

    #[derive(Resource, Default)]
    struct Collected(Vec<(u32, u32)>);

    fn collect_hud(mut reader: EventReader<crate::hud::SnowballCount>, mut acc: ResMut<Collected>) {
        for e in reader.read() {
            acc.0.push((e.have, e.max));
        }
    }

    #[test]
    fn publish_hud_sends_only_on_a_change_and_tracks_the_count() {
        // Run as real systems so `publish_hud`'s `Local` diff and the reader's
        // cursor persist across `update()` calls (`run_system_once` resets them).
        let mut app = App::new();
        app.init_resource::<Game>()
            .init_resource::<Collected>()
            .add_event::<crate::hud::SnowballCount>()
            .add_systems(Update, (publish_hud, collect_hud).chain());

        app.update();
        assert_eq!(
            app.world().resource::<Collected>().0,
            vec![(0, max_balls())],
            "the initial state is published once"
        );

        // No change: the next update sends nothing new.
        app.world_mut().resource_mut::<Collected>().0.clear();
        app.update();
        assert!(
            app.world().resource::<Collected>().0.is_empty(),
            "no change, no event"
        );

        // Change the count: exactly one event with the new value.
        app.world_mut().resource_mut::<Game>().snowballs = 2;
        app.update();
        assert_eq!(
            app.world().resource::<Collected>().0,
            vec![(2, max_balls())]
        );
    }
}
