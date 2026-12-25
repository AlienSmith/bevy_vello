# Record the keyboard into a script, and replay it

Status: design draft (not implemented).

The game scene (`GAME=1`) is the one place the walker is driven by the keyboard:
A/D walk, W jump, Shift boost, E pick, F throw. This plan records such a
keyboard session into the **existing** `SCRIPT` timeline format and replays it
through the same command path, so a play session becomes a reproducible script
with no extra runner.

## 1. Goal

- `RECORD=path.json` in the game scene writes the keyboard session as a script
  in the current `SCRIPT` format.
- `SCRIPT=path.json` replays it; the four actions — walk, jump, pick, throw —
  all survive the round trip.
- The script gains the `pick` and `throw` actions (and `jump` on a move, the
  keyboard's direction+W chord), without changing any existing script.
- **`Command` becomes an enum** that carries the data in each variant, with
  `Pick` and `Throw` as variants. Keyboard and script both produce the same
  `Command`; the state machine still consumes it.

## 2. What exists today

- [`Command`](../walker_control/src/control/command.rs:8) is a **struct** — a
  flag bag: `dir: Vec2`, `speed: f32`, `boost: bool`, `jump: bool`, `mocap: bool`.
  There is no pick/throw field. `mocap` only means "play the clip configured on
  the walker once".
- The pick/throw distinction is the separate
  [`MocapAction`](../walker_control/src/control/mocap/action.rs:33) enum
  (`Clip | Pick(PickSpec) | Pitch(PitchSpec)`), on `WalkerConfig::mocap_action`;
  [`control_stage`](../walker_control/src/walker.rs:409) reads it when the
  machine enters `LocoMode::Mocap`.
- The keyboard path is [`keyboard_intent`](../walker_qa/src/main.rs:1225)
  (`Update`) → [`WalkerIntent`](../walker_control/src/plugin.rs:103) →
  [`intent_system`](../walker_control/src/plugin.rs:224) (`FixedUpdate`) →
  `Command`. **`WalkerIntent` stays exactly as it is.** The E/F press never takes
  that route: [`game_step`](../walker_qa/src/game.rs:316) reads
  `keys.pressed(KeyE / KeyF)` directly, queues `game.pending`, and on a quiet
  stance swaps `walker.config.mocap` / `mocap_action` and raises a one-tick
  `mocap` pulse through the intent.
- The script is a playhead over timed cells: [`Cell`](../walker_control/src/script.rs:81)
  (`stand`, `move`, `boost`, `jump`, `mocap`), ticked by
  [`ScriptTrack::tick`](../walker_control/src/script.rs:222) and written onto
  `Walker::command` by [`script_system`](../walker_control/src/plugin.rs:208).
  While a [`ScriptResource`](../walker_control/src/plugin.rs:147) exists,
  `intent_system` is inert — the script is the only command source.
- Three gaps block a faithful script:
  1. `Command` cannot say pick or throw, so the game reads the keys itself and
     a scripted run cannot start a game action at all (its launch pulse goes
     through the intent, which `intent_system` ignores under a script).
  2. `pick` and `throw` are not script cells.
  3. A direction held **with** jump (`Command.jump` plus `is_move`) has no cell:
     `move`/`boost` both force `jump: false`.

## 3. `Command` becomes an enum

An action is one thing, never a combination: the game has no "throw while
jumping". An enum with the data in each variant says that in the type, and lets
keyboard and script produce the same value.

```rust
// walker_control/src/control/command.rs

/// One command: what the input asks the walker to do on this tick.
///
/// An enum, not a flag bag: a command is exactly one action. There is no
/// "throw while jumping" — a pick or a throw is its own command, and the state
/// machine treats it as `no locomotion` (the body brakes / stands while the
/// host starts the clip).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum Command {
    /// No command: the machine returns to standing.
    #[default]
    Idle,
    /// Hold a plain horizontal gait move. `dir` is the x sign (−1 / 0 / +1),
    /// `speed` px/s.
    Walk { dir: f32, speed: f32 },
    /// A move that launches through `BoostStart` (the `boost` verb).
    Boost { dir: f32, speed: f32 },
    /// The authored hop: jump held with a direction, or in place
    /// (`dir: 0.0, speed: 0.0` is the old `Command::jump()`).
    Hop { dir: f32, speed: f32 },
    /// The trained vertical jump intent (`dir` is `(1, −1)` by definition;
    /// only `Jumping` consults the jump residual).
    Jump { speed: f32 },
    /// Play the configured mocap clip once (the host sets clip + action before
    /// the launch tick).
    Mocap,
    /// Pick-up action key held this tick. A **press level**, not a launch: the
    /// host decides when the body is quiet enough and starts the clip.
    Pick,
    /// Throw action key held this tick. `aim` is the recorded offset from the
    /// ball in hand; `None` means the live cursor.
    Throw { aim: Option<Vec2> },
}
```

`WalkerIntent` is **not** changed (see §4.1): it remains the keyboard movement
struct. `intent_system` maps it to `Command` with a pure helper:

```rust
// walker_control/src/plugin.rs

fn command_from_intent(i: &WalkerIntent) -> Option<Command> {
    if !(i.dir.length() > 0.0 || i.speed > 0.0 || i.jump || i.mocap) {
        return None;
    }
    Some(if i.mocap {
        Command::Mocap
    } else if i.dir.y < -0.5 {
        Command::Jump { speed: i.speed }
    } else if i.jump {
        Command::Hop { dir: i.dir.x, speed: i.speed }
    } else if i.boost {
        Command::Boost { dir: i.dir.x, speed: i.speed }
    } else {
        Command::Walk { dir: i.dir.x, speed: i.speed }
    })
}
```

The old constructors stay, now returning variants:
`walk(speed)` → `Walk { dir: speed.signum(), speed }`, `boost(speed)` →
`Boost`, `jump()` → `Hop { dir: 0.0, speed: 0.0 }`, `jump_vertical(speed)` →
`Jump { speed }`, `mocap_clip()` → `Mocap`. `Command::default()` is `Idle`.

### 3.1 The walker's side (behaviour-preserving)

The controllers and the machine read the command through accessors that
reproduce the old fields exactly, so the only edits are mechanical:

| old read | new |
|---|---|
| `cmd.vx()` | unchanged (`Walk`/`Boost`/`Hop` = `dir·speed`, `Jump` = `speed`, else `0`) |
| `cmd.is_move(threshold)` | unchanged (`vx().abs() > threshold`) |
| `c.jump` (authored hop flag) | `c.is_hop()` |
| `c.is_jump()` (vertical intent) | unchanged (`matches!(c, Command::Jump { .. })`) |
| `c.boost` | `c.is_boost()` |
| `c.mocap` | `c.is_mocap()` |
| `cmd.dir` / `cmd.speed` in the learned and jump-residual observations | `cmd.dir()` / `cmd.speed()` (`Jump` reports `(1, −1)`; `Idle`/`Mocap`/`Pick`/`Throw` report zero) |
| `decide` arms | match the variants: `Idle` filtered to `None`; `Pick`/`Throw` are not active (stand/brake); `Hop`/`Mocap` active; `Boost`/`Hop`/`Jump` arms as today |

Two consequences to keep in mind:

- `Pick` and `Throw` are **not** locomotion, so a press while walking lets the
  gait brake to standing (`(Walking, None) if v_hip > stop` keeps the gait to
  brake, then `(_, None) => Standing`). The action then launches from standing —
  the game's existing launch rule. That is the no-composition rule in action.
- `Mocap` is the launch signal, exactly the old `mocap: bool`: rising edge from
  `Standing`, a held command after the clip stands (no retrigger).

## 4. Script extension (`walker_control::script`)

### 4.1 Cells

`Cell` gains `Pick(ActionArgs)` and `Throw(ActionArgs)`, and
[`MoveArgs`](../walker_control/src/script.rs:38) gains an optional `jump`
(default `false`). The action cells carry only their own data — there are no
hold fields, because there is no composition:

```json
{
  "script": [
    { "stand": { "dur": 1.0 } },
    { "move": { "dir": [1.0, 0.0], "speed": 120.0, "dur": 2.4 } },
    { "move": { "dir": [1.0, 0.0], "speed": 120.0, "dur": 0.35, "jump": true } },
    { "stand": { "dur": 0.6 } },
    { "pick": { "dur": 0.08 } },
    { "stand": { "dur": 1.9 } },
    { "throw": { "dur": 0.08, "aim": [513.0, 69.0] } },
    { "stand": { "dur": 1.6 } }
  ]
}
```

Rules:

- `Cell::command()` returns the enum directly:
  `Stand` → `None`; `Move` → `Walk { dir: a.dir[0], speed }` (or `Hop { .. }`
  when `jump`); `Boost` → `Boost { .. }`; `Jump` → `Jump { speed }`;
  `Mocap` → `Mocap`; `Pick` → `Pick`; `Throw` → `Throw { aim: a.aim.map(Vec2) }`.
- `pick` / `throw` are **press levels**: every tick of the cell is
  `Command::Pick` / `Command::Throw`. The game's
  [`action_allowed`](../walker_qa/src/game.rs:237) already refuses while busy or
  pending, so a held key retriggers after a clip exactly as it does with the
  keyboard, and a tap costs one action.
- `ActionArgs { dur: f32, aim: Option<[f32; 2]> }` — `aim` is optional and only
  meaningful on `throw` (the offset from the ball in hand, the units
  [`FALLBACK_AIM`](../walker_qa/src/game.rs:80) uses). It is skipped when
  absent.
- `MoveArgs` stays `{ dir: [f32; 2], speed, dur }` (schema unchanged); the enum
  uses `dir[0]` as the x sign. `MoveArgs.jump` lets `move` hold a direction with
  jump — the keyboard's W+A/D chord, which records as `move { jump: true }` with
  boost suppressed, matching `keyboard_intent`.
- Both E and F held on the same tick: the recorder emits `pick` (pick wins,
  which is also the order [`game_step`](../walker_qa/src/game.rs:502) processes
  two simultaneous presses).
- `ScriptTrack::tick` keeps its signature.

### 4.2 Keyboard state → cell

The recorder maps the resolved `Command` (not raw keys) back to a cell:

| command from the input chain | cell |
|---|---|
| `Idle` / no command | `stand` |
| `Walk { dir, speed }` | `move` (speed 120) |
| `Boost { dir, speed }` | `boost` (speed 120) |
| `Hop { dir, speed }` | `move` with `jump: true` |
| `Jump { speed }` | `jump` (speed 100) |
| `Pick` | `pick` |
| `Throw { aim }` | `throw` with `aim` |

Consecutive ticks with the same cell and data merge into one cell; the cell
duration is `ticks / 90`, nudged so `ceil(dur · 90) == ticks` on playback.

## 5. Game path (`walker_qa`)

### 5.1 Keyboard actions become `Command`

A small fixed-tick system sits right after `WalkerControlSet::Input` and before
`game_step`:

- when `SCRIPT` is set it is a no-op (the script owns the command);
- else it reads `KeyE` / `KeyF` and, when pressed, writes the action command
  onto the walkers: `Command::Pick`, or `Command::Throw { aim: None }` (the live
  cursor aims). When no action key is pressed it writes nothing, so the
  `intent_system` movement command stands.

So both input paths now end at the same `Command` enum: `intent_system` builds
the movement variants from the unchanged `WalkerIntent`; this system builds the
action variants from the keys; the script builds them from cells.

### 5.2 `game_step` reads the command

- The press comes from the tick's `walker.command`: `Command::Pick` →
  `Action::Pick`; `Command::Throw { aim }` → `Action::Throw` (and `game.aim =
  aim`). The `ButtonInput` query goes away. The press goes into the **same**
  `pressed` / `pending` queue, so launch-on-standing, the 2 s cancel, the clip
  swap, the scoop window, the ball detach and the throw release are untouched.
- The launch tick writes `walker.command = Some(Command::Mocap)` directly for
  both paths (the config swap and the command land in the same tick, so the
  machine enters `LocoMode::Mocap` on that tick). This replaces the one-tick
  `intent.mocap` pulse and the `arming` flag; the next tick the input systems
  write the normal command again. `GAME_AUTO` presses still call the same launch
  path.
- While a script is loaded, `script_system` is the only movement writer, so the
  game naturally sees only the script's action; the E/F keys are ignored.

### 5.3 The recorded throw aim

- `Game` gains `aim: Option<Vec2>` — the recorded throw offset, `None` = the
  live cursor. `game_step` sets it from `Command::Throw { aim }`; `resolve`
  clears it when the throw ends.
- [`aim_from_mouse`](../walker_qa/src/game.rs:615) applies a recorded aim even
  while a throw is pending or playing: `ball.target = Some(ball.centre + aim)`
  and `steer_target(Some(ball.centre + aim), ball.centre)` for
  `mocap_throw_rot`. With `aim: None` it keeps the existing cursor /
  `GAME_AIM=fix` behaviour.

## 6. Recorder (`walker_qa::record`)

New module + plugin, enabled by `RECORD=path.json` (recording is off when
`SCRIPT` is set — that is a replay, not a session).

- A fixed-tick sampler placed right after the input chain (so it sees the
  resolved `Command`, before `game_step` writes the launch `Mocap`) reads
  `walker.command`, maps it to the cell table in §4.2, and appends to the last
  cell or opens a new one.
- When the command is `Command::Throw { .. }`, the throw cell captures the aim
  offset `ball.target − ball.centre` (the previous tick's value; `aim_from_mouse`
  runs `.after(game_step)` and `ball.target` is set while a ball is held).
- Flush writes `{ "script": [ ... ] }` to `RECORD`, on the telemetry cadence
  (so a window closed by hand keeps the session up to the last flush) and on
  `AppExit` (like [`flush_on_exit`](../walker_qa/src/ball.rs:1142)).
- The JSON writer lives beside the format: `Serialize` on the cell types plus
  `cells_to_json` in [`script.rs`](../walker_control/src/script.rs:1), since
  `serde_json` is already a `walker_control` dependency. The writer verifies
  `ceil(dur · rate) == ticks` and nudges down a microsecond when float rounding
  would add a tick.

Replay is the existing path: `SCRIPT=path.json` with the same scene env
(`GAME=1 BALL=1 SNOW=1 MAP=...`). [`script_exit`](../walker_qa/src/main.rs:1188)
already closes the app when the track ends; `GAME_AUTO` must not be combined
with a replayed script.

## 7. Code map

| file | change |
|---|---|
| [`walker_control/src/control/command.rs`](../walker_control/src/control/command.rs:8) | `Command` enum with the data in each variant; accessors (`vx`, `is_move`, `is_hop`, `is_jump`, `is_boost`, `is_mocap`, `dir`, `speed`); constructors return variants |
| [`walker_control/src/plugin.rs`](../walker_control/src/plugin.rs:103) | `WalkerIntent` untouched; `intent_system` uses `command_from_intent` |
| [`walker_control/src/control/machine.rs`](../walker_control/src/control/machine.rs:517) | variant matches and accessor reads only; behaviour identical |
| [`walker_control/src/walker.rs`](../walker_control/src/walker.rs:183) | `set_command` builds a variant; `c.jump` / `c.mocap` reads become accessors |
| [`walker_control/src/learned.rs`](../walker_control/src/learned.rs:239), [`jump_residual.rs`](../walker_control/src/jump_residual.rs:307), [`kinematic.rs`](../walker_control/src/kinematic.rs:154) | `cmd.dir` / `cmd.speed` reads become accessors |
| [`walker_control/src/telemetry.rs`](../walker_control/src/telemetry.rs:352), [`walk.rs`](../walker_control/src/control/walk.rs:420), [`boost.rs`](../walker_control/src/control/boost.rs:95), [`airborne.rs`](../walker_control/src/control/airborne.rs:175) | unchanged (`vx()` only) except test literals |
| [`walker_control/src/script.rs`](../walker_control/src/script.rs:1) | `Pick`/`Throw` cells, `ActionArgs` (dur + aim), `MoveArgs::jump`, `Cell::command()` returns `Command`, `Serialize` + `cells_to_json`, tests |
| [`walker_qa/src/main.rs`](../walker_qa/src/main.rs:315) | `mod record;`, register the recorder, document `RECORD` |
| [`walker_qa/src/game.rs`](../walker_qa/src/game.rs:316) | `keyboard_action` (keys → `Command`); `game_step` reads `Command` and writes `Command::Mocap` on the launch tick; `Game.aim` in `aim_from_mouse` |
| [`walker_qa/src/record.rs`](../walker_qa/src/record.rs) (new) | recorder resource, sampler from `walker.command`, throw-aim capture, flush/exit writer |
| [`tools/physics-qa/run_game_scene.sh`](../tools/physics-qa/run_game_scene.sh:1) | header usage for `RECORD=` / replay |

## 8. Order of work

1. `command.rs`: the enum + accessors + constructors. `plugin.rs`: `command_from_intent`
   (`WalkerIntent` unchanged). `machine.rs` / `walker.rs` / `learned.rs` /
   `jump_residual.rs` / `kinematic.rs`: mechanical reads and test literals;
   `cargo test -p walker_control` must show identical behaviour.
2. `script.rs`: `Pick`/`Throw` cells, `ActionArgs`, `MoveArgs::jump`,
   `Cell::command()` returning the enum, `Serialize` + `cells_to_json`, tests
   (parse, command mapping, press only on action cells, tick-exact durations at
   90 Hz).
3. `walker_qa`: `keyboard_action`, `game_step` reading `Command` and writing
   `Command::Mocap` on launch, `Game.aim` in `aim_from_mouse`.
4. `record.rs`: sampler + run-length cells + aim capture + flush; pure tests for
   compression and for **command stream → cells → JSON → parse → tick**
   reproducing the same per-tick `Command`s.
5. Header/README usage; then a real session: record on `flat`/`slope_stairs`,
   replay headless and compare the pick/throw log lines and the CSV.

## 9. Risks and limits

- The launch `Command::Mocap` is written directly by `game_step` for both paths;
  the keyboard launch lands on the same tick the config is swapped (the old
  pulse through the intent landed one tick later). Replay matches the recording
  because both use this path.
- A held action key (or a long `pick`/`throw` cell) is a level: the game's
  `action_allowed` decides whether a second action may start, exactly as today.
- `keyboard_intent` runs in `Update`, the machine in `FixedUpdate`; the sampler
  reads the resolved command at the fixed tick, i.e. exactly what `control_stage`
  consumes. A key edge lands on the next fixed tick, not mid-tick.
- Replay reproduces the input timeline, not the world: same map, rig, clips and
  tuning give the same run; a different map or knob set diverges by design.
