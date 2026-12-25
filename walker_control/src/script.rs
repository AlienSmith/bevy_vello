//! The **command track** — a JSON script that drives the state machine.
//!
//! A script is a flat list of timed cells; the track is a playhead over them.
//! Each tick it hands the machine one [`Command`] (a held move) or `None`
//! (no active command — which is what ends a run and returns the character to
//! standing). The machine ([`crate::control::LocoState`]) decides which
//! controller runs; the track only decides *what is commanded*:
//!
//! ```json
//! { "script": [
//!   { "stand": { "dur": 6.0 } }
//! ] }
//! ```
//!
//! - `stand` — no command for `dur` seconds: the machine sits in Standing.
//! - `move` — hold a plain gait command. `"jump": true` makes it a `Hop`
//!   (the keyboard's direction+W chord); the schema's `dir` is `[x, y]` and
//!   only the x sign is used.
//! - `boost` — hold a **launch** command: the machine runs it through
//!   [`crate::control::LocoMode::BoostStart`] until the *measured* speed
//!   clears the exit threshold.
//! - `jump` — hold the trained vertical-hop intent (`dir = (1, −1)`), which
//!   selects `LocoMode::Jumping` and therefore the loaded jump residual.
//!   `{ "jump": { "dur": 2.0 } }`; optional `"speed"` (default 100).
//! - `pick` — hold the pick-up action key for `dur` seconds: every tick of the
//!   cell is [`Command::Pick`], a press level the game host consumes.
//!   `{ "pick": { "dur": 0.08 } }`.
//! - `throw` — hold the throw action key for `dur` seconds (`Command::Throw`);
//!   optional `"aim": [dx, dy]` is the recorded offset from the ball in hand.
//!   `{ "throw": { "dur": 0.08, "aim": [513.0, 69.0] } }`.
//!
//! The playhead is tick-clocked (plan Law 3): it advances by the fixed-step
//! `dt`, exactly like the walker chain it feeds. A finished track keeps
//! returning `None`, so every run ends parked in Standing.
//!
//! [`cells_to_json`] writes the same shape back out — the keyboard recorder
//! uses it, so a recording replays with `SCRIPT=path.json` unchanged.

use glam::Vec2;
use serde::{Deserialize, Serialize};

use crate::control::Command;

/// A `move` / `boost` cell: dir × speed held for `dur` seconds.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
pub struct MoveArgs {
    /// Travel direction (only `x` matters on this model).
    pub dir: [f32; 2],
    /// Commanded speed magnitude, px/s.
    #[serde(default)]
    pub speed: f32,
    /// Hold duration, seconds.
    pub dur: f32,
    /// Direction + hop: the keyboard's W+A/D chord (`Command::Hop`). Default
    /// false, and omitted from the JSON when false.
    #[serde(default, skip_serializing_if = "is_false")]
    pub jump: bool,
}

/// A `stand` cell: no command, `dur` seconds.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
pub struct StandArgs {
    pub dur: f32,
}

/// A `jump` cell: hold the **PPO jump intent** for `dur` seconds.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
pub struct JumpArgs {
    /// Hold duration, seconds. One stroke + landing window is ~2 s; holding
    /// past `jump_land_hold` makes the expert re-hop (see [`Cell::Jump`]).
    pub dur: f32,
    /// Speed magnitude on the intent (`dir = (1, −1)`, the training command).
    #[serde(default = "default_jump_speed")]
    pub speed: f32,
}

/// The trained harness's jump speed (`walker_ppo`'s `DEFAULT_JUMP_SPEED`).
fn default_jump_speed() -> f32 {
    100.0
}

/// A `mocap` cell: play the loaded mocap clip once (the press starts it; the
/// cell's `dur` is how long the command is held, which should cover the clip).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
pub struct MocapArgs {
    pub dur: f32,
}

/// A `pick` / `throw` cell: the action key held for `dur` seconds.
///
/// The press is a **level**, exactly like the E/F keys: every tick of the cell
/// carries [`Command::Pick`] / [`Command::Throw`]. There are no hold fields —
/// the game does not compose actions (no walking or jumping while throwing).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
pub struct ActionArgs {
    /// Hold duration, seconds.
    pub dur: f32,
    /// Throw only: the aim offset from the ball in hand (`None` = the live
    /// cursor). Omitted from the JSON when absent.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aim: Option<[f32; 2]>,
}

/// `skip_serializing_if` helper: omit a `false` field from the written JSON.
fn is_false(b: &bool) -> bool {
    !*b
}

/// One script cell. Externally tagged, matching the harness's existing
/// `command.rs` style: `{ "stand": { .. } }`.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Cell {
    /// No command: the machine stands (and ends any prior move command).
    Stand(StandArgs),
    Move(MoveArgs),
    /// A move that launches through BoostStart (the `boost` verb).
    Boost(MoveArgs),
    /// An in-place vertical hop (the `jump` verb).
    ///
    /// Emits [`Command::Jump`] — `dir = (1, −1)`, the **same intent
    /// `walker_ppo` trains on**. That matters: the FSM routes `Command::Hop`
    /// to `LocoMode::Jump` (the authored stroke) but `Command::Jump` to
    /// `LocoMode::Jumping`, and only **Jumping** consults
    /// `WalkerConfig::jump_residual`. A plain `Command::jump()` (a `Hop` with
    /// no travel) would therefore silently replay the pure expert and never
    /// run a loaded checkpoint.
    Jump(JumpArgs),
    /// Play the loaded mocap clip once (`{ "mocap": { "dur": 6.0 } }`).
    Mocap(MocapArgs),
    /// Hold the pick-up action key (`Command::Pick`, a press level).
    Pick(ActionArgs),
    /// Hold the throw action key (`Command::Throw`), with an optional recorded
    /// aim offset.
    Throw(ActionArgs),
}

impl Cell {
    /// How long the playhead dwells on this cell.
    pub fn dur(&self) -> f32 {
        match self {
            Cell::Stand(a) => a.dur,
            Cell::Move(a) | Cell::Boost(a) => a.dur,
            Cell::Jump(a) => a.dur,
            Cell::Mocap(a) => a.dur,
            Cell::Pick(a) | Cell::Throw(a) => a.dur,
        }
    }

    /// The command this cell holds while active (`None` = no command).
    pub fn command(&self) -> Option<Command> {
        match self {
            Cell::Stand(_) => None,
            Cell::Move(a) => Some(if a.jump {
                Command::Hop {
                    dir: a.dir[0],
                    speed: a.speed,
                }
            } else {
                Command::Walk {
                    dir: a.dir[0],
                    speed: a.speed,
                }
            }),
            Cell::Boost(a) => Some(if a.jump {
                Command::Hop {
                    dir: a.dir[0],
                    speed: a.speed,
                }
            } else {
                Command::Boost {
                    dir: a.dir[0],
                    speed: a.speed,
                }
            }),
            Cell::Jump(a) => Some(Command::jump_vertical(a.speed)),
            Cell::Mocap(_) => Some(Command::mocap_clip()),
            Cell::Pick(_) => Some(Command::Pick),
            Cell::Throw(a) => Some(Command::Throw {
                aim: a.aim.map(|v| Vec2::new(v[0], v[1])),
            }),
        }
    }

    /// Kind label (for logs/telemetry symmetry with the old harness).
    pub fn kind(&self) -> &'static str {
        match self {
            Cell::Stand(_) => "stand",
            Cell::Move(_) => "move",
            Cell::Boost(_) => "boost",
            Cell::Jump(_) => "jump",
            Cell::Mocap(_) => "mocap",
            Cell::Pick(_) => "pick",
            Cell::Throw(_) => "throw",
        }
    }
}

/// The parsed file shape: `{ "script": [ ... ] }`.
#[derive(Debug, Clone, PartialEq, Deserialize, Serialize)]
pub struct ScriptFile {
    pub script: Vec<Cell>,
}

/// Write cells back out in the script file shape (`{ "script": [ ... ] }`).
/// The keyboard recorder uses this, so a recording replays with
/// `SCRIPT=path.json` unchanged.
pub fn cells_to_json(cells: &[Cell]) -> Result<String, String> {
    serde_json::to_string_pretty(&ScriptFile {
        script: cells.to_vec(),
    })
    .map_err(|e| format!("serialize failed: {e}"))
}

/// The playhead: an ordered [`Cell`] list plus the active index and the tick
/// count spent in it. Lives as a Bevy resource; the harness system advances it
/// once per fixed tick and writes the active command onto every
/// [`crate::walker::Walker`] — exactly like keyboard intent, but scripted, so
/// runs are deterministic and replayable.
///
/// A cell of `dur` seconds covers `ceil(dur · rate)` ticks, where `rate` is
/// derived from the first non-zero `dt` the track sees. Rollover is an
/// **integer** tick count, not a float time accumulator, so `1/90`-second
/// boundaries never drift with float rounding.
#[derive(Debug, Clone, Default)]
pub struct ScriptTrack {
    cells: Vec<Cell>,
    index: usize,
    ticks_in_cell: u64,
    ticks_per_sec: u64,
}

impl ScriptTrack {
    /// Parse a JSON track from a file. Keeps the path in the error so the
    /// harness can print the reason without re-reading.
    pub fn from_path(path: &str) -> Result<Self, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        Self::from_json(&text).map_err(|e| format!("{path}: {e}"))
    }

    /// Parse from JSON text (unit-testable without a filesystem).
    pub fn from_json(text: &str) -> Result<Self, String> {
        let file: ScriptFile =
            serde_json::from_str(text).map_err(|e| format!("parse failed: {e}"))?;
        if file.script.is_empty() {
            return Err("script is empty".to_string());
        }
        Ok(Self::from_cells(file.script))
    }

    /// A track from already-built cells (tests, future AI planners).
    pub fn from_cells(cells: Vec<Cell>) -> Self {
        Self {
            cells,
            index: 0,
            ticks_in_cell: 0,
            ticks_per_sec: 0,
        }
    }

    pub fn done(&self) -> bool {
        self.index >= self.cells.len()
    }

    /// The active cell's command *before* advancing (idempotent read).
    pub fn peek(&self) -> Option<Command> {
        self.cells.get(self.index).and_then(|c| c.command())
    }

    /// The active cell's kind label (`"done"` after the script finishes).
    pub fn kind(&self) -> &'static str {
        self.cells
            .get(self.index)
            .map(|c| c.kind())
            .unwrap_or("done")
    }

    /// Advance the playhead by one fixed tick of `dt` and return the command
    /// to hold this tick. The command returned is the cell that was active
    /// *during* this tick; rollover happens after it, so a cell of `dur`
    /// seconds covers `ceil(dur · rate)` ticks. When the script finishes,
    /// every further tick returns `None` — the "command end" that parks the
    /// machine in Standing.
    pub fn tick(&mut self, dt: f32) -> Option<Command> {
        if dt <= 0.0 {
            return self.peek();
        }
        // Learn the tick rate from the first real tick (the fixed clock is
        // constant, so one measurement is exact).
        if self.ticks_per_sec == 0 {
            self.ticks_per_sec = (1.0 / dt).round().max(1.0) as u64;
        }
        // Rollover on ENTRY: this tick belongs to the cell that still has
        // room for it. A cell of `dur` s covers exactly `ceil(dur·rate)`
        // ticks; a zero-dur cell is instantaneous (occupies no tick, so it
        // can never leak a phantom one).
        let mut budget = self.ticks_in_cell + 1;
        while !self.done() {
            let span = self.span_ticks(self.index);
            if budget <= span {
                break;
            }
            budget -= span;
            self.index += 1;
        }
        self.ticks_in_cell = if self.done() { 0 } else { budget };
        self.peek()
    }

    /// Cell `index`'s span in ticks: `ceil(dur · rate)`.
    fn span_ticks(&self, index: usize) -> u64 {
        (self.cells[index].dur() * self.ticks_per_sec as f32)
            .ceil()
            .max(0.0) as u64
    }

    /// Rewind to the first cell (used between harness cells / replays).
    pub fn rewind(&mut self) {
        self.index = 0;
        self.ticks_in_cell = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
        "script": [
            { "boost": { "dir": [1.0, 0.0], "speed": 120.0, "dur": 2.0 } },
            { "stand": { "dur": 1.0 } },
            { "move":  { "dir": [-1.0, 0.0], "speed": 90.0, "dur": 4.0 } }
        ]
    }"#;

    #[test]
    fn the_jump_cell_holds_the_ppo_jump_intent() {
        // The `jump` verb must emit the *trained* intent (`dir = (1, −1)`),
        // because only `is_jump()` reaches `LocoMode::Jumping`, the one mode
        // that consults the loaded jump residual. `plans/jump_script.json`
        // uses exactly this shape.
        let t = ScriptTrack::from_json(r#"{ "script": [ { "jump": { "dur": 0.8 } } ] }"#)
            .expect("jump script parses");
        assert_eq!(t.cells.len(), 1);
        let c = t.cells[0].command().expect("jump emits a command");
        assert!(c.is_jump(), "the trained vertical jump intent");
        assert!(!c.is_hop(), "not the authored-hop variant");
        assert!(!c.is_boost(), "a hop is not a horizontal launch");
        assert_eq!(c.vx(), 100.0, "default jump speed on the intent");
        assert_eq!(c.dir(), Vec2::new(1.0, -1.0), "the trained encoding");
        assert_eq!(t.cells[0].kind(), "jump");
        assert!((t.cells[0].dur() - 0.8).abs() < 1e-6);
    }

    #[test]
    fn a_move_with_jump_is_a_hop() {
        let t = ScriptTrack::from_json(
            r#"{ "script": [ { "move": { "dir": [1.0, 0.0], "speed": 120.0, "dur": 0.5, "jump": true } } ] }"#,
        )
        .expect("jump-on-move parses");
        let c = t.cells[0].command().expect("move emits a command");
        assert_eq!(
            c,
            Command::Hop {
                dir: 1.0,
                speed: 120.0
            },
            "the keyboard's direction+W chord"
        );
        assert!(
            !c.is_jump(),
            "a direction-held hop is not the vertical intent"
        );
    }

    #[test]
    fn pick_and_throw_cells_are_action_presses() {
        let t = ScriptTrack::from_json(
            r#"{ "script": [
                { "pick": { "dur": 0.08 } },
                { "throw": { "dur": 0.12, "aim": [513.0, 69.0] } },
                { "throw": { "dur": 0.05 } }
            ] }"#,
        )
        .expect("action cells parse");
        assert_eq!(t.cells.len(), 3);
        assert_eq!(t.cells[0].command(), Some(Command::Pick));
        assert_eq!(t.cells[0].kind(), "pick");
        assert!((t.cells[0].dur() - 0.08).abs() < 1e-6);
        assert_eq!(
            t.cells[1].command(),
            Some(Command::Throw {
                aim: Some(Vec2::new(513.0, 69.0))
            })
        );
        assert_eq!(t.cells[1].kind(), "throw");
        assert_eq!(
            t.cells[2].command(),
            Some(Command::Throw { aim: None }),
            "no aim is the live cursor"
        );
    }

    #[test]
    fn cells_round_trip_through_json() {
        let cells = vec![
            Cell::Stand(StandArgs { dur: 0.5 }),
            Cell::Move(MoveArgs {
                dir: [1.0, 0.0],
                speed: 120.0,
                dur: 1.0,
                jump: false,
            }),
            Cell::Boost(MoveArgs {
                dir: [-1.0, 0.0],
                speed: 120.0,
                dur: 0.4,
                jump: false,
            }),
            Cell::Move(MoveArgs {
                dir: [1.0, 0.0],
                speed: 120.0,
                dur: 0.3,
                jump: true,
            }),
            Cell::Jump(JumpArgs {
                dur: 0.2,
                speed: 100.0,
            }),
            Cell::Mocap(MocapArgs { dur: 2.0 }),
            Cell::Pick(ActionArgs {
                dur: 0.05,
                aim: None,
            }),
            Cell::Throw(ActionArgs {
                dur: 0.05,
                aim: Some([513.0, 69.0]),
            }),
        ];
        let text = cells_to_json(&cells).expect("serialize");
        let t = ScriptTrack::from_json(&text).expect("parse back");
        assert_eq!(t.cells, cells, "recorded and parsed cells are identical");
    }

    #[test]
    fn a_jump_cell_takes_an_optional_speed() {
        let t = ScriptTrack::from_json(
            r#"{ "script": [ { "jump": { "dur": 1.0, "speed": 70.0 } } ] }"#,
        )
        .expect("speed override parses");
        assert_eq!(t.cells[0].command().expect("command").vx(), 70.0);
    }

    #[test]
    fn json_tracks_the_three_cell_kinds() {
        let t = ScriptTrack::from_json(SAMPLE).expect("sample parses");
        assert_eq!(t.cells.len(), 3);
        assert!(matches!(t.cells[0], Cell::Boost(_)));
        assert!(matches!(t.cells[1], Cell::Stand(_)));
        assert_eq!(t.cells[1].command(), None, "stand means no command");
        assert_eq!(
            t.cells[2].command(),
            Some(Command::Walk {
                dir: -1.0,
                speed: 90.0
            })
        );
    }

    #[test]
    fn the_boost_cell_holds_a_boost_command() {
        let t = ScriptTrack::from_json(SAMPLE).unwrap();
        let c = t.cells[0].command().unwrap();
        assert!(c.is_boost());
        assert_eq!(c.vx(), 120.0);
    }

    #[test]
    fn a_standing_script_is_the_only_sane_default_today() {
        // Only StandingCtrl is implemented; a stand-only track must simply
        // never produce a command, in any length of run.
        let mut t =
            ScriptTrack::from_json(r#"{ "script": [ { "stand": { "dur": 10.0 } } ] }"#).unwrap();
        for _ in 0..900 {
            assert_eq!(t.tick(1.0 / 90.0), None);
        }
    }

    #[test]
    fn playhead_advances_by_dur_then_goes_quiet() {
        let mut t = ScriptTrack::from_json(SAMPLE).unwrap();
        let dt = 1.0 / 90.0;
        // Boost cell: 2 s ⇒ exactly 180 held ticks.
        for _ in 0..180 {
            assert_eq!(
                t.tick(dt).map(|c| c.is_boost()),
                Some(true),
                "boost held for its full duration"
            );
        }
        // Stand cell: 1 s of None.
        for _ in 0..90 {
            assert_eq!(t.tick(dt), None, "stand means no command");
        }
        // Move cell: 4 s of a plain move.
        for _ in 0..360 {
            let c = t.tick(dt).expect("move active");
            assert!(!c.is_boost());
            assert_eq!(c.vx(), -90.0);
        }
        // Finished: quiet forever (the command-end that parks Standing).
        for _ in 0..90 {
            assert_eq!(t.tick(dt), None);
        }
        assert!(t.done());
    }

    #[test]
    fn zero_dur_cells_are_instantaneous() {
        let mut t = ScriptTrack::from_cells(vec![
            Cell::Stand(StandArgs { dur: 0.0 }),
            Cell::Move(MoveArgs {
                dir: [1.0, 0.0],
                speed: 50.0,
                dur: 1.0,
                jump: false,
            }),
        ]);
        // A zero-dur stand occupies no tick: the move owns the very first one.
        for _ in 0..90 {
            let c = t.tick(1.0 / 90.0).expect("move is active");
            assert_eq!(c.speed(), 50.0);
        }
        // Then the playhead finishes and never looks back.
        assert_eq!(t.tick(1.0 / 90.0), None);
    }

    #[test]
    fn empty_or_broken_scripts_are_rejected() {
        assert!(ScriptTrack::from_json(r#"{ "script": [] }"#).is_err());
        assert!(ScriptTrack::from_json(r#"{ "script": [ { "flee": {} } ] }"#).is_err());
    }

    #[test]
    fn speed_defaults_to_zero_when_omitted() {
        let t = ScriptTrack::from_json(
            r#"{ "script": [ { "move": { "dir": [1.0, 0.0], "dur": 1.0 } } ] }"#,
        )
        .unwrap();
        assert_eq!(t.cells[0].command().unwrap().speed(), 0.0);
    }

    #[test]
    fn rewind_replays_the_track() {
        let mut t = ScriptTrack::from_json(SAMPLE).unwrap();
        // 2 s + 1 s + 4 s = 630 ticks, +1 until the playhead flips to done
        // (rollover happens on the next tick's entry).
        for _ in 0..631 {
            t.tick(1.0 / 90.0);
        }
        assert!(t.done());
        t.rewind();
        assert_eq!(t.tick(1.0 / 90.0).map(|c| c.is_boost()), Some(true));
    }
}
