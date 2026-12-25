//! `RECORD=path.json`: record the keyboard session as a script.
//!
//! The recorder samples the **resolved [`Command`]** each fixed tick — after
//! the input path (`intent_system` / [`crate::game::keyboard_action`], or the
//! script's cells) wrote it and before [`crate::game::game_step`] turns an
//! action into a clip launch. Runs of the same command merge into one script
//! cell (`stand`, `move`, `boost`, `move { jump: true }`, `jump`, `pick`,
//! `throw`), written in the same JSON shape `SCRIPT=path.json` reads, so a
//! recording replays unchanged.
//!
//! A `throw` cell also carries the aim offset (`ball.target − ball.centre`) at
//! the press, so a replay lands where the live session did.

use bevy::prelude::*;
use bevy::time::Fixed;
use walker_control::control::Command;
use walker_control::script::{
    cells_to_json, ActionArgs, Cell, JumpArgs, MocapArgs, MoveArgs, StandArgs,
};
use walker_control::walker::Walker;

use crate::ball::Ball;

/// Flush cadence: rewrite the file every this many sampled ticks (~1 s at
/// 90 Hz), so a window closed by hand keeps the session up to the last flush.
const FLUSH_EVERY_TICKS: u64 = 90;

fn record_path() -> Option<String> {
    std::env::var("RECORD")
        .ok()
        .map(|p| p.trim().to_string())
        .filter(|p| !p.is_empty() && p != "0")
}

/// Is a recording path configured?
pub(crate) fn enabled() -> bool {
    record_path().is_some()
}

/// The recorder: closed cells in order plus the open cell whose duration is
/// still growing.
#[derive(Resource)]
pub(crate) struct Recorder {
    path: String,
    cells: Vec<Cell>,
    /// The open cell and the ticks spent in it.
    open: Option<(Cell, u32)>,
    /// Tick rate learned from the fixed clock (90 in the QA scene).
    rate: u32,
    /// Ticks sampled, driving the flush cadence.
    samples: u64,
    /// The aim offset captured for the current throw press.
    throw_aim: Option<[f32; 2]>,
    /// Whether the file has been written at least once.
    wrote: bool,
}

impl Recorder {
    fn new(path: String) -> Self {
        Self {
            path,
            cells: Vec::new(),
            open: None,
            rate: 90,
            samples: 0,
            throw_aim: None,
            wrote: false,
        }
    }

    /// Every cell in order: the closed ones plus the open one (if any).
    fn all_cells(&self) -> Vec<Cell> {
        let mut cells = self.cells.clone();
        if let Some((cell, ticks)) = self.open {
            cells.push(with_dur(cell, dur_for(ticks, self.rate)));
        }
        cells
    }

    fn write(&mut self) {
        let cells = self.all_cells();
        if cells.is_empty() {
            return;
        }
        let text = match cells_to_json(&cells) {
            Ok(text) => text,
            Err(e) => {
                warn!("record: {e}");
                return;
            }
        };
        if let Some(parent) = std::path::Path::new(&self.path).parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        match std::fs::write(&self.path, text) {
            Ok(()) => {
                if !self.wrote {
                    info!(
                        "record: RECORD={} ({} cells so far)",
                        self.path,
                        cells.len()
                    );
                    self.wrote = true;
                }
            }
            Err(e) => warn!("record: cannot write '{}': {e}", self.path),
        }
    }
}

/// A cell duration that survives the playhead's `ceil(dur · rate)` rollover as
/// exactly `ticks` ticks. The 1e-3 tick nudge down keeps float rounding from
/// turning an exact tick count into one extra tick.
fn dur_for(ticks: u32, rate: u32) -> f32 {
    if rate == 0 || ticks == 0 {
        return 0.0;
    }
    ((ticks as f32 - 1e-3) / rate as f32).max(0.0)
}

fn with_dur(cell: Cell, dur: f32) -> Cell {
    match cell {
        Cell::Stand(_) => Cell::Stand(StandArgs { dur }),
        Cell::Move(mut a) => {
            a.dur = dur;
            Cell::Move(a)
        }
        Cell::Boost(mut a) => {
            a.dur = dur;
            Cell::Boost(a)
        }
        Cell::Jump(mut a) => {
            a.dur = dur;
            Cell::Jump(a)
        }
        Cell::Mocap(_) => Cell::Mocap(MocapArgs { dur }),
        Cell::Pick(mut a) => {
            a.dur = dur;
            Cell::Pick(a)
        }
        Cell::Throw(mut a) => {
            a.dur = dur;
            Cell::Throw(a)
        }
    }
}

/// Same cell kind and data, ignoring the duration.
fn same_cell(a: &Cell, b: &Cell) -> bool {
    match (a, b) {
        (Cell::Stand(_), Cell::Stand(_)) => true,
        (Cell::Move(x), Cell::Move(y)) => x.dir == y.dir && x.speed == y.speed && x.jump == y.jump,
        (Cell::Boost(x), Cell::Boost(y)) => x.dir == y.dir && x.speed == y.speed,
        (Cell::Jump(x), Cell::Jump(y)) => x.speed == y.speed,
        (Cell::Mocap(_), Cell::Mocap(_)) => true,
        (Cell::Pick(_), Cell::Pick(_)) => true,
        (Cell::Throw(x), Cell::Throw(y)) => x.aim == y.aim,
        _ => false,
    }
}

/// The cell for one tick of `command` (duration filled in when the run ends).
fn cell_of(command: Option<Command>, aim: Option<[f32; 2]>) -> Cell {
    match command.unwrap_or(Command::Idle) {
        Command::Idle => Cell::Stand(StandArgs { dur: 0.0 }),
        Command::Walk { dir, speed } => Cell::Move(MoveArgs {
            dir: [dir, 0.0],
            speed,
            dur: 0.0,
            jump: false,
        }),
        Command::Boost { dir, speed } => Cell::Boost(MoveArgs {
            dir: [dir, 0.0],
            speed,
            dur: 0.0,
            jump: false,
        }),
        Command::Hop { dir, speed } => Cell::Move(MoveArgs {
            dir: [dir, 0.0],
            speed,
            dur: 0.0,
            jump: true,
        }),
        Command::Jump { speed } => Cell::Jump(JumpArgs { dur: 0.0, speed }),
        Command::Mocap => Cell::Mocap(MocapArgs { dur: 0.0 }),
        Command::Pick => Cell::Pick(ActionArgs {
            dur: 0.0,
            aim: None,
        }),
        Command::Throw { aim: cmd_aim } => Cell::Throw(ActionArgs {
            dur: 0.0,
            aim: cmd_aim.map(|v| v.to_array()).or(aim),
        }),
    }
}

/// Append one sampled tick: extend the open cell when it is the same kind and
/// data, otherwise close it and open a new one.
fn push_sample(rec: &mut Recorder, command: Option<Command>, aim: Option<[f32; 2]>) {
    let cell = cell_of(command, aim);
    rec.samples += 1;
    match &mut rec.open {
        Some((open, ticks)) if same_cell(open, &cell) => *ticks += 1,
        _ => {
            if let Some((open, ticks)) = rec.open.take() {
                rec.cells.push(with_dur(open, dur_for(ticks, rec.rate)));
            }
            rec.open = Some((cell, 1));
        }
    }
}

/// The fixed-tick sampler. Runs right after the input path wrote the command
/// and before `game_step` writes the one-tick `Command::Mocap` launch.
pub(crate) fn sample(
    time: Res<Time<Fixed>>,
    mut rec: ResMut<Recorder>,
    walkers: Query<&Walker>,
    ball: Option<Res<Ball>>,
) {
    let dt = time.delta_secs();
    if dt > 0.0 {
        rec.rate = (1.0 / dt).round().max(1.0) as u32;
    }
    let command = walkers.iter().next().and_then(|w| w.command);
    // A new throw press captures the live aim offset before `game_step` starts
    // the clip and `aim_from_mouse` stops updating it.
    let new_throw = matches!(command, Some(Command::Throw { .. }))
        && !matches!(rec.open.as_ref().map(|(c, _)| c), Some(Cell::Throw(_)));
    if new_throw {
        rec.throw_aim = ball
            .as_ref()
            .and_then(|b| b.target.map(|t| (t - b.centre).to_array()));
    }
    let aim = rec.throw_aim;
    push_sample(&mut rec, command, aim);
}

/// Periodic flush, so a window closed by hand keeps the session up to the last
/// flush.
fn flush(mut rec: ResMut<Recorder>, mut last: Local<u64>) {
    if rec.samples.saturating_sub(*last) >= FLUSH_EVERY_TICKS {
        *last = rec.samples;
        rec.write();
    }
}

/// The last rows, written when the app exits.
fn flush_on_exit(mut exit: EventReader<AppExit>, mut rec: ResMut<Recorder>) {
    if exit.read().next().is_some() && rec.samples > 0 {
        rec.write();
        info!(
            "record: wrote {} cells to '{}' (replay with SCRIPT={})",
            rec.all_cells().len(),
            rec.path,
            rec.path
        );
    }
}

pub struct RecordPlugin;

impl Plugin for RecordPlugin {
    fn build(&self, app: &mut App) {
        let Some(path) = record_path() else { return };
        if std::env::var("SCRIPT")
            .ok()
            .is_some_and(|s| !s.trim().is_empty())
        {
            warn!("record: RECORD is ignored while SCRIPT is set (that is a replay)");
            return;
        }
        if !crate::game::enabled() {
            warn!("record: RECORD needs the game scene (GAME=1); ignored");
            return;
        }
        app.insert_resource(Recorder::new(path))
            .add_systems(
                FixedUpdate,
                sample
                    .after(crate::game::keyboard_action)
                    .before(crate::game::game_step),
            )
            .add_systems(Update, flush)
            .add_systems(Last, flush_on_exit);
        info!(
            "record: RECORD set — the keyboard session is written as a script \
             (replay with SCRIPT=...)"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use walker_control::script::ScriptTrack;

    fn rec() -> Recorder {
        Recorder::new("unused.json".to_string())
    }

    #[test]
    fn cell_of_maps_every_command() {
        assert_eq!(cell_of(None, None), Cell::Stand(StandArgs { dur: 0.0 }));
        assert_eq!(
            cell_of(Some(Command::walk(120.0)), None),
            Cell::Move(MoveArgs {
                dir: [1.0, 0.0],
                speed: 120.0,
                dur: 0.0,
                jump: false
            })
        );
        assert_eq!(
            cell_of(
                Some(Command::Hop {
                    dir: -1.0,
                    speed: 120.0
                }),
                None
            ),
            Cell::Move(MoveArgs {
                dir: [-1.0, 0.0],
                speed: 120.0,
                dur: 0.0,
                jump: true
            })
        );
        assert_eq!(
            cell_of(Some(Command::Jump { speed: 100.0 }), None),
            Cell::Jump(JumpArgs {
                dur: 0.0,
                speed: 100.0
            })
        );
        assert_eq!(
            cell_of(Some(Command::Throw { aim: None }), Some([513.0, 69.0])),
            Cell::Throw(ActionArgs {
                dur: 0.0,
                aim: Some([513.0, 69.0])
            })
        );
    }

    #[test]
    fn dur_for_survives_the_playhead_rollover() {
        for t in 1..=600u32 {
            let cell = Cell::Move(MoveArgs {
                dir: [1.0, 0.0],
                speed: 10.0,
                dur: dur_for(t, 90),
                jump: false,
            });
            let mut track = ScriptTrack::from_cells(vec![cell]);
            let mut held = 0u32;
            for _ in 0..(t + 3) {
                if track.tick(1.0 / 90.0).is_some() {
                    held += 1;
                }
            }
            assert_eq!(held, t, "{t} ticks must play as exactly {t} ticks");
        }
    }

    #[test]
    fn runs_merge_and_replay_the_same_commands() {
        let aim = [513.0, 69.0];
        let mut r = rec();
        // The tick stream: (command, ticks). The throw arrives with aim 0 (the
        // keyboard command); the recorder attaches the captured aim.
        let stream: Vec<(Option<Command>, u32)> = vec![
            (None, 90),
            (Some(Command::walk(120.0)), 180),
            (
                Some(Command::Hop {
                    dir: 1.0,
                    speed: 120.0,
                }),
                30,
            ),
            (None, 45),
            (Some(Command::Pick), 2),
            (None, 170),
            (Some(Command::Throw { aim: None }), 2),
            (None, 150),
            (Some(Command::Jump { speed: 100.0 }), 20),
            (None, 90),
        ];
        for (command, ticks) in &stream {
            for _ in 0..*ticks {
                push_sample(&mut r, *command, Some(aim));
            }
        }
        let cells = r.all_cells();
        assert_eq!(cells.len(), stream.len(), "one cell per run");
        let text = cells_to_json(&cells).expect("serialize");
        let mut track = ScriptTrack::from_json(&text).expect("parse back");
        let mut replayed: Vec<Option<Command>> = Vec::new();
        let total: u32 = stream.iter().map(|(_, t)| *t).sum();
        for _ in 0..total {
            replayed.push(track.tick(1.0 / 90.0));
        }
        let mut expected: Vec<Option<Command>> = Vec::new();
        for (command, ticks) in &stream {
            let cmd = match *command {
                None => None,
                Some(Command::Throw { .. }) => Some(Command::Throw {
                    aim: Some(Vec2::new(aim[0], aim[1])),
                }),
                Some(other) => Some(other),
            };
            expected.extend(std::iter::repeat(cmd).take(*ticks as usize));
        }
        assert_eq!(
            replayed, expected,
            "the replay must reproduce the command stream"
        );
        assert!(
            track.tick(1.0 / 90.0).is_none() && track.done(),
            "the replayed track ends after the recorded ticks"
        );
    }
}
