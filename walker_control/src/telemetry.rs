//! The **telemetry** module — CSV export of the values this architecture owns.
//!
//! The header is [`SCALAR_COLUMNS`] (44 scalars), followed by the measured
//! particle channels for [`REALITY_PARTICLES`]: the hip (`P3`), both knees
//! (`P40`/`P41`, position only), both feet (`PLLL`/`PRLL`), and — position only,
//! appended last — the chest `P1`, the waist `P2`, both elbows (`P10` left,
//! `P13` right) and both hands (`PLLA` left, `PRLA` right). The upper-body
//! particles read `0` on a rig without arm handles (as a missing knee does).
//!
//! Columns that no producer fills were **removed**, not exported as zeros:
//!
//! - the legacy harness playhead/classifier block (`tau`, `act`, `kind`, `kp`,
//!   `kd`, `theta_deg`, `omega`) — the new harness writes no `HarnessSlice`;
//! - the loop-3 / DCM internals (`body_theta`, `body_omega`, `att_*`, `trig_*`,
//!   `sat`, `x_max`, `v_plan`, `v_fic`, `v_law`) — `DebugInfo` is never
//!   constructed by the current controllers;
//! - the hardcoded placeholders (`vphase`, `ext_pin`, `att_rest_cos`,
//!   `att_rest_sin`) — there is no vertical phase, no pin, and the rest basis is
//!   always upright;
//! - the remaining upper-body particles (`P0`, `PH`) and the knee velocities —
//!   [`Fiction`] carries no such data. (`P1`, `P2`, the elbows and the hands came
//!   back: the actuator now drives them and reads them live.)
//!
//! # The record lives on the character, one writer per field
//! [`TickRecord`] is a field of [`crate::walker::Walker`], not a shared
//! resource: the record's lifetime is the character's lifetime, and multiple
//! characters need no keying or bookkeeping. Each block has exactly **one
//! producer**:
//!
//! | block | producer | method |
//! |---|---|---|
//! | reality (`v_filt`, measured lean, contacts, `grounded`) | [`crate::walker::observe_stage`] | [`TickRecord::write_reality`] |
//! | command (`cmd_vx`, `v_des`, gait, `mode`, target feet/hip) | [`crate::walker::control_stage`] | [`TickRecord::write_control`] |
//! | knees (`tP40`/`tP41`) | [`crate::walker::actuate_stage`] | [`TickRecord::write_knees`] |
//! | upper body (`P1`,`P2`,`P10`,`P13`,`PLLA`,`PRLA`) | [`crate::walker::actuate_stage`] | [`TickRecord::write_live_upper`] |
//!
//! The formatter is the only place a value becomes text, so precision and
//! column order have one owner: [`TickRecord::format`].
//!
//! # Where each column comes from
//!
//! | column(s) | source |
//! |---|---|
//! | `t` | accumulated physics time |
//! | `cmd_vx` | `ControlOut.hip_vel.x` |
//! | `v_filt` | `Fiction.v_com.x` (the observer's EMA) |
//! | `v_des` | `Command::vx()` |
//! | `gait_l`,`gait_r` | `ControlOut.pose.*_foot.stance` (0 = stance, 1 = swing) |
//! | `meas_theta` | `Observer::raw.lean` (pre-filter, vello frame) |
//! | `tP3*` | `ControlOut.pose.hip` + `hip_vel` |
//! | `tP40*`,`tP41*` | [`crate::actuate::ik_knee_target`] — the knee actuation aims at |
//! | `tPLLL*`,`tPRLL*` | `ControlOut.pose.*_foot.pos` + finite difference |
//! | `mode`,`grounded` | controller mode / debounced whole-body support |
//! | `planL*`,`planR*` | the placement law's own swing target (`ControlOut::plan`); `NaN` outside the gait |
//! | `ang_mom`,`omega_com` | `Fiction.ang_momentum` / `Fiction.omega_com` (ALIPM) |
//! | `P3`,`PLLL`,`PRLL` | measured hip/feet (`x,y,vx,vy`) |
//! | `P40`,`P41` | measured knee positions (`x,y`) |
//! | `P1`,`P2`,`P10`,`P13`,`PLLA`,`PRLA` | measured chest, waist, elbows, hands (`x,y`) |
//!
//! # Frame
//! Everything here is Vello **y-down**, the frame the old `t*` columns were
//! exported in, so `t<name>x - <name>x` remains directly readable as tracking
//! error.

use glam::Vec2;

use crate::actuate::Pose;
use crate::control::{Command, ControlOut, LocoMode};
use crate::observe::{Fiction, Observer};

/// Columns of the scalar block, in the exact order the formatter emits them.
pub const SCALAR_COLUMNS: [&str; 44] = [
    "t",
    "cmd_vx",
    "v_filt",
    "v_des",
    "gait_l",
    "gait_r",
    "meas_theta",
    "tP3x",
    "tP3y",
    "tP3vx",
    "tP3ax",
    "tP40x",
    "tP40y",
    "tP40vx",
    "tP40vy",
    "tP40ax",
    "tP40ay",
    "tP41x",
    "tP41y",
    "tP41vx",
    "tP41vy",
    "tP41ax",
    "tP41ay",
    "tPLLLx",
    "tPLLLy",
    "tPLLLvx",
    "tPLLLvy",
    "tPLLLax",
    "tPLLLay",
    "tPRLLx",
    "tPRLLy",
    "tPRLLvx",
    "tPRLLvy",
    "tPRLLax",
    "tPRLLay",
    "mode",
    "grounded",
    // The placement law's own swing target per foot, as a Vello world point
    // (`ControlOut::plan`). `tPLLLx/y` is the *profile* foot the actuator is
    // asked for; these four columns are the plant the LAW aimed at. `nan`
    // outside the gait controller.
    "planLx",
    "planLy",
    "planRx",
    "planRy",
    // ALIPM: whole-body angular momentum about the CoM and its spin rate.
    "ang_mom",
    "omega_com",
    // The clip event fired this tick (`release_l` / `release_r`), empty otherwise.
    "event",
];

/// The commanded-target column groups, in header order: `tP3` (hip), `tP40`
/// (left knee), `tP41` (right knee), `tPLLL` (left foot), `tPRLL` (right foot).
const TARGET_NAMES: [&str; 5] = ["tP3", "tP40", "tP41", "tPLLL", "tPRLL"];

/// The measured particle groups written after the scalar block, in the old
/// `V10_PARTICLES` relative order. Only the particles [`Fiction`] carries are
/// present; the upper body is gone.
pub const REALITY_PARTICLES: [&str; 11] = [
    "P3", "P40", "P41", "PRLL", "PLLL", "P1", "P2", "P10", "P13", "PLLA", "PRLA",
];

/// Hand particles carry position and velocity (the throw's release speed is the
/// hand's measured velocity); the other upper-body particles are position only.
const PARTICLE_POS_ONLY: [&str; 2] = ["x", "y"];
const PARTICLE_POS_VEL: [&str; 4] = ["x", "y", "vx", "vy"];

/// The channels exported per particle group. Knees carry position only; the
/// hip and feet also carry velocity.
fn particle_components(name: &str) -> &'static [&'static str] {
    match name {
        "P40" | "P41" | "P1" | "P2" | "P10" | "P13" => &PARTICLE_POS_ONLY,
        _ => &PARTICLE_POS_VEL,
    }
}

/// Total number of measured-particle CSV columns.
pub fn particle_channel_count() -> usize {
    REALITY_PARTICLES
        .iter()
        .map(|name| particle_components(name).len())
        .sum()
}

/// The complete CSV header: the scalar block, then the measured particle
/// channels. A CSV written with this header and [`TickRecord::format`] rows
/// loads directly in the remaining analysis tools (`plot_p3.py`).
pub fn legacy_header() -> String {
    let mut cols: Vec<String> = SCALAR_COLUMNS.iter().map(|s| (*s).to_string()).collect();
    for name in REALITY_PARTICLES {
        for suffix in particle_components(name) {
            cols.push(format!("{name}{suffix}"));
        }
    }
    cols.join(",")
}

/// Stable CSV spelling of a mode (`mode` column).
pub fn mode_name(mode: LocoMode) -> &'static str {
    match mode {
        LocoMode::Standing => "standing",
        LocoMode::Walking => "walking",
        LocoMode::BoostStart => "boost",
        LocoMode::Jump => "jump",
        LocoMode::Learned => "learned",
        LocoMode::Jumping => "jump",
        LocoMode::SimpleJump => "simple_jump",
        LocoMode::Airborne => "airborne",
        LocoMode::Mocap => "mocap",
        LocoMode::Recover => "recover",
    }
}

/// `0` = stance (loaded support), `1` = swing — the frozen `gait_*` encoding.
fn gait_code(stance: bool) -> String {
    if stance {
        "0".to_string()
    } else {
        "1".to_string()
    }
}

fn finite_difference(cur: Vec2, prev: Vec2, dt: f32) -> Vec2 {
    if dt <= 0.0 {
        Vec2::ZERO
    } else {
        (cur - prev) / dt
    }
}

/// Finite-difference history for the commanded target columns.
///
/// Two histories are kept because the two derivatives need two different
/// differences: velocity from **positions**, acceleration from **velocities**.
/// (One shared slot is the bug that turns a 10 px foot step into a six-figure
/// `ax`.)
#[derive(Debug, Clone, Default)]
struct FdState {
    prev_pos: [Vec2; 5],
    prev_vel: [Vec2; 5],
    primed: bool,
}

/// One tick's telemetry, stored on the character. Every block has one producer
/// (see the module docs); [`TickRecord::format`] is the only formatter.
#[derive(Debug, Clone)]
pub struct TickRecord {
    // ---- written by `observe_stage` (reality block) ----
    /// Filtered CoM velocity along travel (`Fiction.v_com.x`).
    pub v_filt: f32,
    /// Pre-filter measured lean, rad (the `meas_theta` column).
    pub body_theta: f32,
    /// Debounced per-foot support.
    pub contact: [bool; 2],
    /// Raw per-foot touch this tick.
    pub hit: [bool; 2],
    /// Debounced whole-body support flag.
    pub grounded: bool,
    /// Filtered whole-body angular momentum about the CoM, px²/s per unit mass.
    pub ang_mom: f32,
    /// Filtered whole-body spin rate about the CoM, rad/s (`L / I`).
    pub omega_com: f32,
    /// Measured hip (`P3`) position, raw Vello frame.
    pub real_hip: Vec2,
    /// Measured hip velocity (pre-filter — the particle channels are raw).
    pub real_hip_vel: Vec2,
    /// Measured foot positions `[left (PLLL), right (PRLL)]`.
    pub real_feet: [Vec2; 2],
    /// Measured foot velocities `[left, right]`, unfiltered.
    pub real_feet_vel: [Vec2; 2],
    /// Measured knee positions `[left (P40), right (P41)]`, live from the
    /// particles at the actuate tick. Written by [`Self::write_live_knees`].
    pub real_knees: [Vec2; 2],
    /// Measured upper-body particles `[P1, P2, P10, P13, PLLA, PRLA]` (chest,
    /// waist, left elbow, right elbow, left hand, right hand). Written by
    /// [`Self::write_live_upper`]; zeros when the rig has no arm handles.
    pub real_upper: [Vec2; 6],
    /// Measured hand velocities `[PLLA, PRLA]`, px/s (the physics particles' own
    /// velocity). Written by [`Self::write_live_upper`].
    pub real_hand_vel: [Vec2; 2],
    /// The clip event fired on this tick, as its CSV spelling. Written by
    /// [`Self::write_event`].
    pub event: Option<&'static str>,

    // ---- written by `control_stage` (command block) ----
    /// Commanded hip velocity x (the `cmd_vx` / `tP3vx` signal).
    pub cmd_vx: f32,
    /// Desired speed (`Command::vx()`).
    pub v_des: f32,
    /// Per-foot stance flags, traded to 0/1 by the formatter (`gait_*`).
    pub stance: [bool; 2],
    /// Which controller produced this tick.
    pub mode: LocoMode,
    /// Commanded hip position.
    pub hip: Vec2,
    /// Commanded hip velocity.
    pub hip_vel: Vec2,
    /// The placement law's swing target per foot, Vello world point; `NaN`
    /// outside the gait controller (`ControlOut::plan`).
    pub plan: [Vec2; 2],
    /// Commanded foot positions.
    pub feet: [Vec2; 2],

    // ---- written by `actuate_stage` (knees) ----
    /// IK knee targets; `None` when the bones were degenerate.
    pub knees: [Option<Vec2>; 2],

    // ---- formatter's own bookkeeping ----
    /// Accumulated physics time, seconds — the `t` column.
    clock: f32,
    fd: FdState,
}

impl Default for TickRecord {
    /// Absent features are zero-filled. `stance` is the one exception that must
    /// not default to a *lie*: the frozen `gait_*` encoding is `0` = stance /
    /// `1` = swing, and a record that has never been written describes a
    /// **standing** character, not a swinging one. So stance starts loaded and
    /// `begin_tick` restores that same benign value if the control stage stalls.
    fn default() -> Self {
        Self {
            v_filt: 0.0,
            body_theta: 0.0,
            contact: [false; 2],
            hit: [false; 2],
            grounded: false,
            ang_mom: 0.0,
            omega_com: 0.0,
            real_hip: Vec2::ZERO,
            real_hip_vel: Vec2::ZERO,
            real_feet: [Vec2::ZERO; 2],
            real_feet_vel: [Vec2::ZERO; 2],
            real_knees: [Vec2::ZERO; 2],
            real_upper: [Vec2::ZERO; 6],
            real_hand_vel: [Vec2::ZERO; 2],
            event: None,
            cmd_vx: 0.0,
            v_des: 0.0,
            stance: [true; 2],
            mode: LocoMode::default(),
            hip: Vec2::ZERO,
            hip_vel: Vec2::ZERO,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            feet: [Vec2::ZERO; 2],
            knees: [None; 2],
            clock: 0.0,
            fd: FdState::default(),
        }
    }
}

impl TickRecord {
    /// Record the reality block. Called by `observe_stage` right after the
    /// fiction update, from the values it just wrote.
    pub fn write_reality(&mut self, observer: &Observer) {
        let fiction = &observer.fiction;
        self.v_filt = fiction.v_com.x;
        self.body_theta = observer.raw.lean;
        for i in 0..2 {
            self.contact[i] = observer.foot_debounce()[i].grounded;
            self.hit[i] = fiction.feet[i].touching;
        }
        self.grounded = fiction.grounded;
        self.ang_mom = fiction.ang_momentum;
        self.omega_com = fiction.omega_com;
        self.real_hip = fiction.hip;
        self.real_hip_vel = observer.raw.v_hip;
        for i in 0..2 {
            self.real_feet[i] = fiction.feet[i].pos;
            self.real_feet_vel[i] = fiction.feet[i].vel;
        }
    }

    /// Record the command block. Called by `control_stage` from the output it
    /// just produced, so the columns can never describe a different pose than
    /// the one being actuated.
    pub fn write_control(&mut self, out: &ControlOut, command: &Command) {
        self.cmd_vx = out.hip_vel.x;
        self.v_des = command.vx();
        self.stance = [out.pose.left_foot.stance, out.pose.right_foot.stance];
        self.mode = out.mode;
        self.hip = out.pose.hip;
        self.hip_vel = out.hip_vel;
        self.plan = out.plan;
        self.feet = [out.pose.left_foot.pos, out.pose.right_foot.pos];
    }

    /// Record the IK knee targets. Called by `actuate_stage`, which computes
    /// them for the joint commands — the columns are a byproduct of the real
    /// actuation, never a separate derivation.
    pub fn write_knees(&mut self, knees: [Option<Vec2>; 2]) {
        self.knees = knees;
    }

    /// Record the MEASURED knee positions from the live particles. Called by
    /// `actuate_stage` alongside [`Self::write_knees`] so the commanded and the
    /// actual knees export from the same tick's leg snapshot.
    pub fn write_live_knees(&mut self, knees: [Vec2; 2]) {
        self.real_knees = knees;
    }

    /// Record the MEASURED chest/waist/elbows/hands from the live particles, in
    /// the order `[P1, P2, P10, P13, PLLA, PRLA]`.
    pub fn write_live_upper(&mut self, upper: [Vec2; 6], hand_vel: [Vec2; 2]) {
        self.real_upper = upper;
        self.real_hand_vel = hand_vel;
    }

    /// Record the clip event fired this tick (a second event on the same tick
    /// keeps the first; clips do not place two at once).
    pub fn write_event(&mut self, kind: walker_mocap::EventKind, limb: Option<u8>) {
        self.event.get_or_insert(match (kind, limb) {
            (walker_mocap::EventKind::Release, Some(0)) => "release_l",
            (walker_mocap::EventKind::Release, Some(_)) => "release_r",
            (walker_mocap::EventKind::Release, None) => "release",
            (walker_mocap::EventKind::Dig, Some(0)) => "dig_l",
            (walker_mocap::EventKind::Dig, Some(_)) => "dig_r",
            (walker_mocap::EventKind::Dig, None) => "dig",
        });
    }

    /// Clear the tick-scoped blocks so a stalled stage cannot report last tick's
    /// values. The FD history survives by design (it is the derivative's
    /// memory).
    pub fn begin_tick(&mut self) {
        self.contact = [false; 2];
        self.hit = [false; 2];
        self.grounded = false;
        self.ang_mom = 0.0;
        self.omega_com = 0.0;
        self.real_hip = Vec2::ZERO;
        self.real_hip_vel = Vec2::ZERO;
        self.real_feet = [Vec2::ZERO; 2];
        self.real_feet_vel = [Vec2::ZERO; 2];
        self.real_knees = [Vec2::ZERO; 2];
        self.real_upper = [Vec2::ZERO; 6];
        self.real_hand_vel = [Vec2::ZERO; 2];
        self.event = None;
        self.v_filt = 0.0;
        self.body_theta = 0.0;
        self.cmd_vx = 0.0;
        self.v_des = 0.0;
        // Not `[false; 2]`: `gait_*` encodes `1` as *swing*, and a stalled
        // control tick must not claim a swing it never commanded. The benign
        // resting value is the same one `Default` uses.
        self.stance = [true; 2];
        self.hip = Vec2::ZERO;
        self.hip_vel = Vec2::ZERO;
        self.feet = [Vec2::ZERO; 2];
        self.knees = [None; 2];
    }

    /// The five commanded targets in header order: hip, both knees, both feet.
    fn target_positions(&self) -> [Vec2; 5] {
        [
            self.hip,
            self.knees[0].unwrap_or(Vec2::ZERO),
            self.knees[1].unwrap_or(Vec2::ZERO),
            self.feet[0],
            self.feet[1],
        ]
    }

    /// Format one row of `(key, value)` pairs in [`SCALAR_COLUMNS`] order, and
    /// advance the finite-difference history. `dt` is the physics tick; `t` is
    /// accumulated internally so the record owns its own clock-free column.
    ///
    /// Only the root's velocity is commanded (it is not a derivative); the
    /// knees and feet get a one-tick position difference, and every target's
    /// acceleration is a velocity difference. On the first tick there is no
    /// history, so both derivatives are zero — the same priming the old exporter
    /// used.
    pub fn format(&mut self, dt: f32) -> Vec<(String, String)> {
        let dt = if dt > 0.0 { dt } else { 1.0 / 90.0 };
        self.clock += dt;
        let positions = self.target_positions();

        let primed = self.fd.primed;
        let mut vel = [Vec2::ZERO; 5];
        let mut acc = [Vec2::ZERO; 5];
        for i in 0..5 {
            if i == 0 {
                // Commanded, not differentiated: it exists from tick 0.
                vel[i] = self.hip_vel;
            } else if primed {
                vel[i] = finite_difference(positions[i], self.fd.prev_pos[i], dt);
            }
            if primed {
                acc[i] = finite_difference(vel[i], self.fd.prev_vel[i], dt);
            }
            self.fd.prev_pos[i] = positions[i];
            self.fd.prev_vel[i] = vel[i];
        }
        self.fd.primed = true;

        let mut rows: Vec<(String, String)> = Vec::with_capacity(SCALAR_COLUMNS.len());
        let mut push = |k: &str, v: String| rows.push((k.to_string(), v));

        // ---- Velocity / command block ----
        push("t", format!("{:.4}", self.clock));
        push("cmd_vx", format!("{:.2}", self.cmd_vx));
        push("v_filt", format!("{:.2}", self.v_filt));
        push("v_des", format!("{:.2}", self.v_des));
        push("gait_l", gait_code(self.stance[0]));
        push("gait_r", gait_code(self.stance[1]));
        push("meas_theta", format!("{:.4}", self.body_theta));

        // ---- Commanded targets: x, y, vx, vy, ax, ay each ----
        // `hip_vel.y` is the MEASURED vertical motion (the walk's height law is
        // carried in `pose.hip.y`, not as a velocity command), so no vertical
        // velocity column is synthesized for `tP3` here.
        for (i, name) in TARGET_NAMES.iter().enumerate() {
            let p = positions[i];
            let v = vel[i];
            let a = acc[i];
            push(&format!("{name}x"), format!("{:.2}", p.x));
            push(&format!("{name}y"), format!("{:.2}", p.y));
            push(&format!("{name}vx"), format!("{:.2}", v.x));
            if *name != "tP3" {
                push(&format!("{name}vy"), format!("{:.2}", v.y));
            }
            push(&format!("{name}ax"), format!("{:.1}", a.x));
            if *name != "tP3" {
                push(&format!("{name}ay"), format!("{:.1}", a.y));
            }
        }

        // ---- Appended: the signals this architecture owns ----
        push("mode", mode_name(self.mode).to_string());
        push("grounded", format!("{}", self.grounded as u8));
        push("planLx", format!("{:.2}", self.plan[0].x));
        push("planLy", format!("{:.2}", self.plan[0].y));
        push("planRx", format!("{:.2}", self.plan[1].x));
        push("planRy", format!("{:.2}", self.plan[1].y));
        // ALIPM rotational state.
        push("ang_mom", format!("{:.2}", self.ang_mom));
        push("omega_com", format!("{:.4}", self.omega_com));
        push("event", self.event.unwrap_or("").to_string());

        // ---- Measured particle channels (plot_p3.py): hip + knees + feet. ----
        for name in REALITY_PARTICLES {
            let (pos, vel) = match name {
                "P3" => (self.real_hip, self.real_hip_vel),
                "P40" => (self.real_knees[0], Vec2::ZERO),
                "P41" => (self.real_knees[1], Vec2::ZERO),
                "PLLL" => (self.real_feet[0], self.real_feet_vel[0]),
                "PRLL" => (self.real_feet[1], self.real_feet_vel[1]),
                "P1" => (self.real_upper[0], Vec2::ZERO),
                "P2" => (self.real_upper[1], Vec2::ZERO),
                "P10" => (self.real_upper[2], Vec2::ZERO),
                "P13" => (self.real_upper[3], Vec2::ZERO),
                "PLLA" => (self.real_upper[4], self.real_hand_vel[0]),
                "PRLA" => (self.real_upper[5], self.real_hand_vel[1]),
                _ => unreachable!("REALITY_PARTICLES is exhaustive"),
            };
            for comp in particle_components(name) {
                let value = match *comp {
                    "x" => pos.x,
                    "y" => pos.y,
                    "vx" => vel.x,
                    "vy" => vel.y,
                    _ => unreachable!("particle component is x/y/vx/vy"),
                };
                push(&format!("{name}{comp}"), format!("{:.2}", value));
            }
        }

        rows
    }
}

/// Convenience for adapters that build a record from a bare pose (e.g. a
/// pre-spawn preview). Keeps the "no pose" fallback in one place.
pub fn pose_or_default(pose: Option<Pose>, facing: f32) -> Pose {
    pose.unwrap_or(Pose {
        hip: Vec2::ZERO,
        left_foot: crate::actuate::FootPose::default(),
        right_foot: crate::actuate::FootPose::default(),
        facing,
        upper_angle: 0.0,
        stance_split: false,
        left_hand: None,
        right_hand: None,
        torso: None,
    })
}

/// The `v_filt` source for callers without a `TickRecord`.
pub fn filtered_vx(fiction: &Fiction) -> f32 {
    fiction.v_com.x
}

#[cfg(test)]
#[allow(clippy::field_reassign_with_default)] // the tests deliberately start from the unwritten record
mod tests {
    use super::*;
    use crate::actuate::FootPose;
    use crate::control::{ControlConfig, StandingCtrl, Step};
    use crate::observe::FootState;

    fn keys(rows: &[(String, String)]) -> Vec<String> {
        rows.iter().map(|(k, _)| k.clone()).collect()
    }

    fn value<'a>(rows: &'a [(String, String)], key: &str) -> &'a str {
        rows.iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
            .unwrap_or_else(|| panic!("missing column {key}"))
    }

    fn fiction(lean: f32, vx: f32, grounded: bool, touching: [bool; 2]) -> Fiction {
        Fiction {
            dt: 1.0 / 90.0,
            hip: Vec2::new(0.0, -140.0),
            v_hip: Vec2::new(vx, 0.0),
            lean,
            lean_rate: 0.1,
            com: Vec2::new(0.0, -140.0),
            v_com: Vec2::new(vx, 0.0),
            ang_momentum: 0.0,
            omega_com: 0.0,
            feet: [
                FootState {
                    pos: Vec2::new(-10.0, -90.0),
                    vel: Vec2::ZERO,
                    touching: touching[0],
                },
                FootState {
                    pos: Vec2::new(10.0, -90.0),
                    vel: Vec2::ZERO,
                    touching: touching[1],
                },
            ],
            grounded,
            body_contact: false,
            feet_guarded: [false; 2],
            ..Fiction::default()
        }
    }

    fn standing_out() -> ControlOut {
        // A squashed quiet rest seeds from the measured feet on the first tick,
        // so run the settle out to record the resting stance the actor holds.
        let cfg = ControlConfig::default();
        let f = fiction(0.0, 0.0, true, [true, true]);
        let mut c = StandingCtrl::new(&walker_math::LowerBodyConfig::default());
        let mut out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        for _ in 0..40 {
            out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        }
        out
    }

    #[test]
    fn format_emits_exactly_the_columns_in_order() {
        let mut rec = TickRecord::default();
        let rows = rec.format(1.0 / 90.0);
        let mut expected: Vec<String> = SCALAR_COLUMNS.iter().map(|s| s.to_string()).collect();
        for name in REALITY_PARTICLES {
            for suffix in particle_components(name) {
                expected.push(format!("{name}{suffix}"));
            }
        }
        assert_eq!(keys(&rows), expected);
        assert_eq!(rows.len(), legacy_header().split(',').count());
    }

    #[test]
    fn the_upper_body_particles_export_in_their_own_columns_and_only_the_hands_carry_velocity() {
        let mut rec = TickRecord::default();
        rec.write_live_upper(
            [
                Vec2::new(1.0, 2.0),
                Vec2::new(3.0, 4.0),
                Vec2::new(5.0, 6.0),
                Vec2::new(7.0, 8.0),
                Vec2::new(9.0, 10.0),
                Vec2::new(11.0, 12.0),
            ],
            [Vec2::new(100.0, -200.0), Vec2::new(300.0, -400.0)],
        );
        let rows = rec.format(1.0 / 90.0);
        for (name, x, y) in [
            ("P1", "1.00", "2.00"),
            ("P2", "3.00", "4.00"),
            ("P10", "5.00", "6.00"),
            ("P13", "7.00", "8.00"),
            ("PLLA", "9.00", "10.00"),
            ("PRLA", "11.00", "12.00"),
        ] {
            assert_eq!(value(&rows, &format!("{name}x")), x);
            assert_eq!(value(&rows, &format!("{name}y")), y);
            let has_vel = name.ends_with('A');
            assert_eq!(
                rows.iter().any(|(k, _)| *k == format!("{name}vx")),
                has_vel,
                "{name} velocity column"
            );
        }
        // Only the hands carry velocity: it is the throw's release speed.
        assert_eq!(value(&rows, "PLLAvx"), "100.00");
        assert_eq!(value(&rows, "PLLAvy"), "-200.00");
        assert_eq!(value(&rows, "PRLAvx"), "300.00");
        assert_eq!(value(&rows, "PRLAvy"), "-400.00");
    }

    #[test]
    fn a_clip_event_is_recorded_on_its_tick_only() {
        let mut rec = TickRecord::default();
        assert_eq!(value(&rec.format(1.0 / 90.0), "event"), "");
        rec.write_event(walker_mocap::EventKind::Release, Some(1));
        assert_eq!(value(&rec.format(1.0 / 90.0), "event"), "release_r");
        rec.begin_tick();
        assert_eq!(
            value(&rec.format(1.0 / 90.0), "event"),
            "",
            "cleared with the tick"
        );
    }

    #[test]
    fn an_unwritten_record_is_all_zeros_and_still_rectangular() {
        let mut rec = TickRecord::default();
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(rows.len(), SCALAR_COLUMNS.len() + particle_channel_count());
        for key in ["cmd_vx", "v_filt", "v_des"] {
            assert_eq!(value(&rows, key), "0.00", "{key} is zero");
        }
        assert_eq!(value(&rows, "meas_theta"), "0.0000");
        assert_eq!(value(&rows, "gait_l"), "0");
        assert_eq!(value(&rows, "mode"), "standing");
        assert_eq!(value(&rows, "grounded"), "0");
        assert_eq!(value(&rows, "tP3x"), "0.00");
        // Unwritten reality channels are zero-filled too.
        assert_eq!(value(&rows, "P3x"), "0.00");
        assert_eq!(value(&rows, "PLLLvx"), "0.00");
        assert_eq!(
            value(&rows, "PRLAx"),
            "0.00",
            "upper body reads zero until written"
        );
        // The removed placeholder columns are gone, not zero-exported.
        for gone in ["body_theta", "vphase", "ext_pin", "PHx", "P0x"] {
            assert!(
                !rows.iter().any(|(k, _)| k == gone),
                "{gone} must not be exported"
            );
        }
    }

    #[test]
    fn write_reality_fills_the_legacy_hip_and_feet_channels() {
        let mut observer = Observer::new();
        observer.fiction = fiction(0.0, 0.0, true, [true, true]);
        observer.raw.v_hip = Vec2::new(7.5, -1.0);
        let mut rec = TickRecord::default();
        rec.write_reality(&observer);
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "P3x"), "0.00");
        assert_eq!(value(&rows, "P3y"), "-140.00");
        assert_eq!(value(&rows, "P3vx"), "7.50", "raw pre-filter hip velocity");
        assert_eq!(value(&rows, "PLLLx"), "-10.00");
        assert_eq!(value(&rows, "PLLLy"), "-90.00");
        assert_eq!(value(&rows, "PRLLx"), "10.00");
        // Knees export position only now — no velocity columns.
        assert!(!rows.iter().any(|(k, _)| k == "P40vx"));
    }

    #[test]
    fn write_control_records_the_pose_the_actuator_will_consume() {
        let mut rec = TickRecord::default();
        let out = standing_out();
        rec.write_control(&out, &Command::walk(120.0));
        assert_eq!(rec.mode, LocoMode::Standing);
        assert_eq!(rec.hip, out.pose.hip);
        assert_eq!(rec.feet[0], out.pose.left_foot.pos);

        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "tP3x"), "0.00");
        // The v10 rest offsets under `P3` (hip at the origin in this fixture).
        assert_eq!(value(&rows, "tPLLLx"), "-33.00");
        assert_eq!(value(&rows, "tPRLLx"), "39.50");
        assert_eq!(value(&rows, "gait_l"), "0");
        assert_eq!(value(&rows, "v_des"), "120.00");
    }

    #[test]
    fn measured_lean_is_the_meas_theta_column() {
        let mut observer = Observer::new();
        observer.fiction = fiction(0.25, 88.0, true, [true, false]);
        observer.raw.lean = 0.25;
        observer.raw.lean_rate = 0.1;
        let mut rec = TickRecord::default();
        rec.write_reality(&observer);
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "meas_theta"), "0.2500");
        assert_eq!(value(&rows, "v_filt"), "88.00");
        assert_eq!(value(&rows, "grounded"), "1");
    }

    #[test]
    fn each_block_has_exactly_one_writer() {
        // Reality and command are disjoint: writing one cannot perturb the other.
        let mut rec = TickRecord::default();
        let out = standing_out();
        rec.write_control(&out, &Command::default());
        let before = rec.format(1.0 / 90.0);
        let cmd_before = value(&before, "cmd_vx").to_string();

        let mut observer = Observer::new();
        observer.fiction = fiction(0.0, 10.0, true, [true, true]);
        observer.raw.lean = 0.1;
        rec.write_reality(&observer);
        let after = rec.format(1.0 / 90.0);
        assert_eq!(
            value(&after, "cmd_vx"),
            cmd_before,
            "reality must not touch the command block"
        );
        assert_eq!(value(&after, "v_filt"), "10.00");
    }

    #[test]
    fn begin_tick_clears_this_tick() {
        let mut rec = TickRecord::default();
        rec.hip = Vec2::new(5.0, -140.0);
        rec.grounded = true;
        rec.begin_tick();
        assert_eq!(rec.hip, Vec2::ZERO);
        assert!(!rec.grounded);
    }

    #[test]
    fn first_tick_has_no_derivatives_then_position_differences_kick_in() {
        let mut rec = TickRecord::default();
        rec.feet = [Vec2::new(-20.0, -90.0), Vec2::new(20.0, -90.0)];
        let rows1 = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows1, "tPLLLvx"), "0.00", "no history ⇒ no velocity");
        assert_eq!(value(&rows1, "tPLLLax"), "0.0");

        // Move the left foot 10 px in one tick at 90 Hz ⇒ 900 px/s.
        rec.feet[0] = Vec2::new(-10.0, -90.0);
        let rows2 = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows2, "tPLLLvx"), "900.00");
        assert!(value(&rows2, "tPLLLax").parse::<f32>().unwrap().abs() > 1.0);
    }

    #[test]
    fn root_velocity_is_the_commanded_hip_velocity_not_a_difference() {
        // `cmd_vx` comes from the command block and `tP3vx` from the target
        // block; both must carry the same number. On the first tick a
        // *differentiated* root would read `0.00`; `120.00` proves it is commanded.
        let mut rec = TickRecord::default();
        let mut out = standing_out();
        out.hip_vel = Vec2::new(120.0, 0.0);
        rec.write_control(&out, &Command::walk(120.0));
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "tP3vx"), "120.00");
        assert_eq!(value(&rows, "cmd_vx"), "120.00", "same signal, two columns");
    }

    #[test]
    fn knee_columns_come_from_the_record_not_a_second_derivation() {
        let mut rec = TickRecord::default();
        rec.write_knees([Some(Vec2::new(0.0, -55.0)), None]);
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "tP40y"), "-55.00");
        assert_eq!(value(&rows, "tP41y"), "0.00", "missing knee ⇒ zeros");
    }

    #[test]
    fn gait_columns_trade_stance_flags_for_the_frozen_encoding() {
        let mut rec = TickRecord::default();
        rec.stance = [true, false];
        let rows = rec.format(1.0 / 90.0);
        assert_eq!(value(&rows, "gait_l"), "0", "stance");
        assert_eq!(value(&rows, "gait_r"), "1", "swing");
    }

    #[test]
    fn mode_column_tracks_the_recorded_mode() {
        for (mode, name) in [
            (LocoMode::Standing, "standing"),
            (LocoMode::Walking, "walking"),
            (LocoMode::BoostStart, "boost"),
        ] {
            let mut rec = TickRecord::default();
            rec.mode = mode;
            let rows = rec.format(1.0 / 90.0);
            assert_eq!(value(&rows, "mode"), name);
        }
    }

    #[test]
    fn formatting_is_deterministic_for_identical_records() {
        let mut a = TickRecord::default();
        let mut b = TickRecord::default();
        let out = standing_out();
        let mut ra = Vec::new();
        let mut rb = Vec::new();
        for _ in 0..20 {
            a.write_control(&out, &Command::walk(100.0));
            b.write_control(&out, &Command::walk(100.0));
            ra = a.format(1.0 / 90.0);
            rb = b.format(1.0 / 90.0);
        }
        assert_eq!(ra, rb, "same record ⇒ same row (D1)");
    }

    #[test]
    fn zero_dt_falls_back_to_the_physics_rate() {
        let mut rec = TickRecord::default();
        rec.feet = [Vec2::ZERO, Vec2::ZERO];
        let _ = rec.format(0.0);
        rec.feet[0] = Vec2::new(1.0, 0.0);
        let rows = rec.format(0.0);
        assert_eq!(value(&rows, "tPLLLvx"), "90.00", "1 px at 90 Hz");
    }

    #[test]
    fn pose_or_default_produces_a_finite_pose() {
        let p = pose_or_default(None, 1.0);
        assert_eq!(p.facing, 1.0);
        assert!(p.hip.is_finite());
        assert_eq!(p.left_foot, FootPose::default());
    }
}
