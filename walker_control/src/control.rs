//! The **control** module — fiction + command → [`ControlOut`] (plan §1).
//!
//! This module is the *only* place the walking algorithm lives. It is split
//! into:
//!
//! - **Contracts** ([`Command`], [`ControlOut`], [`LocoMode`]) — data-only,
//!   no ECS. The pose itself is [`crate::actuate::Pose`]; control builds it
//!   and wraps it in [`ControlOut`] with the non-actuation fields (`hip_vel`,
//!   `mode`, `debug`).
//! - **[`LocoState`]** — the state machine whose *only* job is deciding which
//!   controller is active. It reads command + fiction and nothing else.
//! - **[`Controller`]** — an enum of three controllers sharing one slot:
//!   [`StandingCtrl`] (rest-pose hold), [`WalkingCtrl`] (the `walker_math`
//!   gait seam), [`BoostStartCtrl`] (the leaned-stance launch, plan §5).
//!
//! # Law 2 — controller state is schedule + reference only
//! Every *body* field the controller needs arrives in [`Fiction`] (measured by
//! observe). The controller may integrate only what physics cannot measure:
//! the `v_ref` ramp, foot-placement plans, FSM timers. There is no
//! `hip_pos += v·dt` here, by construction — there is nowhere to write it.
//!
//! # Frame
//! Vello **y-down**, same as [`crate::observe`] and [`crate::actuate`]. The
//! `walker_math` seam (y-up) flips at the stamp; nothing else does.
//!
//! # The standing controller is deliberately a dummy
//! The default pose *is* standing, so standing commands essentially "keep
//! doing what you are doing, only balanced": hold the measured feet, hold the
//! measured hip height, drift the hip horizontally toward the foot midpoint at
//! a capped rate, and command an upright attitude. Emitted constraint targets
//! then land inside [`crate::actuate`]'s dead zone whenever the character
//! already stands balanced — zero actuation ticks, which is the correct
//! behaviour for a body at rest.

use glam::Vec2;
use walker_math::{DebugInfo, LowerBodyConfig};

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

// ---------------------------------------------------------------------------
// Contracts
// ---------------------------------------------------------------------------

/// Player/script intent, written by the input system. Units are px/s and
/// Vello y-down. A `Command` is a **held move** (a script cell's duration);
/// "no command" is `None` in [`crate::walker::Walker::command`], which is what
/// ends a run and returns the machine to standing.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    /// Commanded horizontal direction, unit-ish (`+x` = travel right).
    pub dir: Vec2,
    /// Commanded speed magnitude, px/s. `0` = stop / stay put.
    pub speed: f32,
    /// This move is a **launch**: start it through [`LocoMode::BoostStart`]
    /// instead of entering the gait directly. The launch is an **upright**
    /// held stance — squash, then push the back foot backwards — held while
    /// this flag is set; the machine hands over to [`LocoMode::Walking`] when
    /// the launch schedule has played out *and* the DCM has passed the front
    /// foot (see [`boost_handover_due`]).
    pub boost: bool,
    /// This command is a **vertical hop** (`LocoMode::Jump`): crouch, extend,
    /// fly, absorb. Unlike `boost` it asks for no horizontal travel — the
    /// stroke is in place (the loop-2 vertical law, `plans/raibert-xpbd-2d-walker.md`
    /// §5). `dir`/`speed` are ignored by the jump controller.
    pub jump: bool,
}

impl Command {
    /// Convenience: a pure horizontal move command (no launch boost).
    pub fn walk(speed: f32) -> Self {
        let dir = Vec2::new(speed.signum(), 0.0);
        Self {
            dir,
            speed,
            boost: false,
            jump: false,
        }
    }

    /// Convenience: a boosted launch move — the kick start of the gait.
    pub fn boost(speed: f32) -> Self {
        let dir = Vec2::new(speed.signum(), 0.0);
        Self {
            dir,
            speed,
            boost: true,
            jump: false,
        }
    }

    /// Convenience: an in-place vertical hop.
    pub fn jump() -> Self {
        Self {
            dir: Vec2::ZERO,
            speed: 0.0,
            boost: false,
            jump: true,
        }
    }

    /// Convenience: a **vertical jump intent** (the first PPO milestone, plan
    /// §0). Vello y-down ⇒ "up" is `dir.y < 0`. The x-component is `1` purely
    /// so [`Self::is_move`] passes (`vx = dir.x·speed` gates the FSM on
    /// horizontal speed); the learned controller reads `dir.y` in its
    /// observation as the move intent, so the sign carries the meaning.
    pub fn jump_vertical(speed: f32) -> Self {
        Self {
            dir: Vec2::new(1.0, -1.0),
            speed,
            boost: false,
            jump: false,
        }
    }

    /// True when the command's vertical channel asks for a jump: `dir.y <
    /// −0.5` (vello y-down ⇒ up). Only meaningful on commands that already
    /// pass [`Self::is_move`] (the jump carries `dir.x = 1` for exactly that).
    pub fn is_jump(&self) -> bool {
        self.dir.y < -0.5
    }

    /// Signed horizontal command speed (`dir.x · speed`).
    pub fn vx(&self) -> f32 {
        self.dir.x * self.speed
    }

    /// True when this command actually asks for locomotion: a nonzero signed
    /// speed above `threshold`. A command below it counts as *ended* — the
    /// machine treats it exactly like no command (return to standing).
    pub fn is_move(&self, threshold: f32) -> bool {
        self.vx().abs() > threshold
    }
}

/// The coarse locomotion mode. Deliberately **three** entries: one per
/// controller. Finer phases (`GaitPhase`, `VerticalPhase`) belong to the
/// controller that owns them; they are not modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocoMode {
    /// Balanced quiet stance.
    Standing,
    /// The gait schedule (Raibert / deadbeat DCM).
    Walking,
    /// The swappable launch used to start moving (`plans/walker-control-rewrite.md` §5).
    BoostStart,
    /// The vertical hop: loop 2's crouch → launch → flight → absorb stroke,
    /// driven through the stance chord instead of a leg-PD height target.
    /// See [`JumpCtrl`].
    Jump,
    /// The **learned** policy — a `walker_nn` controller behind this same seam
    /// (`plans/ppo-learned-walker.md`). Chosen by [`ControlConfig::use_learned`]
    /// instead of [`Walking`](LocoMode::Walking) for a move command.
    Learned,
    /// The **hand-rolled jump** — a scripted crouch→extend stroke
    /// ([`crate::jump::JumpCtrl`]), the authored expert for the jump intent
    /// (`dir.y < −0.5`). Chosen only when `use_learned` is off; the learned
    /// path keeps its own jump handling through `Learned` untouched.
    Jumping,
}

impl Default for LocoMode {
    /// A fresh character stands. This also lets [`crate::telemetry::TickRecord`]
    /// derive `Default` without a hand-written initializer.
    fn default() -> Self {
        LocoMode::Standing
    }
}

/// One control tick's output.
///
/// The **pose is a field, not a copy**. Control produces [`Pose`] — actuate's
/// own contract type, with no second struct mirroring it — and wraps it with
/// the three values actuate must never see because they are not actuation:
///
/// | field | consumer |
/// |---|---|
/// | [`pose`](Self::pose) | [`crate::actuate::actuate_tick`] (the only input it reads) |
/// | `hip_vel` | telemetry (`cmd_vx`, `tP3vx`) and prediction bookkeeping |
/// | `mode` | diagnostics; [`LocoState::mode`] is the authority |
/// | `debug` | CSV passthrough (plan §3b); `None` outside the gait controller |
///
/// Keeping `Pose` as the actuate layer's own type is deliberate: the bottom
/// layer stays self-contained and knows nothing about commands, modes, or
/// telemetry, while control cannot silently feed it extra fields because the
/// only path is `out.pose`.
///
/// Note the pose has **no torso-tip field**. The old architecture aimed a
/// *position* there (the spine's external position constraint); this one
/// commands the stick's **orientation** as an angle through the leg hip
/// joints (`P40-P3-P2` / `P41-P3-P2`), so a torso point would be write-only.
/// Loop-3's pendulum model still needs a torso length, but that lives in
/// [`walker_math::LowerBodyConfig::torso_len`] — a balance-law parameter, not
/// an actuation target.
#[derive(Debug, Clone, Copy)]
pub struct ControlOut {
    /// Exactly what actuate consumes this tick.
    pub pose: Pose,
    /// Root velocity target (telemetry + prediction).
    pub hip_vel: Vec2,
    /// The **placement law's own swing target** per foot, as a Vello world
    /// point (same frame as [`Pose::left_foot`]); `NaN` outside `WalkingCtrl`.
    ///
    /// `pose.*_foot.pos` is the *profile* position the actuator is commanded to
    /// (the Hermite output, IK-clamped); this is the plant the law asked for
    /// (`DebugInfo::left/right_target_x`, planted at the config floor) before
    /// the profile and the pose map touched it. Exporting both separates "the
    /// law aimed wrong" from "the leg did not reach the aim", and lets the QA
    /// plot draw the aim on BOTH axes (x target + the plant's floor height).
    pub plan: [Vec2; 2],
    /// Vertical launch impulse for this tick, px/s (`Δv_y` on the hip particle
    /// `P3`). Zero everywhere except the single tick the jump's power stroke
    /// releases; applied by `actuate_stage` as an idempotent velocity write,
    /// exactly like the boost's `boost_hip_accel` on the horizontal axis.
    pub jump_impulse: f32,
    /// **Torso drive** for this tick, px/s² (Vello world x). Zero outside the
    /// force-driven [`WalkingCtrl`].
    ///
    /// This is the simple gait's only horizontal authority. It is applied by
    /// `actuate_stage` as a real per-tick XPBD impulse to **both** torso
    /// particles (`P2` and `P3`) with the *same* `Δv`: `J = Δv / inv_mass`,
    /// because the solver turns an impulse into `Δpos = J·inv_mass·dt`. The
    /// pair is driven together, so the `Upright/P3_P2` couple sees no x error
    /// and does not eat the drive as a lean. Bounded and grounded-gated by the
    /// controller — ground friction is the only reaction.
    pub torso_accel: Vec2,
    /// Which controller produced this.
    pub mode: LocoMode,
    /// Walking-internals telemetry; `None` outside the gait controller.
    pub debug: Option<DebugInfo>,
}

/// Tuning for the control layer. Everything here is a *decision* knob;
/// solver hardware (compliance/ζ) lives in [`crate::actuate::ActuatorConfig`],
/// and rig geometry (bone lengths, torso length, hip height, floor) lives in
/// [`walker_math::LowerBodyConfig`] — seeded once from the rig at spawn, never
/// guessed here.
#[derive(Debug, Clone, Copy)]
pub struct ControlConfig {
    /// Max horizontal hip drift toward the foot midpoint while standing, px/s.
    pub stand_settle_rate: f32,
    /// Speed magnitude (px/s) below which a move command means "stop".
    pub move_threshold: f32,
    /// Boost: seconds to slide the FRONT foot (the one ahead of the hip in
    /// travel) to directly under the hip, then hold. The gather only needs to
    /// outlast the handover event (see [`boost_handover_due`]). The back foot
    /// stays planted: support is always BEHIND ξ while walking (see
    /// [`BoostStartCtrl`]).
    pub boost_gather_ts: f32,
    /// Boost→Walking handover lead, seconds: the DCM approximation
    /// `ξ ≈ com + v_com·τ` (τ ≈ 1/ω₀ at standing height). The launch releases
    /// when this leads past the frontmost foot — [`boost_handover_due`].
    pub boost_lead_tau: f32,
    /// Boost crouch time, seconds: the plant depths ease from the blueprint
    /// rest depths to `LowerBodyConfig::hip_height` over this window instead
    /// of stepping there on the first boost tick. A step on a planted chord is
    /// a velocity kick — a 5 px squash (`HIP_HEIGHT=98`) drove the hip
    /// 7→31 px/s DOWN and −11→−61 px/s BACKWARD in a single tick, walked the
    /// hip 9 px behind its start, and because ξ = com + v·τ then never passed
    /// the frontmost foot the launch never released: the boost ran its whole
    /// cell and the gait handed over with the CoM behind both plants.
    pub boost_crouch_ts: f32,
    /// Boost push-off, px: extend the BACK leg's chord (the one pointing
    /// against travel) this far along its own hip→foot direction, ramped in
    /// from half a gather window. The pushing foot is flagged `stance` for the
    /// duration — a swing foot rides the idle 1e-2 tether and has no authority
    /// to push with. Clamped to the reach the leg actually has left
    /// (`thigh + calf − chord`): the v10 back foot already sits at 111 px of a
    /// 110 px leg, so a push only has room AFTER a crouch — crouch first, then
    /// extend, exactly like a real launch. Default **0** (off).
    pub boost_push: f32,
    /// Boost push-off ramp, seconds (smoothstep; a step is a velocity kick).
    pub boost_push_ts: f32,
    /// Boost **step two**: move **both** plant targets this far BACKWARDS along
    /// travel, so both legs extend behind the body and the reaction pushes the
    /// hips FORWARD. 100 % of this displacement is forward travel, unlike the
    /// ~30 % a chord extension gives (the chord is ~18° off vertical).
    ///
    /// The launch is explicitly two steps, in this order:
    /// 1. **squash** — `rest_shift` eases both plant depths toward
    ///    `hip_height` over `boost_crouch_ts` (vertical only, nothing moves in
    ///    x), with both feet support so the HIP is pulled down;
    /// 2. **move both feet backwards** — this knob, starting only once step 1
    ///    has landed, because the legs need the crouch's reach room before they
    ///    can translate: each foot is clamped by its own
    ///    `sqrt(reach² − y²) − |x|` (~50 px for the gathered front foot, ~15 px
    ///    for the back one at `hip_height = 96`, none at the v10 rest depth).
    ///
    /// Release is unchanged: the DCM `ξ = com + v_com·τ` passing the frontmost
    /// foot ([`boost_handover_due`]). Default 15 px, **back foot only** — see
    /// [`Self::boost_kick_front`].
    pub boost_kick: f32,
    /// Boost step two, the **front** foot's share of the backward translation,
    /// px. Default **0**: the gathered front foot is the support the body is
    /// standing on, so dragging it backwards removes that support and tips the
    /// body back (measured: the two-feet version fell backwards). Keep this at 0
    /// and let the back leg do the pushing.
    pub boost_kick_front: f32,
    /// Boost kick-off ramp, seconds. Short = a kick, long = a shove: at 0.04 s
    /// a 15 px drive is ~375 px/s of foot speed, fast enough to beat the slip
    /// that turned the first (0.12 s, 8 px) attempt into a drag.
    pub boost_kick_ts: f32,
    /// Boost **hip thrust**, px/s² (`BOOST_HIP_ACCEL`). While the launch is
    /// pushing (`since ≥ boost_crouch_ts`), `actuate_stage` adds one tick of
    /// horizontal `Δv = dir · accel · dt` to the **hip particle `P3`**, as an
    /// idempotent velocity overwrite (last write wins, so a lost or duplicated
    /// application can never accumulate energy).
    ///
    /// This is the one place the launch puts force where it belongs. Every
    /// pose-level push can only move FEET, and a foot that slides delivers
    /// almost nothing (measured: 6 px of foot drag → 0.6 px of hip travel). The
    /// speed the gait inherits is the speed of the BODY, so it is set directly.
    /// At 300 px/s² over the 0.29 s launch that is ~87 px/s of forward speed —
    /// the cruise the plan asks for. 0 disables it.
    pub boost_hip_accel: f32,
    /// Jump **launch impulse**, px/s: the vertical `Δv_y` applied to the hip
    /// particle `P3` when the jump's power stroke fires, as an idempotent
    /// velocity write (same pattern as [`Self::boost_hip_accel`], on the other
    /// axis).
    ///
    /// This is the jump's *only* real authority. The pose-level strut is a
    /// rest-length servo whose travel is capped by the leg's extension budget:
    /// standing already sits at 104.5 of 110 px, leaving **5.5 px**, so the
    /// measured apex saturated there no matter what the law asked for, and any
    /// crouch deep enough to add stroke tipped the body 91° (see
    /// `plans/walker-jump-findings.md`). The legs keep their job — support and
    /// attitude — but the height comes from this impulse.
    ///
    /// `v0 = sqrt(2·g·apex)`; for `apex = 28 px`, `g = 980` ⇒ ~234 px/s.
    pub jump_launch_impulse: f32,
    /// Jump **Load→Launch gate**, chord ratio (`JUMP_FIRE_R`). Default `0.8`.
    ///
    /// The authored jump clip is a replay: its shape is a pure function of the
    /// stroke clock. The one place that hurt is `Load→Launch` — on a run-up hop
    /// the timer fired the power stroke while the feet were still unplanted, so
    /// the extension pushed into an unbraced stance (measured: apex +0.7 px, a
    /// lunge) instead of lifting the body. `plans/jump-ppo-residual-polar-
    /// action.md` §11's fix: hold the cursor at the crouch key until the
    /// MEASURED chord has actually compressed — `mean(|foot − hip|)/leg_len <
    /// jump_fire_r` over the touching feet — exactly as `Flight→Land` already
    /// waits for contact. The shape keys are untouched; only the advance rule
    /// for `t` gains a gate. `<= 0.0` disables the gate (pure clock replay).
    pub jump_fire_r: f32,
    /// Jump Load→Launch gate fallback, seconds (`JUMP_LOAD_CAP`). Default
    /// `0.30` — a little longer than the clip's natural `0.22 s` load, so a
    /// healthy crouch fires on compression and only a body that never loads
    /// waits for the cap. Never a hang: the stroke always launches.
    pub jump_load_cap: f32,
    /// Jump **landing hold**, seconds (`JUMP_LAND_HOLD`). Default `1.0`.
    ///
    /// Touchdown is the *start* of landing, not the end: the body still has to
    /// absorb the impact, kill its vertical velocity, and stand back up. The
    /// stroke's authored Land segment (`1.04 − 0.79 ≈ 0.25 s`, [`crate::jump_clip`])
    /// plays that absorb, and the controller then holds the **rest stance**
    /// while the body settles. The hold clock runs from **touchdown**, so this
    /// one second includes the absorb — "one second with the feet on the
    /// ground". The episode is only "landed" once the hold has elapsed **and**
    /// the body is finally grounded and upright —
    /// see [`crate::jump::JumpCtrl::landing_complete`].
    ///
    /// `0.0` restores the old behaviour (the stroke is over the moment the Land
    /// segment plays out), which respawned the body the instant it touched down.
    /// A **negative** value disables landing completion entirely, so the stroke
    /// simply re-hops while the jump intent is held (the pre-hold loop).
    pub jump_land_hold: f32,
    /// Jump landing hold **stability gate**, radians (`JUMP_LAND_LEAN`). Default
    /// `0.35`.
    ///
    /// The hold only counts as "landing properly" while the measured lean is
    /// inside this band. A body that lands and then tips over keeps the hold
    /// from completing, so landing is never declared on a toppling body — the
    /// fall gate (elsewhere) owns that failure. `<= 0` disables the check.
    pub jump_land_lean: f32,
    /// Attitude-loop closure: position gain on the MEASURED lean error
    /// (radians → radians). `0.0` keeps `upper_angle` a pure echo of the
    /// solver's model lean — the open loop whose damper (`−kd·ω`) sees fiction
    /// ω≈0 while the gait kicks the real torso, so the wobble grows until the
    /// body falls. Nonzero routes the command through
    /// [`walker_math::attitude_lean_pd`]: model lean = bias, correction PD on
    /// the measured lean/rate. This keeps the model's integral memory;
    /// hard-stamping θ/ω from reality instead is a gain-1 echo (zero restoring
    /// force) and collapsed FASTER (sync120: clamp by t=2.5, down by t=3).
    /// Gains are angle→angle, so they are ~450x smaller than the model's 45/11
    /// acceleration-domain pair. Sweep on walk_in_120 (10s track, same rig):
    /// (0,0) fell at ~9.5s with v_filt runaway 163→209; (0.4,0.2) fell at 5.5s
    /// — hard position feedback destabilizes; (0,0.15) damped wobble but still
    /// ran away to 202 and fell at 11.1s; (0.2,0.3) fell at 4.9s. The baked
    /// (0.1,0.15): v_filt steady ~150 through t=3–11, lean sd 0.02 (10x the
    /// baseline), survived the whole walk cell.
    pub att_closure_kp: f32,
    /// Attitude-loop closure: rate gain on the MEASURED lean rate (rad/s →
    /// radians). Damps the real wobble the fiction damper cannot see.
    pub att_closure_kd: f32,
    /// Stance-foot press, px (`STANCE_DEPTH`). Default **0** (off ⇒ the pose is
    /// bit-identical to the solver output). When nonzero, `WalkingCtrl::step`
    /// extends the STANCE leg's commanded foot a few px FURTHER along the
    /// hip→foot chord as the very last act of the controller, before the
    /// actuator reads the pose. Pressing along the leg axis (not straight down)
    /// loads the foot into the floor the way the strut actually pushes, and
    /// leaves the planner's geometry (`floor_y`, plants, swing targets) and the
    /// vertical loop completely untouched — it is a pure actuation preload.
    ///
    /// Shaped by a stance-phase envelope: mild at touchdown and liftoff,
    /// strongest mid-stance (`sin(π·age/T_stance)`), so it never yanks at the
    /// stance boundaries where the contact is being made/broken.
    pub stance_press_depth: f32,
    /// Stance **pin**, px-free switch (`STANCE_PIN`). Default **false**.
    ///
    /// The walking pose is emitted as `measured_hip + (plant − solver_hip)`, so
    /// every stance target rides the body: the commanded foot travels forward
    /// with the hip for the whole stance, and the actuator drags the real foot
    /// with it (measured: a stance foot moving at up to 1283 px/s while the
    /// body moves ~100). Friction cannot hold a point that is being carried —
    /// see `plans/actuator-frame-divergence.md`.
    ///
    /// When on, [`WalkingCtrl`] latches the stance foot's **world x** the first
    /// tick the leg is flagged stance, and emits every later tick of that
    /// stance at the latched x (released on lift-off). The strut rest length and
    /// the knee angle are both derived from the emitted pose, so the whole
    /// actuation chain then agrees with a foot that is actually planted: the
    /// leg pivots over the pin instead of chasing it. Only x is held — y keeps
    /// the hip-relative mapping, because every vertical re-anchor tried so far
    /// lost the over-extension the body was standing on.
    ///
    /// A physical hold (an external position constraint on the foot particle)
    /// was added on top of this and **reverted**: it does remove the residual
    /// ±13 px of ankle travel around the pin, but the walk loses the speed-
    /// control tendency and stops looking natural, because a foot that cannot
    /// move at all turns every servo error into body load. The command-side pin
    /// alone is the version that walks well. Default **true** (`STANCE_PIN=0`
    /// disables it).
    pub stance_pin: bool,
    /// Simple gait **commanded hip depth**, px below the measured hip to the
    /// foot target (Vello y-down). Smaller than the rig's standing hip→foot
    /// distance ⇒ the leg is asked to fold, the planted foot pushes back, and
    /// the body squats to this depth. The squat is what gives the stance leg
    /// horizontal reach: at `reach = 110` and depth `92`, the hip can travel
    /// `sqrt(110² − 92²) ≈ 60 px` over a pinned foot before full extension.
    /// **Must** stay below `thigh_len + calf_len − margin` or the hip cannot
    /// translate at all (a fully extended leg is a vertical strut).
    pub walk_hip_height: f32,
    /// Squat ramp, seconds. The depth eases from the measured entry depth to
    /// [`Self::walk_hip_height`] over this window; a step is a chord-velocity
    /// kick through the struts (see `boost_crouch_ts`).
    pub walk_crouch_ts: f32,
    /// Double-support dwell, seconds, between one foot's touchdown and the
    /// other's lift-off. Also sets the stance estimate used for the swing lead
    /// (`T_stance ≈ swing_ts + 2·double_ts`).
    ///
    /// Default **0**: the swings run back-to-back (one foot is always the
    /// support) instead of pausing with both planted. A 0.10 s dwell was
    /// measured as 13 frames of double support between every swing; removing
    /// it raised the walking speed 18.7 → 22.8 px/s with the same hip height
    /// and regular plant spacing. The FSM still needs the touchdown tick to
    /// register the new stance pin, so ~1-2 ticks of overlap remain — that is
    /// the discrete handoff, not a dwell.
    pub walk_double_ts: f32,
    /// Torso velocity servo gain, 1/s: `α = kp·(v_ref − v_hip.x)`. The drive
    /// is applied to `P2`+`P3` as a per-tick impulse (see
    /// [`ControlOut::torso_accel`]). This is **the** walking authority in the
    /// simple gait — the legs only place feet and hold height.
    pub walk_force_kp: f32,
    /// Torso drive saturation, px/s². Ground friction is the only reaction, so
    /// an unbounded command just slides the stance foot; keep the requested
    /// acceleration inside what one loaded foot can hold (≈ μ·g).
    pub walk_force_accel_max: f32,
    /// Speed below which a finished move command releases the gait back to
    /// [`LocoMode::Standing`], px/s. Above it the FSM keeps `Walking` alive so
    /// the torso servo can brake to a stop instead of the pose hold coasting
    /// into a fall.
    pub walk_stop_speed: f32,
    /// Route move commands through [`LocoMode::Learned`] instead of the authored
    /// [`Walking`](LocoMode::Walking) gait (`plans/ppo-learned-walker.md`).
    /// Off by default so every existing scene/test keeps the DCM pipeline; the
    /// training app and the `POLICY=` deploy path turn it on. The policy itself
    /// lives on `WalkerConfig` (this struct is `Copy`); see
    /// [`crate::walker::WalkerConfig::learned`].
    pub use_learned: bool,
    /// The gait is the standalone kinematic walker (`LowerBodyConfig::kinematic`).
    /// Mirrored here so the FSM can keep jump intent INSIDE the gait (a hop is a
    /// step where both feet swing) instead of routing it to the jump stroke.
    pub kinematic: bool,
}

impl Default for ControlConfig {
    fn default() -> Self {
        Self {
            // Off by default (0 ⇒ no impulse): the stroke's own extension is
            // the control case; a nonzero `JUMP_IMPULSE` turns on the real
            // authority (see the field docs). `qa_prompt`/harness set it.
            jump_launch_impulse: 0.0,
            // Gate the authored Load→Launch on measured compression (§11).
            jump_fire_r: 0.8,
            jump_load_cap: 0.30,
            // Landing is a window, not an instant: 1.5 s of grounded time after
            // touchdown (absorb + a held rest stance) before the landing counts.
            // On touchdown the body is still extended and carries momentum; 1 s
            // was measured too short to settle.
            jump_land_hold: 1.5,
            jump_land_lean: 0.35,
            stand_settle_rate: 40.0,
            move_threshold: 5.0,
            // Deliberately BELOW the gait's own cruise lean (~0.15 rad): the
            // gathered feet already put ξ ahead of both plants at handover, so
            // the lean only needs to nudge, not launch. A hard tilt (0.25)
            // overshoots 120 px/s, sags z_com, and ω₀ = √(g/z_com) inflates
            // x_max — the runaway that collapsed the hip ~100 px. Measured
            // lean 0.05: symmetric steps, bounded sag, avg ~94 px/s.
            // Front foot sweeps 39.5 px inward over this window; the handover
            // event fires partway through it (~0.3 s), so the gather only has
            // to be fast enough to MEET ξ, never overshoot past it.
            boost_gather_ts: 0.4,
            // 1/ω₀ at hip_height ≈ 104 (ω₀ = √(980/104) ≈ 3.07): the DCM's
            // velocity lead over the CoM.
            boost_lead_tau: 0.33,
            // Long enough to be a ramp at 90 Hz (≈ 23 ticks), short enough
            // that the crouch is in place before the handover event.
            boost_crouch_ts: 0.25,
            // Off by default: the launch stays a pure leaned stance until a
            // sweep says the push helps.
            boost_push: 0.0,
            boost_push_ts: 0.3,
            // On by default, but the reach clamp makes it a no-op unless the
            // launch is crouched (see the field docs).
            boost_kick: 15.0,
            boost_kick_front: 0.0,
            boost_kick_ts: 0.04,
            // ~90 px/s of forward speed over the 0.29 s launch.
            boost_hip_accel: 300.0,
            // Validated on the 10s track (see the field docs): full-walk
            // survival + 10x wobble damping vs the open loop.
            att_closure_kp: 0.1,
            att_closure_kd: 0.15,
            // Off by default: the walking pose stays bit-identical to the
            // solver output until a sweep says otherwise.
            stance_press_depth: 0.0,
            // On by default: the stance foot holds its world x.
            stance_pin: true,
            // ~12 px below the QA rig's standing hip→foot depth (~104), so the
            // stance leg has real horizontal reach instead of standing at full
            // extension. Sweepable with WALK_HIP_HEIGHT.
            walk_hip_height: 92.0,
            walk_crouch_ts: 0.25,
            // No double-support dwell: the next swing starts as the previous
            // foot lands (see the field docs). A 0.10 s dwell was 13 frames of
            // both-feet-planted between every swing.
            walk_double_ts: 0.0,
            // 120 px/s of error ⇒ 360 px/s², inside a ~0.35 g foot budget;
            // clamp so a slipped foot is never asked for more than it can hold.
            walk_force_kp: 3.0,
            walk_force_accel_max: 450.0,
            walk_stop_speed: 12.0,
            // The authored gait is the default; the learned path is opted into
            // by the training app / `POLICY=` deploy.
            use_learned: false,
            kinematic: false,
        }
    }
}

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// A pose that commands exactly what physics currently has: measured hip,
/// measured feet, measured attitude. Emitted targets collide with the live
/// pose inside actuate's dead zone, so a hold is genuinely inert.
///
/// Used by the two unimplemented controllers so the wiring, telemetry, and
/// mode machine can be exercised end-to-end before their algorithms land.
#[inline]
pub fn hold_pose(
    fiction: &Fiction,
    _cfg: &ControlConfig,
    mode: LocoMode,
    facing: f32,
) -> ControlOut {
    ControlOut {
        pose: Pose {
            hip: fiction.hip,
            left_foot: FootPose {
                pos: fiction.feet[0].pos,
                stance: fiction.feet[0].touching,
            },
            right_foot: FootPose {
                pos: fiction.feet[1].pos,
                stance: fiction.feet[1].touching,
            },
            facing,
            upper_angle: fiction.lean,
            stance_split: false,
        },
        hip_vel: fiction.v_hip,
        jump_impulse: 0.0,
        torso_accel: Vec2::ZERO,
        plan: [Vec2::new(f32::NAN, f32::NAN); 2],
        mode,
        debug: None,
    }
}

// ---------------------------------------------------------------------------
// Controllers
// ---------------------------------------------------------------------------

/// The controller contract. One call per fixed tick.
///
/// `facing` is the character's travel orientation (`+1` = `+x`), a spawn-time
/// constant rather than command state — but it is one of the five pose elements
/// control produces, so it is passed here instead of being patched in later.
pub trait Step {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut;
    fn mode(&self) -> LocoMode;
}

/// Balanced quiet stance: the **v10 rest pose**, hardcoded.
///
/// # The pose is translation-invariant, so only offsets matter
/// The actuate layer never reads a world position: it consumes only the
/// hip→foot chord (IK knee), the hip→knee→foot angle (knee joint), and the
/// `P3→P2` axis rotated by `upper_angle` (hip joint). The hip particle is free
/// (no position constraint). So `pose.hip` can be anything — moving it in world
/// space changes *nothing*. What actuates the legs is the **shape**: the two
/// hip→foot offset vectors and the lean.
///
/// That is why this controller feeds **no physics feedback**: every value it
/// emits is a constant offset from the blueprint's rest pose. Reading the
/// measured hip or feet here would close a loop and let a sag walk away.
///
/// # The constants
/// Taken from `v10.character.json` (SVG units, then × 0.5 spawn scale), all
/// measured from `P3` (the hip):
///
/// | particle | SVG offset from `P3` | scale-0.5 px |
/// |---|---|---|
/// | `P2` (waist ref) | `( 0.0, −70.0)` | `( 0.0, −35.0)` |
/// | `P40` (L knee) | `(−33.0, 106.0)` | `(−16.5, 53.0)` |
/// | `P41` (R knee) | `( 39.0, 103.0)` | `( 19.5, 51.5)` |
/// | `PLLL` (L foot) | `(−66.0, 212.0)` | `(−33.0, 106.0)` |
/// | `PRLL` (R foot) | `( 79.0, 206.0)` | `( 39.5, 103.0)` |
///
/// Note the rest leg is **fully extended** (hip→foot ≈ 111 px ≈
/// `thigh + calf`), not a bent-knee drop pose: that is what the rig stands on
/// with no actuation at all. Commanding any shorter chord asks the knee to fold
/// against two rigid distance bones, which is what collapsed the stance.
#[derive(Debug, Clone, Copy)]
pub struct StandingCtrl {
    /// Seconds spent standing (telemetry; also lets later hysteresis gates read
    /// a settle time).
    pub since: f32,
    /// Hardcoded `P3 → PLLL` offset, px, vello y-down. Left foot.
    left_foot_offset: Vec2,
    /// Hardcoded `P3 → PRLL` offset, px, vello y-down. Right foot.
    right_foot_offset: Vec2,
}

/// v10 rest offsets under `P3`, px at spawn scale 0.5 (y-down: +y is below).
const REST_LEFT_FOOT: Vec2 = Vec2::new(-33.0, 106.0);
const REST_RIGHT_FOOT: Vec2 = Vec2::new(39.5, 103.0);

impl StandingCtrl {
    pub fn new(_lower: &walker_math::LowerBodyConfig) -> Self {
        Self {
            since: 0.0,
            left_foot_offset: REST_LEFT_FOOT,
            right_foot_offset: REST_RIGHT_FOOT,
        }
    }
}

impl Step for StandingCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        _cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if dt > 0.0 {
            self.since += dt;
        }
        // Anchor the frame at the measured hip so the *world* pose is right, but
        // emit only hardcoded offsets: the shape is constant, so the emitted
        // joint rests coincide with the v10 rest pose and land in actuate's dead
        // zone. The body then stands on its own rigid bones, exactly as it does
        // with no actuation at all.
        let hip = fiction.hip;
        let left_foot = hip + self.left_foot_offset;
        let right_foot = hip + self.right_foot_offset;

        ControlOut {
            pose: Pose {
                hip,
                left_foot: FootPose {
                    pos: left_foot,
                    stance: fiction.feet[0].touching,
                },
                right_foot: FootPose {
                    pos: right_foot,
                    stance: fiction.feet[1].touching,
                },
                facing,
                // The rest pose's `P3→P2` axis is straight up (offset
                // `(0, −35)`), so the attitude command is upright.
                upper_angle: 0.0,
                stance_split: false,
            },
            hip_vel: Vec2::ZERO,
            jump_impulse: 0.0,
            torso_accel: Vec2::ZERO,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Standing,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Standing
    }
}

/// Simple gait phase. Only the feet are scheduled; the body is driven by
/// [`ControlOut::torso_accel`], and the stance legs hold it up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WalkPhase {
    /// Both feet pinned to their world x. The next swing starts after
    /// [`ControlConfig::walk_double_ts`] (plus the squat ramp on the first one).
    DoubleSupport,
    /// One foot is in the air, moving to its next plant.
    Swing,
}

/// The **simple force-driven walk**.
///
/// The architecture is deliberately split:
///
/// - **Torso**: a horizontal velocity servo (`walk_force_kp`) emits
///   [`ControlOut::torso_accel`], applied by `actuate_stage` as an impulse to
///   `P2` and `P3` together. The upright couple therefore never sees a spine
///   error and does not eat the drive as a lean.
/// - **Legs**: only two jobs — hold the body up (the hip↔foot strut + knee
///   triangle) and place feet. A stance foot is pinned in **world x**; the
///   swing foot arcs to a lead computed from the measured speed. There is no
///   DCM/capture-point law: the torso servo regulates speed, the feet keep the
///   support under it.
/// - **Squat**: the commanded depth eases from the entry depth to
///   [`ControlConfig::walk_hip_height`] so the stance leg has horizontal reach.
///   At full extension a pinned foot + rigid strut leaves the hip no horizontal
///   travel at all, so the squat is a precondition, not a style choice.
///
/// The controller integrates only schedule state (phase clock, pins, swing
/// endpoints) and reads the body through [`Fiction`] — Law 2.
#[derive(Debug, Clone)]
pub struct WalkingCtrl {
    /// Swing duration, seconds (from [`LowerBodyConfig::swing_duration_ts`]).
    swing_ts: f32,
    /// Swing foot lift, px (from [`LowerBodyConfig::step_height`]).
    step_height: f32,
    /// Full leg reach `thigh_len + calf_len`, px.
    reach: f32,

    seeded: bool,
    /// Seconds since the gait began (squat + force ramp clock).
    since: f32,
    /// Measured hip→foot depth at entry, evaluated into the squat.
    entry_depth: f32,

    phase: WalkPhase,
    timer: f32,
    /// Foot that swings at the next lift-off.
    swing_leg: usize,
    /// World x of each stance pin.
    pin_x: [f32; 2],
    swing_from_x: f32,
    swing_to_x: f32,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,
}

impl WalkingCtrl {
    pub fn new(cfg: &LowerBodyConfig) -> Self {
        Self {
            swing_ts: cfg.swing_duration_ts.max(0.05),
            step_height: cfg.step_height.max(0.0),
            reach: (cfg.thigh_len + cfg.calf_len).max(1.0),
            seeded: false,
            since: 0.0,
            entry_depth: 0.0,
            phase: WalkPhase::DoubleSupport,
            timer: 0.0,
            swing_leg: 0,
            pin_x: [0.0; 2],
            swing_from_x: 0.0,
            swing_to_x: 0.0,
            steps: 0,
        }
    }

    /// Travel sign from the command, falling back to facing.
    fn travel_sign(cmd: &Command, facing: f32) -> f32 {
        let vx = cmd.vx();
        if vx.abs() > 1e-3 {
            vx.signum()
        } else if facing < 0.0 {
            -1.0
        } else {
            1.0
        }
    }

    /// First tick: latch the measured plants and pick the trailing foot to
    /// swing first (the front foot supports the first step).
    fn seed(&mut self, cmd: &Command, fiction: &Fiction, facing: f32) {
        self.seeded = true;
        self.since = 0.0;
        self.phase = WalkPhase::DoubleSupport;
        self.timer = 0.0;
        self.steps = 0;

        let mut depth = 0.0;
        for i in 0..2 {
            self.pin_x[i] = fiction.feet[i].pos.x;
            depth += (fiction.feet[i].pos.y - fiction.hip.y) * 0.5;
        }
        self.entry_depth = depth.clamp(20.0, self.reach);

        let s = Self::travel_sign(cmd, facing);
        let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
        self.swing_leg = if behind(0) <= behind(1) { 0 } else { 1 };
        self.swing_from_x = self.pin_x[self.swing_leg];
        self.swing_to_x = self.swing_from_x;
    }
}

impl Step for WalkingCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        if !self.seeded {
            self.seed(cmd, fiction, facing);
        }
        let dt = dt.max(0.0);
        self.since += dt;
        let crouch_t = cfg.walk_crouch_ts.max(1e-3);

        // ---- Squat: ease the commanded hip→foot depth down ----
        let ramp = smoothstep01(self.since / crouch_t);
        let depth = (self.entry_depth
            + (cfg.walk_hip_height - self.entry_depth) * ramp)
            .clamp(20.0, (self.reach - 4.0).max(20.0));
        // Horizontal room the stance leg has at this depth (90 % of the
        // geometric maximum, so the pose never asks for full extension).
        let max_dx = (self.reach * self.reach - depth * depth)
            .max(1.0)
            .sqrt()
            * 0.9;

        let v_cmd = cmd.vx();
        let s = Self::travel_sign(cmd, facing);

        // ---- Gait clock: double support → swing → double support ----
        match self.phase {
            WalkPhase::DoubleSupport => {
                self.timer += dt;
                let wait = if self.steps == 0 {
                    crouch_t + cfg.walk_double_ts.max(0.0)
                } else {
                    cfg.walk_double_ts.max(0.0)
                };
                if self.timer >= wait {
                    // The feet FOLLOW the body: place the plant from the hip's
                    // REAL horizontal speed, never from the command. The legs
                    // are decorative horizontally — the torso drive is the only
                    // thing that moves the hip, so the stride must be sized by
                    // what the hip is actually doing. Sizing by `v_cmd` (or a
                    // blend) places each foot for a speed the body has not
                    // reached, and the plants ratchet ahead of the hip.
                    let v_along = (fiction.v_hip.x * s).max(0.0);
                    let stance_est = self.swing_ts + 2.0 * cfg.walk_double_ts.max(0.0);
                    let lead = v_along * (self.swing_ts + 0.5 * stance_est);
                    self.swing_from_x = self.pin_x[self.swing_leg];
                    self.swing_to_x = fiction.hip.x + s * lead.clamp(0.0, max_dx);
                    self.phase = WalkPhase::Swing;
                    self.timer = 0.0;
                }
            }
            WalkPhase::Swing => {
                self.timer += dt;
                if self.timer >= self.swing_ts {
                    // Touchdown: freeze the pin at where the foot ACTUALLY
                    // landed, not the predicted command. `swing_to_x` is a
                    // lookahead guess and the foot can plant a few px off it;
                    // using the command as the pin makes the leg servo drag the
                    // planted foot toward a point it is not on — a source of
                    // stance slide. Pinning the measured x gives the servo
                    // zero horizontal pull once loaded.
                    self.pin_x[self.swing_leg] = fiction.feet[self.swing_leg].pos.x;
                    self.swing_leg = 1 - self.swing_leg;
                    self.phase = WalkPhase::DoubleSupport;
                    self.timer = 0.0;
                    self.steps += 1;
                }
            }
        }

        // ---- Foot targets ----
        let swing = self.phase == WalkPhase::Swing;
        let u = if swing {
            (self.timer / self.swing_ts.max(1e-3)).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        for i in 0..2 {
            if swing && i == self.swing_leg {
                // Quintic ease for x: zero velocity AND zero acceleration at
                // both ends, so the foot does not jerk sideways at lift-off or
                // plant.
                let e = smootherstep01(u);
                let x = self.swing_from_x + (self.swing_to_x - self.swing_from_x) * e;
                // `sin²` bell for the lift: zero slope at u=0 and u=1, unlike
                // `sin`, which leaves/arrives with `π·step_height` of vertical
                // speed. Measured with `sin`, the target dropped ~230 px/s into
                // touchdown, the foot lagged ~12 px above it, then snapped down
                // one tick later (855 px/s). The bell lets the foot settle.
                // (A ground-hold variant that flattened the last 20 % was
                // rejected: commanding the foot to the floor while it is still
                // flagged swing fights the contact and launched the body.)
                let s = (std::f32::consts::PI * u).sin();
                let lift = self.step_height * s * s;
                feet[i] = Vec2::new(x, fiction.hip.y + depth - lift);
                stance[i] = false;
            } else {
                feet[i] = Vec2::new(self.pin_x[i], fiction.hip.y + depth);
            }
        }

        // ---- Torso drive: the gait's only horizontal authority ----
        // Ground friction is the reaction, so the drive is grounded-gated and
        // ramped in with the squat. `v_cmd` is 0 during the FSM's braking hold,
        // which makes this decelerate the body to a stop.
        let alpha = if cfg.walk_force_kp != 0.0 && fiction.grounded {
            let err = v_cmd - fiction.v_hip.x;
            (cfg.walk_force_kp * err)
                .clamp(-cfg.walk_force_accel_max, cfg.walk_force_accel_max)
                * ramp
        } else {
            0.0
        };

        ControlOut {
            pose: Pose {
                hip: fiction.hip,
                left_foot: FootPose {
                    pos: feet[0],
                    stance: stance[0],
                },
                right_foot: FootPose {
                    pos: feet[1],
                    stance: stance[1],
                },
                facing,
                // Reference the hip joints to the MEASURED stick, not to zero:
                // the `Upright/P3_P2` couple owns torso attitude, and the hip
                // servos are ~10,000x stiffer — commanding "upright" here turns
                // them into a competing attitude loop.
                upper_angle: fiction.lean,
                stance_split: true,
            },
            hip_vel: Vec2::new(v_cmd, 0.0),
            jump_impulse: 0.0,
            torso_accel: Vec2::new(alpha, 0.0),
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Walking,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Walking
    }
}

/// The launch (plan §5) — the stand→walk bridge: **tilt forward and gather
/// the feet under the hip.** Two jobs, in parallel, inside the boost cell.
///
/// # Why lean instead of push
/// The deadbeat DCM cannot bootstrap from a dead stop with an upright body:
/// ξ ≈ x_CoM sits under the hip, its first steps merely re-place the feet
/// under the CoM, and nothing falls. The old boost tried to create speed with
/// a skate push (sliding one foot toward under-hip), and the boost stopped
/// pushing entirely once it became a static leaned stance. But the measured
/// handover (`evt104.csv`) exposed the rest-pose geometry: the v10 blueprint
/// stands asymmetric (left foot 33 px BEHIND the hip, right foot 39.5 px
/// AHEAD of it). At handover ξ ≈ hip, so the DCM event lifts the *left*
/// (behind-ξ) foot — and the remaining support is the right foot, 39.5 px
/// AHEAD of ξ: a foot ahead of the capture point tips the body BACKWARD. The
/// first step was committed the wrong way, and the gait fell before it ever
/// had forward velocity.
///
/// # The gather
/// So the boost cell does two things: it tilts the stick AND slides the
/// FRONT foot — the one ahead of the hip in travel, right at +39.5 for an
/// eastward boost — inward to directly under the hip (`boost_gather_ts`
/// seconds, then holds). The back foot never moves (it is already behind the
/// hip, zero drag). At handover the lean has put ξ ahead of BOTH plants, and
/// the gathered front foot is the one ξ crossed most recently — so the DCM
/// event lifts *it* first, a step-in-place, and the remaining support is the
/// back foot 33 px BEHIND ξ: the body is planted to fall FORWARD. Gathering
/// both feet instead would leave ξ near-center on lift, inviting the
/// backward-tip / negative-velocity window the `evt104` trace showed; with
/// the back foot held, a foot is always strictly behind ξ while walking.
///
/// Handover is **command-driven**: the pose holds while the command carries
/// the `boost` flag, so for a script the `boost` cell's duration *is* the
/// gather+lean window (it must exceed `boost_gather_ts`), and a plain `move`
/// cell (or a released keyboard modifier) ends it.
#[derive(Debug, Clone, Copy)]
pub struct BoostStartCtrl {
    pub since: f32,
    /// Front-foot gather progress 0..1: 0 = rest offset, 1 = directly under
    /// the hip (x offset 0, rest depth). Ramps over `boost_gather_ts`. The
    /// back foot holds its rest offset throughout.
    pub gather: f32,
    /// Rig standing hip height (`LowerBodyConfig::hip_height`, vello y-down
    /// px). The support (right) plant is placed this depth below the hip
    /// instead of the blueprint's hardcoded 103 px, so `HIP_HEIGHT` crouches
    /// the launch exactly as it crouches the gait. `<= 0` / non-finite falls
    /// back to the rest depth.
    pub hip_height: f32,
    /// Bone reach (`thigh_len + calf_len`, px). The push-off is clamped to
    /// `reach − chord`, so it can never command a leg past full extension.
    pub reach: f32,
}

impl BoostStartCtrl {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        Self {
            since: 0.0,
            gather: 0.0,
            hip_height: lower.hip_height,
            reach: lower.thigh_len + lower.calf_len,
        }
    }
}

impl Default for BoostStartCtrl {
    fn default() -> Self {
        Self::new(&LowerBodyConfig::default())
    }
}

impl Step for BoostStartCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        self.since += dt.max(0.0);
        // Travel sign: command direction if moving, else facing (a boost
        // always carries a nonzero vx through the machine's entry gate).
        let s = if cmd.vx() != 0.0 {
            cmd.vx().signum()
        } else if facing < 0.0 {
            -1.0
        } else {
            1.0
        };
        // Gather only the FRONT foot (offset pointing along travel) to under
        // the hip — x offset 0, rest depth, chord 103-106 of a 110 leg, a
        // slight fold off the full-extension singularity — then hold. The
        // back foot stays planted at its rest offset; the tilt is unchanged.
        self.gather = (self.since / cfg.boost_gather_ts.max(1e-3)).clamp(0.0, 1.0);
        let gather = |off: Vec2| {
            if off.x * s > 0.0 {
                Vec2::new(off.x * (1.0 - self.gather), off.y)
            } else {
                off
            }
        };
        //
        // The RIGHT foot is the support (stance) foot: it is the v10 FRONT
        // foot for an eastward boost and the one the gather pulls under the
        // hip, so it carries the launch. Flagged stance, its strut is active
        // and it also takes the stance press (`STANCE_DEPTH`) — the same
        // chord-aligned extension `WalkingCtrl` applies — so the launch loads
        // the support leg into the floor instead of standing on a relaxed
        // chord that lets the leaned CoM keep rolling forward.
        //
        // The LEFT foot is the swing foot: it holds its rest offset behind the
        // hip and is placed by the angular joints only. Keeping one foot
        // strictly BEHIND the hip is what makes the handover commit the fall
        // forward, so the back foot stays put — unless the push-off is armed,
        // in which case the back leg is the one that pushes (see below).
        let hip = fiction.hip;
        // Rig hip height: the support plant sits at the commanded standing
        // height below the hip, not the blueprint's hardcoded 103 px, so
        // `HIP_HEIGHT` crouches the launch like it crouches the gait. The
        // whole rest pose shifts by the same amount, which keeps the v10
        // asymmetry (left foot 3 px lower than the right) intact.
        let hip_h = if self.hip_height.is_finite() && self.hip_height > 0.0 {
            self.hip_height
        } else {
            REST_RIGHT_FOOT.y
        };
        // The crouch is EASED, never stepped: the plants are holding the whole
        // body, so a depth step is a chord-velocity kick straight through the
        // struts (see `boost_crouch_ts`). At `since = 0` the pose is the
        // blueprint rest pose, i.e. what the body already has.
        let crouch = smoothstep01(self.since / cfg.boost_crouch_ts.max(1e-3));
        let rest_shift = Vec2::new(0.0, (hip_h - REST_RIGHT_FOOT.y) * crouch);
        let ts = cfg.boost_gather_ts.max(1e-3);
        // --- STEP 1: SQUASH (vertical only) -------------------------------
        // `rest_shift` eases both plant targets toward the hip over
        // `boost_crouch_ts`; nothing moves in x yet, and both feet are support
        // so the crouch pulls the HIP down onto planted feet.
        let left_off = gather(REST_LEFT_FOOT + rest_shift);
        let right_off = gather(REST_RIGHT_FOOT + rest_shift);
        // --- STEP 2: MOVE BOTH FEET BACKWARDS -----------------------------
        // Only after the squash has landed. BOTH plant targets translate
        // backwards along travel by the same amount, so the hips are pushed
        // forward whichever foot carries the load — a single back-foot kick
        // only pushes if that one foot grips (measured: it slid 6 px for 0.6 px
        // of hip travel). Each foot is limited by ITS OWN horizontal reach room
        // `sqrt(reach² − y²) − |x|`: the gathered front foot has ~50 px, the
        // back one only ~15 px at 96 and none at the v10 rest depth, which is
        // why the squash comes first.
        let step2_age = (self.since - cfg.boost_crouch_ts.max(1e-3)).max(0.0);
        let step2 = smoothstep01(step2_age / cfg.boost_kick_ts.max(1e-3));
        let reach = self.reach;
        // The BACK leg is the pusher (`boost_kick`); the FRONT foot is the
        // support and stays put (`boost_kick_front`, default 0). Dragging the
        // support backwards removes what the body is standing on.
        let left_back = REST_LEFT_FOOT.x * s <= 0.0;
        let kick_of = |back: bool| {
            let base = if back {
                cfg.boost_kick
            } else {
                cfg.boost_kick_front
            };
            base * step2
        };
        let push_age = step2_age;
        let push_off = |off: Vec2, kick: f32| {
            let room = (reach * reach - off.y * off.y).max(0.0).sqrt() - off.x.abs();
            let kicked = off + Vec2::new(-s * kick.min(room.max(0.0)), 0.0);
            // `BOOST_PUSH` (default 0) rides on top: extend the kicked chord
            // along itself, which reacts on the hip up-and-forward and lifts the
            // body out of the crouch. Clamped to the reach left too.
            let push = cfg.boost_push.min((reach - kicked.length()).max(0.0))
                * smoothstep01(push_age / cfg.boost_push_ts.max(1e-3));
            chord_extend(kicked, push)
        };
        let left_off = push_off(left_off, kick_of(left_back));
        let right_off = push_off(right_off, kick_of(!left_back));
        // BOTH feet are SUPPORT for the whole launch. A swing-flagged foot
        // rides the idle 1e-2 tether, so the crouch ramp merely lifts it off
        // the floor and the kick then drags it through the air — the back leg
        // must be a stance leg from the entry tick for its strut to carry load.
        let left_stance = true;
        let right_stance = true;
        // Press envelope: `stance_press` peaks at `age = t_stance / 2`, so the
        // launch ramps in over the first half of the gather window and then
        // holds at full depth (`self.since` is clamped, pinning `age`).
        let press_timer = ts - self.since.min(ts * 0.5);
        let depth = cfg.stance_press_depth;
        // Never command a chord past the bone reach: the back leg is already at
        // 111 px of a 110 px leg at the v10 rest depth, and the press adds to it.
        let left_off = clamp_len(
            stance_press(depth, ts, left_stance, press_timer, left_off),
            self.reach,
        );
        let right_off = clamp_len(
            stance_press(depth, ts, right_stance, press_timer, right_off),
            self.reach,
        );
        ControlOut {
            pose: Pose {
                hip,
                left_foot: FootPose {
                    pos: hip + left_off,
                    stance: left_stance,
                },
                right_foot: FootPose {
                    pos: hip + right_off,
                    stance: right_stance,
                },
                facing,
                // No pre-lean: the launch is upright and the KICK supplies the
                // forward drive (`boost_kick`). The old 0.05 rad tilt only
                // bought ~1.8 px of CoM offset and, because the torso target is
                // referenced to the live thigh, it also had to be paid for in
                // pitch. Upright keeps the attitude loop's reference vertical
                // for the whole cell.
                upper_angle: 0.0,
                stance_split: false,
            },
            // The boost commands no velocity: it is a held pose. Telemetry
            // reads the real forward creep only after the walking handover.
            hip_vel: Vec2::ZERO,
            jump_impulse: 0.0,
            torso_accel: Vec2::ZERO,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::BoostStart,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::BoostStart
    }
}

/// The **vertical hop** — loop 2's `Stand → Load → Launch → Flight → Land`
/// stroke, delivered through the stance chord instead of a leg-PD height
/// target.
///
/// # Why the chord is the actuator
/// [`crate::actuate`] consumes only the pose *shape*: a `stance: true` foot gets
/// a stiff hip↔foot strut at `|hip − foot|`. So shortening a stance foot's
/// offset while it is friction-planted pulls the hip **down** (Load), and
/// re-extending it pushes the hip **up** (Launch). `pose.hip` itself is a free
/// anchor. That is the same channel [`crate::control::BoostStartCtrl`] uses for
/// its crouch, and the channel the `ppo-learned-walker` branch measured lifting
/// the hip ~25 px — the physics of the stroke is proven, only the controller
/// is new.
///
/// # The law is loop 2's, not a new one
/// The stroke depth per hop comes from [`walker_math::update_delta_l`]
/// (`Δl = Δl_prev + k_p·(h_desired − h_apex)`), the launch release from
/// [`walker_math::apex_to_launch_speed`] (altitude-aware: coast from *here* to
/// the target apex), and the apex is the **measured** rise, so the integrator
/// closes on real ground reaction rather than a timer. See
/// `plans/raibert-xpbd-2d-walker.md` §5 and `plans/vertical-stabilizer.md`.
///
/// # Spin and landing (the reason this is more than a timer)
/// In flight there is no external torque about the CoM, so `L` is conserved:
/// the landing tilt is `ω_com · T_flight`. Two authored countermeasures, both
/// closed form (no learning):
///
/// - **Load spin-nulling.** The rest stance is asymmetric by construction
///   (left `x = −33`, right `x = +39.5`), so a symmetric stroke *must* produce
///   torque `τ ∝ x_L·F_L + x_R·F_R`. Cancelling it needs
///   `F_L/F_R = −x_R/x_L = 1.197`: press the behind foot ~20 % harder. Applied
///   as a differential depth scale during Load.
/// - **Land absorb.** Any residual `L` at touchdown is spent by the ALIPM
///   catch offset (`walker_math::alipm_offset`) — the same `k_L` term the
///   walking gait now ships, which is exactly the right shape for absorbing
///   conserved spin on contact.
///
/// `jump_apex` should stay modest (≈25–30 px): flight time grows as `√apex`,
/// so a tall hop multiplies the conserved-spin tilt for free.
#[derive(Debug, Clone)]
pub struct JumpCtrl {
    phase: JumpPhase,
    /// Seconds inside the current phase (guards the edge cases only — every
    /// real transition is measured).
    t: f32,
    /// `Δl` from loop 2's law: the crouch depth this hop banks.
    delta_l: f32,
    /// Measured apex rise of the last completed hop (`h_apex` in the law).
    h_apex_prev: f32,
    /// Measured hip y at Load entry (vello y-down). All depths are relative to
    /// this, so the stroke inherits the body's actual standing height.
    stand_y: f32,
    /// Running max rise this hop (vello y-down: `rise = stand_y − hip.y`).
    h_apex: f32,
    /// True once the current stroke has been seeded (Load entry).
    seeded: bool,
    /// Set when the power stroke releases; the next emit applies the vertical
    /// launch impulse to the hip particle (one tick only).
    fire_impulse: bool,
    /// Set once the single authored hop has absorbed and recovered. The
    /// controller then holds the rest shape (no re-arm) so it cannot ratchet
    /// the body down hop after hop; the command ends the mode.
    done: bool,
    /// The measured floor line at seed (max measured foot y). Seeded from
    /// reality, not `hip_height`, because the standing strut leaves the feet a
    /// few px above `hip_height` — clamping to the config value would shorten
    /// the rest chord on every tick.
    floor_est: f32,
    /// The measured hip y the design height is measured from
    /// (`floor_est − stance_h`). The grounded pose is expressed as an absolute
    /// height above the floor, NOT as an offset from the drifting hip.
    stand_hip_y: f32,
    /// The world x the grounded pose is anchored at (measured hip x at seed).
    /// Held fixed, NOT tracked: following the measured x is what let the feet
    /// ride the falling body (measured −90 px drift).
    anchor_x: f32,
    /// The two **world** plant points (measured feet at seed). While grounded
    /// the commanded feet sit exactly here — the walking gait's stance latch,
    /// extended to y as well.
    plant_l: Vec2,
    plant_r: Vec2,
    /// Flight tuck: the foot offsets relative to the MEASURED hip, captured on
    /// the release tick. In flight the feet ride the body rigidly
    /// (`foot = fiction.hip + fly_*`), so the strut length is held constant and
    /// the compliant leg cannot drag the impulse back down. Captured relative to
    /// the measured hip, they equal `plant_*` on the first flight tick — the
    /// pose stays continuous across the Launch→Flight boundary.
    fly_l: Vec2,
    fly_r: Vec2,
    /// Completed touchdown count (telemetry/tests).
    pub hops: u32,
    /// Gait config copy: supplies `jump_apex`, `k_p_apex`, `launch_accel`,
    /// `gravity`, the leg lengths and the loop-3 gains.
    cfg: LowerBodyConfig,
}

/// The jump stroke's phases. Mirrors the loop-2 machine
/// ([`walker_math::VerticalPhase`]) but is owned here because the actuator is
/// the chord, not the solver's height integrator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JumpPhase {
    /// Chord shortens toward the banked crouch; feet planted. This is the
    /// window where spin is nulled while friction is available.
    Load,
    /// Chord re-extends to the rest length: the power stroke.
    Launch,
    /// Airborne. Stance off; shape held; loop 3 re-orients in the air.
    Flight,
    /// Touchdown: stance back on, chord absorbs, residual `L` spent on the aim.
    Land,
}

/// The v10 rest offsets the whole stack stands on (spawn scale 0.5). The jump
/// reuses them so a landed hop leaves the body exactly where standing would.
const JUMP_REST_LEFT: Vec2 = Vec2::new(-33.0, 106.0);
const JUMP_REST_RIGHT: Vec2 = Vec2::new(39.5, 103.0);

impl JumpCtrl {
    pub fn new(lower: &LowerBodyConfig) -> Self {
        Self {
            phase: JumpPhase::Load,
            t: 0.0,
            delta_l: 0.0,
            h_apex_prev: 0.0,
            stand_y: 0.0,
            h_apex: 0.0,
            seeded: false,
            fire_impulse: false,
            done: false,
            floor_est: 0.0,
            stand_hip_y: 0.0,
            anchor_x: 0.0,
            plant_l: Vec2::ZERO,
            plant_r: Vec2::ZERO,
            fly_l: Vec2::ZERO,
            fly_r: Vec2::ZERO,
            hops: 0,
            cfg: lower.clone(),
        }
    }

    /// Ease factor on normalized phase time (zero slope at both ends): every
    /// chord length change is a velocity kick through the whole body.
    fn ease(&self, dur: f32) -> f32 {
        if dur <= 0.0 {
            return 1.0;
        }
        smoothstep01(self.t / dur)
    }

    /// Crouch depth banked for this hop, from loop 2's law. First hop:
    /// `Δl = k_p·jump_apex` (`h_apex_prev = 0`).
    fn bank_delta_l(&mut self) {
        self.delta_l = walker_math::update_delta_l(
            self.delta_l,
            self.cfg.jump_apex,
            self.h_apex_prev,
            self.cfg.k_p_apex,
        );
        // Never ask for more crouch than the legs have: the chord must stay
        // above the knee-fold floor (`crouch_height` above the floor).
        let max_crouch = (self.cfg.hip_height - self.cfg.crouch_height).max(0.0);
        self.delta_l = self.delta_l.clamp(0.0, max_crouch);
    }

    /// Mean rest depth of the two jump offsets — the standing hip height above
    /// the measured floor line (`floor − stance_h`). With the v10 rest offsets
    /// this is 104.5 px, which reproduces the measured standing hip (≈203.5 for
    /// a 308 floor).
    fn stance_h() -> f32 {
        0.5 * (JUMP_REST_LEFT.y + JUMP_REST_RIGHT.y)
    }

    /// Differential depth scale that nulls the stroke's torque about the CoM.
    ///
    /// Torque from two planted feet is `τ = x_L·F_L + x_R·F_R`; with
    /// `F ∝ depth` the cancelling ratio is `F_L/F_R = −x_R/x_L`. Returns
    /// `(left_scale, right_scale)` normalized so the *mean* depth is unchanged
    /// (the hop height the law banked is preserved; only the split moves).
    ///
    /// **The x must be the real PLANTED contacts, not the rest offsets.** The
    /// rest offsets are asymmetric (−33 / +39.5 → ratio 1.197) but the measured
    /// plants are symmetric about the hip (measured −37.3 / +37.2 → ratio 1.0).
    /// Using the rest ratio on symmetric plants is a pure 20 % differential
    /// with nothing to cancel — it INJECTS torque, and the tip grows with crouch
    /// depth (measured: `JUMP_APEX=0`, which applies no split, holds
    /// `|ω_com|` at 0.11; a 14 px crouch drives it to 1.88 rad/s and tips the
    /// torso 91°).
    fn spin_null_scales(&self, hip_x: f32) -> (f32, f32) {
        let xl = self.plant_l.x - hip_x;
        let xr = self.plant_r.x - hip_x;
        if xl.abs() < f32::EPSILON || xr.abs() < f32::EPSILON {
            return (1.0, 1.0);
        }
        // F_L/F_R = |x_R|/|x_L|
        let r = (xr / xl).abs();
        // Split around the mean: a = 2r/(1+r), b = 2/(1+r)  (a/b = r, mean 1).
        let a = 2.0 * r / (1.0 + r);
        let b = 2.0 / (1.0 + r);
        (a, b)
    }
}

impl Step for JumpCtrl {
    fn step(
        &mut self,
        _cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        let dt = dt.max(0.0);
        self.t += dt;

        // ---- Seed at Load entry: standing height, floor line, plants, depth ----
        if !self.seeded {
            self.seeded = true;
            self.stand_y = fiction.hip.y;
            self.h_apex = 0.0;
            self.bank_delta_l();
            // Floor line and plants from the MEASURED feet, not `hip_height`:
            // the standing strut leaves the feet a few px above the nominal line.
            self.floor_est = fiction
                .feet
                .iter()
                .map(|f| f.pos.y)
                .fold(f32::MIN, f32::max);
            self.plant_l = fiction.feet[0].pos;
            self.plant_r = fiction.feet[1].pos;
            // Standing hip y implied by the rest stance: the floor minus the
            // mean rest chord. Grounded height targets are expressed from here.
            self.stand_hip_y = self.floor_est - Self::stance_h();
            self.anchor_x = fiction.hip.x;
        }

        // Current measured rise above the standing height (vello y-down:
        // smaller y = higher, so rise is `stand_y − hip.y`).
        let rise = self.stand_y - fiction.hip.y;
        if rise > self.h_apex {
            self.h_apex = rise;
        }
        let v_up = -fiction.v_hip.y; // positive = rising

        // ---- Phase transitions: every one is measured, not timed ----
        // A completed hop latches `done` and holds the rest shape; it does NOT
        // re-arm Load. Re-arming re-seeds `stand_y` at whatever sagged height
        // the body happens to be at, which ratchets it downward hop after hop.
        if !self.done {
            match self.phase {
                JumpPhase::Load => {
                    // Crouch banked and reached (or the leg can fold no further).
                    let target = self.stand_hip_y + self.delta_l;
                    let loaded = fiction.hip.y >= target - 1.0 || self.t > 0.45;
                    if loaded {
                        self.phase = JumpPhase::Launch;
                        self.t = 0.0;
                    }
                }
                JumpPhase::Launch => {
                    // Release on the altitude-aware cutoff: the launch speed
                    // needed to coast from the CURRENT height to the target
                    // apex. Falling short after a full extension ends it anyway.
                    let rise_target = self.cfg.jump_apex;
                    let v_req = walker_math::apex_to_launch_speed(
                        (rise_target - rise).max(0.0),
                        self.cfg.gravity,
                    );
                    let extended = self.t * self.cfg.launch_accel >= v_req.max(1.0);
                    let airborne = !fiction.grounded;
                    if (v_up >= v_req && rise > 0.0) || extended || airborne || self.t > 0.30 {
                        self.phase = JumpPhase::Flight;
                        self.t = 0.0;
                        // Release the real launch here — once.
                        self.fire_impulse = true;
                        // Capture the flight tuck relative to the MEASURED hip:
                        // the feet then ride the body rigidly in flight, holding
                        // the strut length constant so the compliant leg cannot
                        // pull the impulse back down (the ground "bump"). Equal
                        // to the plants on this tick, so the pose stays
                        // continuous across the boundary.
                        self.fly_l = self.plant_l - fiction.hip;
                        self.fly_r = self.plant_r - fiction.hip;
                    }
                }
                JumpPhase::Flight => {
                    // Land on measured contact, not on the ballistic clock.
                    if fiction.grounded || (rise <= 1.0 && v_up <= 0.0 && self.t > 0.10) {
                        self.h_apex_prev = self.h_apex;
                        self.hops += 1;
                        self.phase = JumpPhase::Land;
                        self.t = 0.0;
                    } else if self.t > 1.2 {
                        // Never came down (tunnelled / lost contact): recover.
                        self.h_apex_prev = self.h_apex;
                        self.phase = JumpPhase::Land;
                        self.t = 0.0;
                    }
                }
                JumpPhase::Land => {
                    // Absorb completed (or already grounded): latch the hop.
                    if self.t > 0.30 && fiction.grounded {
                        self.done = true;
                    }
                }
            }
        }

        // ---- Shape: chord offsets for this phase ----
        let (sl, sr) = self.spin_null_scales(self.anchor_x);
        let mut stance = true;
        // Loop 3 on every phase (control closure gains, order 0.1 — NOT the
        // solver's `attitude_kp`, which is 45). Measured: forcing this to 0
        // made the tip WORSE (−1.59 → −1.67 rad), so loop 3 is not the cause;
        // the cause is the pose discontinuity fixed in the emit block below.
        let upper_angle = if cfg.att_closure_kp != 0.0 || cfg.att_closure_kd != 0.0 {
            walker_math::attitude_lean_pd(
                fiction.lean,
                fiction.lean_rate,
                0.0,
                cfg.att_closure_kp,
                cfg.att_closure_kd,
                self.cfg.theta_max,
            )
        } else {
            0.0
        };

        // The grounded stroke is expressed as foot depth vs a FIXED hip below
        // (see the emit block); here only Flight needs a shape — the pencil.
        if !self.done && self.phase == JumpPhase::Flight {
            stance = false;
        }

        // ---- Pose: WORLD-ANCHORED while grounded, hip-riding in flight ----
        //
        // The strata that must not be conflated:
        //
        // * The actuator's strut is a position servo on `rest_length =
        //   |pose.hip − foot|`. Emitting `pose.hip = measured_hip` makes that
        //   target identically `|offset|` — the strut follows the body and can
        //   never command an absolute height. Worse, "shorten the offset"
        //   then commands a knee FOLD, which against a hip-following foot is a
        //   fold-to-sitting attractor (measured: hip ends 9 px above the floor).
        // * The vertical stroke is therefore expressed as the FEET moving down
        //   from a FIXED hip, not the hip moving from fixed feet: with the hip
        //   pinned at the design height, a lower foot *is* a longer chord and a
        //   higher foot *is* a shorter one, so the strut reads a real length
        //   error and pushes.
        // * Grounded x is anchored at `anchor_x`, never tracked: tracking the
        //   measured x is what let the plants ride the falling body.
        // Extension overshoot: how far the hip may rise ABOVE standing before
        // the leg hits full reach. Without this the power stroke returns to the
        // standing chord (already 104.5 of 110 px) and stops — the hip never
        // exceeds `stand_hip_y`, so no upward velocity is ever handed to Flight
        // (measured: apex 0.05 px vs 28 target).
        let reach = self.cfg.thigh_len + self.cfg.calf_len;
        let overshoot = (reach - Self::stance_h()).max(0.0);

        // ---- Launch impulse: the jump's real authority ----
        // Fired on the single tick the power stroke releases (the
        // Launch→Flight transition). The legs cannot deliver a hop — the strut
        // is a rest-length servo with only 5.5 px of extension left at standing
        // (see `plans/walker-jump-findings.md`) — so the height is handed to the
        // body directly as a vertical velocity on P3, exactly as the boost does
        // it on the horizontal axis. Deeper crouches are therefore unnecessary,
        // which is what keeps the pose out of the tip cliff.
        let jump_impulse = if self.fire_impulse {
            self.fire_impulse = false;
            // Launch speed in px/s. `JUMP_IMPULSE` semantics:
            //   > 0  literal launch speed,
            //   == 0 derived from the apex target (`sqrt(2·g·apex)`), so
            //        `JUMP_APEX` alone still produces the whole hop,
            //   < 0  DISABLED — pure loop-2 (the strut alone must launch; the
            //        control experiment for "can the legs do it?").
            // The apex is measured from the CURRENT height (`jump_apex − rise`),
            // not a blind constant: the body may still be below standing when
            // the stroke releases.
            let v0 = if cfg.jump_launch_impulse > 0.0 {
                cfg.jump_launch_impulse
            } else if cfg.jump_launch_impulse == 0.0 {
                let apex_needed = (self.cfg.jump_apex - rise).max(1.0);
                (2.0 * self.cfg.gravity * apex_needed).sqrt()
            } else {
                0.0
            };
            // vello y is DOWN, so an upward launch is a NEGATIVE Δv_y.
            -v0.max(0.0)
        } else {
            0.0
        };

        let ground_depth = match (self.done, self.phase) {
            // Crouch: drop the hip below standing (chord shortens).
            (false, JumpPhase::Load) => self.delta_l * self.ease(0.22),
            // Power stroke: drive from the crouch all the way PAST rest into the
            // remaining leg extension — this is the stroke that launches.
            (false, JumpPhase::Launch) => {
                self.delta_l * (1.0 - self.ease(0.12)) - overshoot * self.ease(0.12)
            }
            // Absorb: relax back to rest.
            (false, JumpPhase::Land) => self.delta_l * 0.25 * (1.0 - self.ease(0.25)),
            _ => 0.0,
        };

        let pose_hip = if stance {
            // Design height: the crouch lowers the hip by the same depth the
            // chord shortens, so `|hip − foot|` grows monotonically and the
            // strut sees a real error.
            Vec2::new(self.anchor_x, self.stand_hip_y + ground_depth)
        } else {
            // Airborne: the hip is a free anchor; ride reality.
            fiction.hip
        };

        let mut foot_l;
        let mut foot_r;
        if stance {
            foot_l = self.plant_l;
            foot_r = self.plant_r;
            // Spin-null split on the power stroke only (see `spin_null_scales`):
            // press the behind foot harder by pushing it FURTHER DOWN, i.e.
            // lowering its plant only while thrust is actually generated.
            if !self.done && self.phase == JumpPhase::Launch {
                let push = self.delta_l * (1.0 - self.ease(0.12));
                foot_l.y += push * (sl - 1.0);
                foot_r.y += push * (sr - 1.0);
            }
            // Land absorb's catch: shift the aim, not the height.
            if !self.done && self.phase == JumpPhase::Land {
                let catch = walker_math::alipm_offset(
                    fiction.ang_momentum,
                    (self.stand_hip_y - self.cfg.floor_y).max(1.0) + rise,
                    self.cfg.gravity,
                    self.cfg.k_l,
                )
                .clamp(-self.cfg.step_height, self.cfg.step_height);
                foot_l.x += catch;
                foot_r.x += catch;
            }
        } else {
            // Airborne: the feet RIDE the body. The tuck offsets were captured
            // at release relative to the measured hip, so on the first flight
            // tick `fiction.hip + fly == plant` — the pose is continuous across
            // the boundary. Holding the fixed world plants instead made the
            // strut length `|hip − foot|` grow without bound as the hip rose,
            // so the compliant leg dragged the hip straight back down: the
            // measured ground "bump" (P3 rose 6 px then bounced, `grounded`
            // toggling). Riding the hip keeps `rest_length = |fly|` constant,
            // so the leg neither launches nor damps — the impulse is free.
            foot_l = fiction.hip + self.fly_l;
            foot_r = fiction.hip + self.fly_r;
        }

        ControlOut {
            pose: Pose {
                hip: pose_hip,
                left_foot: FootPose {
                    pos: foot_l,
                    stance,
                },
                right_foot: FootPose {
                    pos: foot_r,
                    stance,
                },
                facing,
                upper_angle: upper_angle * facing,
                stance_split: false,
            },
            // No horizontal intent: an in-place hop.
            hip_vel: Vec2::ZERO,
            jump_impulse,
            torso_accel: Vec2::ZERO,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Jump,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Jump
    }
}

/// The four controllers, one shared slot (the component field is this enum).
#[derive(Debug, Clone)]
pub enum Controller {
    Standing(StandingCtrl),
    Walking(WalkingCtrl),
    /// The standalone kinematic walker (2× foot law). Selected for move commands
    /// when [`LowerBodyConfig::kinematic`] is on; reports [`LocoMode::Walking`].
    Kinematic(crate::kinematic::KinematicWalkCtrl),
    BoostStart(BoostStartCtrl),
    Jump(JumpCtrl),
    /// The learned policy behind the same seam (`plans/ppo-learned-walker.md`).
    Learned(crate::learned::LearnedCtrl),
    /// The hand-rolled jump stroke — the authored expert for the jump intent
    /// (the `Jumping` mode; only reachable when `use_learned` is off).
    Jumping(crate::jump::JumpCtrl),
    /// The **jump residual** — a PPO policy correcting the authored expert in
    /// the polar action space (`plans/jump-ppo-residual-polar-action.md`). Only
    /// built when a residual policy is injected (`WalkerConfig::jump_residual`).
    JumpResidual(crate::jump_residual::JumpResidual),
}

impl Controller {
    /// Build the controller for a mode. `lower` supplies the gait config;
    /// `learned` is the policy slot used for [`LocoMode::Learned`]. A `None`
    /// with a `Learned` request is a wiring bug, so it falls back to Standing
    /// rather than inventing a net.
    pub fn for_mode(
        mode: LocoMode,
        lower: &LowerBodyConfig,
        learned: Option<crate::learned::LearnedCtrl>,
    ) -> Self {
        match mode {
            LocoMode::Standing => Controller::Standing(StandingCtrl::new(lower)),
            LocoMode::Walking => {
                if lower.kinematic {
                    Controller::Kinematic(crate::kinematic::KinematicWalkCtrl::new(lower))
                } else {
                    Controller::Walking(WalkingCtrl::new(lower))
                }
            }
            LocoMode::BoostStart => Controller::BoostStart(BoostStartCtrl::new(lower)),
            LocoMode::Jump => Controller::Jump(JumpCtrl::new(lower)),
            LocoMode::Learned => match learned {
                Some(c) => Controller::Learned(c),
                None => Controller::Standing(StandingCtrl::new(lower)),
            },
            LocoMode::Jumping => Controller::Jumping(crate::jump::JumpCtrl::new(lower)),
        }
    }

    /// Dispatch through the enum; one tick of control.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        match self {
            Controller::Standing(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Walking(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Kinematic(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::BoostStart(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Jump(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Learned(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Jumping(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::JumpResidual(c) => c.step(cmd, fiction, cfg, dt, facing),
        }
    }

    pub fn mode(&self) -> LocoMode {
        match self {
            Controller::Standing(c) => c.mode(),
            Controller::Walking(c) => c.mode(),
            Controller::Kinematic(c) => c.mode(),
            Controller::BoostStart(c) => c.mode(),
            Controller::Jump(c) => c.mode(),
            Controller::Learned(c) => c.mode(),
            Controller::Jumping(c) => c.mode(),
            Controller::JumpResidual(c) => c.mode(),
        }
    }

    /// Hand the training harness this tick's recorded policy step
    /// ([`crate::learned::LastStep`]) — the observation, sampled action, its
    /// log-prob and the critic value. `None` from any non-learned controller.
    /// The harness closes the transition with the reward/done it computes from
    /// the *next* fiction (plan §4: controller reports, harness collects).
    pub fn take_last(&mut self) -> Option<crate::learned::LastStep> {
        match self {
            Controller::Learned(c) => c.take_last(),
            Controller::JumpResidual(c) => c.take_last(),
            _ => None,
        }
    }

    /// Whether the active jump controller has **completed a landing**: the
    /// authored absorb played out and the body then held a stable grounded
    /// stance for `ControlConfig::jump_land_hold`. `None` from any non-jump
    /// controller, so a harness can tell "no landing concept" from "not yet
    /// landed". Used to end a jump episode on a real landing, not on touchdown.
    pub fn landing_complete(&self, cfg: &ControlConfig) -> Option<bool> {
        match self {
            // Only the authored stroke (`jump::JumpCtrl`) and its residual have
            // a landing window; the legacy `control::JumpCtrl` does not.
            Controller::Jumping(c) => Some(c.landing_complete(cfg)),
            Controller::JumpResidual(c) => Some(c.landing_complete(cfg)),
            _ => None,
        }
    }

    /// Whether the landing **grace window** is still open (touchdown → hold
    /// elapsed). The harness keeps the fall gate silent during it, so a body
    /// that is folding/wobbling on impact is not cut down before it can land.
    /// `None` from any non-jump controller.
    pub fn landing_window_open(&self, cfg: &ControlConfig) -> Option<bool> {
        match self {
            Controller::Jumping(c) => Some(c.landing_window_open(cfg)),
            Controller::JumpResidual(c) => Some(c.landing_window_open(cfg)),
            _ => None,
        }
    }

    /// Whether the active jump controller has closed its authored **launch
    /// window** (the power stroke was released and the stroke is now in Flight
    /// or Land). `None` from any non-jump controller. The jump reward consumes
    /// this for the §3 launch-missed termination:
    /// [`crate::jump::JumpCtrl::launch_window_over`].
    pub fn launch_window_over(&self) -> Option<bool> {
        match self {
            Controller::Jumping(c) => Some(c.launch_window_over()),
            Controller::JumpResidual(c) => Some(c.launch_window_over()),
            _ => None,
        }
    }
}

impl Default for Controller {
    fn default() -> Self {
        Controller::Standing(StandingCtrl::new(&LowerBodyConfig::default()))
    }
}

// ---------------------------------------------------------------------------
// State machine: decides only WHICH controller runs
// ---------------------------------------------------------------------------

/// The mode machine. It owns no gait state — only the current mode and how
/// long it has held; it reads nothing but the command and the fiction.
///
/// Three states, one per controller:
///
/// ```text
///               move + boost flag
///  Standing ────────────────────────► BoostStart
///    ▲  ▲                                  │  boost flag dropped
///    │  │  command ended (None / stop)     │  (plain move still held)
///    │  │                                  ▼
///    │  └──────────── Walking ◄───────── (leaned stance → gait)
///    │                 ▲   │
///    └─────────────────┘   └── command ended → Standing
///               plain move (no boost) goes Standing → Walking directly
/// ```
///
/// The boost exit is **event-driven, and scheduled**: the launch holds while
/// the `boost` flag is set AND the launch's own schedule has not played out
/// (squash `boost_crouch_ts`, then push `boost_kick_ts`) AND the DCM has not
/// yet reached the gathered front foot ([`boost_handover_due`]). Once all three
/// hold, the handover fires the instant ξ crosses the frontmost foot — the very
/// condition WalkingCtrl's own first `dcm_crossed` liftoff waits for — so the
/// gait opens with a step in place. A timer handover (the old cell-end release)
/// overshoots: the gather sweeps the foot *past* ξ, storing a gap the first step
/// must spend as a giant leap (measured v_filt ran to 220 px/s against a 120
/// command, past the reach envelope). A plain `move` cell (flag drop) still
/// releases as a fallback when the event never fires. Command end — `None`, or a
/// signed speed under [`ControlConfig::move_threshold`] — always returns to
/// Standing from any mode.
///
/// The schedule gate exists because the DCM event can fire *during* the squash
/// or a few ticks into the push: the body is given to the gait before the push
/// has delivered its speed, and the walk then starts from rest against the full
/// planned speed.
#[derive(Debug, Clone, Copy)]
pub struct LocoState {
    pub mode: LocoMode,
    /// Seconds in the current mode.
    pub since: f32,
}

impl Default for LocoState {
    fn default() -> Self {
        Self {
            mode: LocoMode::Standing,
            since: 0.0,
        }
    }
}

impl LocoState {
    pub fn new() -> Self {
        Self::default()
    }

    /// Decide the mode for this tick.
    pub fn decide(
        &mut self,
        cmd: Option<Command>,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
    ) -> LocoMode {
        self.since += dt.max(0.0);
        // A held command; anything else counts as no command at all. A jump is
        // held even though its speed is zero — `is_move` alone would filter it
        // out and drop the machine straight back to Standing.
        let active = cmd.filter(|c| c.jump || c.is_move(cfg.move_threshold));

        // The controller a *move* maps to: the authored gait, or the learned
        // policy when `use_learned` routes it (plan §4). Standing/BoostStart
        // stay authored either way.
        let move_mode = if cfg.use_learned {
            LocoMode::Learned
        } else {
            LocoMode::Walking
        };
        let next = match (self.mode, active) {
            // A finished move while the body is still rolling stays in the
            // gait so the torso servo can brake it (`v_cmd == 0`). Standing
            // would hold the measured pose instead, coasting into a fall.
            (LocoMode::Walking, None) if fiction.v_hip.x.abs() > cfg.walk_stop_speed => {
                LocoMode::Walking
            }
            // Command ended (or never started): stand, from any mode.
            (_, None) => LocoMode::Standing,
            // Launch: a boosted move kicks the gait through BoostStart.
            (LocoMode::Standing, Some(c)) if c.boost => LocoMode::BoostStart,
            // A plain move enters the gait directly (already up to speed).
            // With the kinematic gait, a jump is PART of the walk (both feet go
            // to swing), so jump intent stays in the gait instead of the stroke.
            (LocoMode::Standing, Some(c)) if c.jump && !cfg.kinematic => LocoMode::Jump,
            // A PPO vertical jump intent (`dir.y < −0.5`) selects the hand-rolled
            // expert stroke directly from standing.
            (LocoMode::Standing, Some(c))
                if !cfg.use_learned && c.is_jump() && !cfg.kinematic =>
            {
                LocoMode::Jumping
            }
            (LocoMode::Standing, Some(_)) => move_mode,
            // The impulse hop owns the body until its command is released;
            // landing is inside the stroke, never a hand-back to Standing.
            (LocoMode::Jump, Some(c)) if c.jump => LocoMode::Jump,
            (LocoMode::Jump, Some(_)) => LocoMode::Standing,
            (LocoMode::BoostStart, Some(c)) => {
                // Event handover: hold the launch while the boost flag is
                // set, until the DCM crosses the gathered front foot; the
                // first plain move releases it even if the event never fires.
                if c.boost && !boost_handover_due(&c, fiction, cfg, self.since) {
                    LocoMode::BoostStart
                } else {
                    move_mode
                }
            }
            (LocoMode::Walking, Some(c)) if !cfg.use_learned && c.is_jump() && !cfg.kinematic => {
                LocoMode::Jumping
            }
            (LocoMode::Walking, Some(_)) => LocoMode::Walking,
            (LocoMode::Learned, Some(_)) => LocoMode::Learned,
            // The stroke self-clocks and re-hops while the jump intent is held;
            // any non-jump command releases it back to the gait/learned mode.
            (LocoMode::Jumping, Some(c)) if !cfg.use_learned && c.is_jump() => LocoMode::Jumping,
            (LocoMode::Jumping, Some(_)) => move_mode,
        };

        if next != self.mode {
            self.mode = next;
            self.since = 0.0;
        }
        self.mode
    }
}

/// Stance-foot press (`STANCE_DEPTH`): extend a STANCE leg's commanded
/// hip→foot offset by `depth · sin(π · age / T_stance)` px **along the chord**,
/// i.e. away from the hip in the same direction the strut already pushes.
/// Mild at the stance boundaries (`age → 0` and `age → T_stance`, where the
/// envelope vanishes), strongest mid-stance. Returns `off` untouched when the
/// leg is in swing, when `depth == 0` (keeps the pose bit-identical), or for a
/// degenerate zero-length chord. Pure and side-effect free so it can be tested
/// directly. Two callers: `WalkingCtrl::step` (both feet, each gated by its own
/// stance flag) and `BoostStartCtrl::step` (the right/support foot only, with
/// its timer pinned at the envelope peak so the launch holds full depth).
fn stance_press(depth: f32, t_stance: f32, stance: bool, timer: f32, off: Vec2) -> Vec2 {
    if !stance || depth == 0.0 {
        return off;
    }
    // `timer` counts DOWN from `t_stance` after the solver tick; age is the
    // fraction of stance already spent, clamped so a stretched/early state can
    // never push the envelope outside [0, 1] cycles.
    let age = (t_stance - timer).clamp(0.0, t_stance);
    let env = ((age / t_stance) * std::f32::consts::PI).sin();
    chord_extend(off, depth * env)
}

/// Extend `off` along its own direction by `delta` px (`delta < 0` shortens),
/// i.e. push the foot away from the hip down the chord the strut already lies
/// on. The single definition of "push along the hip→foot chord" for both the
/// stance press and the boost push-off; returns `off` untouched for a
/// degenerate chord or a zero delta.
fn chord_extend(off: Vec2, delta: f32) -> Vec2 {
    let len = off.length();
    if delta == 0.0 || len <= f32::EPSILON {
        return off;
    }
    off * (1.0 + delta / len)
}

/// Scale `off` down to at most `max` px (direction preserved). The pose may
/// never command a chord longer than the leg — the solver would only fold it.
fn clamp_len(off: Vec2, max: f32) -> Vec2 {
    let l = off.length();
    if l > max && l > f32::EPSILON {
        off * (max / l)
    } else {
        off
    }
}

/// Smooth 0→1 with zero slope at both ends. Every planted-chord length change
/// goes through this: a step is a velocity kick through the whole body.
fn smoothstep01(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Quintic ease 0→1 with zero first AND second derivative at both ends. Used
/// for the swing foot's horizontal travel: `smoothstep01` still steps on the
/// acceleration at lift-off/plant, which reads as a sideways flick.
fn smootherstep01(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * x * (x * (x * 6.0 - 15.0) + 10.0)
}

/// The boost release event: has the DCM `ξ ≈ com + v_com·boost_lead_tau`
/// (vello x; the boost body is barely moving, so the CoM term dominates) led
/// past the FRONTMOST foot in travel? Walking's gather sweeps that foot to
/// meet ξ; at the crossing both feet are behind ξ — the state in which the
/// walking gait wants to liftoff the front foot *now* — and the launch
/// converts to the fall.
fn boost_handover_due(cmd: &Command, fiction: &Fiction, cfg: &ControlConfig, since: f32) -> bool {
    // The launch has a SCHEDULE — squash (`boost_crouch_ts`), then push
    // (`boost_kick_ts`) — and the DCM event alone can fire during the squash or
    // a few ticks into the push, which hands the body to the gait BEFORE the
    // push has delivered its speed. The walk then starts from (almost) rest
    // while the plan asks for the full speed, and the first step is a leap.
    // Hold the launch until the schedule has played out.
    let launch_done = cfg.boost_crouch_ts.max(0.0) + cfg.boost_kick_ts.max(0.0);
    if since < launch_done {
        return false;
    }
    // Travel sign: a boost always carries a nonzero vx through the entry gate.
    let s = cmd.vx().signum();
    let xi = fiction.com.x + fiction.v_com.x * cfg.boost_lead_tau;
    // No foot may remain ahead of ξ in the travel direction.
    fiction.feet.iter().all(|f| (f.pos.x - xi) * s <= 0.0)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::observe::FootState;

    fn fiction(hip: Vec2, feet: [Vec2; 2], touching: [bool; 2], lean: f32, v: Vec2) -> Fiction {
        Fiction {
            dt: 1.0 / 90.0,
            hip,
            v_hip: v,
            lean,
            lean_rate: 0.0,
            com: hip,
            v_com: v,
            ang_momentum: 0.0,
            omega_com: 0.0,
            feet: [
                FootState {
                    pos: feet[0],
                    vel: Vec2::ZERO,
                    touching: touching[0],
                },
                FootState {
                    pos: feet[1],
                    vel: Vec2::ZERO,
                    touching: touching[1],
                },
            ],
            grounded: touching[0] || touching[1],
            body_contact: false,
        }
    }

    fn centered() -> Fiction {
        // Feet at ±STANCE_SPREAD, exactly on the x-stance: standing holds x and
        // only lifts the hip toward the stand height.
        fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-10.0, -90.0), Vec2::new(10.0, -90.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        )
    }

    #[test]
    fn standing_emits_the_hardcoded_v10_rest_offsets() {
        // The frame is the v10 rest pose: constant offsets under the measured
        // `P3`, identical whatever the measured feet do and whether grounded.
        // This is what makes the emitted joint rests land in actuate's dead
        // zone — no feedback, no sag walk-away.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        for touching in [[true, true], [false, false]] {
            let f = fiction(
                Vec2::new(3.0, -120.0),
                [Vec2::new(-45.0, -11.0), Vec2::new(12.0, -80.0)],
                touching,
                0.0,
                Vec2::new(11.0, -7.0),
            );
            let mut c = StandingCtrl::new(&walker_math::LowerBodyConfig::default());
            let out = c.step(&Command::default(), &f, &cfg, dt, 1.0);
            assert_eq!(out.mode, LocoMode::Standing);
            assert_eq!(
                out.pose.hip, f.hip,
                "anchor: measured hip (world placement)"
            );
            assert_eq!(
                out.pose.left_foot.pos,
                f.hip + REST_LEFT_FOOT,
                "left foot is the hardcoded P3→PLLL offset"
            );
            assert_eq!(
                out.pose.right_foot.pos,
                f.hip + REST_RIGHT_FOOT,
                "right foot is the hardcoded P3→PRLL offset"
            );
            assert_eq!(out.pose.left_foot.stance, touching[0]);
            assert_eq!(out.pose.right_foot.stance, touching[1]);
            assert_eq!(out.pose.upper_angle, 0.0, "the rest P3→P2 axis is upright");
            assert_eq!(out.pose.facing, 1.0);
            assert!(out.debug.is_none(), "no gait internals in standing");
        }
    }

    #[test]
    fn the_rest_offsets_match_the_v10_blueprint_at_scale_half() {
        // Regression guard on the hardcoded numbers: blueprint SVG offsets
        // scaled by the 0.5 spawn factor.
        assert_eq!(REST_LEFT_FOOT, Vec2::new(-33.0, 106.0));
        assert_eq!(REST_RIGHT_FOOT, Vec2::new(39.5, 103.0));
    }

    #[test]
    fn control_out_carries_the_pose_and_the_actuator_never_sees_the_rest() {
        // `pose` is a field, not a copy: the ControlOut IS what actuate reads,
        // and hip_vel/mode/debug sit beside it where actuate cannot reach them.
        let out = ControlOut {
            pose: Pose {
                hip: Vec2::new(4.0, -140.0),
                left_foot: FootPose {
                    pos: Vec2::new(-10.0, -90.0),
                    stance: true,
                },
                right_foot: FootPose {
                    pos: Vec2::new(10.0, -90.0),
                    stance: false,
                },
                facing: 1.0,
                upper_angle: 0.1,
                stance_split: true,
            },
            hip_vel: Vec2::new(50.0, 0.0),
            jump_impulse: 0.0,
            torso_accel: Vec2::ZERO,
            plan: [Vec2::new(f32::NAN, f32::NAN); 2],
            mode: LocoMode::Standing,
            debug: None,
        };
        assert_eq!(out.pose.hip, Vec2::new(4.0, -140.0));
        assert_eq!(out.pose.left_foot.pos, Vec2::new(-10.0, -90.0));
        assert!(out.pose.left_foot.stance);
        assert!(!out.pose.right_foot.stance);
        assert_eq!(out.pose.facing, 1.0);
        assert_eq!(out.pose.upper_angle, 0.1);
        assert_eq!(
            out.hip_vel.x, 50.0,
            "velocity is beside the pose, not in it"
        );
    }

    #[test]
    fn hold_pose_stubs_are_inert_and_carry_their_mode() {
        let cfg = ControlConfig::default();
        let f = centered();
        let out = hold_pose(&f, &cfg, LocoMode::Walking, 1.0);
        assert_eq!(out.mode, LocoMode::Walking);
        assert_eq!(out.pose.hip, f.hip);
        assert_eq!(
            out.pose.upper_angle, f.lean,
            "hold must not invent an attitude"
        );
        assert_eq!(out.pose.facing, 1.0);
    }

    #[test]
    fn state_machine_starts_standing_and_stays_without_a_command() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        for _ in 0..50 {
            let m = st.decide(None, &f, &cfg, 1.0 / 90.0);
            assert_eq!(m, LocoMode::Standing);
        }
        assert!(st.since > 0.5, "since accumulates while standing");
    }

    #[test]
    fn a_plain_move_starts_the_gait_directly() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Walking, "no boost flag ⇒ no launch window");
    }

    #[test]
    fn a_jump_intent_mid_walk_arms_the_stroke() {
        // Run up (Walking) and switch the command's vertical channel: the
        // gait hands over to the jump stroke while travel keeps going.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0),
            LocoMode::Walking
        );
        let m = st.decide(Some(Command::jump_vertical(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Jumping, "dir.y arms the stroke mid-gait");
    }

    #[test]
    fn a_jump_intent_selects_the_hand_rolled_stroke() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Jumping, "dir.y < −0.5 ⇒ authored jump");
        // Held jump intent stays in the stroke (it self-clocks and re-hops).
        for _ in 0..90 {
            let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
            assert_eq!(m, LocoMode::Jumping);
        }
        // Command end returns to standing like every other mode.
        let m = st.decide(None, &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Standing);
    }

    #[test]
    fn a_walk_command_mid_stroke_releases_to_the_gait() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        let m = st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Walking, "no vertical intent ⇒ gait");
    }

    #[test]
    fn the_learned_path_keeps_its_own_jump_handling() {
        // With `use_learned` on (training/deploy), the jump intent must NOT
        // route to the authored stroke — `Learned` owns it through the obs.
        let mut cfg = ControlConfig::default();
        cfg.use_learned = true;
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(
            m,
            LocoMode::Learned,
            "PPO path untouched by the expert gate"
        );
    }

    #[test]
    fn a_boosted_move_hands_over_when_the_boost_flag_drops() {
        // The script (or keyboard) owns the lean window: BoostStart holds the
        // pose exactly while the command carries `boost`; the first plain move
        // — same speed, same direction, flag gone — is the handover tick.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let rest = centered();
        let dt = 1.0 / 90.0;
        let m = st.decide(Some(Command::boost(120.0)), &rest, &cfg, dt);
        assert_eq!(m, LocoMode::BoostStart);

        // Held boost keeps holding, however long (the pose is as stable as
        // standing; there is no timer to expire).
        for i in 0..900 {
            let m = st.decide(Some(Command::boost(120.0)), &rest, &cfg, dt);
            assert_eq!(m, LocoMode::BoostStart, "tick {i} still leaning");
        }

        // The plain move cell takes over on its very first tick.
        let m = st.decide(Some(Command::walk(120.0)), &rest, &cfg, dt);
        assert_eq!(m, LocoMode::Walking, "boost flag dropped => gait");
    }

    #[test]
    fn the_boost_holds_until_the_dcm_passes_the_front_foot() {
        // Event handover: a foot still AHEAD of ξ = com + v·τ keeps the
        // launch; the instant the frontmost foot falls behind ξ (the gather
        // swept it under, or the body raced past it) the gait takes over —
        // that crossing is exactly WalkingCtrl's first `dcm_crossed` liftoff.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        // Rest-like pose: front (right) foot 39.5 AHEAD of the hip/CoM.
        let holding = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut st = LocoState::new();
        st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        for i in 0..300 {
            assert_eq!(
                st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt),
                LocoMode::BoostStart,
                "tick {i}: a foot ahead of ξ must keep the launch"
            );
        }
        // The gathered front foot sits under the hip — right with ξ: released.
        let arrived = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(0.0, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &arrived, &cfg, dt),
            LocoMode::Walking,
            "ξ past every foot => the fall converts to the gait"
        );
        // A zooming body (ξ = 400·0.33 = 132) releases even with feet at hip —
        // but only once the launch SCHEDULE (squash + push) has played out.
        let mut st = LocoState::new();
        st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        let zooming = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::new(400.0, 0.0),
        );
        // Right at entry the schedule is not done: even a body that is already
        // past ξ must hold, or the walk starts before the push has delivered.
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &zooming, &cfg, dt),
            LocoMode::BoostStart,
            "the launch schedule outranks the DCM event"
        );
        for _ in 0..40 {
            st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        }
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &zooming, &cfg, dt),
            LocoMode::Walking,
            "velocity feeds the event through ξ, once the schedule is done"
        );
        // The flag-drop fallback still releases even when the event never
        // fires (front foot stays ahead of ξ):
        let m = st.decide(Some(Command::walk(120.0)), &holding, &cfg, dt);
        assert_eq!(m, LocoMode::Walking, "plain move lifts the flag anyway");
    }

    #[test]
    fn command_end_returns_any_mode_to_standing() {
        let cfg = ControlConfig::default();
        let f = centered();
        // From Walking: command gone ⇒ Standing.
        let mut st = LocoState::new();
        st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(st.mode, LocoMode::Walking);
        assert_eq!(st.decide(None, &f, &cfg, 1.0 / 90.0), LocoMode::Standing);

        // A sub-threshold command counts as ended, not held.
        let mut st = LocoState::new();
        st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        let stop = Command {
            dir: Vec2::X,
            speed: cfg.move_threshold * 0.5,
            boost: false,
            jump: false,
        };
        assert_eq!(
            st.decide(Some(stop), &f, &cfg, 1.0 / 90.0),
            LocoMode::Standing,
            "speed under the threshold = command ended"
        );
    }

    #[test]
    fn mode_entry_resets_since() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        for _ in 0..10 {
            st.decide(None, &f, &cfg, 1.0 / 90.0);
        }
        st.decide(Some(Command::boost(120.0)), &f, &cfg, 1.0 / 90.0);
        assert!(
            st.since < 0.02,
            "entering BoostStart restarts the timeout clock"
        );
    }

    #[test]
    fn controller_slot_swaps_with_the_mode_and_dispatches() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = Controller::for_mode(LocoMode::Standing, &low, None);
        assert_eq!(c.mode(), LocoMode::Standing);
        let f = centered();
        let out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::Standing);

        // Swapping the slot is just a reassignment — the enum shares one field.
        c = Controller::for_mode(LocoMode::BoostStart, &low, None);
        assert_eq!(c.mode(), LocoMode::BoostStart);
        let out = c.step(&Command::walk(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::BoostStart);

        c = Controller::for_mode(LocoMode::Walking, &low, None);
        assert_eq!(c.mode(), LocoMode::Walking);
        let out = c.step(&Command::walk(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::Walking);
    }

    /// The boost's blueprint assertions assume the rig stands at the v10 rest
    /// depth (support foot 103 px below the hip): `HIP_HEIGHT` replaces that
    /// hardcoded depth, and `LowerBodyConfig::default()` is the sandbox's
    /// crouched 90. Pinning the height to the blueprint keeps the geometry
    /// tests on the unmodified rest pose.
    fn boost_lower() -> LowerBodyConfig {
        LowerBodyConfig {
            hip_height: REST_RIGHT_FOOT.y,
            ..LowerBodyConfig::default()
        }
    }

    #[test]
    fn boost_stays_upright_and_gathers_the_feet_under_the_hip() {
        // Kick off: this test is about the gather + the upright torso only.
        // The launch is UPRIGHT (the kick supplies the forward drive) and the
        // FRONT foot slides from its rest offset to directly under the hip over
        // `boost_gather_ts`, then holds. Both feet are support; a held pose
        // commands no hip velocity.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0; // step two has its own test
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        assert_eq!(out.mode, LocoMode::BoostStart);
        assert_eq!(out.pose.hip, f.hip, "frame anchored at measured hip");
        assert_eq!(
            out.pose.upper_angle, 0.0,
            "the launch is upright — the kick is the drive"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true),
            "both feet are support: the back leg must be loaded before it kicks"
        );
        assert_eq!(out.hip_vel, Vec2::ZERO, "a held pose commands no velocity");
        // Tick 1 starts from the rest offsets and the FRONT foot (right, +x
        // travel) creeps inward; one more tick moves it <1 px toward hip x,
        // depth unchanged. The BACK foot (left) never moves.
        let o1 = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let r0 = out.pose.right_foot.pos.x - f.hip.x;
        let r1 = o1.pose.right_foot.pos.x - f.hip.x;
        assert!(r0 < 40.0 && r0 > 38.0, "starts near the rest offset: {r0}");
        assert!(
            r1 < r0 && r0 - r1 < 1.5,
            "front foot gathering inward ~1 px/tick: {r0} -> {r1}"
        );
        assert_eq!(
            o1.pose.right_foot.pos.y,
            f.hip.y + REST_RIGHT_FOOT.y,
            "depth held at the rest depth"
        );
        assert!(
            (o1.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "back foot stays at its rest offset (chord clamped to the reach): {:?}",
            o1.pose.left_foot.pos - f.hip
        );

        // Hold for the gather window + slack: the FRONT foot (right, +x travel)
        // converges UNDER the hip (x offset 0, rest depth), the BACK foot stays
        // at its rest offset, and the pose then never changes.
        let mut last = out;
        for _ in 0..300 {
            last = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        assert!(
            (last.pose.right_foot.pos.x - f.hip.x).abs() < 0.01,
            "front foot directly under the hip: {:?}",
            last.pose.right_foot.pos.x
        );
        assert_eq!(
            last.pose.right_foot.pos.y,
            f.hip.y + REST_RIGHT_FOOT.y,
            "gathered at the rest depth (chord 103 of 110: a fold, off the singularity)"
        );
        assert!(
            (last.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "back foot stays at its rest offset (chord clamped to the reach)"
        );
        let settled = last;
        for _ in 0..60 {
            let o = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
            assert_eq!(o.pose.left_foot.pos, settled.pose.left_foot.pos);
            assert_eq!(o.pose.right_foot.pos, settled.pose.right_foot.pos);
            assert_eq!(o.pose.upper_angle, settled.pose.upper_angle);
        }
    }

    #[test]
    fn boost_gathers_the_front_foot_toward_the_command_travel_sign() {
        // A -x launch gathers the other foot: the FRONT foot (the offset
        // pointing along travel) moves under the hip, the back foot never does.
        // The torso stays upright either way; the step-two translation is off
        // here so the gather is what is measured.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0;
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let west = Command {
            dir: Vec2::new(-1.0, 0.0),
            speed: 120.0,
            boost: true,
            jump: false,
        };
        let mut out = c.step(&west, &f, &cfg, dt, 1.0);
        assert_eq!(
            out.pose.upper_angle, 0.0,
            "upright in both travel directions"
        );
        for _ in 0..300 {
            out = c.step(&west, &f, &cfg, dt, 1.0);
        }
        assert!(
            (out.pose.left_foot.pos.x - f.hip.x).abs() < 0.01,
            "westward: the left foot is the front foot, it gathers: {:?}",
            out.pose.left_foot.pos.x
        );
        let back = out.pose.right_foot.pos - f.hip;
        assert!(
            (back - REST_RIGHT_FOOT).length() < 0.5,
            "the back foot (right) stays at its rest offset (chord clamped to \
             the reach): {back:?}"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true),
            "both feet are support, independent of travel"
        );
    }

    #[test]
    fn boost_applies_the_stance_press_to_the_right_foot_only() {
        // `STANCE_DEPTH` in the launch: the support (right) foot's chord is
        // extended along its own hip->foot direction, exactly like a walking
        // stance, while the swing (left) foot is left untouched and the press
        // ramps in (no step) over the first half of the gather window.
        let mut cfg = ControlConfig::default();
        cfg.stance_press_depth = 4.0;
        cfg.boost_kick = 0.0; // the press alone (no step-two translation)
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&boost_lower());
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let first_r = first.pose.right_foot.pos - f.hip;
        let gathered_first = Vec2::new(
            REST_RIGHT_FOOT.x * (1.0 - dt / cfg.boost_gather_ts),
            REST_RIGHT_FOOT.y,
        );
        assert!(
            (first_r.length() - gathered_first.length()).abs() < 1.0,
            "the press ramps in rather than stepping: {first_r:?}"
        );

        // Hold through the full gather window: the gather lands under the hip
        // at rest depth, and the press adds exactly `depth` px along the chord.
        let mut out = first;
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip;
        assert!(right.x.abs() < 0.01, "gathered under the hip: {right:?}");
        assert!(
            (right.length() - (REST_RIGHT_FOOT.y.abs() + 4.0)).abs() < 0.01,
            "support chord pressed by STANCE_DEPTH: {right:?}"
        );
        assert!(right.y > 0.0, "the press extends away from the hip");
        // The back foot is a support foot too, so it takes the press — and its
        // chord is clamped to the reach (111 px + press would be 115 of 110).
        assert!(out.pose.left_foot.stance);
        assert!(
            (out.pose.left_foot.pos - f.hip).length()
                <= boost_lower().thigh_len + boost_lower().calf_len + 1e-3,
            "the back chord is pressed only up to the reach"
        );
        assert_eq!(
            (out.pose.left_foot.stance, out.pose.right_foot.stance),
            (true, true)
        );

        // Depth 0 (the default) keeps the gathered chord bit-identical.
        let mut plain = ControlConfig::default();
        plain.boost_kick = 0.0;
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        }
        let gathered = g.pose.right_foot.pos - f.hip;
        assert!(
            (gathered.length() - REST_RIGHT_FOOT.y.abs()).abs() < 0.01,
            "depth 0 keeps the gathered chord: {gathered:?}"
        );
    }

    #[test]
    fn boost_crouches_the_support_plant_to_the_configured_hip_height() {
        // `HIP_HEIGHT` reaches the launch: a lower standing height deepens the
        // gather (feet closer to the hip) while the v10 x offsets and the 3 px
        // left/right depth skew are preserved. An unseeded (zero) height falls
        // back to the blueprint depth. The kick is off here so this test sees
        // the crouch alone.
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0;
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let mut c = BoostStartCtrl::new(&low);
        let mut out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip;
        let left = out.pose.left_foot.pos - f.hip;
        assert!(right.x.abs() < 0.01, "gathered under the hip: {right:?}");
        assert!(
            (right.y - 96.0).abs() < 1e-3,
            "the support plant depth IS the hip height: {right:?}"
        );
        assert!(
            (left.y - 99.0).abs() < 1e-3,
            "the 3 px blueprint skew is kept: {left:?}"
        );
        assert!(
            (left.x - REST_LEFT_FOOT.x).abs() < 1e-3,
            "the back foot's x offset never changes: {left:?}"
        );

        // Zero / unseeded height: the rest depth, exactly as before.
        let mut zero = boost_lower();
        zero.hip_height = 0.0;
        let mut c0 = BoostStartCtrl::new(&zero);
        let mut g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        assert!(
            (g.pose.right_foot.pos.y - (f.hip.y + REST_RIGHT_FOOT.y)).abs() < 1e-3,
            "an unseeded height falls back to the blueprint depth"
        );
    }

    #[test]
    fn boost_eases_into_the_crouch_instead_of_stepping_it() {
        // A squash applied as a step yanks a planted chord (measured: a 5 px
        // step at HIP_HEIGHT=98 moved the hip 7→31 px/s down and −11→−61 px/s
        // BACKWARD in ONE tick, and the launch then never released). The depth
        // must ramp out of the rest pose the body already has.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 98.0;
        let mut c = BoostStartCtrl::new(&low);
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let d0 = first.pose.right_foot.pos.y - f.hip.y;
        assert!(
            (d0 - REST_RIGHT_FOOT.y).abs() < 0.5,
            "no depth step on the entry tick: {d0}"
        );
        let mut out = first;
        let ticks = ((cfg.boost_crouch_ts * 1.5) / dt) as usize;
        for _ in 0..ticks {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let d1 = out.pose.right_foot.pos.y - f.hip.y;
        assert!(
            (d1 - 98.0).abs() < 0.02,
            "the crouch arrives at the rig hip height: {d1}"
        );
    }

    #[test]
    fn boost_push_extends_the_back_chord_up_to_the_reach_left() {
        // `BOOST_PUSH` extends the BACK (left, −x travel) leg along its own
        // hip→foot chord and flags it stance so its strut can push. The
        // extension is clamped to `thigh + calf − chord`: at the v10 rest
        // depth the back leg already sits at 111 px of a 110 px leg, so there
        // is no room to push until the crouch has bought some.
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let mut cfg = ControlConfig::default();
        cfg.boost_kick = 0.0; // this test is about the chord extension alone
        cfg.boost_push = 20.0; // deliberately more than the headroom
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut c = BoostStartCtrl::new(&low);
        let mut out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let left = out.pose.left_foot.pos - f.hip;
        let reach = low.thigh_len + low.calf_len;
        assert!(
            (left.length() - reach).abs() < 0.01,
            "clamped to the reach left: {} of {reach}",
            left.length()
        );
        let crouched = REST_LEFT_FOOT.y + 96.0 - REST_RIGHT_FOOT.y;
        assert!(
            (left.y / left.x - crouched / REST_LEFT_FOOT.x).abs() < 1e-4,
            "the push keeps the chord's own direction: {left:?}"
        );
        assert!(out.pose.left_foot.stance, "the pushing leg must be stance");
        // `BOOST_PUSH` extends BOTH chords along themselves (it is applied after
        // the step-two translation), so both land on the reach here.
        let right = out.pose.right_foot.pos - f.hip;
        assert!(
            (right.length() - reach).abs() < 0.01,
            "the front chord is extended to the reach too: {right:?}"
        );
        // Off (the default): both feet stay at their rest offsets.
        let plain = ControlConfig::default();
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &plain, dt, 1.0);
        }
        assert!(
            g.pose.left_foot.stance,
            "both feet are support in the launch"
        );
        assert!(
            (g.pose.left_foot.pos - (f.hip + REST_LEFT_FOOT)).length() < 1.5,
            "no push ⇒ the back foot is the rest offset (chord clamped to reach)"
        );
    }

    #[test]
    fn boost_squashes_first_then_pushes_the_back_foot() {
        // Two steps, in this order: (1) squash vertically — both depths ease
        // toward `hip_height`, nothing moves in x; (2) the BACK foot translates
        // backwards along travel, so its leg extends behind the body and the
        // reaction pushes the hips forward (100 % of that displacement is
        // forward travel). The FRONT foot is the support and does not move:
        // dragging it backwards removes what the body is standing on.
        let cfg = ControlConfig::default(); // kick 15 px, ramp 0.04 s
        let dt = 1.0 / 90.0;
        let f = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut low = boost_lower();
        low.hip_height = 96.0;
        let reach = low.thigh_len + low.calf_len;
        // Step 1 only: one tick after entry, before the squash has landed, the
        // plants have not moved in x at all.
        let mut c = BoostStartCtrl::new(&low);
        let first = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        let r0 = first.pose.right_foot.pos - f.hip;
        let l0 = first.pose.left_foot.pos - f.hip;
        assert!(
            r0.x > 38.0 && (l0.x - REST_LEFT_FOOT.x).abs() < 1.0,
            "step 1 is vertical only: no plant has been translated backwards \
             yet (only the gather has started): {r0:?} {l0:?}"
        );

        // Both steps settled.
        let mut out = first;
        for _ in 0..300 {
            out = c.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let right = out.pose.right_foot.pos - f.hip; // front foot (gathered)
        let left = out.pose.left_foot.pos - f.hip; // back foot
        assert!(
            right.x.abs() < 0.02,
            "the front foot is the support and stays under the hip: {right:?}"
        );
        assert!(
            left.x < REST_LEFT_FOOT.x - 14.0,
            "the back foot is driven well behind its rest offset (clamped to its \
             own ~15 px of room): {left:?}"
        );
        assert!(
            left.length() <= reach + 1e-3 && right.length() <= reach + 1e-3,
            "neither chord is commanded past the reach: {} {}",
            left.length(),
            right.length()
        );
        assert!(
            (right.y - 96.0).abs() < 0.02 && (left.y - 99.0).abs() < 0.02,
            "the squash depths survive step 2: {right:?} {left:?}"
        );
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "both legs are support through both steps"
        );

        // No squash, no reach room: step 2 cannot move the back foot at all.
        let mut c0 = BoostStartCtrl::new(&boost_lower());
        let mut g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        for _ in 0..300 {
            g = c0.step(&Command::boost(120.0), &f, &cfg, dt, 1.0);
        }
        let back = g.pose.left_foot.pos - f.hip;
        assert!(
            (back - REST_LEFT_FOOT).length() < 1.5,
            "no room ⇒ the back foot cannot translate: {back:?}"
        );
        // …and the front (support) foot never moves in x, squash or not.
        let front = g.pose.right_foot.pos - f.hip;
        assert!(
            front.x.abs() < 1.0,
            "the front foot is support: it does not translate: {front:?}"
        );
    }

    #[test]
    fn control_is_deterministic_for_identical_input_streams() {
        let cfg = ControlConfig::default();
        let low = LowerBodyConfig::default();
        let run = || {
            let mut c = Controller::for_mode(LocoMode::Standing, &low, None);
            let mut st = LocoState::new();
            let mut outs = Vec::new();
            for i in 0..40 {
                let v = Vec2::new(i as f32, 0.0);
                let f = fiction(
                    Vec2::new(i as f32, -140.0),
                    [Vec2::new(-20.0, -90.0), Vec2::new(20.0, -90.0)],
                    [i % 4 != 0, i % 5 != 0],
                    0.01 * i as f32,
                    v,
                );
                let cmd = if i % 3 == 0 {
                    None
                } else if i < 20 {
                    Some(Command::boost(100.0))
                } else {
                    Some(Command::walk(100.0))
                };
                let mode = st.decide(cmd, &f, &cfg, 1.0 / 90.0);
                if mode != c.mode() {
                    c = Controller::for_mode(mode, &low, None);
                }
                let out = c.step(&cmd.unwrap_or_default(), &f, &cfg, 1.0 / 90.0, 1.0);
                outs.push((
                    out.mode,
                    (out.pose.hip.x * 1000.0).round() as i64,
                    (out.pose.upper_angle * 1000.0).round() as i64,
                ));
            }
            outs
        };
        let a = run();
        let b = run();
        assert_eq!(a, b, "same inputs ⇒ same outputs (D1)");
    }

    #[test]
    fn stance_press_is_chord_aligned_envelope_shaped_and_stance_only() {
        // Geometry: hip at solver origin, foot 100 px directly BELOW it in the
        // solver's y-UP frame (a perfectly vertical leg). The press must lengthen
        // the hip→foot chord — never tilt it — so the x component stays 0.
        let off = Vec2::new(0.0, -100.0);
        let t = 0.28;
        let depth = 6.0;

        // Swing foot: untouched, bit-identical.
        assert_eq!(
            stance_press(depth, t, false, t * 0.5, off),
            off,
            "swing leg not pressed"
        );

        // depth == 0: inert even in stance (bit-identical pose when off).
        assert_eq!(
            stance_press(0.0, t, true, t * 0.5, off),
            off,
            "zero depth is inert"
        );

        // Mid-stance (age = t/2): envelope peaks at sin(π/2) = 1 ⇒ +depth px,
        // purely along the chord (direction unchanged, length +depth).
        let mid = stance_press(depth, t, true, t - t * 0.5, off);
        assert_eq!(mid.x, 0.0, "press stays on the vertical chord");
        assert!(
            (mid.length() - (100.0 + depth)).abs() < 1e-3,
            "mid-stance press = depth along chord: {}",
            mid.length()
        );
        // Direction preserved (still straight down in solver frame).
        assert!(
            mid.y < 0.0 && mid.y < off.y,
            "foot pushed FURTHER from hip, not lifted"
        );

        // Boundaries: touchdown (age 0) and liftoff (age t) envelope → 0.
        let td = stance_press(depth, t, true, t, off);
        assert!(
            (td - off).length() < 1e-4,
            "touchdown is mild (envelope→0): {td:?}"
        );
        let lo = stance_press(depth, t, true, 0.0, off);
        assert!(
            (lo - off).length() < 1e-4,
            "liftoff is mild (envelope→0): {lo:?}"
        );

        // Monotone ramp-up on the first half, ramp-down on the second.
        let quarter = stance_press(depth, t, true, t - t * 0.25, off).length();
        let three_quarter = stance_press(depth, t, true, t - t * 0.75, off).length();
        assert!(
            quarter > td.length() && quarter < mid.length(),
            "quarter-stance rises toward the peak: {quarter}"
        );
        assert!(
            (three_quarter - quarter).abs() < 1e-2,
            "envelope is symmetric about mid-stance: {quarter} vs {three_quarter}"
        );

        // Degenerate zero-length chord must not divide by zero.
        assert_eq!(
            stance_press(depth, t, true, t * 0.5, Vec2::ZERO),
            Vec2::ZERO
        );

        // Fractional depth is exact: `STANCE_DEPTH` is an f32 the whole way
        // (env → `ControlConfig` → here), so 2.5 px means 2.5 px, not 2.
        let frac = stance_press(2.5, t, true, t - t * 0.5, off);
        assert!(
            (frac.length() - 102.5).abs() < 1e-4,
            "fractional depth is preserved: {}",
            frac.length()
        );
    }

    // -----------------------------------------------------------------------
    // JumpCtrl — the loop-2 vertical hop
    // -----------------------------------------------------------------------

    /// Standing fiction with the feet at the v10 rest offsets under a hip, and
    /// an explicit `grounded` / vertical-velocity state so a hop can be driven.
    fn jump_fiction(hip: Vec2, feet: [Vec2; 2], grounded: bool, v: Vec2) -> Fiction {
        let mut f = fiction(hip, feet, [grounded, grounded], 0.0, v);
        f.grounded = grounded;
        f
    }

    fn jump_rest_feet(hip: Vec2) -> [Vec2; 2] {
        [hip + JUMP_REST_LEFT, hip + JUMP_REST_RIGHT]
    }

    /// Drive a controller through a whole hop, returning every output and the
    /// phase reached. The fiction is advanced by a crude but honest ballistic
    /// model: while the controller commands stance the hip is braced (it cannot
    /// rise), in flight it moves ballistically. That is enough to exercise the
    /// phase machine's measured transitions.
    fn run_hop(
        ctrl: &mut JumpCtrl,
        cfg: &ControlConfig,
        apex: f32,
        ticks: usize,
    ) -> Vec<ControlOut> {
        let dt = 1.0 / 90.0;
        let g = ctrl.cfg.gravity;
        let mut hip = Vec2::new(0.0, -140.0);
        let stand = hip.y;
        let mut vy = 0.0f32;
        let mut grounded = true;
        let mut out = Vec::with_capacity(ticks);
        for _ in 0..ticks {
            let feet = jump_rest_feet(hip);
            let f = jump_fiction(hip, feet, grounded, Vec2::new(0.0, vy));
            let o = ctrl.step(&Command::jump(), &f, cfg, dt, 1.0);
            // Advance the crude plant: a stance chord reaches its target and
            // the hip follows; a flight arc is integrated ballistically.
            let target_y = o.pose.left_foot.pos.y - JUMP_REST_LEFT.y;
            if ctrl.phase == JumpPhase::Flight {
                vy -= g * dt;
                hip.y += vy * dt;
                grounded = false;
                if hip.y >= stand {
                    hip.y = stand;
                    vy = 0.0;
                    grounded = true;
                }
            } else {
                // Braced: the hip sits where the commanded chord puts it.
                hip.y = stand + target_y.min(0.0);
                vy = 0.0;
                grounded = true;
            }
            out.push(o);
            // Keep the rise bounded so a broken stroke cannot run away.
            if hip.y < stand - 2.0 * apex.max(30.0) {
                hip.y = stand - 2.0 * apex.max(30.0);
                vy = vy.min(0.0);
            }
        }
        out
    }

    #[test]
    fn jump_ctrl_reports_the_jump_mode_and_starts_loading() {
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let hip = Vec2::new(0.0, -140.0);
        let f = jump_fiction(hip, jump_rest_feet(hip), true, Vec2::ZERO);
        let o = c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(o.mode, LocoMode::Jump);
        assert_eq!(c.mode(), LocoMode::Jump);
        assert_eq!(
            c.phase,
            JumpPhase::Load,
            "a fresh hop starts by banking depth"
        );
        assert!(
            o.pose.left_foot.stance && o.pose.right_foot.stance,
            "loaded feet are planted"
        );
    }

    #[test]
    fn jump_ctrl_banks_the_loop_two_depth_on_the_first_hop() {
        // First hop: Δl = k_p·jump_apex (h_apex_prev = 0).
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let hip = Vec2::new(0.0, -140.0);
        let f = jump_fiction(hip, jump_rest_feet(hip), true, Vec2::ZERO);
        c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
        let want = (lower.k_p_apex * lower.jump_apex).min(lower.hip_height - lower.crouch_height);
        assert!(
            (c.delta_l - want).abs() < 1e-3,
            "banked Δl {} != k_p·apex {}",
            c.delta_l,
            want
        );
    }

    #[test]
    fn jump_ctrl_shortens_then_restores_the_stance_chord() {
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let outs = run_hop(&mut c, &cfg, lower.jump_apex, 60);
        let depth = |o: &ControlOut| o.pose.left_foot.pos.y - o.pose.hip.y;
        let rest = JUMP_REST_LEFT.y;
        // Load must shorten the chord below rest before Launch restores it.
        let min_depth = outs.iter().map(depth).fold(f32::INFINITY, f32::min);
        assert!(
            min_depth < rest - 2.0,
            "the crouch never shortened the chord (min {min_depth} vs rest {rest})"
        );
        // And the stroke must return to (at least) rest for the power stroke.
        let max_depth = outs.iter().map(depth).fold(f32::NEG_INFINITY, f32::max);
        assert!(
            max_depth >= rest - 0.5,
            "the stroke never extended back to rest (max {max_depth})"
        );
    }

    #[test]
    fn jump_ctrl_flight_is_airborne_and_pencil_shaped() {
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let outs = run_hop(&mut c, &cfg, lower.jump_apex, 80);
        let flying: Vec<_> = outs.iter().filter(|o| !o.pose.left_foot.stance).collect();
        assert!(!flying.is_empty(), "the stroke never left the ground");
        for o in &flying {
            assert!(!o.pose.right_foot.stance, "flight is airborne on both feet");
            // Pencil: the airborne shape keeps the rest x-offsets (swinging the
            // legs would reaction-rotate the torso).
            let lx = o.pose.left_foot.pos.x - o.pose.hip.x;
            let rx = o.pose.right_foot.pos.x - o.pose.hip.x;
            assert!(
                (lx - JUMP_REST_LEFT.x).abs() < 1.5 && (rx - JUMP_REST_RIGHT.x).abs() < 1.5,
                "airborne x-offsets drifted: {lx} {rx}"
            );
        }
    }

    #[test]
    fn jump_ctrl_spin_null_uses_the_real_plant_geometry() {
        // The ratio MUST come from the planted contact points, not the rest
        // offsets. Symmetric plants about the hip need NO differential: any
        // non-1.0 split there injects torque and tips the body.
        let lower = LowerBodyConfig::default();
        let mut c = JumpCtrl::new(&lower);
        c.plant_l = Vec2::new(-37.3, 308.0);
        c.plant_r = Vec2::new(37.2, 307.0);
        let (sl, sr) = c.spin_null_scales(0.0);
        assert!(
            (sl / sr - 1.0).abs() < 0.02,
            "symmetric plants must give a ~1.0 ratio, got {}",
            sl / sr
        );

        // An asymmetric plant DOES need a differential: F_L/F_R = |x_R|/|x_L|.
        c.plant_l = Vec2::new(-33.0, 308.0);
        c.plant_r = Vec2::new(39.5, 307.0);
        let (sl, sr) = c.spin_null_scales(0.0);
        let want = (39.5f32 / 33.0).abs();
        assert!(
            (sl / sr - want).abs() < 1e-4,
            "differential press ratio {} != |x_R/x_L| {want}",
            sl / sr
        );
        // Mean is unchanged, so the law's banked hop height survives the split.
        assert!(
            (0.5 * (sl + sr) - 1.0).abs() < 1e-4,
            "the split must preserve mean depth"
        );
        // The behind foot (negative x) is the one pressed harder.
        assert!(
            sl > sr,
            "the left (behind) foot must carry the larger depth"
        );
    }

    #[test]
    fn jump_ctrl_apex_is_closed_on_the_measured_rise() {
        // A hop whose measured apex is short must bank MORE depth next time:
        // that is the loop-2 integrator's job (Δl grows with h_desired − h_apex).
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let hip = Vec2::new(0.0, -140.0);
        let f = jump_fiction(hip, jump_rest_feet(hip), true, Vec2::ZERO);
        c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
        let dl_first = c.delta_l;

        // Finish the hop with a measured apex far below the target.
        c.phase = JumpPhase::Flight;
        c.h_apex = lower.jump_apex * 0.5;
        c.h_apex_prev = c.h_apex;
        c.phase = JumpPhase::Land;
        c.t = 0.0;
        // Re-seed for the next hop and bank against the short apex.
        c.seeded = false;
        c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert!(
            c.delta_l > dl_first,
            "a short apex must grow the crouch: {} -> {}",
            dl_first,
            c.delta_l
        );
    }

    #[test]
    fn jump_ctrl_is_deterministic() {
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut a = JumpCtrl::new(&lower);
        let mut b = JumpCtrl::new(&lower);
        let oa = run_hop(&mut a, &cfg, lower.jump_apex, 70);
        let ob = run_hop(&mut b, &cfg, lower.jump_apex, 70);
        for (x, y) in oa.iter().zip(ob.iter()) {
            assert_eq!(x.pose.left_foot.pos, y.pose.left_foot.pos);
            assert_eq!(x.pose.right_foot.pos, y.pose.right_foot.pos);
            assert_eq!(x.pose.upper_angle.to_bits(), y.pose.upper_angle.to_bits());
        }
    }

    #[test]
    fn jump_ctrl_fires_the_launch_impulse_once_at_release() {
        // The legs cannot launch the hop (5.5 px of extension budget), so the
        // real authority is the vertical Δv written once onto P3 when the power
        // stroke releases. It must fire on exactly ONE tick, be upward (vello
        // y-down ⇒ negative), and match the configured launch speed literally.
        let lower = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.jump_launch_impulse = 234.0;
        let mut c = JumpCtrl::new(&lower);
        let outs = run_hop(&mut c, &cfg, lower.jump_apex, 80);
        let fired: Vec<f32> = outs
            .iter()
            .map(|o| o.jump_impulse)
            .filter(|v| *v != 0.0)
            .collect();
        assert_eq!(
            fired.len(),
            1,
            "the launch impulse must fire once, fired {} times",
            fired.len()
        );
        assert!(
            (fired[0] + 234.0).abs() < 1e-3,
            "impulse {} should be −234 px/s (upward)",
            fired[0]
        );
    }

    #[test]
    fn jump_ctrl_negative_knob_disables_the_impulse() {
        // `JUMP_IMPULSE < 0` means DISABLED — the loop-2-only control case:
        // no impulse is ever fired, so the legs alone must carry the hop.
        let lower = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.jump_launch_impulse = -1.0;
        let mut c = JumpCtrl::new(&lower);
        let outs = run_hop(&mut c, &cfg, lower.jump_apex, 80);
        assert!(
            outs.iter().all(|o| o.jump_impulse == 0.0),
            "a negative knob must fire no impulse"
        );
    }

    #[test]
    fn jump_ctrl_derives_the_impulse_from_the_apex_when_unset() {
        // With no explicit `JUMP_IMPULSE`, the launch speed is derived from the
        // apex target so `JUMP_APEX` alone still produces the whole hop. It is
        // reduced by any rise the legs already banked, so it is never MORE than
        // the speed for the full apex — that is the energetic invariant.
        let lower = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = JumpCtrl::new(&lower);
        let outs = run_hop(&mut c, &cfg, lower.jump_apex, 80);
        let impulse = outs
            .iter()
            .map(|o| o.jump_impulse)
            .find(|v| *v != 0.0)
            .expect("the stroke never fired the impulse");
        let full = (2.0 * lower.gravity * lower.jump_apex).sqrt();
        assert!(impulse < 0.0, "the impulse must be upward, got {impulse}");
        assert!(
            impulse.abs() <= full + 1e-3,
            "derived {} exceeds the full-apex speed {full}",
            impulse.abs()
        );
    }

    #[test]
    fn jump_ctrl_land_absorb_is_inert_at_zero_k_l() {
        // The residual-spin spend on landing is the ALIPM term: with k_L = 0 it
        // must contribute nothing, so the absorb aim is the plain plant x.
        // Seed through a real tick (the controller owns its plants/anchors).
        let cfg = ControlConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let feet = jump_rest_feet(hip);
        let mut f = jump_fiction(hip, feet, true, Vec2::ZERO);
        f.ang_momentum = 5000.0;

        let land_at = |k_l: f32| -> f32 {
            let mut lower = LowerBodyConfig::default();
            lower.k_l = k_l;
            let mut c = JumpCtrl::new(&lower);
            // One tick to seed (plant_l/plant_r/anchor_x/stand_hip_y).
            c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
            // Force a landed stroke with a large measured spin.
            c.delta_l = 20.0;
            c.h_apex = lower.jump_apex;
            c.phase = JumpPhase::Land;
            c.t = 0.0;
            let o = c.step(&Command::jump(), &f, &cfg, 1.0 / 90.0, 1.0);
            o.pose.left_foot.pos.x - feet[0].x
        };

        let zero = land_at(0.0);
        assert!(
            zero.abs() < 1e-3,
            "k_L = 0 must not move the aim, got {zero}"
        );
        let one = land_at(1.0);
        assert!(
            one.abs() > 0.5,
            "k_L = 1 must spend the spin on the aim, got {one}"
        );
    }

    #[test]
    fn the_state_machine_enters_and_holds_the_jump() {
        let f = centered();
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        assert_eq!(
            st.decide(Some(Command::jump()), &f, &cfg, 1.0 / 90.0),
            LocoMode::Jump
        );
        // Held odd: the mode stays Jump even as the stroke advances.
        // (decide() has no stroke state, so a held jump must never fall back.)
        assert_eq!(
            st.decide(Some(Command::jump()), &f, &cfg, 1.0 / 90.0),
            LocoMode::Jump
        );
        // Released: back to standing, from Jump.
        assert_eq!(st.decide(None, &f, &cfg, 1.0 / 90.0), LocoMode::Standing);
    }

    #[test]
    fn a_jump_command_wins_over_a_plain_move() {
        // A jump is not a walk: if both flags are set the vertical stroke owns
        // the body (a hop with horizontal intent is out of scope for now).
        let f = centered();
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let both = Command {
            dir: Vec2::X,
            speed: 100.0,
            boost: false,
            jump: true,
        };
        assert_eq!(st.decide(Some(both), &f, &cfg, 1.0 / 90.0), LocoMode::Jump);
    }
}
