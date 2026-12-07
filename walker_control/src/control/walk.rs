use glam::Vec2;
use walker_math::LowerBodyConfig;

use crate::actuate::{FootPose, Pose};
use crate::observe::Fiction;

use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::math::{smootherstep01, smoothstep01};
use super::output::ControlOut;
use super::step::Step;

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

/// Jump-during-walk sub-state. The hop runs **inside** the walk — the torso
/// servo and the foot schedule resume after landing — instead of being handed
/// to the scripted stroke, so horizontal speed is never given up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum WalkHop {
    /// Intent latched. The normal gait keeps running until both feet are
    /// planted (double support) and the hip is over the support centre: a
    /// vertical launch from a clean two-foot base (no lever-arm lurch).
    Wait,
    /// Both feet stance-pinned on the measured floor line while the launch
    /// clock runs. This is the clean, floor-held support the release impulse
    /// fires from — NOT a stroke: the strut is a rest-length servo, so asking
    /// it to lift the body only over-extends it (see
    /// `plans/jump_during_walk_fix.md`).
    Push,
    /// Stance off; the feet ride the measured hip at the launch offsets.
    Fly,
    /// Feet on the floor after flight; the legs absorb the descent while the
    /// gait schedule stays frozen. Resolving the hop on the first ground
    /// contact resumed stepping mid-descent from a feet-under-hip stance, and
    /// the body then toppled backward over its (ahead) support — measured
    /// post-hop `v_filt` 116 → −124 → −237 px/s. This phase is `HopCtrl`'s
    /// `Land`: plant, absorb, then hand a settled double support to the gait.
    Land,
}

/// Leave this much chord unused at full reach so the knee IK never asks for
/// ≥ full extension (the `acos` singularity). The stroke drives the stance
/// chord to exactly `reach − this`: the planted foot cannot move down, so the
/// over-length is delivered to the BODY as the launch.
const HOP_REACH_MARGIN: f32 = 2.0;
/// Safety cap on flight, s, so a push that never leaves the ground still lands.
const HOP_FLY_CAP: f32 = 0.6;
/// Flight tuck, s: the feet gather under the hip at the walking squat depth over
/// this window. Landing at the depth the gait will command is what keeps the
/// walk alive after a hop — hanging the legs at the full release extension
/// leaves the resumed gait to deepen the squat by ~25 px on touchdown, and a
/// loaded leg folding with the foot ahead translates the hip BACKWARD
/// (measured `v_filt` → −314 px/s; the walk lost ~180 px across the first
/// landing at `WALK_HIP_HEIGHT=80`).
const HOP_TUCK_TS: f32 = 0.25;
/// Launch window, s: the whole `jump_launch_impulse` is delivered as a
/// CONTINUOUS upward Δv over this window instead of a one-frame velocity kick.
/// A single-frame kick on top of the old chord over-drive punched the stance
/// foot ~17 px below the floor (soft contact ⇒ ~9 px penetration) and popped
/// the body unstably; a smooth force on top of floor-held feet keeps the
/// contact clean and is the height authority.
const HOP_LAUNCH_TS: f32 = 0.12;
/// The hip must sit within this distance (px) of the support centre before the
/// power stroke fires. Pushing from an off-centre or single-foot stance turns
/// the chord extension into a LURCH — the lever arm to the CoM converts the
/// vertical push into torque about the support (measured: 600+ px/s of backward
/// hip velocity at `jumpwalk2` t=8.6, which then tipped the body over).
const HOP_CENTER_TOL: f32 = 12.0;
/// Never wait longer than this for a centred double support, s. A stopped gait
/// can sit in a single stance indefinitely; the hop must still fire.
const HOP_WAIT_CAP: f32 = 0.5;
/// Landing absorb, s (`Land`): the feet stay pinned and the gait clock stays
/// frozen until this has elapsed AND the body is on the floor with a small
/// vertical speed. The absorb window is what lets the scheduled steps resume
/// from a settled double support instead of mid-descent.
const HOP_LAND_TS: f32 = 0.18;
/// Hard cap on the landing absorb, s, so a body that never settles still hands
/// control back to the gait.
const HOP_LAND_CAP: f32 = 0.45;
/// Landing-stance lead / trail (px, travel direction). The release spread is
/// measured with the hip already AHEAD of its pinned feet (Push runs with the
/// feet planted), so landing in it puts the body ahead of its support. The
/// flight eases the leading foot to `+LEAD` and the trailing to `−TRAIL`, so
/// touchdown straddles the CoM.
const HOP_LAND_LEAD: f32 = 26.0;
const HOP_LAND_TRAIL: f32 = 16.0;

/// World-pinned stance foot: `x` is the world latch, `y` rides the measured hip
/// `depth` below it. This is the only world-anchored foot primitive — a planted
/// foot gives the torso drive its friction reaction and carries the weight.
#[inline]
fn stance_foot(pin_x: f32, hip_y: f32, depth: f32) -> Vec2 {
    Vec2::new(pin_x, hip_y + depth)
}

/// Hip-relative free foot: `dx` is the offset from the travelling hip, `depth_y`
/// the hip→foot depth (callers subtract the swing lift). Used by the plain swing
/// and by the hop's flight pose — both are "the foot relocates, the hip keeps
/// moving".
#[inline]
fn free_foot(hip: Vec2, dx: f32, depth_y: f32) -> Vec2 {
    Vec2::new(hip.x + dx, hip.y + depth_y)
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
///   triangle) and place feet. The feet are decorative horizontally: the torso
///   servo is the only horizontal authority. A stance foot is pinned in
///   **world x**; the swing foot plants at the neutral point for the hip's
///   actual travel (`hip + ½·travel`), starting from its measured lift-off
///   offset. There is no DCM/capture-point law and no velocity sample: the
///   support point just stays ±½·travel around the hip, at any speed.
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
    /// Foot x **offset from the hip** at swing lift-off, latched from the
    /// MEASURED foot (not from the stance pin: the actuator holds the real foot
    /// a few px ahead of the commanded pin, so starting from the pin would
    /// command a backward first tick).
    swing_from_dx: f32,
    /// Hip x latched at swing lift-off. The plant goes to
    /// `hip + ½·(hip_now − hip_lift)`: the neutral point for the body's ACTUAL
    /// travel during this swing. The stance then sweeps the foot symmetrically
    /// around the hip at any speed, and the plan needs only a position — no
    /// velocity sample, no stride-to-stride filter.
    swing_hip_x: f32,
    /// Completed swings; the first lift-off also waits out the squat ramp.
    steps: u32,

    /// Standing hip→foot depth (px) the flight pose **starts** from, latched at
    /// release: the legs hang at the extension the power stroke ended at, so the
    /// pose stays continuous across Launch→Flight.
    stand_depth: f32,
    /// Walking squat depth (px) the flight pose **tucks** the feet to. Eased
    /// from [`Self::stand_depth`] over [`HOP_TUCK_TS`] so touchdown happens at
    /// the depth the resumed gait commands — no post-landing chord kick.
    fly_to_depth: f32,
    /// Lateral half-spread of the two feet under the hip (px), latched at the
    /// request from the measured feet. The flight pose keeps each foot this far
    /// to the side of the (travelling) hip — a standing stance that rides the
    /// body, so the legs stay under the CoM and the body lands on its feet.
    stand_spread: [f32; 2],
    /// Landing stance in the hip frame (px, travel direction), latched at
    /// release: the forward foot at `+HOP_LAND_LEAD`, the other at
    /// `−HOP_LAND_TRAIL`. The flight pose eases from `stand_spread` (the
    /// measured plants, for a continuous takeoff) to this stagger.
    land_spread: [f32; 2],
    /// Seconds the airborne x-stagger has been running. The stroke clock starts
    /// on the first frame NEITHER foot is guard-armed and then runs to
    /// completion, so the x ease is continuous.
    hop_x_t: f32,

    /// Jump-during-walk sub-state (`None` = plain gait).
    hop: Option<WalkHop>,
    /// Seconds inside the current hop phase.
    hop_t: f32,
    /// Seconds spent in `Wait` gathering the centred two-foot stance.
    hop_wait_t: f32,
    /// Measured floor line (max foot y, vello y-down) latched at the stance the
    /// launch fires from: the push holds the stance feet HERE so it never
    /// commands them through the floor.
    hop_floor_y: f32,
    /// Latched once the body has actually left the ground this hop, so the
    /// landing test cannot fire on the release tick.
    hop_airborne: bool,
    /// Target apex (px above the launch height) the hop's release impulse is
    /// sized to when [`ControlConfig::jump_launch_impulse`] is `0`, latched from
    /// the rig's `jump_apex`. The release targets a LAUNCH SPEED
    /// (`sqrt(2·g·apex)`) by cancelling the body's measured vertical velocity,
    /// so the apex does not depend on the gait's vertical bounce phase. The
    /// height authority is the body impulse, never a hip-joint reference:
    /// driving the reference above the measured hip over-extends the strut past
    /// leg reach and the IK yanks the feet (see
    /// `plans/jump_during_walk_fix.md`).
    jump_apex: f32,
    /// Gravity (px/s²), latched from the rig. Sizes the apex-derived launch
    /// speed (`sqrt(2·g·apex)`), exactly like
    /// [`HopCtrl`](super::hop::HopCtrl) and
    /// [`JumpCtrl`](crate::jump::JumpCtrl).
    gravity: f32,
    /// Previous tick's jump intent (`cmd.jump || cmd.is_jump()`).
    ///
    /// The hop is armed on the **rising edge** only: holding the key inserts
    /// one hop and then resumes the gait, instead of re-arming on the landing
    /// tick and bunny-hopping forever. Releasing the key clears the latch, so
    /// the next press inserts the next hop.
    jump_held: bool,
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
            stand_depth: cfg.hip_height,
            fly_to_depth: cfg.hip_height,
            stand_spread: [0.0; 2],
            land_spread: [0.0; 2],
            hop_x_t: 0.0,
            jump_apex: cfg.jump_apex.max(0.0),
            gravity: cfg.gravity.max(1.0),
            phase: WalkPhase::DoubleSupport,
            timer: 0.0,
            swing_leg: 0,
            pin_x: [0.0; 2],
            swing_from_dx: 0.0,
            swing_hip_x: 0.0,
            steps: 0,
            hop: None,
            hop_t: 0.0,
            hop_wait_t: 0.0,
            hop_floor_y: 0.0,
            hop_airborne: false,
            jump_held: false,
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

    /// Launch speed (px/s) for this hop. The SAME `JUMP_IMPULSE` contract as
    /// the proven stroke in [`HopCtrl`](super::hop::HopCtrl) /
    /// [`JumpCtrl`](crate::jump::JumpCtrl):
    ///
    /// - `> 0` literal launch speed,
    /// - `== 0` derived from the apex target, `sqrt(2·g·apex)`, so `JUMP_APEX`
    ///   alone produces the whole hop,
    /// - `< 0` DISABLED — no impulse (pure leg experiment).
    fn launch_speed(&self, cfg: &ControlConfig) -> f32 {
        if cfg.jump_launch_impulse > 0.0 {
            cfg.jump_launch_impulse
        } else if cfg.jump_launch_impulse == 0.0 {
            (2.0 * self.gravity * self.jump_apex.max(1.0))
                .max(0.0)
                .sqrt()
        } else {
            0.0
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
        self.swing_from_dx = 0.0;
        self.swing_hip_x = 0.0;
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
        let depth = (self.entry_depth + (cfg.walk_hip_height - self.entry_depth) * ramp)
            .clamp(20.0, (self.reach - 4.0).max(20.0));
        // Horizontal room the stance leg has at this depth (90 % of the
        // geometric maximum, so the pose never asks for full extension). Used
        // only to guard the plant OFFSET below — never to truncate a lookahead.
        let max_dx = (self.reach * self.reach - depth * depth).max(1.0).sqrt() * 0.9;

        let v_cmd = cmd.vx();
        let s = Self::travel_sign(cmd, facing);

        // ---- Jump intent: latch the integrated hop on a rising edge ----
        // A jump during the walk is part of the gait: the legs deliver it,
        // the torso servo keeps the horizontal speed, and the schedule resumes
        // after landing. Both the in-place flag (`cmd.jump`, a held key with a
        // direction) and the PPO vertical intent (`cmd.is_jump`, `dir.y <
        // −0.5`, the script cell) arm the same hop.
        //
        // Only the EDGE arms it. An input source holds its command for as long
        // as the key/cell is active; without the latch the hop would re-arm on
        // the very tick it resolved and the walker would bounce continuously
        // while the key stayed down. One press = one hop.
        let jump_intent = cmd.jump || cmd.is_jump();
        if self.hop.is_none() && jump_intent && !self.jump_held {
            self.hop = Some(WalkHop::Wait);
        }
        self.jump_held = jump_intent;

        // ---- Gait clock: double support → swing → double support ----
        // Frozen while the hop owns the legs; `Wait` keeps walking until both
        // feet are planted.
        if !matches!(
            self.hop,
            Some(WalkHop::Push) | Some(WalkHop::Fly) | Some(WalkHop::Land)
        ) {
            match self.phase {
                WalkPhase::DoubleSupport => {
                    self.timer += dt;
                    let wait = if self.steps == 0 {
                        crouch_t + cfg.walk_double_ts.max(0.0)
                    } else {
                        cfg.walk_double_ts.max(0.0)
                    };
                    if self.timer >= wait {
                        // The feet are decorative horizontally: the torso drive
                        // is the only horizontal authority, so the swing only
                        // relocates the support point. Keep the plan purely
                        // geometric and hip-relative:
                        //
                        // - start at the foot's MEASURED offset (the stance pin
                        //   trails the real foot by the actuator's steady-state
                        //   offset, so starting from the pin commands a backward
                        //   first tick), and
                        // - latch the hip x so the arc can plant at the NEUTRAL
                        //   point for this swing's actual hip travel:
                        //   `hip + ½·travel`. The stance then sweeps the foot
                        //   ±½·travel around the hip, so the gait is neutral at
                        //   whatever speed the torso drive produces. Using the
                        //   command speed here instead is a brake whenever the
                        //   body is slower than commanded (measured: 71 → 34
                        //   px/s over the same script).
                        self.swing_from_dx = fiction.feet[self.swing_leg].pos.x - fiction.hip.x;
                        self.swing_hip_x = fiction.hip.x;
                        self.phase = WalkPhase::Swing;
                        self.timer = 0.0;
                    }
                }
                WalkPhase::Swing => {
                    self.timer += dt;
                    if self.timer >= self.swing_ts {
                        // Touchdown: freeze the pin at where the foot ACTUALLY
                        // landed, not the commanded offset. The swing target is a
                        // hip-relative prediction and the foot can plant a few px
                        // off it; using the target as the pin makes the leg servo
                        // drag the planted foot toward a point it is not on — a
                        // source of stance slide. Pinning the measured x gives the
                        // servo zero horizontal pull once loaded.
                        self.pin_x[self.swing_leg] = fiction.feet[self.swing_leg].pos.x;
                        self.swing_leg = 1 - self.swing_leg;
                        self.phase = WalkPhase::DoubleSupport;
                        self.timer = 0.0;
                        self.steps += 1;
                    }
                }
            }
        }

        // ---- Hop: wait until the hip is directly above the support, then push ----
        // The launch is a VERTICAL stroke, so the hip must be over the centre of
        // the stance feet first. Pushing from an off-centre or single-foot
        // support turns the chord extension into a lurch: the lever arm to the
        // CoM converts the push into torque about the plant (measured 600+ px/s
        // of backward hip velocity at `jumpwalk2` t=8.6 → topple). The normal
        // gait keeps stepping until the hip arrives; a stopped gait can sit in a
        // single stance forever, so `HOP_WAIT_CAP` bounds the wait.
        if let Some(WalkHop::Wait) = self.hop {
            // Measure against the FEET THEMSELVES, never `self.pin_x`: the pins
            // are the *walking* stance latch and go stale as the hip travels
            // (measured: pins ~100 px behind the hip after a sprint, so the
            // "centred" test never passed and the timeout latched a stroke on a
            // 100 px lever arm — the hip was flung backwards at −400 px/s).
            let mid_x = (fiction.feet[0].pos.x + fiction.feet[1].pos.x) * 0.5;
            // Both feet must actually be on the floor: pushing off one planted
            // foot while the other swings is a hop with a pivot, not a vertical
            // launch.
            let both_planted = fiction.feet[0].touching && fiction.feet[1].touching;
            let centred = (fiction.hip.x - mid_x).abs() < HOP_CENTER_TOL && both_planted;
            self.hop_wait_t += dt;
            if centred || self.hop_wait_t >= HOP_WAIT_CAP {
                // Pin both feet where they actually are: the stroke then drives
                // the chords from the real plants, and the extension is symmetric.
                //
                // Latch the FLIGHT pose here (not at release): the feet start at
                // the measured plants, so their lateral offsets from the hip ARE
                // the standing stance the body will carry through the air.
                for i in 0..2 {
                    self.pin_x[i] = fiction.feet[i].pos.x;
                }
                // The standing pose carried through the air: each foot at a fixed
                // lateral spread from the (travelling) hip, hanging at the standing
                // strut length. Uses the measured hip→foot depth at the plants —
                // the actual standing stance — not the squat depth, so the legs
                // hang at their real standing extension.
                let mut stand = depth.max(20.0);
                for i in 0..2 {
                    stand = stand.max(fiction.feet[i].pos.y - fiction.hip.y);
                }
                self.stand_depth = stand.min(self.reach - HOP_REACH_MARGIN);
                self.stand_spread = [self.pin_x[0] - fiction.hip.x, self.pin_x[1] - fiction.hip.x];
                // Latch the floor line from the measured plants and start the
                // continuous launch clock. The push then holds the feet on it.
                self.hop_floor_y = fiction.feet[0].pos.y.max(fiction.feet[1].pos.y);
                self.hop = Some(WalkHop::Push);
                self.hop_t = 0.0;
            }
        }

        // ---- Foot targets (plain gait, or the hop's phases) ----
        let mut feet = [Vec2::ZERO; 2];
        let mut stance = [true; 2];
        // Export the plain-gait foot TARGETS (the plant the law asked for) so QA
        // can compare the commanded swing target against the realized foot.
        let mut plan = [Vec2::new(f32::NAN, f32::NAN); 2];
        let mut release_impulse = false;
        match self.hop {
            Some(WalkHop::Push) => {
                self.hop_t += dt;
                // HOLD THE STANCE FEET ON THE MEASURED FLOOR LINE through the
                // launch window. The foot target is capped by the leg's reach at
                // the pin, so the pose can NEVER command the foot below the
                // floor (the old over-drive was the ~17 px penetration that
                // whipped the feet). The height is the release impulse below;
                // this phase only guarantees a clean, floor-held support.
                for i in 0..2 {
                    let dx = (self.pin_x[i] - fiction.hip.x).abs();
                    let d_geom = (self.reach * self.reach - dx * dx).max(0.0).sqrt();
                    let dy = (self.hop_floor_y - fiction.hip.y).max(1.0).min(d_geom);
                    feet[i] = stance_foot(self.pin_x[i], fiction.hip.y, dy);
                    stance[i] = true;
                }
                // Release on liftoff or when the launch window is spent.
                if !fiction.grounded || self.hop_t >= HOP_LAUNCH_TS {
                    // Refresh the standing pose from the RELEASE pose: the feet
                    // have walked inward to the strut as the stroke extended, so
                    // `hop_from_depth` (the squash) under-reports the actual
                    // standing chord. The deepest hip→foot distance here is the
                    // standing strut to hang the legs at in flight.
                    let mut released = 0.0f32;
                    for i in 0..2 {
                        released = released.max(fiction.feet[i].pos.y - fiction.hip.y);
                    }
                    self.stand_depth = released.max(20.0).min(self.reach - HOP_REACH_MARGIN);
                    // The tuck target is the walking squat the gait will command
                    // the instant it resumes (`depth`), so once the flight has
                    // eased down to it the landing needs no further deepening.
                    self.fly_to_depth =
                        depth.clamp(20.0, (self.reach - HOP_REACH_MARGIN).max(20.0));
                    self.stand_spread = [
                        fiction.feet[0].pos.x - fiction.hip.x,
                        fiction.feet[1].pos.x - fiction.hip.x,
                    ];
                    // Landing stagger: the foot that was AHEAD at release keeps
                    // the lead, the other trails.
                    let s = Self::travel_sign(cmd, facing);
                    let ahead = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
                    let lead_i = if ahead(0) >= ahead(1) { 0 } else { 1 };
                    self.land_spread = [0.0; 2];
                    self.land_spread[lead_i] = s * HOP_LAND_LEAD;
                    self.land_spread[1 - lead_i] = -s * HOP_LAND_TRAIL;
                    self.hop = Some(WalkHop::Fly);
                    self.hop_t = 0.0;
                    self.hop_airborne = false;
                    self.hop_x_t = 0.0;
                    release_impulse = true;
                    // Emit the FLIGHT pose on this impulse tick, exactly as
                    // `HopCtrl` does (it transitions to Flight before its emit
                    // block consumes `fire_impulse`). With the feet still
                    // flagged stance on the floor, the strut/leg solve braked
                    // the launch on the very tick the impulse landed (measured:
                    // a `-262 px/s` impulse arrived as ~`-160` and the apex was
                    // about half the target). At `tuck = 0` the flight pose IS
                    // the measured plant (same spread, same depth), so the pose
                    // stays continuous across the boundary.
                    for i in 0..2 {
                        feet[i] = free_foot(fiction.hip, self.stand_spread[i], self.stand_depth);
                        stance[i] = false;
                    }
                }
            }
            Some(WalkHop::Fly) => {
                self.hop_t += dt;
                // AIRBORNE POSE: the depth eases from the release extension to
                // the walking squat; the fore/aft offsets ease to the landing
                // stagger, but only from the first frame NEITHER foot is
                // guard-armed. `feet_guarded` is the engine's own per-frame
                // status (the exact frames the contact-mass boost + tangential
                // weld are on), so this is the "lift first, then move" rule the
                // swing phase already obeys: a stroke through an armed foot is
                // turned into a backward body impulse (measured at the second
                // hop's liftoff). Once started, the stroke runs to completion so
                // a descending foot re-arming does not freeze it mid-ease.
                // Height comes from the launch impulse.
                let tuck = smoothstep01(self.hop_t / HOP_TUCK_TS.max(1e-3));
                let base = self.stand_depth + (self.fly_to_depth - self.stand_depth) * tuck;
                let both_free = !fiction.feet_guarded[0] && !fiction.feet_guarded[1];
                if both_free || self.hop_x_t > 0.0 {
                    self.hop_x_t += dt;
                }
                let x_tuck = smoothstep01(self.hop_x_t / HOP_TUCK_TS.max(1e-3));
                for i in 0..2 {
                    let dx = self.stand_spread[i]
                        + (self.land_spread[i] - self.stand_spread[i]) * x_tuck;
                    feet[i] = free_foot(fiction.hip, dx, base);
                    stance[i] = false;
                }
                if !fiction.grounded {
                    self.hop_airborne = true;
                }
                // Land on the FIRST ground contact after the body has actually
                // been airborne. The old `hop_t > 0.20` fallback could resolve
                // the hop while STILL rising, re-seeding the walking schedule
                // mid-flight — the body then walked its feet through the air,
                // which is the `jumpwalk2` t=8.6 runaway.
                let landed = self.hop_airborne && fiction.grounded;
                if landed || self.hop_t > HOP_FLY_CAP {
                    // Ground contact starts the ABSORB, not the gait: pin the
                    // measured plants and let the legs take the descent.
                    for i in 0..2 {
                        self.pin_x[i] = fiction.feet[i].pos.x;
                    }
                    self.hop = Some(WalkHop::Land);
                    self.hop_t = 0.0;
                    self.entry_depth = base;
                }
            }
            Some(WalkHop::Land) => {
                self.hop_t += dt;
                // Command the WALKING SQUAT depth (a real support demand). A
                // floor-line target with the measured-hip reference is a
                // zero-error strut, so the body would free-fall through the
                // absorb.
                for i in 0..2 {
                    feet[i] = stance_foot(self.pin_x[i], fiction.hip.y, depth);
                    stance[i] = true;
                }
                let settled = fiction.grounded && fiction.v_hip.y.abs() < 90.0;
                if (self.hop_t >= HOP_LAND_TS && settled) || self.hop_t > HOP_LAND_CAP {
                    // Hand a settled double support back to the gait. Pick the
                    // TRAILING foot as the next swing (same rule as `seed`):
                    // lifting the front foot while the body is behind the
                    // support is what pitches the walk backward.
                    for i in 0..2 {
                        self.pin_x[i] = fiction.feet[i].pos.x;
                    }
                    let s = Self::travel_sign(cmd, facing);
                    let behind = |i: usize| (fiction.feet[i].pos.x - fiction.hip.x) * s;
                    self.swing_leg = if behind(0) <= behind(1) { 0 } else { 1 };
                    self.swing_from_dx = 0.0;
                    self.swing_hip_x = 0.0;
                    self.phase = WalkPhase::DoubleSupport;
                    self.timer = 0.0;
                    self.hop = None;
                    // The squat already sits at the walking depth (the flight
                    // tuck eased to it), so keep the ramp at full authority:
                    // the torso drive is available the tick the gait resumes.
                    self.since = crouch_t;
                }
            }
            _ => {
                let swing = self.phase == WalkPhase::Swing;
                let u = if swing {
                    (self.timer / self.swing_ts.max(1e-3)).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                for i in 0..2 {
                    if swing && i == self.swing_leg {
                        // Quintic ease for the hip-relative x offset: zero
                        // velocity AND zero acceleration at both ends, so the
                        // foot does not jerk sideways at lift-off or plant.
                        let e = smootherstep01(u);
                        // Neutral plant: the foot lands at half the hip's ACTUAL
                        // travel over this swing, so the stance sweeps it
                        // ±½·travel around the hip at any speed. A displacement
                        // over the swing is already a swing-length average, so it
                        // cannot alias the gait-frequency velocity ripple the way
                        // a single `v_hip` sample did. `max_dx` is a real
                        // over-speed/reach guard only.
                        let travelled =
                            ((fiction.hip.x - self.swing_hip_x) * s).clamp(0.0, 2.0 * max_dx);
                        let plant_dx = s * 0.5 * travelled;
                        let dx = self.swing_from_dx + (plant_dx - self.swing_from_dx) * e;
                        // `sin²` bell for the lift: zero slope at u=0 and u=1,
                        // unlike `sin`, which leaves/arrives with
                        // `π·step_height` of vertical speed. Measured with `sin`,
                        // the target dropped ~230 px/s into touchdown, the foot
                        // lagged ~12 px above it, then snapped down one tick
                        // later (855 px/s). The bell lets the foot settle.
                        let bell = (std::f32::consts::PI * u).sin();
                        let lift = self.step_height * bell * bell;
                        feet[i] = free_foot(fiction.hip, dx, depth - lift);
                        stance[i] = false;
                    } else {
                        feet[i] = stance_foot(self.pin_x[i], fiction.hip.y, depth);
                    }
                }
                plan = feet;
            }
        }

        // ---- Launch impulse: the height authority ----
        // The legs cannot launch the hop themselves (the stance foot is held on
        // the floor, and a torso force is absorbed by the planted feet), so the
        // height is handed to the BODY as a one-tick upward Δv on the release
        // tick (vello y-down ⇒ negative). `JUMP_IMPULSE` has the SAME semantics
        // as the proven stroke in `HopCtrl`/`JumpCtrl`:
        //   > 0  literal launch speed,
        //   == 0 derived from the apex target (`sqrt(2·g·apex)`), so
        //        `JUMP_APEX` alone produces the whole hop,
        //   < 0  DISABLED — no impulse (pure leg experiment).
        //
        // The impulse is a VELOCITY TARGET, not a fixed Δv: it cancels the
        // body's current vertical velocity so the release starts at `launch`
        // px/s upward. The body does not arrive at the release at rest — the
        // gait's vertical bounce sets `v_hip.y`. Measured in QA: the old braked
        // gait handed the hop `v_hip.y ≈ −60` px/s (already rising) and the apex
        // measured 30 px; the neutral gait hands it `≈ +10` px/s (slightly
        // sinking) and the SAME impulse measured 23 px. Adding a fixed Δv on
        // top of that velocity makes the apex a gait-phase lottery; cancelling
        // it makes the apex the command.
        let launch = self.launch_speed(cfg);
        let jump_impulse = if release_impulse && launch > 0.0 {
            -(launch + fiction.v_hip.y)
        } else {
            0.0
        };

        // ---- Torso drive: the gait's only horizontal authority ----
        // Ground friction is the reaction, so normally the drive is
        // grounded-gated. BUT during a hop the drive stays ON even airborne:
        // the body must carry its forward speed THROUGH the jump, otherwise it
        // lands slow, both feet end up ahead of the CoM, and the stiff stance
        // leg drags the hip backward while this (small) force cannot recover it.
        // `v_cmd` is 0 during the FSM's braking hold, which decelerates to a
        // stop as before.
        let hop_active = self.hop.is_some();
        let alpha = if cfg.walk_force_kp != 0.0 && (fiction.grounded || hop_active) {
            let err = v_cmd - fiction.v_hip.x;
            (cfg.walk_force_kp * err).clamp(-cfg.walk_force_accel_max, cfg.walk_force_accel_max)
                * ramp
        } else {
            0.0
        };

        // The hip JOINT REFERENCE is ALWAYS the measured hip — plain gait, Push
        // and Fly alike ("ride reality", exactly like `HopCtrl`'s flight pose).
        // The strut is a rest-length servo on `|pose.hip − pose.foot|`, so a
        // reference above the measured hip IS an over-extension demand: in Fly
        // the feet ride `fiction.hip + base`, so an `apex`-lifted reference
        // commanded `base + apex` (above leg reach) and the IK yanked the feet —
        // the measured ~17 px penetration and foot whip. The height comes ONLY
        // from the release impulse above, so the reference must follow the body.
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
                // Command the hip joints UPRIGHT (world), NOT the measured lean.
                // Echoing `fiction.lean` looked harmless, but the hip servos are
                // ~10,000x stiffer than the attitude couple: when the torso
                // pitched forward on a landing, following that lean drove the hip
                // BACKWARD — the mystery backward velocity after every hop
                // (measured `P3vx` +120 → −80, `meas_theta` +0.22). Holding the
                // hip reference upright keeps the torso level (`meas_theta`≈0)
                // and the hip moving forward through the landing (measured net
                // +815 px vs +498, backward ticks 178 → 22).
                upper_angle: 0.0,
                stance_split: true,
            },
            hip_vel: Vec2::new(v_cmd, 0.0),
            jump_impulse,
            torso_accel: Vec2::new(alpha, 0.0),
            plan,
            mode: LocoMode::Walking,
            debug: None,
        }
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Walking
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;

    const DT: f32 = 1.0 / 90.0;

    /// A walking body: hip at `hip_y`, both feet on the floor at y = 311,
    /// travelling at `vx` px/s. Feet are symmetric about the hip, so the hip
    /// is over the support centre and the hop's gather gate is satisfied.
    fn walker_fic(hip_y: f32, touching: bool, vx: f32) -> Fiction {
        fiction(
            Vec2::new(0.0, hip_y),
            [Vec2::new(-36.0, 311.0), Vec2::new(36.0, 311.0)],
            [touching, touching],
            0.0,
            Vec2::new(vx, 0.0),
        )
    }

    /// A centred walking body with a vertical hip velocity (`vy`, vello y-down:
    /// positive = sinking), for the release-impulse tests.
    fn sinking_fic(hip_y: f32, vy: f32) -> Fiction {
        fiction(
            Vec2::new(0.0, hip_y),
            [Vec2::new(-36.0, 311.0), Vec2::new(36.0, 311.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, vy),
        )
    }

    /// A walking body whose hip is NOT over the support centre (feet shifted
    /// ahead): the power stroke must not fire until the gait brings the hip
    /// over them.
    fn off_centre_fic(hip_y: f32, touching: bool, vx: f32) -> Fiction {
        fiction(
            Vec2::new(0.0, hip_y),
            [Vec2::new(10.0, 311.0), Vec2::new(86.0, 311.0)],
            [touching, touching],
            0.0,
            Vec2::new(vx, 0.0),
        )
    }

    #[test]
    fn a_jump_intent_starts_the_power_stroke_from_a_centred_stance() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);

        // Seed and settle (still in the first double support).
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, None, "no intent ⇒ plain gait");

        // Jump intent: the hip is over the (symmetric) support, so the stroke
        // starts at once.
        let out = c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, Some(WalkHop::Push), "a centred stance arms the push");
        assert_eq!(out.mode, LocoMode::Walking, "the hop is still the gait");
        // The stance foot is held ON the floor below the hip (the launch is the
        // continuous impulse, tested separately), never driven through it.
        let chord = out.pose.left_foot.pos.y - out.pose.hip.y;
        assert!(
            chord > 20.0,
            "the stance foot must be planted well below the hip: chord {chord}"
        );
        // The reference RIDES the measured hip — no over-extension demand. The
        // height is the release impulse, never the strut.
        let reach = (low.thigh_len + low.calf_len).max(1.0);
        for hip_y in [220.0_f32, 216.0, 212.0] {
            let fi = walker_fic(hip_y, true, 0.0);
            let o = c.step(&Command::jump_vertical(120.0), &fi, &cfg, DT, 1.0);
            assert!(
                (o.pose.hip.y - fi.hip.y).abs() < 1e-3,
                "the hip reference must ride the measured hip: {} vs {}",
                o.pose.hip.y,
                fi.hip.y
            );
            let chord = o.pose.left_foot.pos.y - o.pose.hip.y;
            assert!(
                chord <= reach + 1e-3,
                "the emitted chord must stay inside leg reach: {chord} > {reach}"
            );
        }
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "both feet stay stance-pinned through the push"
        );
    }

    #[test]
    fn an_off_centre_stance_delays_the_push() {
        // The launch is vertical: the stroke must WAIT for the hip to arrive
        // over the support instead of pushing from a lever arm (the measured
        // lurch that toppled `jumpwalk2`).
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = off_centre_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, Some(WalkHop::Wait), "off-centre ⇒ wait, no push");
        // The wait is bounded: it never hangs.
        for _ in 0..(HOP_WAIT_CAP / DT + 4.0) as usize {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        }
        assert!(
            !matches!(c.hop, Some(WalkHop::Wait)),
            "the wait must time out and push"
        );
    }

    #[test]
    fn the_power_stroke_releases_to_flight_and_the_gait_resumes() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        // Push until release (a few ticks at 90 Hz for the 120 ms launch window).
        let mut release_out = None;
        let mut guard = 0;
        while !matches!(c.hop, Some(WalkHop::Fly)) && guard < 40 {
            release_out = Some(c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0));
            guard += 1;
        }
        assert!(
            matches!(c.hop, Some(WalkHop::Fly)),
            "must release to flight"
        );

        // The release tick fires the apex-derived impulse (the height authority).
        let release = release_out.expect("a release tick");
        let expected = -(2.0 * low.gravity * low.jump_apex.max(1.0)).sqrt();
        assert!(
            (release.jump_impulse - expected).abs() < 1e-2,
            "apex-derived impulse on release: {} (expected {expected})",
            release.jump_impulse
        );

        // First flight tick: stance is off and the feet ride the hip.
        let out = c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(
            !out.pose.left_foot.stance && !out.pose.right_foot.stance,
            "airborne ⇒ stance off"
        );
        assert_eq!(out.jump_impulse, 0.0, "the impulse fires once, on release");

        // A couple of airborne ticks, then touch down.
        for _ in 0..2 {
            c.step(
                &Command::jump_vertical(120.0),
                &walker_fic(210.0, false, 120.0),
                &cfg,
                DT,
                1.0,
            );
        }
        // Ground contact starts the ABSORB, not the gait.
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(c.hop, Some(WalkHop::Land), "grounded ⇒ land and absorb");
        for _ in 0..((HOP_LAND_CAP / DT) as usize + 4) {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            if c.hop.is_none() {
                break;
            }
        }
        assert_eq!(c.hop, None, "the absorb hands back to the gait");

        // The next gait tick has both feet stance-pinned again.
        let out = c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        assert_eq!(out.mode, LocoMode::Walking);
        assert!(
            out.pose.left_foot.stance && out.pose.right_foot.stance,
            "the normal gait resumes after landing"
        );
    }

    #[test]
    fn an_optional_vertical_impulse_fires_on_release() {
        let low = LowerBodyConfig::default();
        let mut cfg = ControlConfig::default();
        cfg.jump_launch_impulse = 200.0;
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        let mut release = None;
        let mut guard = 0;
        while !matches!(c.hop, Some(WalkHop::Fly)) && guard < 40 {
            release = Some(c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0));
            guard += 1;
        }
        let out = release.expect("a release tick");
        assert!(
            (out.jump_impulse + 200.0).abs() < 1e-3,
            "the upward impulse is negative (vello y-down): {}",
            out.jump_impulse
        );
    }

    #[test]
    fn the_release_impulse_targets_a_launch_speed_not_a_fixed_delta_v() {
        // The hop must land the same LAUNCH SPEED whatever vertical velocity the
        // gait hands it, otherwise the apex changes with the gait phase (QA:
        // 30 px in the old braked gait vs 23 px in the neutral gait, same
        // impulse). Release Δv = −(v0 + v_hip.y) ⇒ the body leaves at v0.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let v0 = (2.0 * low.gravity * low.jump_apex.max(1.0)).sqrt();
        let mut impulses = Vec::new();
        for vy in [-60.0_f32, 0.0, 40.0] {
            let f = sinking_fic(220.0, vy);
            let mut c = WalkingCtrl::new(&low);
            c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
            let mut release = None;
            let mut guard = 0;
            while !matches!(c.hop, Some(WalkHop::Fly)) && guard < 40 {
                release = Some(c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0));
                guard += 1;
            }
            let out = release.expect("a release tick");
            assert!(
                (out.jump_impulse + vy + v0).abs() < 1e-2,
                "vy {vy}: impulse {} must land the launch speed {v0}",
                out.jump_impulse
            );
            impulses.push(out.jump_impulse);
        }
        assert!(
            impulses[0] > impulses[1] && impulses[1] > impulses[2],
            "a rising body needs a smaller upward impulse: {impulses:?}"
        );
    }

    #[test]
    fn launch_speed_follows_the_impulse_semantics() {
        // Mirrors the proven stroke: 0 ⇒ apex-derived, > 0 ⇒ literal,
        // < 0 ⇒ disabled.
        let low = LowerBodyConfig::default();
        let c = WalkingCtrl::new(&low);
        let mut cfg = ControlConfig::default();

        cfg.jump_launch_impulse = 0.0;
        let apex_speed = (2.0 * low.gravity * low.jump_apex.max(1.0)).sqrt();
        assert!(
            (c.launch_speed(&cfg) - apex_speed).abs() < 1e-2,
            "0 must derive sqrt(2·g·apex): {} vs {apex_speed}",
            c.launch_speed(&cfg)
        );

        cfg.jump_launch_impulse = 200.0;
        assert!(
            (c.launch_speed(&cfg) - 200.0).abs() < 1e-4,
            "> 0 is literal"
        );

        cfg.jump_launch_impulse = -1.0;
        assert_eq!(c.launch_speed(&cfg), 0.0, "< 0 disables the impulse");
    }

    #[test]
    fn a_held_jump_intent_inserts_exactly_one_hop() {
        // The input source holds its command for as long as the key is down.
        // The hop must arm on the PRESS only; otherwise the walker bunny-hops
        // continuously while the key stays held.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = WalkingCtrl::new(&low);
        let f = walker_fic(220.0, true, 120.0);
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);

        // The press (rising edge) arms the hop.
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(c.hop.is_some(), "a press arms the hop");

        // Hold the key: the hop plays out and resolves …
        let mut resolved = false;
        for _ in 0..400 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            if c.hop.is_none() {
                resolved = true;
                break;
            }
        }
        assert!(resolved, "the hop must resolve while the key is held");

        // … and must NOT re-arm on the held intent.
        for _ in 0..200 {
            c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
            assert!(c.hop.is_none(), "a held key must not re-arm a second hop");
        }

        // Release, then press again: a fresh hop.
        c.step(&Command::walk(120.0), &f, &cfg, DT, 1.0);
        c.step(&Command::jump_vertical(120.0), &f, &cfg, DT, 1.0);
        assert!(c.hop.is_some(), "a fresh press arms the next hop");
    }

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
    fn the_swing_plants_at_the_neutral_offset_for_the_measured_advance() {
        // The plan is geometric: the swing starts at the measured foot and
        // plants at `hip + ½·(hip_now − hip_lift)`, so the stance sweeps the
        // foot ±½·travel around the hip at whatever speed the body has.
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
        let hip_lift = out.pose.hip.x;
        // u = 0: the arc starts exactly at the measured foot.
        assert!(
            (foot_pos(&out, leg).x - (-a)).abs() < 1e-3,
            "the swing must start at the measured foot: {} vs {}",
            foot_pos(&out, leg).x,
            -a
        );

        // Last swing tick: the target sits at half the swing's hip travel.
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
        let travel = last.pose.hip.x - hip_lift;
        let offset = foot_pos(&last, leg).x - last.pose.hip.x;
        assert!(
            (offset - 0.5 * travel).abs() < 1.5,
            "neutral plant: offset {offset} vs half-travel {}",
            0.5 * travel
        );
        assert!(
            travel > 10.0,
            "the hip actually advanced in the test: {travel}"
        );
    }

    #[test]
    fn the_swing_plan_reads_position_not_measured_velocity() {
        // The plant is sized by the hip's displacement over the swing, never by
        // the measured velocity sample. The gait-frequency velocity ripple must
        // not change a single commanded foot x.
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let a = 0.5 * 120.0 * low.swing_duration_ts;
        let mut c_slow = WalkingCtrl::new(&low);
        let mut c_fast = WalkingCtrl::new(&low);

        let mut hip_x = 0.0;
        let mut o_slow = c_slow.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 0.0),
            &cfg,
            DT,
            1.0,
        );
        let mut o_fast = c_fast.step(
            &Command::walk(120.0),
            &moving_fic(hip_x, a, 400.0),
            &cfg,
            DT,
            1.0,
        );
        for _ in 0..400 {
            if !foot_is_stance(&o_slow, c_slow.swing_leg) {
                break;
            }
            hip_x += 120.0 * DT;
            o_slow = c_slow.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 0.0),
                &cfg,
                DT,
                1.0,
            );
            o_fast = c_fast.step(
                &Command::walk(120.0),
                &moving_fic(hip_x, a, 400.0),
                &cfg,
                DT,
                1.0,
            );
        }
        assert_eq!(c_slow.swing_leg, c_fast.swing_leg);
        let leg = c_slow.swing_leg;
        assert!(
            !foot_is_stance(&o_fast, leg),
            "the fast twin must be in the same swing"
        );
        assert!(
            (foot_pos(&o_slow, leg).x - foot_pos(&o_fast, leg).x).abs() < 1e-4,
            "the foot target must not depend on the measured hip velocity: {} vs {}",
            foot_pos(&o_slow, leg).x,
            foot_pos(&o_fast, leg).x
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
}
