//! The **actuate** module — pure core (plan §1: `Actuate`).
//!
//! Input is exactly the five-element pose for the stick-on-two-legs model:
//! hip position, two foot positions (+ stance flag for the strut), facing,
//! and the commanded upper-body angle. Everything else — the two knees — is
//! derived here by 2-bone IK. Output is the constraint-command set: the hip
//! and knee angular rest bases plus the hip↔stance-foot strut distance. The
//! emission adapter maps these to `CharacterAngularConstraintEvent` /
//! `CharacterDistanceConstraintEvent` — this core knows nothing about
//! entities, and the `ExternalPositionConstraint` API is not referenced
//! anywhere in this crate (plan Law 1).
//!
//! # Actuation dynamics: fixed compliance + fixed ζ, nothing else
//! The XPBD angular constraint carries `compliance` (spring, `Kp = 1/c`) and
//! `zeta` (the solver's implicit damping ratio, `Kd = 2·ζ·sqrt(Kp·m)`). We
//! emit both as **fixed config values** — deliberately dropping the two
//! dynamic terms the old `leg_pd` used:
//! - the ω-scheduled (back-EMF) compliance softening, and
//! - the velocity projection (`angular_velocity` + `sigma`): proven better
//!   off, so the emitted config leaves `angular_velocity: None` (and `sigma`
//!   is then irrelevant).
//! Consequently this module is **position-only** (no particle velocities) and
//! stateless per tick: given (live particles, pose), the commands are a pure
//! function.
//!
//! # Hip reference: stance drives the spine; only Walking splits the swing leg
//! The body above `P3` is a **rigid stick** (`P1`/head tied to `P2` by
//! blueprint distance joints), so `P1-P2-P3` is *not* an attitude actuator and
//! `P3 → P2` is held only by a distance joint. The hip joint is therefore the
//! only attitude authority, and the two legs use it as:
//!
//! - **Walking, stance leg** → aim against the commanded lean (`a_t`): the
//!   planted foot + leg hold the spine at the desired attitude.
//! - **Walking, swing leg** → aim against the live `P3 → P2`: the swing foot
//!   is placed in the spine frame the stance feet established.
//! - **Standing / Boost / anything else** → aim against `a_t` for BOTH legs
//!   (the committed behaviour). The split is **walking-only**, gated by
//!   [`Pose::stance_split`].
//!
//! Ported from [`calculate_leg_pd`](../../examples/game_lib/src/character/leg_pd.rs)
//! with the dead machinery stripped: no `anchor_chain`/`ext_pin` modes (there
//! is no pin), no thrust/floor-snap target surgery (target shaping is the
//! control module's job).
//!
//! # Frame
//! Vello **y-down**, the physics world frame the live particles are read in
//! (`x` right = travel direction for `facing > 0`, `y` down). The pose's foot
//! heights are *commands*, not measurements — control computes them from the
//! measured stance feet, so no double-delay is introduced.

use glam::Vec2;

// ---------------------------------------------------------------------------
// Types: the pose, the live state, the commands
// ---------------------------------------------------------------------------

/// The five-element pose from the control module. Vello y-down.
#[derive(Debug, Clone, Copy)]
pub struct Pose {
    /// Root target = hip particle (`P3`) position, next-tick predicted.
    pub hip: Vec2,
    /// Commanded left foot (`PLL`) position + stance state.
    pub left_foot: FootPose,
    /// Commanded right foot (`PRL`) position + stance state.
    pub right_foot: FootPose,
    /// Travel direction sign: `+1` faces +x, `-1` faces -x.
    pub facing: f32,
    /// Commanded upper-body (stick) orientation about `P3`, rad,
    /// `+` = forward lean toward `+x`. This is loop 3's actuator value; it is
    /// delivered through the two leg hip joints (`P40-P3-P2`, `P41-P3-P2`) as
    /// the lean of the `P3 → P2` reference axis — never as a waist constraint.
    pub upper_angle: f32,
    /// Whether the stance/swing split is active. `WalkingCtrl` sets `true`; every
    /// other controller sets `false`, which keeps the commanded-lean reference
    /// on **both** legs (the standing/boost behaviour).
    pub stance_split: bool,
    /// Commanded left hand, or `None` to leave the arm alone (a weapon, AI or the
    /// arm controller may own it). See [`HandPose`].
    pub left_hand: Option<HandPose>,
    /// Commanded right hand, same contract as [`Self::left_hand`].
    pub right_hand: Option<HandPose>,
    /// Commanded torso attitude, or `None` to leave the upright couple vertical
    /// and the spine joint alone. See [`TorsoPose`].
    pub torso: Option<TorsoPose>,
}

/// The torso as a two-link chain rooted at the hip `P3`: the waist `P3 → P2`
/// tilts by `lean` (carried by the upright couple's tilt target), and the chest
/// `P2 → P1` bends by `chest_bend` relative to the waist (the `P1-P2-P3` spine
/// joint). Both are radians, `+` = toward `+x` (facing already applied). The
/// legs' hip reference should use the same `lean` (set `Pose::upper_angle` to
/// it) so they are measured against the tilted waist.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct TorsoPose {
    pub lean: f32,
    pub chest_bend: f32,
}

/// Live torso particles for the spine joint.
#[derive(Debug, Clone, Copy)]
pub struct TorsoLive {
    pub chest: Vec2, // P1
    pub waist: Vec2, // P2
    pub hip: Vec2,   // P3
}

/// Spine-joint (`P1-P2-P3`) command for a chest bend: the chest `P1` aims at
/// the waist axis `P3 → P2` rotated by `bend`, at its live bone length. `None`
/// when no bend is commanded or the joint is already there.
pub fn spine_command(live: &TorsoLive, bend: f32, cfg: &ActuatorConfig) -> Option<AngularCommand> {
    if bend == 0.0 || !bend.is_finite() {
        return None;
    }
    let axis = live.waist - live.hip;
    let len = (live.chest - live.waist).length();
    if axis.length() < 1e-3 || len < 1e-3 {
        return None;
    }
    let (s, c) = bend.sin_cos();
    let a = axis.normalize();
    let dir = Vec2::new(a.x * c - a.y * s, a.x * s + a.y * c);
    let target = angle_at(live.waist + dir * len, live.waist, live.hip);
    let current = angle_at(live.chest, live.waist, live.hip);
    joint_command(current, target, cfg.spine_compliance, cfg)
}

/// The relaxed arm pose the actuator holds when a controller does not command a
/// hand: the hand hangs by the side, slightly forward, in ARM LENGTHS from the
/// shoulder (`x` toward the facing, `y` down). It replaces the blueprint's T-pose
/// as the common ground every clip starts and ends from.
pub const IDLE_HAND_REL: Vec2 = Vec2::new(0.12, 0.9);

/// A commanded hand: its offset from the **live shoulder** (`P1`), px, Vello
/// y-down, with the facing mirror already applied (`+x` is toward the world's
/// `+x`). The actuator adds the measured shoulder and solves the two-bone IK, so
/// a controller states intent in the character's own frame and never needs to
/// know where the shoulder is. The elbow always bends toward the back of the
/// body (the mirror of the knee), selected from `Pose::facing`.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct HandPose {
    pub offset: Vec2,
}

/// A foot target plus its stance state (the strut gate).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct FootPose {
    pub pos: Vec2,
    /// `true` while this foot is the loaded support (strut at active
    /// compliance); swing feet get the idle tether.
    pub stance: bool,
}

/// Live leg state read from the particles this tick, Vello y-down.
/// Positions only: with fixed compliance/damping and no velocity projection
/// there is nothing here that needs particle velocities.
#[derive(Debug, Clone, Copy)]
pub struct LegLive {
    /// Waist reference particle (`P2`) — carries the hip joint's incoming bone.
    pub waist: Vec2,
    /// Hip particle (`P3`).
    pub hip: Vec2,
    /// Knee particle (`P40`/`P41`).
    pub knee: Vec2,
    /// Foot particle (`PLL`/`PRL`).
    pub foot: Vec2,
}

impl LegLive {
    fn thigh_len(&self) -> f32 {
        (self.knee - self.hip).length()
    }
    fn calf_len(&self) -> f32 {
        (self.foot - self.knee).length()
    }
}

/// Tuning for the actuation tick. Fixed compliance + damping per the design
/// above — the solver's implicit spring-damper is the entire leg actuation
/// dynamics.
///
/// There is **no rest-angle blend**: the emitted rest *is* the target angle.
/// Blending from the live measured angle (`current + α·(target − current)`)
/// makes the constraint permanently a fraction of a step behind the pose, and
/// because the pose frame rides on the measured hip it turns a sag into a
/// one-way feedback loop — the hip drops, the foot targets drop with it, the
/// leg folds, the hip drops further.
#[derive(Debug, Clone, Copy)]
pub struct ActuatorConfig {
    /// Fixed hip-joint (`P2-P3-knee`) compliance, the solver's `Kp = 1/c`.
    /// Defaults to the v10 blueprint's own `P2_P3_P40` value.
    pub hip_compliance: f32,
    /// Fixed knee-joint (`P3-knee-foot`) compliance. Defaults to the v10
    /// blueprint's own `P3_P40_PLLL` value — one decade softer than the hip,
    /// which is what lets the knee absorb load without folding.
    pub knee_compliance: f32,
    /// Fixed damping ratio `ζ` forwarded to every angular constraint. The
    /// solver derives `Kd = 2·ζ·sqrt(Kp·m)`; the blueprint leaves it at its
    /// serde default of `1.0` (critical damping), so that is the default here.
    pub zeta: f32,
    /// Hip↔stance-foot strut compliance while the foot is the support. The
    /// blueprint's `P3_PLLL`/`P3_PRLL` distance joints use `1e-6`, and the
    /// stand pose depends on that: the strut is what holds the hip off the
    /// foot at the leg's full reach.
    pub strut_active: f32,
    /// Strut compliance while the leg swings (tether rides along, no authority).
    pub strut_idle: f32,
    /// Fixed shoulder-joint (`P2-P1-elbow`) compliance. Arms carry no body
    /// weight, so they are far softer than the legs.
    pub arm_shoulder_compliance: f32,
    /// Fixed elbow-joint (`P1-elbow-hand`) compliance.
    pub arm_elbow_compliance: f32,
    /// Spine joint (`P1-P2-P3`) compliance while a chest bend is commanded.
    pub spine_compliance: f32,
    /// Idle arm pose (arm lengths from the shoulder, see [`IDLE_HAND_REL`]) the
    /// actuator holds for a hand the pose leaves `None`. `None` here leaves such
    /// an arm alone (the older behaviour: a weapon, AI or the limb controller
    /// owns it).
    pub idle_hand: Option<Vec2>,
}

impl Default for ActuatorConfig {
    fn default() -> Self {
        Self {
            // Stiff angular rest targets: the boost QA sweep showed a planted
            // foot only TRACKS a commanded position under the hip when the hip
            // and knee joints are near-rigid (5e-8 / 5e-7 let the leg fold in
            // place instead of dragging the foot along the floor).
            hip_compliance: 1e-9,
            knee_compliance: 1e-8,
            zeta: 1.0,
            // The strut keeps the softer 1e-6: hip↔foot distance authority is
            // already adequate, the foot-drag was an angular-stiffness limit.
            strut_active: 1e-6,
            strut_idle: 1e-2,
            arm_shoulder_compliance: 1e-7,
            arm_elbow_compliance: 1e-7,
            spine_compliance: 1e-7,
            idle_hand: Some(IDLE_HAND_REL),
        }
    }
}

/// One angular constraint command (rest basis + solver params).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AngularCommand {
    pub rest_cos: f32,
    pub rest_sin: f32,
    pub compliance: f32,
    pub zeta: f32,
}

/// One distance constraint command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DistanceCommand {
    pub rest_length: f32,
    pub compliance: f32,
}

/// Commands for one leg's hip (`P2-P3-knee` = `P40-P3-P2`) and knee
/// (`P3-knee-foot`) joints plus the hip↔foot strut. `None` angular = inside
/// the dead zone (current == target; emit nothing).
#[derive(Debug, Clone, Copy, Default)]
pub struct LegCommands {
    pub hip_joint: Option<AngularCommand>,
    pub knee_joint: Option<AngularCommand>,
    pub strut: Option<DistanceCommand>,
}

/// The full command set for one tick. The emission adapter maps joints to the
/// character's joint entities; there is no waist joint on this model.
#[derive(Debug, Clone, Copy, Default)]
pub struct Actuation {
    pub left: LegCommands,
    pub right: LegCommands,
}

// ---------------------------------------------------------------------------
// Arms — the same two-bone chain as a leg, driven by the same maths
// ---------------------------------------------------------------------------

/// Live arm state read from the particles this tick, Vello y-down. The arm
/// chain is `[P2, P1, elbow, hand]`, the exact analogue of the leg's
/// `[P2, P3, knee, foot]`: the shoulder (`P1`) plays the hip, the incoming bone
/// is the upper torso `P1 → P2`, and there is **no strut** (an arm carries no
/// weight, so only the two joint angles are commanded).
#[derive(Debug, Clone, Copy)]
pub struct ArmLive {
    /// Waist reference particle (`P2`) — carries the shoulder joint's incoming bone.
    pub waist: Vec2,
    /// Shoulder particle (`P1`).
    pub shoulder: Vec2,
    /// Elbow particle (`P13` / `P10`).
    pub elbow: Vec2,
    /// Hand particle (`PRLA` / `PLLA`).
    pub hand: Vec2,
}

impl ArmLive {
    fn upper_len(&self) -> f32 {
        (self.elbow - self.shoulder).length()
    }
    fn fore_len(&self) -> f32 {
        (self.hand - self.elbow).length()
    }
}

/// Commands for one arm's shoulder (`P2-P1-elbow`) and elbow (`P1-elbow-hand`)
/// joints. `None` = inside the dead zone.
#[derive(Debug, Clone, Copy, Default)]
pub struct ArmCommands {
    pub shoulder_joint: Option<AngularCommand>,
    pub elbow_joint: Option<AngularCommand>,
}

/// The world hand target the arm aims at: the live shoulder plus the pose's
/// shoulder-relative offset, clamped to the arm's reach so the IK and the joint
/// targets never ask for a longer chord than the bones can span.
pub fn hand_target(live: &ArmLive, hand: HandPose) -> Option<Vec2> {
    let reach = live.upper_len() + live.fore_len();
    if reach < 1e-3 || !live.shoulder.is_finite() || !hand.offset.is_finite() {
        return None;
    }
    let off = hand.offset;
    let d = off.length();
    let max = reach * 0.999;
    let off = if d > max && d > 1e-6 { off * (max / d) } else { off };
    Some(live.shoulder + off)
}

/// IK elbow target for one arm: the chord is `shoulder → hand target`, the bone
/// lengths are the live ones, and the elbow is placed on the **posterior** side
/// of the chord (behind the body for the facing direction) — the mirror of
/// [`ik_knee_target`]'s anterior knee. One bend side per limb is what a side
/// view needs: the elbow can only flex one way, so there is never a choice to
/// make and no flip through a straight arm.
///
/// Returns `None` when the bones are degenerate or the inputs are non-finite.
pub fn ik_elbow_target(facing: f32, hand: HandPose, live: &ArmLive) -> Option<Vec2> {
    let upper = live.upper_len();
    let fore = live.fore_len();
    if upper < 1e-3 || fore < 1e-3 {
        return None;
    }
    let target = hand_target(live, hand)?;
    let (raw, _eff) = walker_math::solve_leg_ik(live.shoulder, target, upper, fore, 1.0);
    // `-facing` selects the side opposite the knee's.
    Some(walker_math::select_anterior_knee(
        live.shoulder,
        target,
        raw,
        -facing,
    ))
}

/// Shoulder + elbow angular commands for one commanded hand.
pub fn arm_commands(
    live: &ArmLive,
    hand: HandPose,
    facing: f32,
    cfg: &ActuatorConfig,
) -> ArmCommands {
    let mut out = ArmCommands::default();
    let Some(elbow) = ik_elbow_target(facing, hand, live) else {
        return out;
    };
    let Some(target) = hand_target(live, hand) else {
        return out;
    };
    // The shoulder joint's incoming bone is the upper torso `P1 → P2`.
    if (live.waist - live.shoulder).length_squared() < 1e-6 {
        return out;
    }
    let theta_sh = angle_at(live.waist, live.shoulder, live.elbow);
    let theta_el = angle_at(live.shoulder, live.elbow, live.hand);
    let target_sh = angle_at(live.waist, live.shoulder, elbow);
    let target_el = angle_at(live.shoulder, elbow, target);
    out.shoulder_joint = joint_command(theta_sh, target_sh, cfg.arm_shoulder_compliance, cfg);
    out.elbow_joint = joint_command(theta_el, target_el, cfg.arm_elbow_compliance, cfg);
    out
}

/// Arm commands for both hands; a hand the pose does not command (`None`)
/// yields no commands, leaving that arm to its other owner (weapon, AI).
pub fn actuate_arms(
    left: &ArmLive,
    right: &ArmLive,
    pose: &Pose,
    cfg: &ActuatorConfig,
) -> [ArmCommands; 2] {
    let hand_or_idle = |hand: Option<HandPose>, live: &ArmLive| {
        hand.or_else(|| {
            cfg.idle_hand.map(|rel| HandPose {
                offset: Vec2::new(rel.x * pose.facing.signum(), rel.y) * (live.upper_len() + live.fore_len()),
            })
        })
    };
    [
        hand_or_idle(pose.left_hand, left)
            .map(|h| arm_commands(left, h, pose.facing, cfg))
            .unwrap_or_default(),
        hand_or_idle(pose.right_hand, right)
            .map(|h| arm_commands(right, h, pose.facing, cfg))
            .unwrap_or_default(),
    ]
}

// ---------------------------------------------------------------------------
// The pure tick
// ---------------------------------------------------------------------------

/// Angular dead zone (rad): below this, current == target ⇒ no emission.
/// Matches the reference `FOREARM_ANGULAR_EPSILON`.
const ANGLE_EPSILON: f32 = 1e-4;

/// One tick of the pure actuate core.
///
/// `dt` is accepted for signature stability (and so callers do not branch on
/// it) but no longer scales anything: the emitted rest angle is the target.
pub fn actuate_tick(
    left: &LegLive,
    right: &LegLive,
    pose: &Pose,
    cfg: &ActuatorConfig,
    _dt: f32,
) -> Actuation {
    Actuation {
        left: leg_commands(left, pose, pose.left_foot, cfg),
        right: leg_commands(right, pose, pose.right_foot, cfg),
    }
}

/// IK knee target for one leg: the chord is `pose.hip → foot_pose.pos`, the
/// bone lengths are the live ones (`|knee−hip|`, `|foot−knee|`), and the
/// anatomical (anterior) mirror is selected on the facing side of the chord
/// (continuous through horizontal chords, unlike an x-axis comparison).
///
/// This is the exact value [`leg_commands`] aims the knee joint at, exposed so
/// telemetry can report it (`tP40`/`tP41`) without ever disagreeing with the
/// actuation it describes.
///
/// Returns `None` when the bones are degenerate or either chord endpoint is
/// non-finite — the same guard that makes the angular commands inert.
pub fn ik_knee_target(pose: &Pose, foot_pose: FootPose, live: &LegLive) -> Option<Vec2> {
    let thigh = live.thigh_len();
    let calf = live.calf_len();
    if thigh < 1e-3 || calf < 1e-3 || !foot_pose.pos.is_finite() || !pose.hip.is_finite() {
        return None;
    }
    let (knee_raw, _foot_eff) =
        walker_math::solve_leg_ik(pose.hip, foot_pose.pos, thigh, calf, 1.0);
    Some(walker_math::select_anterior_knee(
        pose.hip,
        foot_pose.pos,
        knee_raw,
        pose.facing,
    ))
}

/// Derive the knee by IK from the pose (hip→foot chord, live bone lengths),
/// then hip + knee angular commands and the strut.
/// Clamp a commanded foot onto the leg's reach circle around the hip.
///
/// A stance foot is authored at a world-pinned `pin_x`; when the hip overruns
/// it, the raw `|hip − foot|` chord exceeds `thigh + calf`. A stiff strut then
/// commands that **impossible** length and keeps yanking the body toward the
/// floor foot while the external hip force pushes the other way — two strong
/// actuators on the same body, which is the violent "chopper". Clamping the
/// commanded foot to the reach circle bounds the strut rest length AND the
/// IK/angle targets to what the leg can physically span. Reachable poses pass
/// through unchanged.
#[inline]
fn clamp_foot(hip: Vec2, foot: FootPose, reach: f32) -> FootPose {
    if !hip.is_finite() || !foot.pos.is_finite() {
        return foot;
    }
    let to = foot.pos - hip;
    let d = to.length();
    if d > reach && d > 1e-6 {
        FootPose {
            pos: hip + to * (reach / d),
            stance: foot.stance,
        }
    } else {
        foot
    }
}

fn leg_commands(
    live: &LegLive,
    pose: &Pose,
    foot_pose: FootPose,
    cfg: &ActuatorConfig,
) -> LegCommands {
    let mut out = LegCommands::default();

    // Bound the commanded foot to the leg's reach before anything is derived
    // from it, so the strut and the angular targets can never ask for a longer
    // chord than the bones can span.
    let reach = (live.thigh_len() + live.calf_len()).max(1.0);
    let foot = clamp_foot(pose.hip, foot_pose, reach);

    // ---- Strut first: hip↔foot is pose-only, needs no knee ----
    if pose.hip.is_finite() && foot.pos.is_finite() {
        out.strut = Some(DistanceCommand {
            rest_length: (pose.hip - foot.pos).length().max(1.0),
            compliance: if foot.stance {
                cfg.strut_active
            } else {
                cfg.strut_idle
            },
        });
    }

    // ---- Angular commands require valid bones ----
    // IK: knee for hip→foot_target, then pick the anatomical (anterior) mirror
    // on the facing side of the chord. The selection makes the bend sign irrelevant.
    let Some(knee) = ik_knee_target(pose, foot, live) else {
        return out;
    };
    // The hip joint's incoming bone is `P3 → P2`; it is also the stick whose
    // orientation loop 3 commands.
    let spine = live.waist - live.hip;
    if spine.length_squared() < 1e-6 {
        return out;
    }

    // ---- Current joint angles (vello y-down) ----
    let theta_hip = angle_at(live.waist, live.hip, live.knee);
    let theta_knee = angle_at(live.hip, live.knee, live.foot);

    // ---- Target angles ----
    // Walking only (`Pose::stance_split`):
    // - STANCE leg → controls the SPINE: aim against the commanded lean (`a_t`),
    //   so the planted foot + leg hold the torso at the desired attitude.
    // - SWING leg → places its FOOT in the spine frame the stance feet have
    //   established: aim against the live `P3→P2`.
    // Standing / Boost / every other controller leaves `stance_split = false`
    // and keeps the committed `a_t` reference on BOTH legs.
    let split_swing = pose.stance_split && !foot_pose.stance;
    let target_hip = if split_swing {
        angle_at(live.waist, live.hip, knee)
    } else {
        let len = spine.length();
        let (sin_lean, cos_lean) = pose.upper_angle.sin_cos();
        let a_t = pose.hip + Vec2::new(len * sin_lean, -len * cos_lean);
        angle_at(a_t, pose.hip, knee)
    };
    let target_knee = angle_at(pose.hip, knee, foot.pos);

    // ---- Emit (dead zone, fixed compliance/zeta, rest = target) ----
    out.hip_joint = joint_command(theta_hip, target_hip, cfg.hip_compliance, cfg);
    out.knee_joint = joint_command(theta_knee, target_knee, cfg.knee_compliance, cfg);

    out
}

// ---------------------------------------------------------------------------
// Math helpers (ported from the reference; all pure)
// ---------------------------------------------------------------------------

/// Joint angle at the pivot: θ = φ₁ − φ₂, i.e. `atan2` of the basis returned
/// by [`angle_basis`] (matches the solver's measurement).
#[inline]
fn angle_at(p0: Vec2, pivot: Vec2, p2: Vec2) -> f32 {
    match angle_basis(p0, pivot, p2) {
        Some((c, s)) => s.atan2(c),
        None => 0.0,
    }
}

/// Mirror of the solver's angle measurement: `v1 = pivot−p0`, `v2 = p2−pivot`,
/// `(cos, sin) = (u1·u2, u1.y*u2.x − u1.x*u2.y)`. `None` on degenerate bones.
#[inline]
fn angle_basis(p0: Vec2, pivot: Vec2, p2: Vec2) -> Option<(f32, f32)> {
    let v1 = pivot - p0;
    let v2 = p2 - pivot;
    let l1 = v1.length();
    let l2 = v2.length();
    if l1 < 1e-6 || l2 < 1e-6 {
        return None;
    }
    let u1 = v1 / l1;
    let u2 = v2 / l2;
    Some((u1.dot(u2), u1.y * u2.x - u1.x * u2.y))
}

/// Wrap to (−π, π].
#[inline]
fn wrap_angle(a: f32) -> f32 {
    (a + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

/// Pack one joint's **target** angle as the constraint rest, with the fixed
/// compliance/damping.
///
/// No interpolation: `rest` is what the pose asked for. `current` is used only
/// for the dead zone (already at the target ⇒ emit nothing).
fn joint_command(
    current: f32,
    target: f32,
    compliance: f32,
    cfg: &ActuatorConfig,
) -> Option<AngularCommand> {
    let err = wrap_angle(target - current).abs();
    if err <= ANGLE_EPSILON {
        return None;
    }
    let (s, c) = target.sin_cos();
    Some(AngularCommand {
        rest_cos: c,
        rest_sin: s,
        compliance,
        zeta: cfg.zeta,
    })
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    const L: f32 = 55.0; // v10 thigh = calf

    /// A leg built **from a pose** so its live geometry is IK-consistent:
    /// `knee` is the anterior IK solution for `hip → foot`. With `thigh=calf=L`.
    fn leg_from_pose(hip: Vec2, foot: Vec2, facing: f32) -> LegLive {
        let (knee_raw, _) = walker_math::solve_leg_ik(hip, foot, L, L, 1.0);
        let knee = walker_math::select_anterior_knee(hip, foot, knee_raw, facing);
        LegLive {
            waist: hip + Vec2::new(0.0, -40.0), // straight above hip (upright stick)
            hip,
            knee,
            foot,
        }
    }

    /// v10-scale standing leg in y-down: waist y=-180, hip y=-140, straight
    /// column to foot y=-30 (full extension).
    fn standing_leg(x: f32) -> LegLive {
        LegLive {
            waist: Vec2::new(x, -180.0),
            hip: Vec2::new(x, -140.0),
            knee: Vec2::new(x, -85.0),
            foot: Vec2::new(x, -30.0),
        }
    }

    #[test]
    fn spine_command_aims_the_chest_along_the_bent_waist_axis() {
        let cfg = ActuatorConfig::default();
        let live = TorsoLive {
            hip: Vec2::new(0.0, 0.0),
            waist: Vec2::new(0.0, -60.0),
            chest: Vec2::new(0.0, -120.0),
        };
        assert!(spine_command(&live, 0.0, &cfg).is_none(), "no bend, no command");
        let cmd = spine_command(&live, 0.5, &cfg).expect("a bend is commanded");
        // The target must equal the joint angle of a chest rotated +0.5 rad (toward +x).
        let (s, c) = 0.5f32.sin_cos();
        let chest = Vec2::new(60.0 * s, -60.0 * c) + live.waist;
        let want = angle_at(chest, live.waist, live.hip);
        assert!((cmd.rest_sin.atan2(cmd.rest_cos) - want).abs() < 1e-5);
        assert!(chest.x > 0.0, "positive bend leans toward +x");
    }

    fn pose_with(left: FootPose, right: FootPose, upper_angle: f32) -> Pose {
        Pose {
            hip: Vec2::new(0.0, -140.0),
            left_foot: left,
            right_foot: right,
            facing: 1.0,
            upper_angle,
            stance_split: true,
            left_hand: None,
            right_hand: None,
            torso: None,
        }
    }

    #[test]
    fn commands_are_emitted_for_a_moving_pose() {
        // Right foot stepping forward ⇒ its knee/hip targets move.
        let cfg = ActuatorConfig::default();
        let l = standing_leg(-20.0);
        let r = standing_leg(20.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(-20.0, -30.0),
                stance: false,
            },
            FootPose {
                pos: Vec2::new(60.0, -60.0),
                stance: true,
            },
            0.0,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(
            a.right.knee_joint.is_some(),
            "stepping leg must get a knee command"
        );
        assert!(
            a.right.hip_joint.is_some(),
            "stepping leg must get a hip command"
        );
        assert_eq!(a.left.strut.unwrap().compliance, cfg.strut_idle);
        assert_eq!(a.right.strut.unwrap().compliance, cfg.strut_active);
        assert!(
            (a.right.strut.unwrap().rest_length - (pose.hip - pose.right_foot.pos).length()).abs()
                < 1e-4
        );
    }

    #[test]
    fn compliance_and_zeta_are_fixed_config_values() {
        // Simplification law: every emitted angular command carries exactly
        // the configured compliance and zeta — no ω-schedule, no projection.
        let cfg = ActuatorConfig {
            hip_compliance: 3.3e-7,
            knee_compliance: 9.1e-7,
            zeta: 0.8,
            ..Default::default()
        };
        let l = standing_leg(-20.0);
        let r = standing_leg(20.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(-20.0, -30.0),
                stance: true,
            },
            FootPose {
                pos: Vec2::new(60.0, -90.0),
                stance: true,
            },
            0.2,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        // Hip and knee carry their OWN compliance (the blueprint's two values
        // differ by a decade); both carry the one shared ζ.
        for (cmd, want) in [
            (a.left.hip_joint, cfg.hip_compliance),
            (a.left.knee_joint, cfg.knee_compliance),
            (a.right.hip_joint, cfg.hip_compliance),
            (a.right.knee_joint, cfg.knee_compliance),
        ]
        .into_iter()
        .filter_map(|(cmd, want)| cmd.map(|cmd| (cmd, want)))
        {
            assert_eq!(cmd.compliance, want);
            assert_eq!(cmd.zeta, cfg.zeta);
        }
    }

    #[test]
    fn strut_rest_length_uses_the_commanded_pose_not_live_parts() {
        // Live hip drifts 10 px behind the pose ⇒ rest length follows the pose.
        let cfg = ActuatorConfig::default();
        let mut l = standing_leg(0.0);
        l.hip = l.hip + Vec2::X * 10.0;
        let r = standing_leg(0.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(0.0, -30.0),
                stance: true,
            },
            FootPose {
                pos: Vec2::new(0.0, -30.0),
                stance: false,
            },
            0.0,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        // pose hip (0,-140) → foot (0,-30): length 110 exactly.
        assert!((a.left.strut.unwrap().rest_length - 110.0).abs() < 1e-3);
    }

    #[test]
    fn an_out_of_reach_stance_foot_is_clamped_to_the_leg_reach() {
        // A world-pinned stance foot can end up far from the hip once the body
        // overruns it. The strut must NOT command that impossible chord (the
        // stiff "welded foot while the body flies" tug-of-war); it is clamped
        // to the leg's reach circle (thigh + calf = 110 here).
        let cfg = ActuatorConfig::default();
        let l = standing_leg(0.0);
        let r = standing_leg(0.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(0.0, 600.0), // 740 px below the hip
                stance: true,
            },
            FootPose {
                pos: Vec2::new(0.0, -30.0),
                stance: false,
            },
            0.0,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        let rest = a.left.strut.unwrap().rest_length;
        assert!(
            rest <= 111.0,
            "strut rest must be reach-bounded, got {rest}"
        );
    }

    #[test]
    fn dead_zone_silences_an_ik_consistent_rest_pose() {
        // A live leg whose geometry is exactly the IK solution of the commanded
        // pose, upright, emits nothing (current == target at every joint).
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0); // dist 80, well inside reach 2L=110
        let l = leg_from_pose(hip, foot, 1.0);
        let r = l;
        let pose = pose_with(
            FootPose {
                pos: foot,
                stance: true,
            },
            FootPose {
                pos: foot,
                stance: false,
            },
            0.0,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(
            a.left.hip_joint.is_none() && a.left.knee_joint.is_none(),
            "IK-consistent upright leg must be in the dead zone"
        );
    }

    #[test]
    fn the_stance_leg_controls_the_spine() {
        // Stance: the planted foot + leg hold the torso at the commanded lean,
        // so a commanded lean must open a hip error.
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0);
        let l = leg_from_pose(hip, foot, 1.0);
        let r = l;
        let pose = pose_with(
            FootPose {
                pos: foot,
                stance: true,
            },
            FootPose {
                pos: foot,
                stance: true,
            },
            0.15,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        // Loop 3 arrives at the HIP joint (no waist joint exists on this model).
        let cmd = a.right.hip_joint.expect("lean must emit a hip command");
        let theta = cmd.rest_sin.atan2(cmd.rest_cos);
        assert!(theta.abs() > 1e-3, "rest angle must carry the lean");
    }

    #[test]
    fn the_swing_leg_is_placed_in_the_live_spine_frame() {
        // Swing: the foot is placed relative to the spine the stance feet have
        // established. An IK-consistent live leg with an upright torso is in
        // the dead zone even when the pose asks for a lean.
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0);
        let l = leg_from_pose(hip, foot, 1.0);
        let r = l;
        let pose = pose_with(
            FootPose {
                pos: foot,
                stance: false,
            },
            FootPose {
                pos: foot,
                stance: false,
            },
            0.15,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(
            a.left.hip_joint.is_none() && a.right.hip_joint.is_none(),
            "the commanded lean must not rotate a swing leg; the live spine is its frame"
        );
    }

    #[test]
    fn a_tilted_spine_does_not_shift_an_already_placed_swing_foot() {
        // The stance feet have pitched the spine by ~9 deg. A swing leg that
        // already sits on its commanded foot must still be in the dead zone:
        // the foot is expressed in that live spine frame, not the world.
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0);
        let mut l = leg_from_pose(hip, foot, 1.0);
        let d = 0.16f32;
        l.waist = hip + Vec2::new(40.0 * d.sin(), -40.0 * d.cos());
        let r = l;
        let pose = pose_with(
            FootPose {
                pos: foot,
                stance: false,
            },
            FootPose {
                pos: foot,
                stance: false,
            },
            0.0,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(
            a.left.hip_joint.is_none() && a.right.hip_joint.is_none(),
            "a tilted spine with the swing foot already placed must not emit a hip error"
        );
    }

    #[test]
    fn non_walking_modes_keep_the_commanded_lean_on_both_feet() {
        // The split is walking-only: with `stance_split = false`, a
        // swing-flagged foot must still be aimed at the commanded lean, which
        // keeps Standing and Boost on the committed behaviour.
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0);
        let l = leg_from_pose(hip, foot, 1.0);
        let r = l;
        let mut pose = pose_with(
            FootPose {
                pos: foot,
                stance: false,
            },
            FootPose {
                pos: foot,
                stance: false,
            },
            0.15,
        );
        pose.stance_split = false;
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(
            a.left.hip_joint.is_some() && a.right.hip_joint.is_some(),
            "non-walking modes keep the commanded-lean reference on both legs"
        );
    }

    #[test]
    fn loop3_has_no_waist_joint() {
        // Structural: the command set carries loop 3 in the two leg hip joints,
        // never a separate `P1-P2-P3` actuator.
        let cfg = ActuatorConfig::default();
        let l = standing_leg(-20.0);
        let r = standing_leg(20.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(-20.0, -30.0),
                stance: true,
            },
            FootPose {
                pos: Vec2::new(60.0, -90.0),
                stance: true,
            },
            0.2,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        assert!(a.left.hip_joint.is_some() && a.right.hip_joint.is_some());
    }

    #[test]
    fn degenerate_thigh_yields_no_angular_but_still_strut() {
        let cfg = ActuatorConfig::default();
        let mut r = standing_leg(20.0);
        r.knee = r.hip; // zero-length thigh
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(-20.0, -30.0),
                stance: false,
            },
            FootPose {
                pos: Vec2::new(60.0, -60.0),
                stance: true,
            },
            0.0,
        );
        let a = actuate_tick(&standing_leg(-20.0), &r, &pose, &cfg, 1.0 / 90.0);
        assert!(a.right.hip_joint.is_none() && a.right.knee_joint.is_none());
        // The strut is hip↔foot: it does not need a knee and must still be emitted.
        assert!(a.right.strut.is_some());
    }

    #[test]
    fn facing_mirrors_the_selected_knee() {
        // Foot straight below the hip on a symmetric bent pose: the two IK
        // mirrors have opposite knee x, and with the live knee ON the chord
        // the emitted hip-joint rest basis mirrors too (equal cos, opposite sin).
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -100.0); // 40 below hip, reachable, bent knee
        let live = LegLive {
            waist: hip + Vec2::new(0.0, -40.0),
            hip,
            knee: hip + Vec2::new(0.0, L), // on the chord: neither mirror wins by x
            foot: hip + Vec2::new(0.0, 110.0),
        };
        let mk = |facing: f32| {
            actuate_tick(
                &live,
                &live,
                &Pose {
                    hip,
                    left_foot: FootPose {
                        pos: foot,
                        stance: true,
                    },
                    right_foot: FootPose {
                        pos: foot,
                        stance: true,
                    },
                    facing,
                    upper_angle: 0.0,
                    stance_split: true,
                    left_hand: None,
                    right_hand: None,
                    torso: None,
                },
                &cfg,
                1.0 / 90.0,
            )
        };
        let a = mk(1.0);
        let b = mk(-1.0);
        let ka = a.right.hip_joint.expect("hip command facing +1");
        let kb = b.right.hip_joint.expect("hip command facing -1");
        assert!((ka.rest_cos - kb.rest_cos).abs() < 1e-3, "cos must match");
        assert!(
            (ka.rest_sin + kb.rest_sin).abs() < 1e-3,
            "sin must mirror: {} vs {}",
            ka.rest_sin,
            kb.rest_sin
        );
    }

    #[test]
    fn commands_stay_finite_for_extreme_poses() {
        let cfg = ActuatorConfig::default();
        let l = standing_leg(-20.0);
        let r = standing_leg(20.0);
        let pose = pose_with(
            FootPose {
                pos: Vec2::new(-20.0, -30.0),
                stance: false,
            },
            FootPose {
                pos: Vec2::new(-400.0, 1000.0),
                stance: true,
            }, // absurd
            3.1,
        );
        let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
        for cmd in [
            a.left.hip_joint,
            a.left.knee_joint,
            a.right.hip_joint,
            a.right.knee_joint,
        ]
        .into_iter()
        .flatten()
        {
            assert!(cmd.rest_cos.is_finite() && cmd.rest_sin.is_finite());
            assert!(cmd.compliance.is_finite() && cmd.zeta.is_finite());
        }
        assert!(a.right.strut.unwrap().rest_length.is_finite());
    }

    #[test]
    fn rest_is_the_target_angle_not_a_blend_toward_it() {
        // The emitted rest must be the IK target angle itself. A 50 % blend
        // (the retired `chase` behaviour) would land halfway between the live
        // angle and the target, which is what let the stance sag.
        let cfg = ActuatorConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let foot = Vec2::new(0.0, -60.0);
        let l = leg_from_pose(hip, foot, 1.0);
        let target_foot = Vec2::new(60.0, -60.0);
        let pose = pose_with(
            FootPose {
                pos: foot,
                stance: true,
            },
            FootPose {
                pos: target_foot,
                stance: true,
            },
            0.0,
        );
        let a = actuate_tick(&l, &l, &pose, &cfg, 1.0 / 90.0);
        let c = a.right.knee_joint.expect("target differs from current");
        let cmd = c.rest_sin.atan2(c.rest_cos);
        let (knee, _) = walker_math::solve_leg_ik(hip, target_foot, L, L, 1.0);
        let knee = walker_math::select_anterior_knee(hip, target_foot, knee, 1.0);
        let want = angle_at(hip, knee, target_foot);
        assert!(
            wrap_angle(cmd - want).abs() < 1e-4,
            "rest must equal the target angle: {cmd} vs {want}"
        );
        // And it must differ from the live angle by the full error, not half.
        let cur = angle_at(l.hip, l.knee, l.foot);
        let half = wrap_angle(cur + 0.5 * wrap_angle(want - cur) - cmd).abs();
        assert!(half > 1e-3, "rest is a blend, not the target");
    }

    #[test]
    fn finite_output_for_finite_input_never_panics() {
        // Sweep lean and foot targets through a wide grid; nothing panics and
        // every emitted basis is unit-length.
        let cfg = ActuatorConfig::default();
        let l = standing_leg(-20.0);
        let r = standing_leg(20.0);
        for i in 0..40 {
            let lean = (i as f32 - 20.0) * 0.08;
            let fx = (i as f32 - 20.0) * 6.0;
            let pose = pose_with(
                FootPose {
                    pos: Vec2::new(-20.0, -30.0),
                    stance: true,
                },
                FootPose {
                    pos: Vec2::new(fx, -30.0 - (i % 7) as f32 * 12.0),
                    stance: true,
                },
                lean,
            );
            let a = actuate_tick(&l, &r, &pose, &cfg, 1.0 / 90.0);
            for cmd in [
                a.left.hip_joint,
                a.left.knee_joint,
                a.right.hip_joint,
                a.right.knee_joint,
            ]
            .into_iter()
            .flatten()
            {
                let norm = (cmd.rest_cos * cmd.rest_cos + cmd.rest_sin * cmd.rest_sin).sqrt();
                assert!(
                    (norm - 1.0).abs() < 1e-3,
                    "rest basis must stay unit-length: {norm}"
                );
            }
        }
    }

    // ---- Arms: the leg's two-bone chain, one bend side, facing-aware ----

    fn arm_hanging() -> ArmLive {
        // Shoulder `P1` above the waist `P2`; the arm hangs straight down, 55 + 55.
        let shoulder = Vec2::new(0.0, -70.0);
        ArmLive {
            waist: shoulder + Vec2::new(0.0, 35.0),
            shoulder,
            elbow: shoulder + Vec2::new(0.0, 55.0),
            hand: shoulder + Vec2::new(0.0, 110.0),
        }
    }

    #[test]
    fn the_elbow_bends_toward_the_back_of_the_body_for_either_facing() {
        let live = arm_hanging();
        // Reach to a point 90 px straight below the shoulder: the elbow must break
        // BEHIND the body (the mirror of the knee), whichever way it faces.
        let hand = HandPose {
            offset: Vec2::new(0.0, 90.0),
        };
        let fwd = ik_elbow_target(1.0, hand, &live).unwrap();
        let back = ik_elbow_target(-1.0, hand, &live).unwrap();
        assert!(fwd.x < live.shoulder.x - 1.0, "facing +x: elbow behind (-x), got {fwd:?}");
        assert!(back.x > live.shoulder.x + 1.0, "facing -x: elbow behind (+x), got {back:?}");
        // And the two are exact mirrors.
        assert!((fwd.x - live.shoulder.x + (back.x - live.shoulder.x)).abs() < 1e-3);
        assert!((fwd.y - back.y).abs() < 1e-3);
    }

    #[test]
    fn reaching_forward_drops_the_elbow_below_the_chord() {
        let live = arm_hanging();
        let hand = HandPose {
            offset: Vec2::new(90.0, 0.0),
        };
        let e = ik_elbow_target(1.0, hand, &live).unwrap();
        assert!(e.y > live.shoulder.y + 1.0, "forward reach: the elbow hangs below, got {e:?}");
        // The elbow is exactly the live bone length from the shoulder and the hand.
        let target = hand_target(&live, hand).unwrap();
        assert!(((e - live.shoulder).length() - 55.0).abs() < 0.05);
        assert!(((target - e).length() - 55.0).abs() < 0.05);
    }

    #[test]
    fn a_hand_past_the_reach_is_clamped_to_the_arm() {
        let live = arm_hanging();
        let far = HandPose {
            offset: Vec2::new(0.0, 500.0),
        };
        let t = hand_target(&live, far).unwrap();
        assert!((t - live.shoulder).length() <= 110.0);
        assert!(ik_elbow_target(1.0, far, &live).is_some(), "the IK stays well-defined");
    }

    #[test]
    fn an_arm_already_on_target_emits_nothing_and_none_hands_are_left_alone() {
        let cfg = ActuatorConfig::default();
        let mut live = arm_hanging();
        let hand = HandPose {
            offset: Vec2::new(60.0, 40.0),
        };
        // Put the live arm exactly on the IK solution: dead zone, no commands.
        live.elbow = ik_elbow_target(1.0, hand, &live).unwrap();
        live.hand = hand_target(&arm_hanging(), hand).unwrap();
        let c = arm_commands(&live, hand, 1.0, &cfg);
        assert!(c.shoulder_joint.is_none() && c.elbow_joint.is_none(), "{c:?}");
        // The hanging arm commanded forward is NOT in the dead zone.
        let c = arm_commands(&arm_hanging(), hand, 1.0, &cfg);
        assert!(c.shoulder_joint.is_some() && c.elbow_joint.is_some());
        // A pose that commands no hand touches neither arm.
        let pose = Pose {
            hip: Vec2::ZERO,
            left_foot: FootPose::default(),
            right_foot: FootPose::default(),
            facing: 1.0,
            upper_angle: 0.0,
            stance_split: false,
            left_hand: None,
            right_hand: None,
            torso: None,
        };
        // With the idle pose turned off, a pose that commands no hand leaves both arms alone.
        let mut no_idle = cfg;
        no_idle.idle_hand = None;
        let out = actuate_arms(&arm_hanging(), &arm_hanging(), &pose, &no_idle);
        for a in out {
            assert!(a.shoulder_joint.is_none() && a.elbow_joint.is_none());
        }
        // With it on (the default) both arms are driven toward the idle hang, which
        // is a different pose from the T-pose the arm starts in.
        let mut tee = arm_hanging();
        tee.hand = tee.shoulder + Vec2::new(110.0, 0.0);
        tee.elbow = tee.shoulder + Vec2::new(55.0, 0.0);
        let out = actuate_arms(&tee, &tee, &pose, &cfg);
        for a in out {
            assert!(a.shoulder_joint.is_some() || a.elbow_joint.is_some(), "the idle arm pose is commanded");
        }
        // Only the commanded hand is driven.
        let pose = Pose {
            left_hand: Some(hand),
            ..pose
        };
        let out = actuate_arms(&arm_hanging(), &arm_hanging(), &pose, &no_idle);
        assert!(out[0].shoulder_joint.is_some());
        assert!(out[1].shoulder_joint.is_none() && out[1].elbow_joint.is_none());
    }
}
