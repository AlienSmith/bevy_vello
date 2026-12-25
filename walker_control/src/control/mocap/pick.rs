//! The **pick-up** clip controller: the pick clip on the shared clip core, plus
//! the dig.
//!
//! The clip plays through [`MocapCtrl`] (`ClipPlay` + `ClipLower` + `ClipUpper`).
//! On top of that this controller owns the pickup's own logic:
//!
//! - **Follow the mocap arm, never bury**: the acting hand keeps the authored
//!   clip key, held at the snow under it — the host's visible surface
//!   (`Fiction::surface`, e.g. the drawn snow top) when published, else the
//!   support grid the feet stand on (`Fiction::terrain`) — plus a small
//!   `dig_depth`. The surface is sampled at the hand's own world x (its
//!   column), not the forward authored column, so a step under the hand cannot
//!   yank it onto another tread. On thin snow / bare floor the hand is pulled
//!   down to the surface over `dig_in` before `dig_t`; the wind-up keys stay
//!   untouched.
//! - **First contact is the scoop**: when the measured hand reaches the snow
//!   top under its column, the scoop point is latched (`dig_depth` into the
//!   snow) and the `Dig` event fires once (contact is truth). The hand is
//!   pinned to that point — it does not sweep on across the snow.
//! - **Retrieve early**: after `PickSpec::dwell_s` the hand lifts to
//!   `PickSpec::carry` over `PickSpec::retrieve_s` while the body keeps the
//!   mocap squash and bend. The action keeps the hands commanded through the
//!   out-blend and relaxes them to the idle pose in its second half.
//!
//! Grid as hint, contact as truth: the grid only aims the hand; the event is
//! gated on the measured hand, and the host's dig removes what is actually
//! there.

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Event, EventKind};

use crate::actuate::IDLE_HAND_REL;
use crate::control::command::{Command, LocoMode};
use crate::control::config::ControlConfig;
use crate::control::math::smoothstep01;
use crate::control::output::ControlOut;
use crate::control::step::Step;
use crate::control::support;
use crate::observe::Fiction;

use super::{ActionHooks, Ctx, MocapCtrl, PickSpec};

/// Keep the commanded hand chord inside the arm reach (the actuator clamps again
/// at the live reach; this only keeps the IK elbow off the straight-arm singular
/// point). `0.995` keeps the scoop point on its column instead of shortening a
/// deep pin.
const HAND_REACH_FRACTION: f32 = 0.995;
/// Ceiling on how fast the commanded hand offset may change, px/s.
const HAND_SLEW_V_MAX: f32 = 900.0;

/// The scoop point latched at first contact, world (y-down).
#[derive(Debug, Clone, Copy)]
struct Scoop {
    /// World x of the scoop column (the measured hand's x at contact).
    x: f32,
    /// World y of the pin point: the snow top under `x` plus `dig_depth`.
    y: f32,
}

#[derive(Debug, Clone)]
pub struct PickCtrl {
    clip: MocapCtrl,
    spec: PickSpec,
    /// Clip time of the pull ramp's anchor, resolved on the first playing tick.
    anchor: Option<f32>,
    /// The scoop latched on first contact (not re-queried after).
    scoop: Option<Scoop>,
    /// Timeline seconds at the first-contact tick (the dwell/retrieve clock).
    contact_since: Option<f32>,
    /// The last commanded offset of the acting hand, character frame (slew ref).
    prev_off: Option<Vec2>,
    /// The `Dig` event fired this clip.
    dug: bool,
    /// Events the action synthesized this tick (drained by `take_events`).
    pending: Vec<Event>,
}

impl PickCtrl {
    pub(super) fn new(clip: Arc<Anim2d>, lower: &LowerBodyConfig, spec: PickSpec) -> Self {
        Self {
            clip: MocapCtrl::new(clip, lower),
            spec,
            anchor: None,
            scoop: None,
            contact_since: None,
            prev_off: None,
            dug: false,
            pending: Vec::new(),
        }
    }

    /// The events that fired since the last call (the clip's own and the `Dig`
    /// the pick synthesizes).
    pub fn take_events(&mut self) -> Vec<Event> {
        self.clip.take_events()
    }

    /// The clip has played out (and the end hold elapsed).
    pub fn done(&self) -> bool {
        self.clip.done()
    }
}

/// The clip moment where the pull toward the snow is fully on: the deepest body
/// bend (max lean). A clip with no lean sits at 0; `PickSpec::dig_t` overrides
/// it. The dig itself fires at the hand's first contact with the snow.
fn dig_time(clip: &Anim2d, spec: &PickSpec) -> f32 {
    if let Some(t) = spec.dig_t {
        return t;
    }
    let mut best = (f32::MIN, 0.0f32);
    for (i, fr) in clip.frames.iter().enumerate() {
        if fr.lean > best.0 {
            best = (fr.lean, i as f32 / clip.fps.max(1e-3));
        }
    }
    best.1
}

/// The pull-down weight at clip time `t`: smoothstep 0 -> 1 over `dig_in`
/// before the anchor, held at 1 after it (the hand is pulled to the surface and
/// kept there until contact).
fn pull_weight(t: f32, anchor: f32, dig_in: f32) -> f32 {
    let tin = dig_in.max(1e-3);
    smoothstep01(((t - (anchor - tin)) / tin).clamp(0.0, 1.0))
}

/// The idle-pose blend weight over the out-blend: hold the pose through the
/// first half of the stand-up, then relax to the idle pose in the second half.
/// Early in the out-blend the torso is still bent, where the hanging idle hand
/// would reach back into the snow.
fn idle_weight(w_out: f32) -> f32 {
    smoothstep01(((w_out - 0.5) / 0.5).clamp(0.0, 1.0))
}

/// The surface the dig hand should reach at `x`: the host's visible surface
/// when published, else the support grid the feet stand on, else `fallback`.
fn surface_at(c: &Ctx, x: f32, fallback: f32) -> f32 {
    c.fiction
        .surface
        .surface_near(x)
        .or_else(|| c.fiction.terrain.surface_near(x))
        .unwrap_or(fallback)
}

/// Clamp an offset inside the arm's reach, px.
fn clamp_reach(mut off: Vec2, max: f32) -> Vec2 {
    let len = off.length();
    if len > max && len > 1e-6 {
        off *= max / len;
    }
    off
}

/// The pick's hooks: aim the dig hand at the snow under it, latch the scoop on
/// first contact, pin it, then retrieve to the carry pose.
struct PickHooks<'a> {
    spec: &'a PickSpec,
    anchor: &'a mut Option<f32>,
    scoop: &'a mut Option<Scoop>,
    contact_since: &'a mut Option<f32>,
    prev_off: &'a mut Option<Vec2>,
    dug: &'a mut bool,
    pending: &'a mut Vec<Event>,
}

impl PickHooks<'_> {
    /// Rate-limit and reach-clamp the commanded offset for the acting hand.
    fn command(&mut self, c: &Ctx, target: Vec2) -> Vec2 {
        let cur = self.prev_off.unwrap_or(target);
        let d = target - cur;
        let n = d.length();
        let max_step = HAND_SLEW_V_MAX * c.dt.max(0.0);
        let slewed = if n > max_step && n > 1e-6 {
            cur + d * (max_step / n)
        } else {
            target
        };
        let off = clamp_reach(slewed, c.cfg.mocap_arm_len * HAND_REACH_FRACTION);
        *self.prev_off = Some(off);
        off
    }
}

impl ActionHooks for PickHooks<'_> {
    fn hands_through_out_blend(&self) -> bool {
        true
    }

    fn hand_offset(&mut self, clip: &Anim2d, c: &Ctx, limb: usize, authored: Vec2) -> Vec2 {
        let idle = IDLE_HAND_REL * c.cfg.mocap_arm_len;
        let out = idle_weight(c.ph.w_out);

        // The other hand follows the clip and relaxes to the idle pose in the
        // second half of the out-blend.
        if limb != self.spec.hand {
            return authored.lerp(idle, out);
        }

        // The scoop is latched: pin the hand at the point, then retrieve to the
        // carry pose. The timeline clock drives the retrieve so it can run
        // through the end hold and out-blend if the spec asks for it.
        if let Some(scoop) = *self.scoop {
            let Some(arm) = c.fiction.arms[limb] else {
                return authored.lerp(idle, out);
            };
            // The scoop is world; the pose offset is shoulder-relative in the
            // character frame (+x toward the facing), which upper mirrors.
            let pin = Vec2::new((scoop.x - arm.shoulder.x) * c.fwd, scoop.y - arm.shoulder.y);
            let carry = Vec2::new(self.spec.carry.x, self.spec.carry.y) * c.cfg.mocap_arm_len;
            let age = (c.ph.since - self.contact_since.unwrap_or(c.ph.since)).max(0.0);
            let base = if age < self.spec.dwell_s {
                pin
            } else {
                let r = smoothstep01(
                    ((age - self.spec.dwell_s) / self.spec.retrieve_s.max(1e-3)).clamp(0.0, 1.0),
                );
                pin.lerp(carry, r)
            };
            let target = base.lerp(idle, out);
            return self.command(c, target);
        }

        // No contact yet. Past the clip (out-blend) release to the idle pose:
        // the hand never reached the snow, so keep it out of it on the way down
        // and relax in the second half.
        if !c.ph.playing() {
            let Some(arm) = c.fiction.arms[limb] else {
                return authored.lerp(idle, out);
            };
            let fallback = c.fiction.hip.y + support::depth(c.cfg);
            let surface = surface_at(c, arm.hand.x, fallback);
            let authored_y = arm.shoulder.y + authored.y;
            let target_y = authored_y.min(surface + self.spec.dig_depth);
            let target = Vec2::new(authored.x, target_y - arm.shoulder.y).lerp(idle, out);
            return self.command(c, target);
        }

        // No measured arm: nothing to aim against (and no contact to fire on).
        let Some(arm) = c.fiction.arms[limb] else {
            return authored;
        };

        let anchor = *self.anchor.get_or_insert_with(|| dig_time(clip, self.spec));
        let w_pull = pull_weight(c.ph.t, anchor, self.spec.dig_in);
        let fallback = c.fiction.hip.y + support::depth(c.cfg);
        // The snow under the hand's own column: aiming at the authored column
        // would cross a riser on stairs and pull the hand up a tread.
        let surface = surface_at(c, arm.hand.x, fallback);
        let want_y = surface + self.spec.dig_depth;
        let authored_y = arm.shoulder.y + authored.y;
        // Never below the surface; above it, pull down as the ramp comes in.
        // With `w_pull = 0` and the key above the snow this is exactly the
        // mocap key (nothing touched).
        let capped = authored_y.min(want_y);
        let target_y = capped + (want_y - capped) * w_pull;
        let target = Vec2::new(authored.x, target_y - arm.shoulder.y);
        let off = self.command(c, target);

        // Contact is truth: the measured hand reaches the snow top under its
        // own column. Latch the scoop once, fire `Dig`, and pin the hand there
        // so it stops sweeping across the snow.
        if !*self.dug && arm.hand.y >= surface {
            *self.dug = true;
            let scoop = Scoop {
                x: arm.hand.x,
                y: want_y,
            };
            *self.scoop = Some(scoop);
            *self.contact_since = Some(c.ph.since);
            self.pending.push(Event {
                t: c.ph.t,
                kind: EventKind::Dig,
                limb: Some(limb as u8),
                speed: 0.0,
            });
            let pin = Vec2::new((scoop.x - arm.shoulder.x) * c.fwd, scoop.y - arm.shoulder.y);
            // Stop the sweep on this tick: command the latched point now.
            let off = clamp_reach(
                pin.lerp(idle, out),
                c.cfg.mocap_arm_len * HAND_REACH_FRACTION,
            );
            *self.prev_off = Some(off);
            return off;
        }
        off
    }

    fn action_events(&mut self, _c: &Ctx) -> Vec<Event> {
        std::mem::take(self.pending)
    }
}

impl Step for PickCtrl {
    fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        // Split borrows: the clip core and the pick's own state.
        let PickCtrl {
            clip,
            spec,
            anchor,
            scoop,
            contact_since,
            prev_off,
            dug,
            pending,
        } = self;
        let mut hooks = PickHooks {
            spec: &*spec,
            anchor,
            scoop,
            contact_since,
            prev_off,
            dug,
            pending,
        };
        clip.step_with_hooks(cmd, fiction, cfg, dt, facing, &mut hooks)
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
