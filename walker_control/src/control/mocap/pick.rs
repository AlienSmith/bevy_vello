//! The **pick-up** clip controller: the pick clip on the shared clip core, plus
//! the dig.
//!
//! The clip plays through [`MocapCtrl`] (`ClipPlay` + `ClipLower` + `ClipUpper`).
//! On top of that this controller owns the pickup's own logic:
//!
//! - **Never below the surface**: the acting hand's authored key is clamped to
//!   the support under it — the host's visible surface (`Fiction::surface`,
//!   e.g. the drawn snow top) when published, else the support grid the feet
//!   stand on (`Fiction::terrain`) — plus a small `dig_depth`. On deep snow the
//!   hand stops at the snow top instead of burying; on thin snow the clip's own
//!   key is untouched by the clamp.
//! - **The dig phase**: a window in clip time around the dig (`PickSpec::dig_t`,
//!   by default the clip's deepest body bend — the bottom of the reach), faded
//!   in over `dig_in` and out over `dig_out`. During the phase the hand is also
//!   *pulled down* to the surface from above when the authored key is still
//!   above it (thin snow / bare floor), so the scoop always reaches the ground.
//!   The surface is latched once the dig is armed (the dig empties the snow
//!   under the hand, so a live re-query would chase the hole).
//! - **The `Dig` event**: fired once when the **measured** hand reaches the
//!   latched surface during the phase (contact is truth), so the host digs
//!   where the hand actually is.
//!
//! Grid as hint, contact as truth: the grid only aims the hand; the event is
//! gated on the measured hand, and the host's dig removes what is actually
//! there.

use std::sync::Arc;

use glam::Vec2;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, Event, EventKind};

use crate::control::command::{Command, LocoMode};
use crate::control::config::ControlConfig;
use crate::control::math::smoothstep01;
use crate::control::output::ControlOut;
use crate::control::step::Step;
use crate::control::support;
use crate::observe::Fiction;

use super::{ActionHooks, Ctx, MocapCtrl, PickSpec};

/// Keep the commanded hand chord inside the arm reach.
const HAND_REACH_FRACTION: f32 = 0.98;
/// Ceiling on how fast the hand offset may change, px/s.
const HAND_SLEW_V_MAX: f32 = 900.0;
/// The phase weight from which the dig is armed (and the surface latched).
const DIG_ARM_W: f32 = 0.5;

#[derive(Debug, Clone)]
pub struct PickCtrl {
    clip: MocapCtrl,
    spec: PickSpec,
    /// Clip time of the dig anchor, resolved on the first playing tick.
    anchor: Option<f32>,
    /// The support surface latched at the dig entry (not re-queried after).
    latched: Option<f32>,
    /// The y offset applied on the previous tick (rate-limit reference).
    dy: f32,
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
            latched: None,
            dy: 0.0,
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

/// The clip moment of the dig: the deepest body bend (max lean) — the bottom of
/// the reach. A clip with no lean sits at 0; `PickSpec::dig_t` overrides it.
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

/// The dig phase weight at clip time `t`: smoothstep in over `dig_in` before
/// the anchor, out over `dig_out` after it (1 at the anchor, 0 outside).
fn dig_weight(t: f32, anchor: f32, spec: &PickSpec) -> f32 {
    let tin = spec.dig_in.max(1e-3);
    let tout = spec.dig_out.max(1e-3);
    if t <= anchor {
        smoothstep01(((t - (anchor - tin)) / tin).clamp(0.0, 1.0))
    } else {
        1.0 - smoothstep01(((t - anchor) / tout).clamp(0.0, 1.0))
    }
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

/// The pick's hooks: steer the dig hand to the surface and fire `Dig` on contact.
struct PickHooks<'a> {
    spec: &'a PickSpec,
    anchor: &'a mut Option<f32>,
    latched: &'a mut Option<f32>,
    dy: &'a mut f32,
    dug: &'a mut bool,
    pending: &'a mut Vec<Event>,
}

impl ActionHooks for PickHooks<'_> {
    fn hand_offset(&mut self, clip: &Anim2d, c: &Ctx, limb: usize, authored: Vec2) -> Vec2 {
        if limb != self.spec.hand {
            return authored;
        }
        let anchor = *self.anchor.get_or_insert_with(|| dig_time(clip, self.spec));
        let w = dig_weight(c.ph.t, anchor, self.spec);
        if w <= 0.0 {
            *self.dy = 0.0;
            return authored;
        }
        // No measured arm: nothing to aim against (and no contact to fire on).
        let Some(arm) = c.fiction.arms[limb] else {
            return authored;
        };
        // The authored key in the world (the shoulder is measured).
        let world_x = arm.shoulder.x + authored.x * c.fwd;
        let authored_y = arm.shoulder.y + authored.y;
        let fallback = c.fiction.hip.y + support::depth(c.cfg);
        let live = surface_at(c, world_x, fallback);
        // Latch the surface once the dig is armed: the dig empties the snow
        // under the hand, so a live re-query would chase the hole.
        let surface = if w >= DIG_ARM_W {
            *self.latched.get_or_insert(live)
        } else {
            live
        };
        let want_y = surface + self.spec.dig_depth;
        // Deep snow: never drive the hand below the surface — clamp the
        // authored key to it. Thin snow / bare floor: during the dig phase pull
        // the hand down to the surface from above.
        let capped = authored_y.min(want_y);
        let target = capped + (want_y - capped) * w - authored_y;
        // Rate-limit the offset so a surface step cannot jump the hand.
        let max_step = HAND_SLEW_V_MAX * c.dt.max(0.0);
        let dy = *self.dy + (target - *self.dy).clamp(-max_step, max_step);
        *self.dy = dy;
        // Keep the chord inside the arm reach.
        let max = c.cfg.mocap_arm_len * HAND_REACH_FRACTION;
        let mut off = Vec2::new(authored.x, authored.y + dy);
        let len = off.length();
        if len > max && len > 1e-6 {
            off *= max / len;
        }
        // Contact is truth: `Dig` fires when the *measured* hand reaches the
        // latched surface during the dig phase.
        if !*self.dug && w >= DIG_ARM_W && arm.hand.y >= surface {
            *self.dug = true;
            self.pending.push(Event {
                t: c.ph.t,
                kind: EventKind::Dig,
                limb: Some(limb as u8),
                speed: 0.0,
            });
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
            latched,
            dy,
            dug,
            pending,
        } = self;
        let mut hooks = PickHooks {
            spec: &*spec,
            anchor,
            latched,
            dy,
            dug,
            pending,
        };
        clip.step_with_hooks(cmd, fiction, cfg, dt, facing, &mut hooks)
    }

    fn mode(&self) -> LocoMode {
        LocoMode::Mocap
    }
}
