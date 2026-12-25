//! The playback clock shared by every part of the mocap controller.
//!
//! Real seconds drive the blends; the clip clock starts after the in-blend and runs at
//! `mocap_speed`. The timeline owns when events fire and when the controller is done,
//! and hands each part a [`Playhead`] to read: it knows nothing about feet or hands.

use walker_mocap::Anim2d;

use crate::control::config::ControlConfig;
use crate::control::math::smoothstep01;

/// A smoothstep 0 -> 1 over `len` seconds starting at `x = 0`; a step when `len` is 0.
pub(super) fn ramp(x: f32, len: f32) -> f32 {
    if len <= 1e-6 {
        (x >= 0.0) as u8 as f32
    } else {
        smoothstep01((x / len).clamp(0.0, 1.0))
    }
}

/// Where the clip is this tick.
#[derive(Debug, Clone, Copy)]
pub(super) struct Playhead {
    /// Real seconds since the controller started.
    pub since: f32,
    /// Seconds into the clip (playback-speed scaled, never past the clip's end).
    pub t: f32,
    /// The clip's duration.
    pub dur: f32,
    /// Real seconds at which the in-blend ends and the clip starts.
    pub t_in: f32,
    /// Real seconds at which the clip and its end hold have played out.
    pub t_end: f32,
    /// 0 -> 1 over the in-blend; 0 -> 1 over the out-blend that follows `t_end`.
    pub w_in: f32,
    pub w_out: f32,
}

impl Playhead {
    /// The clip is on screen: the in-blend, the clip and its held last frame.
    pub fn playing(&self) -> bool {
        self.since >= self.t_in && self.since < self.t_end
    }

    /// The clip is playing or its out-blend is still running: from the clip
    /// start until the out-blend has finished (the final tick excluded).
    pub fn through_out(&self) -> bool {
        self.since >= self.t_in && self.w_out < 1.0
    }
}

#[derive(Debug, Clone)]
pub(super) struct Timeline {
    since: f32,
    t: f32,
    /// The clip time at the previous tick, so each event fires exactly once.
    prev_t: f32,
    /// Events that fired on the latest tick, taken by [`Self::take_events`].
    fired: Vec<walker_mocap::Event>,
    done: bool,
}

impl Timeline {
    pub fn new() -> Self {
        Self {
            since: 0.0,
            t: 0.0,
            prev_t: -1.0,
            fired: Vec::new(),
            done: false,
        }
    }

    /// Timeline (real seconds): ease in to the ready pose and the clip's first frame,
    /// play the clip, hold its last frame, ease back out to the ready pose, then hand
    /// back. The blends are targets the physics follows, so the body moves between
    /// them dynamically rather than being keyed.
    pub fn advance(&mut self, clip: &Anim2d, cfg: &ControlConfig, dt: f32) -> Playhead {
        self.since += dt.max(0.0);
        let dur = clip.duration();
        let t_in = cfg.mocap_blend_in.max(0.0);
        let t_out = cfg.mocap_blend_out.max(0.0);
        let speed = cfg.mocap_speed.max(1e-3);
        self.t = ((self.since - t_in).max(0.0) * speed).min(dur);
        self.fired
            .extend(clip.events_between(self.prev_t, self.t).copied());
        self.prev_t = self.t;
        let t_end = t_in + dur / speed + cfg.mocap_hold_end.max(0.0);
        if self.since >= t_end + t_out {
            self.done = true;
        }
        Playhead {
            since: self.since,
            t: self.t,
            dur,
            t_in,
            t_end,
            w_in: ramp(self.since, t_in),
            w_out: ramp(self.since - t_end, t_out),
        }
    }

    /// The clip events that fired since the last call.
    pub fn take_events(&mut self) -> Vec<walker_mocap::Event> {
        std::mem::take(&mut self.fired)
    }

    /// Append an event an action synthesized this tick (e.g. the pick's `Dig`):
    /// it fires with the clip's own events and is drained by [`Self::take_events`].
    pub fn push_event(&mut self, ev: walker_mocap::Event) {
        self.fired.push(ev);
    }

    pub fn done(&self) -> bool {
        self.done
    }

    pub fn time(&self) -> f32 {
        self.t
    }
}
