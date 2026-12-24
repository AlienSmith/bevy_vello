//! The rig-independent 2D animation type ([`Anim2d`]) and its sampling.
//!
//! # Conventions
//! - Vello **y-down**: `+y` is below. The character faces **+x**.
//! - Every length is in **source leg lengths** (`leg` = the actor's straight
//!   hip-to-ankle length, measured once per clip), except [`Frame2d::hands`],
//!   which are in **source arm lengths** relative to the shoulder. A rig scales
//!   them by its own limb lengths ([`Rig`]), so a clip fits any proportions.
//! - Index `0` is the **left** limb, `1` the **right** (the rig's own
//!   convention: at facing `+1` the left foot rests behind the hip).
//! - The clip is **in place**: horizontal travel of the root is removed.

use serde::{Deserialize, Serialize};

/// One sampled pose, proportion-free.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize, Default)]
pub struct Frame2d {
    /// Torso lean off straight-up, radians. `+` leans toward `+x` (forward).
    pub lean: f32,
    /// Each foot's offset from the hip, in leg lengths. `x` forward, `y` DOWN.
    pub feet: [[f32; 2]; 2],
    /// The shoulder's offset from the hip, in leg lengths. `y` is negative
    /// (above the hip).
    pub shoulder: [f32; 2],
    /// Each hand's offset from the shoulder, in arm lengths. `x` forward, `y` DOWN.
    pub hands: [[f32; 2]; 2],
    /// `0..=1`: how in-plane the limbs were this frame (1 = no foreshortening,
    /// the side-view flattening is trustworthy; low = a limb pointed at/away from
    /// the camera and its 2D direction is a guess).
    pub quality: f32,
}

impl Frame2d {
    /// Linear blend between two frames (`t = 0` is `self`).
    pub fn lerp(&self, o: &Frame2d, t: f32) -> Frame2d {
        let l = |a: f32, b: f32| a + (b - a) * t;
        let l2 = |a: [f32; 2], b: [f32; 2]| [l(a[0], b[0]), l(a[1], b[1])];
        Frame2d {
            lean: l(self.lean, o.lean),
            feet: [l2(self.feet[0], o.feet[0]), l2(self.feet[1], o.feet[1])],
            shoulder: l2(self.shoulder, o.shoulder),
            hands: [l2(self.hands[0], o.hands[0]), l2(self.hands[1], o.hands[1])],
            quality: l(self.quality, o.quality),
        }
    }

    /// This frame in **pixels** for `rig` (offsets multiplied by its limb lengths).
    pub fn scaled(&self, rig: &Rig) -> ScaledFrame {
        let s = |v: [f32; 2], k: f32| [v[0] * k, v[1] * k];
        ScaledFrame {
            lean: self.lean,
            feet: [s(self.feet[0], rig.leg_len), s(self.feet[1], rig.leg_len)],
            shoulder: s(self.shoulder, rig.leg_len),
            hands: [s(self.hands[0], rig.arm_len), s(self.hands[1], rig.arm_len)],
        }
    }
}

/// The target rig's limb lengths, px.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rig {
    /// Straight hip-to-ankle length (thigh + calf), px.
    pub leg_len: f32,
    /// Straight shoulder-to-hand length (upper arm + forearm), px.
    pub arm_len: f32,
}

/// A [`Frame2d`] in pixels (offsets only; the caller adds the measured hip).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScaledFrame {
    pub lean: f32,
    pub feet: [[f32; 2]; 2],
    pub shoulder: [f32; 2],
    pub hands: [[f32; 2]; 2],
}

/// What happened at a moment of a clip. Poses say where the body is; events say
/// what it is doing, so a controller can react (launch a projectile at the
/// release) without guessing it from the pose.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EventKind {
    /// A thrown object leaves the hand.
    Release,
    /// The acting hand reaches the surface to scoop (the pick action; a clip
    /// may place it, or an action controller synthesize it on contact).
    Dig,
}

/// One marker on a clip's timeline.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Event {
    /// Seconds into the clip (the clip's own timeline, before playback speed).
    pub t: f32,
    pub kind: EventKind,
    /// Which limb: `0` left, `1` right (the same indexing as [`Frame2d::hands`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limb: Option<u8>,
    /// The clip's own measure of how hard it happens: for a release, the hand's
    /// speed relative to the shoulder, in arm lengths per second. Informational
    /// (detection and comparison); the controller measures the real speed from
    /// the physics.
    #[serde(default)]
    pub speed: f32,
}

/// A clip: dense uniformly-timed frames.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Anim2d {
    /// Human-readable name (e.g. the source file).
    pub name: String,
    /// Where it came from (free text: file, frame range, view side).
    pub source: String,
    /// Samples per second.
    pub fps: f32,
    pub frames: Vec<Frame2d>,
    /// Markers on the timeline, sorted by time. Optional in the file: older
    /// clips load with none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub events: Vec<Event>,
}

impl Anim2d {
    /// The events with `t0 < t <= t1` (a controller advancing the clip clock
    /// from `t0` to `t1` fires each marker exactly once).
    pub fn events_between(&self, t0: f32, t1: f32) -> impl Iterator<Item = &Event> {
        self.events.iter().filter(move |e| e.t > t0 && e.t <= t1)
    }

    /// Duration in seconds (`(n - 1) / fps`; `0` for fewer than two frames).
    pub fn duration(&self) -> f32 {
        if self.frames.len() < 2 || self.fps <= 0.0 {
            0.0
        } else {
            (self.frames.len() - 1) as f32 / self.fps
        }
    }

    /// The frame at time `t` seconds, linearly interpolated and clamped to the
    /// clip's range. `None` only for an empty clip.
    pub fn sample(&self, t: f32) -> Option<Frame2d> {
        let n = self.frames.len();
        if n == 0 {
            return None;
        }
        if n == 1 || self.fps <= 0.0 {
            return Some(self.frames[0]);
        }
        let x = (t * self.fps).clamp(0.0, (n - 1) as f32);
        let i = (x.floor() as usize).min(n - 2);
        Some(self.frames[i].lerp(&self.frames[i + 1], x - i as f32))
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("Anim2d serialises")
    }

    pub fn from_json(s: &str) -> Result<Self, String> {
        serde_json::from_str(s).map_err(|e| e.to_string())
    }

    /// Load a clip from a JSON file.
    pub fn load(path: &std::path::Path) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::from_json(&s)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clip() -> Anim2d {
        let mut a = Frame2d::default();
        let mut b = Frame2d::default();
        a.lean = 0.0;
        b.lean = 1.0;
        a.feet[0] = [0.0, 1.0];
        b.feet[0] = [0.5, 0.5];
        Anim2d {
            name: "t".into(),
            source: "test".into(),
            fps: 10.0,
            frames: vec![a, b],
            events: Vec::new(),
        }
    }

    #[test]
    fn sampling_interpolates_and_clamps() {
        let c = clip();
        assert!((c.duration() - 0.1).abs() < 1e-6);
        let mid = c.sample(0.05).unwrap();
        assert!((mid.lean - 0.5).abs() < 1e-6);
        assert!((mid.feet[0][1] - 0.75).abs() < 1e-6);
        assert_eq!(c.sample(-1.0).unwrap().lean, 0.0);
        assert_eq!(c.sample(9.0).unwrap().lean, 1.0);
    }

    #[test]
    fn json_round_trips() {
        let c = clip();
        let back = Anim2d::from_json(&c.to_json()).unwrap();
        assert_eq!(c, back);
    }

    #[test]
    fn scaling_uses_leg_for_feet_and_arm_for_hands() {
        let mut f = Frame2d::default();
        f.feet[0] = [1.0, 2.0];
        f.hands[1] = [1.0, 1.0];
        let s = f.scaled(&Rig {
            leg_len: 110.0,
            arm_len: 60.0,
        });
        assert_eq!(s.feet[0], [110.0, 220.0]);
        assert_eq!(s.hands[1], [60.0, 60.0]);
    }
}
