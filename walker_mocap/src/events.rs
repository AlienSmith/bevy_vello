//! Event detection on a finished clip: the markers a controller reacts to.
//!
//! Only `release` so far. A throw's release is where the hand is fastest
//! relative to the shoulder (the ball leaves a hand at about its peak speed),
//! and only if that peak is throw-like: a slow pick-up or a wave has no
//! release. Detection is a heuristic; the clip file is plain JSON, so a wrong
//! time or limb can be corrected by hand.

use crate::anim::{Event, EventKind, Frame2d};

/// The peak hand speed (arm lengths per second, hand relative to the shoulder)
/// below which a clip has no release. Measured: a pick-up peaks around 2, a
/// baseball pitch above 8.
pub const RELEASE_MIN_SPEED: f32 = 4.0;

/// Each hand's speed relative to the shoulder at every frame, arm lengths per
/// second (central difference; one-sided at the ends).
pub fn hand_speeds(frames: &[Frame2d], fps: f32) -> [Vec<f32>; 2] {
    let n = frames.len();
    let speed = |limb: usize| -> Vec<f32> {
        (0..n)
            .map(|i| {
                let (a, b) = (i.saturating_sub(1), (i + 1).min(n - 1));
                if a == b {
                    return 0.0;
                }
                let (pa, pb) = (frames[a].hands[limb], frames[b].hands[limb]);
                let d = ((pb[0] - pa[0]).powi(2) + (pb[1] - pa[1]).powi(2)).sqrt();
                d * fps / (b - a) as f32
            })
            .collect()
    };
    [speed(0), speed(1)]
}

/// Detect the clip's events, sorted by time.
pub fn detect(frames: &[Frame2d], fps: f32) -> Vec<Event> {
    let mut out = Vec::new();
    if frames.len() < 3 || fps <= 0.0 {
        return out;
    }
    let speeds = hand_speeds(frames, fps);
    let mut best: Option<(usize, usize, f32)> = None; // (limb, frame, speed)
    for (limb, sp) in speeds.iter().enumerate() {
        for (i, &v) in sp.iter().enumerate() {
            if best.map_or(true, |b| v > b.2) {
                best = Some((limb, i, v));
            }
        }
    }
    if let Some((limb, i, v)) = best {
        if v >= RELEASE_MIN_SPEED {
            out.push(Event {
                t: i as f32 / fps,
                kind: EventKind::Release,
                limb: Some(limb as u8),
                speed: v,
            });
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clip(hand_x: &[f32]) -> Vec<Frame2d> {
        hand_x
            .iter()
            .map(|&x| {
                let mut f = Frame2d::default();
                f.hands[1] = [x, 0.0];
                f
            })
            .collect()
    }

    #[test]
    fn a_fast_hand_has_a_release_at_its_peak_speed() {
        // Slow, then a whip between frames 4 and 6, then slow again.
        let f = clip(&[0.0, 0.05, 0.1, 0.15, 0.2, 1.2, 2.2, 2.25, 2.3]);
        let ev = detect(&f, 10.0);
        assert_eq!(ev.len(), 1);
        assert_eq!(ev[0].kind, EventKind::Release);
        assert_eq!(ev[0].limb, Some(1));
        assert!((ev[0].t - 0.5).abs() < 0.11, "peak is mid-whip: {}", ev[0].t);
        assert!(ev[0].speed > RELEASE_MIN_SPEED);
    }

    #[test]
    fn a_slow_reach_has_no_release() {
        let f = clip(&[0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6]);
        assert!(detect(&f, 10.0).is_empty(), "1 arm length/s is not a throw");
    }

    #[test]
    fn tiny_or_empty_clips_have_no_events() {
        assert!(detect(&[], 30.0).is_empty());
        assert!(detect(&clip(&[0.0, 5.0]), 30.0).is_empty());
    }

    #[test]
    fn events_round_trip_and_old_files_load_without_them() {
        let mut a = crate::anim::Anim2d {
            name: "x".into(),
            source: "y".into(),
            fps: 10.0,
            frames: clip(&[0.0, 1.0, 2.0]),
            events: vec![],
        };
        // No events: the key is omitted, so older readers and files are unchanged.
        assert!(!a.to_json().contains("events"));
        let old = a.to_json();
        assert!(crate::anim::Anim2d::from_json(&old).unwrap().events.is_empty());
        a.events.push(Event { t: 0.1, kind: EventKind::Release, limb: Some(1), speed: 9.0 });
        let back = crate::anim::Anim2d::from_json(&a.to_json()).unwrap();
        assert_eq!(back.events, a.events);
        assert!(a.to_json().contains("\"release\""));
    }

    #[test]
    fn events_between_fires_each_marker_once() {
        let a = crate::anim::Anim2d {
            name: String::new(),
            source: String::new(),
            fps: 10.0,
            frames: clip(&[0.0, 1.0, 2.0]),
            events: vec![Event { t: 0.1, kind: EventKind::Release, limb: Some(1), speed: 9.0 }],
        };
        assert_eq!(a.events_between(-1.0, 0.05).count(), 0);
        assert_eq!(a.events_between(0.05, 0.1).count(), 1, "t1 is inclusive");
        assert_eq!(a.events_between(0.1, 0.2).count(), 0, "t0 is exclusive");
    }
}
