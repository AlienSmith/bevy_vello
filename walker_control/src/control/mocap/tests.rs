//! Tests for the mocap controller (see `mod.rs`).

use super::*;
use crate::control::command::Command;
use crate::control::config::ControlConfig;
use crate::control::output::{ControlOut, Impulse};
use crate::control::test_support::*;
use crate::observe::{ArmSample, Fiction};
use glam::Vec2;
use std::sync::Arc;
use walker_math::LowerBodyConfig;
use walker_mocap::{Anim2d, EventKind, Frame2d};

fn clip() -> Arc<Anim2d> {
    let mut a = Frame2d::default();
    let mut b = Frame2d::default();
    a.feet = [[0.0, 0.95]; 2];
    b.feet = [[0.0, 0.6]; 2];
    b.lean = 0.5;
    b.hands = [[0.5, 0.5]; 2];
    Arc::new(Anim2d {
        name: "t".into(),
        source: "test".into(),
        fps: 10.0,
        frames: vec![a, b],
        events: Vec::new(),
    })
}

/// The pure-clip config: no ready pose and no blends, so the tests read the
/// clip's own motion. The blend and ready behaviour has its own tests below.
fn cfg0() -> ControlConfig {
    let mut c = ControlConfig::default();
    c.mocap_ready_height = 0.0;
    c.mocap_blend_in = 0.0;
    c.mocap_blend_out = 0.0;
    c.mocap_foot_ramp = 0.0;
    c
}

fn ctrl() -> MocapCtrl {
    MocapCtrl::new(clip(), &LowerBodyConfig::default())
}

#[test]
fn entry_does_not_snap_and_the_squat_follows_the_clip() {
    let cfg = cfg0();
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    );
    let mut c = ctrl();
    let first = c.step(&Command::mocap_clip(), &f, &cfg, 1e-4, 1.0);
    let entry = f.feet[0].pos - f.hip;
    let got = first.pose.left_foot.pos - first.pose.hip;
    assert!(
        (got - entry).length() < 0.5,
        "entry must not snap: {got:?} vs {entry:?}"
    );
    // End of the clip: the chord shortened by the clip's change (0.35 leg).
    let mut last = first;
    for _ in 0..4 {
        last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    let end = last.pose.left_foot.pos - last.pose.hip;
    assert!(
        end.y < entry.y - 20.0,
        "the legs must fold with the clip: {end:?}"
    );
    assert!(last.pose.upper_angle > 0.4, "lean follows the clip");
    for _ in 0..30 {
        last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    assert!(c.done(), "the clip plus the end hold has played out");
    assert!(last.pose.left_foot.stance && last.pose.right_foot.stance);
}

#[test]
fn planted_feet_are_fixed_world_points_and_the_squat_lowers_the_hip() {
    let cfg = cfg0();
    let f = mutual_fiction(&cfg);
    let mut c = ctrl();
    let first = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    let mut last = first;
    for _ in 0..4 {
        // The live hip does not move here; only the commands are under test.
        last = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    assert_eq!(
        last.pose.left_foot.pos, f.feet[0].pos,
        "planted foot stays at its world point"
    );
    assert_eq!(last.pose.right_foot.pos, f.feet[1].pos);
    assert!(
        last.pose.hip.y > first.pose.hip.y + 20.0,
        "the commanded hip goes down (y-down)"
    );
    assert!(last.pose.hip.y - first.pose.hip.y <= cfg.mocap_max_drop + 1e-3);
}

#[test]
fn planted_feet_stay_world_anchored_and_the_hip_follows_the_clip_root() {
    let cfg = cfg0();
    assert_eq!(cfg.mocap_x_follow, 0.0);
    let mut a = Frame2d::default();
    let mut b = Frame2d::default();
    a.feet = [[0.0, 0.9]; 2];
    b.feet = [[0.5, 0.9]; 2];
    let clip = Arc::new(Anim2d {
        name: "x".into(),
        source: "t".into(),
        fps: 10.0,
        frames: vec![a, b],
        events: Vec::new(),
    });
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    );
    let anchor_x = f.feet[0].pos.x;
    let mut c = MocapCtrl::new(clip, &LowerBodyConfig::default());
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    for _ in 0..10 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    assert!(
        (out.pose.left_foot.pos.x - anchor_x).abs() < 0.5,
        "the planted foot stays at its world anchor"
    );
    assert!(
        out.pose.hip.x < f.hip.x - 20.0,
        "the hip follows the clip root (backward here): {}",
        out.pose.hip.x
    );
    assert!(
        matches!(out.impulse, Some(Impulse::TorsoVel(v)) if v.x < 0.0),
        "the root drive is an external torso velocity: {:?}",
        out.impulse
    );
}

#[test]
fn a_sagging_hip_gets_an_upward_torso_velocity_hold() {
    let cfg = cfg0();
    let mut a = Frame2d::default();
    a.feet = [[0.0, 0.9]; 2];
    let clip = Arc::new(Anim2d {
        name: "hold".into(),
        source: "t".into(),
        fps: 10.0,
        frames: vec![a, a],
        events: Vec::new(),
    });
    let f = mutual_fiction(&cfg);
    let mut c = MocapCtrl::new(clip, &LowerBodyConfig::default());
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
    // The body sags 6 px below the commanded height (y-down: larger y).
    let mut sag = f;
    sag.hip.y += 6.0;
    out = c.step(&Command::mocap_clip(), &sag, &cfg, 1.0 / 90.0, 1.0);
    assert!(
        (out.pose.hip.y - f.hip.y).abs() < 1.0,
        "the hip target stays at the clip's world height: {}",
        out.pose.hip.y
    );
    assert!(
        matches!(out.impulse, Some(Impulse::TorsoVel(v)) if v.y < -20.0),
        "a sagging hip asks for an upward torso velocity: {:?}",
        out.impulse
    );
}

#[test]
fn a_stance_foot_sweep_drives_the_hip_forward_through_torso_velocity() {
    let cfg = cfg0();
    let mut a = Frame2d::default();
    let mut b = Frame2d::default();
    // Left lifts and swings forward; right stays stance and its relative x
    // sweeps backward, so the root should advance over the planted right foot.
    a.feet = [[-0.3, 0.9], [0.1, 0.9]];
    b.feet = [[0.6, 0.3], [-0.3, 0.9]];
    let clip = Arc::new(Anim2d {
        name: "root".into(),
        source: "t".into(),
        fps: 10.0,
        frames: vec![a, b],
        events: Vec::new(),
    });
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    );
    let right_anchor = f.feet[1].pos.x;
    let mut c = MocapCtrl::new(clip, &LowerBodyConfig::default());
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    for _ in 0..8 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    assert!(
        out.pose.hip.x > f.hip.x + 20.0,
        "the hip advances over the planted stance foot: {}",
        out.pose.hip.x
    );
    assert!(
        (out.pose.right_foot.pos.x - right_anchor).abs() < 0.5,
        "the right stance foot stays anchored"
    );
    assert!(
        matches!(out.impulse, Some(Impulse::TorsoVel(v)) if v.x > 0.0),
        "the root drive emits a forward torso velocity: {:?}",
        out.impulse
    );
}

#[test]
fn hands_are_shoulder_relative_and_mirrored_by_facing() {
    let cfg = cfg0();
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    );
    let mut c = ctrl();
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    for _ in 0..4 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    let right_facing = out
        .pose
        .left_hand
        .expect("the clip commands the hands")
        .offset;
    let mut c = ctrl();
    for _ in 0..4 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, -1.0);
    }
    let left_facing = out.pose.left_hand.unwrap().offset;
    // The final key puts the hand 0.5 arm lengths forward and 0.5 down.
    assert!((right_facing.x - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
    assert!((left_facing.x + 0.5 * cfg.mocap_arm_len).abs() < 1.0);
    assert!((right_facing.y - 0.5 * cfg.mocap_arm_len).abs() < 1.0);
}

fn standing_fiction() -> Fiction {
    fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    )
}

/// A body standing in the **mutual pose** for `cfg`: hip at `(0, -140)` and the
/// feet at the mutual layout offsets — the stance a clip is entered from and
/// its foot deltas are anchored on.
fn mutual_fiction(cfg: &ControlConfig) -> Fiction {
    let off = crate::control::support::mutual_offsets(cfg, 1.0);
    let hip = Vec2::new(0.0, -140.0);
    fiction(
        hip,
        [hip + off[0], hip + off[1]],
        [true, true],
        0.0,
        Vec2::ZERO,
    )
}

#[test]
fn the_in_blend_holds_the_mutual_ready_height_before_the_clip_moves() {
    // The clip's foot deltas and hip height are anchored on the mutual pose, so
    // a body standing in it needs no height transition: the in-blend holds the
    // ready hip height (the mutual depth over the support) and the hands stay
    // at the idle pose until the clip plays.
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    cfg.mocap_ready_height = 88.0;
    cfg.mocap_blend_in = 0.2;
    let f = mutual_fiction(&cfg);
    let mut c = ctrl();
    let first = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    let mut mid = first;
    for _ in 0..4 {
        mid = c.step(&Command::mocap_clip(), &f, &cfg, 0.05, 1.0);
    }
    let feet_y = f.feet[0].pos.y;
    assert!(
        (mid.pose.hip.y - (feet_y - 88.0)).abs() < 1.0,
        "ready hip {} vs {}",
        mid.pose.hip.y,
        feet_y - 88.0
    );
    assert!(
        (first.pose.hip.y - mid.pose.hip.y).abs() < 1.0,
        "the in-blend holds the ready height from the mutual entry"
    );
    assert!(
        mid.pose.upper_angle.abs() < 1e-3,
        "spine vertical in the ready pose"
    );
    // Before the clip plays the hands are left `None`: the actuator holds its idle
    // arm pose, so the controller commands no hand during the in-blend.
    assert!(first.pose.left_hand.is_none() && first.pose.right_hand.is_none());
}

#[test]
fn the_out_blend_returns_to_the_ready_pose_then_finishes() {
    let mut cfg = ControlConfig::default();
    cfg.walk_hip_height = 88.0;
    cfg.mocap_ready_height = 88.0;
    cfg.mocap_blend_in = 0.1;
    cfg.mocap_blend_out = 0.3;
    let f = mutual_fiction(&cfg);
    let mut c = ctrl();
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 0.0, 1.0);
    let mut deepest: f32 = out.pose.hip.y;
    let mut steps = 0;
    while !c.done() && steps < 200 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 0.02, 1.0);
        deepest = deepest.max(out.pose.hip.y);
        steps += 1;
    }
    assert!(c.done(), "the blends end the controller");
    let feet_y = f.feet[0].pos.y;
    // The squat is capped at `ready_height - min_height` below the ready pose.
    let cap = cfg.mocap_ready_height - cfg.mocap_min_height;
    assert!(
        deepest > feet_y - 88.0 + cap - 1.0,
        "the clip squatted to the cap below the ready pose"
    );
    assert!(deepest <= feet_y - 88.0 + cap + 1.0, "and not past it");
    assert!(
        (out.pose.hip.y - (feet_y - 88.0)).abs() < 1.0,
        "back at the ready hip height"
    );
    assert!(out.pose.upper_angle.abs() < 1e-3, "spine vertical again");
    assert!(
        out.pose.right_hand.is_none(),
        "hands handed back to the idle pose"
    );
}

/// The left foot lifts, swings a stride forward and lands; the right stays put.
fn stride_clip() -> Arc<Anim2d> {
    let f = |lx: f32, ly: f32| {
        let mut a = Frame2d::default();
        a.feet = [[lx, ly], [0.0, 0.9]];
        a
    };
    Arc::new(Anim2d {
        name: "stride".into(),
        source: "test".into(),
        fps: 10.0,
        frames: vec![f(0.0, 0.9), f(0.9, 0.2), f(0.9, 0.2), f(0.9, 0.9)],
        events: Vec::new(),
    })
}

/// Run the stride clip on a **perfect-tracking** body: the measured hip and feet
/// are the commanded ones each tick, and a foot touches the floor when its
/// commanded y is at the floor (the driver latches stance on contact).
fn run_stride(cfg: &ControlConfig) -> Vec<ControlOut> {
    let mut f = mutual_fiction(cfg);
    let floor = f.feet[0].pos.y;
    let mut c = MocapCtrl::new(stride_clip(), &LowerBodyConfig::default());
    (0..40u32)
        .map(|_| {
            let out = c.step(&Command::mocap_clip(), &f, cfg, 1.0 / 90.0, 1.0);
            f.hip = out.pose.hip;
            f.feet[0].pos = out.pose.left_foot.pos;
            f.feet[1].pos = out.pose.right_foot.pos;
            f.feet[0].touching = f.feet[0].pos.y >= floor - 1.0;
            f.feet[1].touching = f.feet[1].pos.y >= floor - 1.0;
            f.grounded = f.feet[0].touching || f.feet[1].touching;
            f.terrain = flat_terrain(f.hip.x, floor);
            out
        })
        .collect()
}

#[test]
fn a_landing_re_pins_the_foot_where_it_was_commanded_not_at_its_entry_spot() {
    let cfg = cfg0();
    let outs = run_stride(&cfg);
    let entry_x = standing_fiction().feet[0].pos.x;
    let swing_x = outs
        .iter()
        .filter(|o| !o.pose.left_foot.stance)
        .map(|o| o.pose.left_foot.pos.x)
        .fold(f32::MIN, f32::max);
    assert!(
        swing_x > entry_x + 60.0,
        "the swing foot must stride forward: {swing_x}"
    );
    let landed = outs
        .iter()
        .position(|o| o.pose.left_foot.stance && o.pose.left_foot.pos.x > entry_x + 60.0);
    let last = outs.last().unwrap().pose.left_foot;
    assert!(
        last.stance && landed.is_some(),
        "the foot lands and is planted"
    );
    assert!(
        (last.pos.x - swing_x).abs() < 25.0,
        "the planted foot stays where it landed ({}), not back at its entry x ({entry_x}); swing reached {swing_x}",
        last.pos.x
    );
}

#[test]
fn the_foot_target_ramps_instead_of_stepping_at_a_state_switch() {
    let max_step = |cfg: &ControlConfig| {
        let outs = run_stride(cfg);
        outs.windows(2)
            .map(|w| (w[1].pose.left_foot.pos - w[0].pose.left_foot.pos).length())
            .fold(0.0f32, f32::max)
    };
    let mut stepped = cfg0();
    stepped.mocap_foot_ramp = 0.0;
    let mut ramped = cfg0();
    ramped.mocap_foot_ramp = 0.10;
    let (a, b) = (max_step(&stepped), max_step(&ramped));
    assert!(
        b < a,
        "the ramp must smooth the switch: ramped {b} vs stepped {a}"
    );
}

#[test]
fn a_swing_foot_has_its_own_lift_cap_apart_from_the_squat_depth_cap() {
    let mut cfg = cfg0();
    cfg.mocap_max_drop = 5.0; // a tiny squat cap must not flatten the stride
    cfg.mocap_max_lift = 90.0;
    let entry_y = standing_fiction().feet[0].pos.y - standing_fiction().hip.y;
    let outs = run_stride(&cfg);
    let min_rel = outs
        .iter()
        .filter(|o| !o.pose.left_foot.stance)
        .map(|o| o.pose.left_foot.pos.y - o.pose.hip.y)
        .fold(f32::MAX, f32::min);
    assert!(
        min_rel < entry_y - 30.0,
        "the swing foot lifts well above the entry offset: {min_rel} vs {entry_y}"
    );
    let mut capped = cfg.clone();
    capped.mocap_max_lift = 5.0;
    let c_min = run_stride(&capped)
        .iter()
        .filter(|o| !o.pose.left_foot.stance)
        .map(|o| o.pose.left_foot.pos.y - o.pose.hip.y)
        .fold(f32::MAX, f32::min);
    assert!(
        c_min > min_rel + 20.0,
        "a small mocap_max_lift limits the lift: {c_min} vs {min_rel}"
    );
}

#[test]
fn a_clip_event_fires_once_when_the_clip_clock_crosses_it() {
    // The stride clip is 0.3 s long; put a release at 0.15 s.
    let mut clip = (*stride_clip()).clone();
    clip.events.push(walker_mocap::Event {
        t: 0.15,
        kind: walker_mocap::EventKind::Release,
        limb: Some(1),
        speed: 9.0,
    });
    let cfg = cfg0();
    let f = standing_fiction();
    let mut c = MocapCtrl::new(Arc::new(clip), &LowerBodyConfig::default());
    let mut fired = Vec::new();
    let mut at = Vec::new();
    for k in 0..60 {
        c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        for e in c.take_events() {
            fired.push(e);
            at.push(k);
        }
    }
    assert_eq!(
        fired.len(),
        1,
        "exactly once over the whole clip and its hold"
    );
    assert_eq!(fired[0].limb, Some(1));
    // 0.15 s at 90 Hz is tick ~13; allow a tick of slack either way.
    assert!(
        (12..=15).contains(&at[0]),
        "fires as the clock reaches 0.15 s, got tick {}",
        at[0]
    );
    assert!(
        c.take_events().is_empty(),
        "taken events are not returned again"
    );
}

#[test]
fn the_throw_steer_rotates_only_the_releasing_hand_and_only_around_the_release() {
    let mut clip = (*stride_clip()).clone();
    clip.events.push(walker_mocap::Event {
        t: 0.15,
        kind: walker_mocap::EventKind::Release,
        limb: Some(1),
        speed: 9.0,
    });
    for fr in clip.frames.iter_mut() {
        fr.hands = [[0.5, 0.2]; 2];
    }
    let clip = Arc::new(clip);
    let f = standing_fiction();
    let run = |rot_deg: f32| -> Vec<(Vec2, Vec2)> {
        let mut cfg = cfg0();
        cfg.mocap_throw_rot = rot_deg.to_radians();
        cfg.mocap_throw_in = 0.1;
        cfg.mocap_throw_out = 0.1;
        let mut c = MocapCtrl::new(clip.clone(), &LowerBodyConfig::default());
        (0..40)
            .filter_map(|_| {
                let o = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
                Some((o.pose.left_hand?.offset, o.pose.right_hand?.offset))
            })
            .collect()
    };
    let (plain, steered) = (run(0.0), run(20.0));
    let ang = |v: Vec2| v.y.atan2(v.x).to_degrees();
    let mut max_turn = 0.0f32;
    for (p, s) in plain.iter().zip(&steered) {
        assert!(
            (p.0 - s.0).length() < 1e-3,
            "the left hand has no release: untouched"
        );
        assert!(
            (p.1.length() - s.1.length()).abs() < 1e-2,
            "a rotation keeps the length"
        );
        max_turn = max_turn.max(ang(s.1) - ang(p.1));
    }
    assert!(
        (max_turn - 20.0).abs() < 0.5,
        "the full rotation is reached at the release: {max_turn}"
    );
    // Rotated toward the floor (y down): a positive angle change.
    assert!(steered
        .iter()
        .zip(&plain)
        .all(|(s, p)| ang(s.1) - ang(p.1) > -1e-3));
    // Well before the ramp-in the hand is the clip's.
    assert!((plain[0].1 - steered[0].1).length() < 1e-3);
}

/// The action dispatch is a zero-behaviour-change split: the pitch controller
/// plays exactly the plain clip (the release steer and the events included).
#[test]
fn the_pitch_action_matches_the_plain_clip() {
    let mut clip = (*stride_clip()).clone();
    clip.events.push(walker_mocap::Event {
        t: 0.15,
        kind: walker_mocap::EventKind::Release,
        limb: Some(1),
        speed: 9.0,
    });
    for fr in clip.frames.iter_mut() {
        fr.hands = [[0.5, 0.2], [0.4, 0.3]];
    }
    let clip = Arc::new(clip);
    let mut cfg = cfg0();
    cfg.mocap_throw_rot = 15.0f32.to_radians();
    cfg.mocap_throw_in = 0.1;
    cfg.mocap_throw_out = 0.1;
    let f = standing_fiction();

    let run = |action: MocapAction| -> Vec<(Vec2, Vec2, Vec2, Vec2, Vec<walker_mocap::Event>)> {
        let mut c = MocapActionCtrl::new(clip.clone(), &LowerBodyConfig::default(), &action);
        (0..40)
            .map(|_| {
                let o = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
                (
                    o.pose.hip,
                    o.pose.left_hand.map(|h| h.offset).unwrap_or_default(),
                    o.pose.right_hand.map(|h| h.offset).unwrap_or_default(),
                    o.pose.left_foot.pos,
                    c.take_events(),
                )
            })
            .collect()
    };
    let plain = run(MocapAction::Clip);
    let pitch = run(MocapAction::Pitch(PitchSpec::default()));
    for (a, b) in plain.iter().zip(&pitch) {
        assert_eq!(a.0, b.0, "the hip is the shared core's");
        assert_eq!(a.1, b.1, "the steer leaves the other hand untouched");
        assert_eq!(a.2, b.2, "the pitch steer matches the plain clip's");
        assert_eq!(a.3, b.3, "the feet are the shared lower body's");
        assert_eq!(a.4, b.4, "the events match");
    }
    assert!(plain.iter().any(|t| !t.4.is_empty()), "the release fired");
}

/// The pick controller keeps the authored hands: a pickup clip has no release
/// event, so the plain clip and the pitch are identical too.
#[test]
fn the_pick_action_plays_the_authored_hands() {
    let clip = stride_clip();
    let mut cfg = cfg0();
    cfg.mocap_throw_rot = 20.0f32.to_radians();
    let f = standing_fiction();

    let run = |action: MocapAction| -> Vec<Vec2> {
        let mut c = MocapActionCtrl::new(clip.clone(), &LowerBodyConfig::default(), &action);
        (0..40)
            .map(|_| {
                let o = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
                o.pose.right_hand.map(|h| h.offset).unwrap_or_default()
            })
            .collect()
    };
    let plain = run(MocapAction::Clip);
    assert_eq!(
        plain,
        run(MocapAction::Pick(PickSpec {
            hand: 1,
            ..Default::default()
        })),
        "the pick leaves the authored hand alone"
    );
    assert_eq!(
        plain,
        run(MocapAction::Pitch(PitchSpec::default())),
        "no release event: the pitch steer is a no-op"
    );
}

/// A pickup-like clip: the body bends (lean peaks mid-clip) and the right hand
/// key sits near the idle pose, so the world hand descends with the bend — the
/// dig is the bottom of the bend, not a hand key. No clip events.
fn pick_clip() -> Arc<Anim2d> {
    let frames = (0..11)
        .map(|i| {
            let t = i as f32 / 10.0;
            let mut a = Frame2d::default();
            a.lean = (std::f32::consts::PI * t).sin();
            a.hands = [[0.3, 0.6], [0.3, 0.6]];
            a.feet = [[-0.3, 0.9], [0.35, 0.9]];
            a
        })
        .collect();
    Arc::new(Anim2d {
        name: "pick".into(),
        source: "test".into(),
        fps: 10.0,
        frames,
        events: Vec::new(),
    })
}

type HandTrace = Vec<(Vec2, Vec2)>;

/// Run the pick action for `clip` on `surface` with a **perfect-tracking** arm:
/// the measured shoulder is fixed and the measured hand is the commanded offset
/// from the previous tick. Returns the hand trace `(left, right)` per tick, the
/// hands at the dig tick(s), the events with their tick index, and the dig count.
fn run_pick_with(
    clip: Arc<Anim2d>,
    surface: crate::terrain_grid::TerrainGrid,
    spec: PickSpec,
) -> (
    HandTrace,
    HandTrace,
    Vec<(usize, walker_mocap::Event)>,
    usize,
) {
    run_pick_with_lag(clip, surface, spec, Vec2::ZERO)
}

/// The same fixture with a constant lag added to the measured acting hand
/// (emulates the arm trailing its commanded target).
fn run_pick_with_lag(
    clip: Arc<Anim2d>,
    surface: crate::terrain_grid::TerrainGrid,
    spec: PickSpec,
    lag: Vec2,
) -> (
    HandTrace,
    HandTrace,
    Vec<(usize, walker_mocap::Event)>,
    usize,
) {
    let cfg = cfg0();
    let shoulder = Vec2::new(0.0, -120.0);
    let mut f = mutual_fiction(&cfg);
    f.surface = surface;
    f.terrain = flat_terrain(f.hip.x, -50.0);
    let mut c = MocapActionCtrl::new(clip, &LowerBodyConfig::default(), &MocapAction::Pick(spec));
    let mut hands = Vec::new();
    let mut at_dig = Vec::new();
    let mut events = Vec::new();
    let mut digs = 0usize;
    for tick in 0..140 {
        let o = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        let (lh, rh) = (
            o.pose.left_hand.map(|h| h.offset).unwrap_or_default(),
            o.pose.right_hand.map(|h| h.offset).unwrap_or_default(),
        );
        hands.push((shoulder + lh, shoulder + rh));
        f.arms[0] = Some(ArmSample {
            shoulder,
            hand: shoulder + lh,
        });
        f.arms[1] = Some(ArmSample {
            shoulder,
            hand: shoulder + rh + lag,
        });
        for ev in c.take_events() {
            events.push((tick, ev));
            if ev.kind == EventKind::Dig {
                digs += 1;
                at_dig.push((shoulder + lh, shoulder + rh));
            }
        }
    }
    (hands, at_dig, events, digs)
}

/// Run the pick action on a flat snow surface at `surface_y`.
fn run_pick(
    surface_y: f32,
    spec: PickSpec,
) -> (HandTrace, HandTrace, Vec<walker_mocap::Event>, usize) {
    let cfg = cfg0();
    let hip_x = mutual_fiction(&cfg).hip.x;
    let (hands, at_dig, events, digs) =
        run_pick_with(pick_clip(), flat_terrain(hip_x, surface_y), spec);
    (
        hands,
        at_dig,
        events.into_iter().map(|(_, e)| e).collect(),
        digs,
    )
}

#[test]
fn the_pick_holds_a_deep_snow_hand_at_the_surface_and_fires_one_dig() {
    // The snow top (-80) is above the authored hand (-54): the hand must be
    // clamped to the snow surface + dig_depth instead of burying. (The fixture
    // shoulder is at -120, so both targets sit inside the 110 px arm reach.)
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        dig_depth: 6.0,
        dig_in: 0.2,
        ..Default::default()
    };
    let surface = -80.0;
    let (_hands, at_dig, events, digs) = run_pick(surface, spec);
    assert_eq!(digs, 1, "exactly one Dig per pickup clip");
    assert_eq!(events.len(), 1, "only the Dig event is synthesized");
    assert_eq!(events[0].kind, EventKind::Dig);
    assert_eq!(events[0].limb, Some(1), "the acting hand is the right one");
    let (left, right) = at_dig[0];
    assert!(
        (right.y - (surface + spec.dig_depth)).abs() < 1.5,
        "the dig hand is held at the snow surface + dig_depth: {right:?} vs {}",
        surface + spec.dig_depth
    );
    // The other hand is the authored key, untouched.
    let cfg = cfg0();
    let authored_left_y = -120.0 + 0.6 * cfg.mocap_arm_len;
    assert!(
        (left.y - authored_left_y).abs() < 1.0,
        "the non-dig hand keeps the authored key: {left:?} vs {authored_left_y}"
    );
}

#[test]
fn the_pick_pulls_a_thin_snow_hand_down_to_the_surface() {
    // The snow top (-30) is below the authored hand (-54): during the dig phase
    // the hand is pulled down to the surface + dig_depth.
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        dig_depth: 6.0,
        dig_in: 0.2,
        ..Default::default()
    };
    let surface = -30.0;
    let (hands, _at_dig, _events, digs) = run_pick(surface, spec);
    let deepest = hands
        .iter()
        .map(|h| h.1.y)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        deepest >= surface,
        "the hand reaches the thin snow surface: {deepest} vs {surface}"
    );
    assert!(
        (deepest - (surface + spec.dig_depth)).abs() < 1.5,
        "and stops at the surface + dig_depth: {deepest} vs {}",
        surface + spec.dig_depth
    );
    assert_eq!(digs, 1, "the thin-snow dig fires once");
}

/// A clip whose acting hand keeps sweeping forward after it reaches the snow
/// (x from 0.25 to 0.80 arm lengths over the clip).
fn sweeping_pick_clip() -> Arc<Anim2d> {
    let frames = (0..11)
        .map(|i| {
            let t = i as f32 / 10.0;
            let mut a = Frame2d::default();
            a.lean = (std::f32::consts::PI * t).sin() * 0.8;
            a.feet = [[-0.3, 0.9], [0.35, 0.9]];
            a.hands = [[0.3, 0.6], [0.25 + 0.55 * t, 0.75]];
            a
        })
        .collect();
    Arc::new(Anim2d {
        name: "sweep-pick".into(),
        source: "test".into(),
        fps: 10.0,
        frames,
        events: Vec::new(),
    })
}

/// A stepped snow surface: `low_y` before `step_x`, the higher `high_y` at and
/// past it (y-down: `high_y < low_y`).
fn step_terrain(
    hip_x: f32,
    low_y: f32,
    step_x: f32,
    high_y: f32,
) -> crate::terrain_grid::TerrainGrid {
    let mut g = crate::terrain_grid::TerrainGrid::new(hip_x);
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let x = crate::terrain_grid::TerrainGrid::column_x(g.trace_index(i));
        g.sample(x, Some(if x >= step_x { high_y } else { low_y }));
    }
    g
}

#[test]
fn the_pick_pins_the_hand_at_first_contact_and_retrieves_to_the_carry() {
    // The clip's acting hand sweeps forward after it touches: once the scoop is
    // latched the hand must stay on the contact column and lift to the carry
    // pose instead of following the sweep.
    let cfg = cfg0();
    let shoulder = Vec2::new(0.0, -120.0);
    let surface_y = -30.0;
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        dig_depth: 6.0,
        dig_in: 0.2,
        dwell_s: 0.06,
        retrieve_s: 0.35,
        carry: Vec2::new(0.15, 0.45),
    };
    let hip_x = mutual_fiction(&cfg).hip.x;
    let (hands, at_dig, events, digs) =
        run_pick_with(sweeping_pick_clip(), flat_terrain(hip_x, surface_y), spec);
    assert_eq!(digs, 1, "exactly one Dig per pickup clip");
    assert_eq!(events.len(), 1, "only the Dig event is synthesized");
    let (_, dig_hand) = at_dig[0];
    assert!(
        (dig_hand.y - (surface_y + spec.dig_depth)).abs() < 1.0,
        "the dig hand is pinned at the scoop: {} vs {}",
        dig_hand.y,
        surface_y + spec.dig_depth
    );
    let dig_tick = events[0].0;
    let dig_x = dig_hand.x;
    // No forward sweep after contact (the authored key runs on to x = 88).
    let max_x_after = hands[dig_tick..]
        .iter()
        .map(|(_, r)| r.x)
        .fold(f32::NEG_INFINITY, f32::max);
    assert!(
        max_x_after <= dig_x + 1.0,
        "the hand must not sweep on after the dig: {max_x_after} vs {dig_x}"
    );
    // It retrieves to the carry pose and never goes below the scoop.
    let carry_world = Vec2::new(spec.carry.x, spec.carry.y) * cfg.mocap_arm_len + shoulder;
    assert!(
        hands.iter().any(|(_, r)| (*r - carry_world).length() < 1.5),
        "the hand retrieves to the carry pose {carry_world:?}"
    );
    assert!(
        hands[dig_tick..]
            .iter()
            .all(|(_, r)| r.y <= surface_y + spec.dig_depth + 1.0),
        "the pinned/retrieved hand never goes back below the scoop"
    );
}

#[test]
fn the_pick_probes_the_snow_under_the_measured_hand_not_the_authored_column() {
    // A 20 px arm lag: the authored key is over the high step, the measured
    // hand is over the low tread. The scoop must follow the hand's column.
    let cfg = cfg0();
    let hip_x = mutual_fiction(&cfg).hip.x;
    let surface = step_terrain(hip_x, -30.0, 20.0, -80.0);
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        dig_depth: 6.0,
        dig_in: 0.2,
        ..Default::default()
    };
    let (hands, at_dig, _events, digs) =
        run_pick_with_lag(pick_clip(), surface, spec, Vec2::new(-20.0, 0.0));
    assert_eq!(digs, 1, "the hand still digs on the low tread");
    let (_, dig_hand) = at_dig[0];
    assert!(
        (dig_hand.y - (-30.0 + spec.dig_depth)).abs() < 1.5,
        "the scoop is at the hand's own (low) tread, not the authored high step: {} vs {}",
        dig_hand.y,
        -30.0 + spec.dig_depth
    );
    assert!(
        hands
            .iter()
            .all(|(_, r)| r.y <= -30.0 + spec.dig_depth + 1.0),
        "the hand never drives down to the high step's surface"
    );
}

#[test]
fn the_pick_command_holds_the_hands_through_the_out_blend() {
    // The pick keeps the hands commanded through the out-blend (unlike the
    // plain clip), and they end at the idle pose.
    let mut cfg = cfg0();
    cfg.mocap_blend_out = 0.3;
    let f = mutual_fiction(&cfg);
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        ..Default::default()
    };
    let mut pick = MocapActionCtrl::new(
        pick_clip(),
        &LowerBodyConfig::default(),
        &MocapAction::Pick(spec),
    );
    let mut plain =
        MocapActionCtrl::new(pick_clip(), &LowerBodyConfig::default(), &MocapAction::Clip);
    let idle = crate::actuate::IDLE_HAND_REL * cfg.mocap_arm_len;
    let (mut pick_out, mut plain_out) = (None, None);
    let mut last_some = None;
    for k in 0..160 {
        let o = pick.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        let p = plain.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        let t = (k + 1) as f32 / 90.0;
        if (1.35..1.45).contains(&t) {
            pick_out = o.pose.right_hand;
            plain_out = p.pose.right_hand;
        }
        if let Some(h) = o.pose.right_hand {
            last_some = Some(h.offset);
        }
    }
    assert!(
        pick_out.is_some(),
        "the pick holds the hand through the out-blend"
    );
    assert!(
        plain_out.is_none(),
        "the plain clip releases the hand at the end hold"
    );
    let last = last_some.expect("the pick commanded the hand at some point");
    assert!(
        (last - idle).length() < 2.0,
        "the last commanded hand is the idle pose: {last:?} vs {idle:?}"
    );
}

#[test]
fn the_pick_without_measured_arms_leaves_the_clip_alone() {
    // No arm samples: no hand adaptation and no Dig event.
    let cfg = cfg0();
    let f = mutual_fiction(&cfg);
    let spec = PickSpec {
        hand: 1,
        dig_t: Some(0.5),
        ..Default::default()
    };
    let mut c = MocapActionCtrl::new(
        pick_clip(),
        &LowerBodyConfig::default(),
        &MocapAction::Pick(spec),
    );
    let mut digs = 0;
    for _ in 0..140 {
        c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        for ev in c.take_events() {
            if ev.kind == EventKind::Dig {
                digs += 1;
            }
        }
    }
    assert_eq!(digs, 0, "no measured hand, no dig");
}

#[test]
fn playback_speed_moves_the_firing_time_but_not_the_event() {
    let mut clip = (*stride_clip()).clone();
    clip.events.push(walker_mocap::Event {
        t: 0.15,
        kind: walker_mocap::EventKind::Release,
        limb: Some(1),
        speed: 9.0,
    });
    let mut cfg = cfg0();
    cfg.mocap_speed = 2.0;
    let f = standing_fiction();
    let mut c = MocapCtrl::new(Arc::new(clip), &LowerBodyConfig::default());
    let mut tick = None;
    for k in 0..60 {
        c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
        if !c.take_events().is_empty() {
            tick = Some(k);
            break;
        }
    }
    // Twice as fast: the marker is reached in about half the real time.
    assert!((5..=8).contains(&tick.unwrap()), "got {tick:?}");
}

#[test]
fn a_landing_puts_the_foot_target_on_the_measured_floor() {
    let cfg = cfg0();
    let outs = run_stride(&cfg);
    let last = outs.last().unwrap().pose;
    assert!(last.left_foot.stance, "the stride foot ends planted");
    let entry_x = standing_fiction().feet[0].pos.x;
    assert!(
        last.left_foot.pos.x > entry_x + 60.0,
        "the landing anchor must stay near the forward landing point, got {}",
        last.left_foot.pos.x
    );
    // The fixture's floor is the mutual fixture's foot height.
    let floor = mutual_fiction(&cfg).feet[0].pos.y;
    assert!(
        (last.left_foot.pos.y - floor).abs() < 1.5,
        "planted target is not on the measured floor: {} vs {floor}",
        last.left_foot.pos.y
    );
}

#[test]
fn a_reachable_landing_keeps_the_mutual_hip_height_within_reach() {
    let cfg = cfg0();
    let outs = run_stride(&cfg);
    let last = outs.last().unwrap().pose;
    let reach = LowerBodyConfig::default().thigh_len + LowerBodyConfig::default().calf_len;
    let floor = mutual_fiction(&cfg).feet[0].pos.y;
    let depth = crate::control::support::depth(&cfg);
    let ready = floor - depth;
    let chord = (last.left_foot.pos - last.hip).length();
    assert!(
        chord <= reach + 0.5,
        "stance chord {chord} exceeds the reach {reach}"
    );
    assert!(
        last.hip.y >= ready - 0.5,
        "the hip never rises above the mutual ready height: {} vs {ready}",
        last.hip.y
    );
    assert!(
        last.hip.y <= ready + 10.0,
        "the hip is only pulled down by the reach clamp: {} vs {ready}",
        last.hip.y
    );
}

#[test]
fn an_over_reached_stance_pin_lowers_the_hip_into_reach() {
    // A planted foot measured far from the hip (a stretched entry stance): the
    // driver's hip feasibility clamp must bring the hip down until the stance
    // chord is inside the leg's reach.
    let cfg = cfg0();
    let reach = LowerBodyConfig::default().thigh_len + LowerBodyConfig::default().calf_len;
    let mut a = Frame2d::default();
    a.feet = [[0.0, 0.9]; 2];
    let clip = Arc::new(Anim2d {
        name: "hold".into(),
        source: "test".into(),
        fps: 10.0,
        frames: vec![a, a],
        events: Vec::new(),
    });
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-100.0, -48.0), Vec2::new(39.5, -48.0)],
        [true, true],
        0.0,
        Vec2::ZERO,
    );
    let mut c = MocapCtrl::new(clip, &LowerBodyConfig::default());
    let mut out = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
    for _ in 0..40 {
        out = c.step(&Command::mocap_clip(), &f, &cfg, 1.0 / 90.0, 1.0);
    }
    for (i, foot) in [out.pose.left_foot, out.pose.right_foot]
        .into_iter()
        .enumerate()
    {
        assert!(foot.stance, "foot {i} is a stance pin");
        let chord = (foot.pos - out.pose.hip).length();
        assert!(
            chord <= reach + 0.5,
            "leg {i} chord {chord} exceeds the reach {reach}"
        );
    }
    assert!(
        out.pose.hip.y > f.hip.y + 1.0,
        "the hip must come down to stay in reach: {} vs entry {}",
        out.pose.hip.y,
        f.hip.y
    );
}

#[test]
fn the_hip_height_slew_limits_a_landing_step() {
    let cfg = cfg0();
    let outs = run_stride(&cfg);
    let max_step = 320.0 / 90.0 + 1e-3;
    for w in outs.windows(2) {
        let dy = (w[1].pose.hip.y - w[0].pose.hip.y).abs();
        assert!(
            dy <= max_step,
            "hip y stepped {dy} px in one tick (max {max_step})"
        );
    }
}

#[test]
fn a_clip_stance_foot_gets_the_stiff_strut_only_with_measured_contact() {
    let cfg = cfg0();
    let f = fiction(
        Vec2::new(0.0, -140.0),
        [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
        [false, false],
        0.0,
        Vec2::ZERO,
    );
    let mut c = MocapCtrl::new(clip(), &LowerBodyConfig::default());
    let out = c.step(&Command::mocap_clip(), &f, &cfg, 1e-4, 1.0);
    assert!(
        !out.pose.left_foot.stance && !out.pose.right_foot.stance,
        "clip stance without measured contact must stay on the idle strut"
    );

    let mut with_ccd = f;
    with_ccd.feet_guarded = [true, false];
    let mut c = MocapCtrl::new(clip(), &LowerBodyConfig::default());
    let out = c.step(&Command::mocap_clip(), &with_ccd, &cfg, 1e-4, 1.0);
    assert!(
        out.pose.left_foot.stance,
        "a CCD contact hit activates the strut"
    );
    assert!(
        !out.pose.right_foot.stance,
        "no contact keeps the other side idle"
    );
}
