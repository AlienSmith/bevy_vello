//! End-to-end tests on a small SYNTHETIC skeleton (never the CMU data).
//!
//! Layout (BVH units, Y-up, actor faces +Z, left is +X): each leg is 5 + 5 = 10
//! long, pelvis to neck is 2 + 6 = 8 above the hips via the Spine, arms are
//! 3 + 3 = 6 long hanging down from shoulders 8 above the hips.

use super::*;

const HIER: &str = "HIERARCHY
ROOT Hips
{
 OFFSET 0 0 0
 CHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation Xrotation
 JOINT LeftUpLeg
 {
  OFFSET 3 0 0
  CHANNELS 3 Zrotation Yrotation Xrotation
  JOINT LeftLeg
  {
   OFFSET 0 -5 0
   CHANNELS 3 Zrotation Yrotation Xrotation
   JOINT LeftFoot
   {
    OFFSET 0 -5 0
    CHANNELS 3 Zrotation Yrotation Xrotation
    End Site
    {
     OFFSET 0 0 1
    }
   }
  }
 }
 JOINT RightUpLeg
 {
  OFFSET -3 0 0
  CHANNELS 3 Zrotation Yrotation Xrotation
  JOINT RightLeg
  {
   OFFSET 0 -5 0
   CHANNELS 3 Zrotation Yrotation Xrotation
   JOINT RightFoot
   {
    OFFSET 0 -5 0
    CHANNELS 3 Zrotation Yrotation Xrotation
    End Site
    {
     OFFSET 0 0 1
    }
   }
  }
 }
 JOINT Spine
 {
  OFFSET 0 2 0
  CHANNELS 3 Zrotation Yrotation Xrotation
  JOINT Neck
  {
   OFFSET 0 6 0
   CHANNELS 3 Zrotation Yrotation Xrotation
   End Site
   {
    OFFSET 0 2 0
   }
  }
  JOINT LeftArm
  {
   OFFSET 4 6 0
   CHANNELS 3 Zrotation Yrotation Xrotation
   JOINT LeftForeArm
   {
    OFFSET 0 -3 0
    CHANNELS 3 Zrotation Yrotation Xrotation
    JOINT LeftHand
    {
     OFFSET 0 -3 0
     CHANNELS 3 Zrotation Yrotation Xrotation
     End Site
     {
      OFFSET 0 -1 0
     }
    }
   }
  }
  JOINT RightArm
  {
   OFFSET -4 6 0
   CHANNELS 3 Zrotation Yrotation Xrotation
   JOINT RightForeArm
   {
    OFFSET 0 -3 0
    CHANNELS 3 Zrotation Yrotation Xrotation
    JOINT RightHand
    {
     OFFSET 0 -3 0
     CHANNELS 3 Zrotation Yrotation Xrotation
     End Site
     {
      OFFSET 0 -1 0
     }
    }
   }
  }
 }
}
";

/// Joint order in `HIER` (channel blocks: Hips 6, the rest 3 each).
const JOINTS: [&str; 15] = [
    "Hips", "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot", "Spine",
    "Neck", "LeftArm", "LeftForeArm", "LeftHand", "RightArm", "RightForeArm", "RightHand",
];

/// Channel index of `joint`'s rotation `axis` (0 = Z, 1 = Y, 2 = X, the file order).
fn ch(joint: &str, axis: usize) -> usize {
    let j = JOINTS.iter().position(|n| *n == joint).unwrap();
    if j == 0 {
        3 + axis
    } else {
        6 + (j - 1) * 3 + axis
    }
}

fn bvh(frames: &[Vec<(usize, f32)>]) -> String {
    let n = 6 + 14 * 3;
    let mut s = String::from(HIER);
    s.push_str(&format!(
        "MOTION\nFrames: {}\nFrame Time: 0.0083333\n",
        frames.len() + 1
    ));
    // Frame 0 is the T-pose the converter skips: make it obviously different.
    let mut t = vec![0.0f32; n];
    t[ch("Hips", 1)] = 123.0;
    s.push_str(&t.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(" "));
    s.push('\n');
    for f in frames {
        let mut v = vec![0.0f32; n];
        for (i, x) in f {
            v[*i] = *x;
        }
        s.push_str(&v.iter().map(|v| v.to_string()).collect::<Vec<_>>().join(" "));
        s.push('\n');
    }
    s
}

fn opts() -> ConvertOpts {
    ConvertOpts {
        process: ProcessOpts {
            smooth_sigma_s: 0.0,
            fps: 120.0,
            ..Default::default()
        },
        ..Default::default()
    }
}

fn approx(a: f32, b: f32, tol: f32) -> bool {
    (a - b).abs() < tol
}

#[test]
fn a_standing_pose_has_straight_legs_and_no_lean() {
    let a = convert(&bvh(&[vec![], vec![]]), &opts()).unwrap();
    let f = a.frames[0];
    assert!(approx(f.lean, 0.0, 1e-4), "lean {}", f.lean);
    for i in 0..2 {
        assert!(approx(f.feet[i][0], 0.0, 1e-4), "{:?}", f.feet);
        assert!(approx(f.feet[i][1], 1.0, 1e-4), "{:?}", f.feet);
    }
    // shoulders 8 above the hips over a leg of 10
    assert!(approx(f.shoulder[1], -0.8, 1e-4), "{:?}", f.shoulder);
    assert!(f.quality > 0.99);
    // The skipped T-pose must not leak in (it yaws the root 123 degrees).
    assert_eq!(a.frames.len(), 2);
}

#[test]
fn yawing_the_whole_actor_does_not_change_the_side_view() {
    let plain = convert(&bvh(&[vec![]]), &opts()).unwrap();
    let yawed = convert(&bvh(&[vec![(ch("Hips", 1), 90.0)]]), &opts()).unwrap();
    let (a, b) = (plain.frames[0], yawed.frames[0]);
    for i in 0..2 {
        assert!(approx(a.feet[i][0], b.feet[i][0], 1e-3), "{:?} {:?}", a.feet, b.feet);
        assert!(approx(a.feet[i][1], b.feet[i][1], 1e-3));
    }
    assert!(approx(a.lean, b.lean, 1e-3));
}

#[test]
fn leaning_forward_is_a_positive_lean() {
    // Spine pitched +20 degrees about X tips the neck toward +Z (forward).
    let a = convert(&bvh(&[vec![(ch("Spine", 2), 20.0)]]), &opts()).unwrap();
    let r = 20.0f32.to_radians();
    let want = (6.0 * r.sin()).atan2(2.0 + 6.0 * r.cos());
    assert!(a.frames[0].lean > 0.0);
    assert!(approx(a.frames[0].lean, want, 1e-3), "{} vs {want}", a.frames[0].lean);
}

#[test]
fn a_forward_foot_has_positive_x_and_a_shorter_chord() {
    // Left leg swung forward 45 degrees (Xrotation -45 on LeftUpLeg).
    let a = convert(&bvh(&[vec![(ch("LeftUpLeg", 2), -45.0)]]), &opts()).unwrap();
    let f = a.frames[0];
    assert!(f.feet[0][0] > 0.4, "foot not forward: {:?}", f.feet);
    assert!(f.feet[0][1] < 1.0 && f.feet[0][1] > 0.5);
    // The other leg is untouched.
    assert!(approx(f.feet[1][1], 1.0, 1e-4));
}

#[test]
fn the_view_side_picks_which_limb_is_index_zero() {
    let b = bvh(&[vec![(ch("LeftUpLeg", 2), -45.0)]]);
    let mut o = opts();
    o.project.side = ViewSide::Left;
    let left = convert(&b, &o).unwrap().frames[0];
    o.project.side = ViewSide::Right;
    let right = convert(&b, &o).unwrap().frames[0];
    assert!(left.feet[0][0] > 0.4 && right.feet[1][0] > 0.4);
    assert!(approx(left.feet[1][0], 0.0, 1e-3) && approx(right.feet[0][0], 0.0, 1e-3));
}

#[test]
fn a_raised_hand_points_up_and_forward_in_arm_lengths() {
    // Left shoulder pitched +90 about X: the arm that hung down now points
    // along +Z (forward). Hand offset from the shoulder is then (1, 0).
    let a = convert(&bvh(&[vec![(ch("LeftArm", 2), -90.0)]]), &opts()).unwrap();
    let h = a.frames[0].hands[0];
    assert!(approx(h[0], 1.0, 1e-3) && approx(h[1], 0.0, 1e-3), "{h:?}");
}

#[test]
fn quality_drops_when_a_limb_points_out_of_the_view_plane() {
    // Swing the left arm out sideways 90 degrees (Zrotation): it lies along the
    // lateral axis, fully out of the side-view plane.
    let flat = convert(&bvh(&[vec![]]), &opts()).unwrap().frames[0].quality;
    let wide = convert(&bvh(&[vec![(ch("LeftArm", 0), 90.0)]]), &opts()).unwrap().frames[0].quality;
    assert!(wide < flat - 0.1, "flat {flat} wide {wide}");
}

#[test]
fn convert_reports_a_missing_joint() {
    let e = convert(crate::bvh::tests::TINY, &opts()).unwrap_err();
    assert!(e.contains("LeftUpLeg"), "{e}");
}

#[test]
fn a_heading_window_follows_the_trim_window() {
    // First half yawed 90 degrees, second half not. With ClipMean over only the
    // second half, the pose there is the unyawed one.
    let mut frames = Vec::new();
    for i in 0..40 {
        if i < 20 {
            frames.push(vec![(ch("Hips", 1), 90.0), (ch("LeftUpLeg", 2), -45.0)]);
        } else {
            frames.push(vec![(ch("LeftUpLeg", 2), -45.0)]);
        }
    }
    let mut o = opts();
    o.project.facing = Facing::ClipMean;
    o.process.start = Some(25.0 / 120.0);
    let a = convert(&bvh(&frames), &o).unwrap();
    assert!(a.frames[0].feet[0][0] > 0.4, "{:?}", a.frames[0].feet);
}

#[test]
fn a_foreshortened_limb_gets_its_length_back_only_when_mostly_in_plane() {
    // Leg swung out sideways by 30 degrees (Zrotation): still mostly in-plane,
    // so the chord keeps close to the true length (the straight leg, 1.0), not
    // the foreshortened cos(30) = 0.87 projection... no, sideways IS out of the
    // side plane: the projected chord would be 0.87 and r = 0.87 >= 0.8 restores it.
    let mild = convert(&bvh(&[vec![(ch("LeftUpLeg", 0), 30.0)]]), &opts()).unwrap().frames[0];
    let mild_len = (mild.feet[0][0].powi(2) + mild.feet[0][1].powi(2)).sqrt();
    assert!(mild_len > 0.97, "mild sideways swing should keep the leg length, got {mild_len}");
    // 75 degrees sideways: mostly out of plane, the projection is kept short.
    let wide = convert(&bvh(&[vec![(ch("LeftUpLeg", 0), 75.0)]]), &opts()).unwrap().frames[0];
    let wide_len = (wide.feet[0][0].powi(2) + wide.feet[0][1].powi(2)).sqrt();
    assert!(wide_len < 0.6, "mostly out-of-plane leg must not be stretched, got {wide_len}");
}
