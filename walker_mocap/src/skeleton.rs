//! Forward kinematics: BVH channels to 3D joint positions per frame.
//!
//! Rotation order follows the file: for `CHANNELS 3 Zrotation Yrotation Xrotation`
//! the local rotation is `Rz · Ry · Rx` applied to column vectors (the first
//! listed channel is the outermost). Angles are degrees, right-handed.

use crate::bvh::{Bvh, Channel};

type M3 = [[f32; 3]; 3];
const I3: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

fn mul(a: &M3, b: &M3) -> M3 {
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    o
}

fn mulv(a: &M3, v: [f32; 3]) -> [f32; 3] {
    [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]
}

fn rot_x(deg: f32) -> M3 {
    let (s, c) = deg.to_radians().sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}
fn rot_y(deg: f32) -> M3 {
    let (s, c) = deg.to_radians().sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}
fn rot_z(deg: f32) -> M3 {
    let (s, c) = deg.to_radians().sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// Joint positions over time.
#[derive(Debug, Clone)]
pub struct Motion3d {
    pub names: Vec<String>,
    /// Seconds per frame.
    pub dt: f32,
    /// `frames[f][j]` is joint `j`'s world position (BVH units, Y-up).
    pub frames: Vec<Vec<[f32; 3]>>,
}

/// World positions of every joint for one frame's channel values.
pub fn pose_positions(bvh: &Bvh, values: &[f32]) -> Vec<[f32; 3]> {
    let n = bvh.joints.len();
    let mut pos = vec![[0.0f32; 3]; n];
    let mut rot = vec![I3; n];
    for (i, j) in bvh.joints.iter().enumerate() {
        let mut t = [0.0f32; 3];
        let mut r = I3;
        for (k, ch) in j.channels.iter().enumerate() {
            let v = values.get(j.first_channel + k).copied().unwrap_or(0.0);
            match ch {
                Channel::Xpos => t[0] += v,
                Channel::Ypos => t[1] += v,
                Channel::Zpos => t[2] += v,
                Channel::Xrot => r = mul(&r, &rot_x(v)),
                Channel::Yrot => r = mul(&r, &rot_y(v)),
                Channel::Zrot => r = mul(&r, &rot_z(v)),
            }
        }
        let local = [
            j.offset[0] + t[0],
            j.offset[1] + t[1],
            j.offset[2] + t[2],
        ];
        match j.parent {
            Some(p) => {
                let d = mulv(&rot[p], local);
                pos[i] = [pos[p][0] + d[0], pos[p][1] + d[1], pos[p][2] + d[2]];
                rot[i] = mul(&rot[p], &r);
            }
            None => {
                pos[i] = local;
                rot[i] = r;
            }
        }
    }
    pos
}

/// Run FK over the whole clip. `skip_first` drops frame 0 (the CMU BVH files
/// have a T-pose prepended there).
pub fn forward_kinematics(bvh: &Bvh, skip_first: bool) -> Motion3d {
    let start = usize::from(skip_first && bvh.frames.len() > 1);
    Motion3d {
        names: bvh.joints.iter().map(|j| j.name.clone()).collect(),
        dt: bvh.frame_time,
        frames: bvh.frames[start..]
            .iter()
            .map(|f| pose_positions(bvh, f))
            .collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bvh::parse;

    #[test]
    fn a_zero_pose_places_joints_at_summed_offsets() {
        let b = parse(crate::bvh::tests::TINY).unwrap();
        let p = pose_positions(&b, &b.frames[0]);
        assert_eq!(p[0], [0.0, 0.0, 0.0]);
        assert_eq!(p[1], [0.0, 10.0, 0.0]);
    }

    #[test]
    fn x_rotation_tips_up_toward_plus_z() {
        // Spine child at +10 up; Xrotation +30 on the Spine joint does not move
        // the Spine itself, but would swing its children. Use the root instead:
        // an Xrotation of +90 on the root rotates the child (0,10,0) to (0,0,10).
        let b = parse(crate::bvh::tests::TINY).unwrap();
        let mut v = b.frames[0].clone();
        v[5] = 90.0; // root Xrotation (last of its six channels)
        let p = pose_positions(&b, &v);
        assert!((p[1][1]).abs() < 1e-4 && (p[1][2] - 10.0).abs() < 1e-4, "{:?}", p[1]);
    }

    #[test]
    fn root_translation_moves_everything() {
        let b = parse(crate::bvh::tests::TINY).unwrap();
        let p = pose_positions(&b, &b.frames[1]);
        assert_eq!(p[0], [1.0, 2.0, 3.0]);
        assert_eq!(p[1], [1.0, 12.0, 3.0]);
    }

    #[test]
    fn skip_first_drops_the_t_pose() {
        let b = parse(crate::bvh::tests::TINY).unwrap();
        assert_eq!(forward_kinematics(&b, true).frames.len(), 1);
        assert_eq!(forward_kinematics(&b, false).frames.len(), 2);
    }
}
