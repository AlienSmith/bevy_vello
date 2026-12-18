//! **Mocap to 2D skeleton animation**, pure and standalone (no Bevy, no ECS).
//!
//! Pipeline: [`bvh::parse`] → [`skeleton::forward_kinematics`] →
//! [`project::project`] (orthographic side view) → [`retarget::retarget`]
//! (proportion-free [`Frame2d`]s) → [`process::process`] (smooth, trim, resample,
//! retime, exaggerate, mirror, clamp) → [`Anim2d`].
//!
//! The output type is rig-independent: every length is in *source limb lengths*,
//! so one clip fits any rig; the player multiplies by its own limb lengths
//! ([`Frame2d::scaled`]). The animation does not have to be physically accurate;
//! the game drives the body with targets, so this is a visual reference.
//!
//! Frame: Vello **y-down**, character faces **+x**.

pub mod anim;
pub mod bvh;
pub mod events;
pub mod process;
pub mod project;
pub mod retarget;
pub mod skeleton;

pub use anim::{Anim2d, Event, EventKind, Frame2d, Rig, ScaledFrame};
pub use process::ProcessOpts;
pub use project::{Facing, HandFilter, ProjectOpts, ViewSide};

/// Everything the converter needs besides the BVH text.
#[derive(Debug, Clone)]
pub struct ConvertOpts {
    pub project: ProjectOpts,
    pub process: ProcessOpts,
    pub name: String,
}

impl Default for ConvertOpts {
    fn default() -> Self {
        Self {
            project: ProjectOpts {
                side: ViewSide::Left,
                facing: Facing::PerFrame,
                window: None,
                hand_filter: HandFilter::default(),
            },
            process: ProcessOpts::default(),
            name: String::new(),
        }
    }
}

/// BVH text to a finished [`Anim2d`].
pub fn convert(text: &str, opts: &ConvertOpts) -> Result<Anim2d, String> {
    let bvh = bvh::parse(text)?;
    let motion = skeleton::forward_kinematics(&bvh, true);
    if motion.frames.is_empty() {
        return Err("no frames after skipping the T-pose".into());
    }
    let mut popts = opts.project;
    // The facing window follows the trim window, so a throw's heading comes from
    // the throw and not from the whole file.
    if popts.window.is_none() {
        let dt = motion.dt;
        if opts.process.start.is_some() || opts.process.end.is_some() {
            let n = motion.frames.len();
            let a = opts.process.start.map_or(0, |s| (s / dt).round().max(0.0) as usize);
            let b = opts.process.end.map_or(n - 1, |e| (e / dt).round().max(0.0) as usize);
            popts.window = Some((a.min(n - 1), b.min(n - 1)));
        }
    }
    let projected = project::project(&motion, &popts)?;
    let frames = retarget::retarget(&projected);
    let mut anim = process::process(&frames, projected.dt, &opts.process);
    anim.name = opts.name.clone();
    Ok(anim)
}

#[cfg(test)]
mod tests;
