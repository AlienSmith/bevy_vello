//! **The walk controller's two exits** — the step-off to the fall and the
//! hand-over to the standalone jump.
//!
//! Neither exit reads the stride plan or the pose grade. They look at the
//! measured body ([`Fiction`]), the command and the terrain grid, and say
//! whether the gait should stop owning the body:
//!
//! - **cliff**: the terrain shows a lip in the travel direction and the hip has
//!   walked [`CLIFF_HANDOFF_MARGIN`] px past it, so the body is committed to
//!   the drop and the fall controller takes it (it tucks both feet under the
//!   hip). The same scan hands the walk law the plant LIMIT (`lip`), a terrain
//!   fact the law must not plant across.
//! - **jump**: a jump intent arrived (the machine arms it on the rising edge)
//!   and the body is aligned over a stance foot (or has waited long enough);
//!   the machine then swaps to the standalone jump.

use crate::observe::Fiction;

use super::super::command::LocoMode;
use super::super::output::Handoff;

/// How far past a cliff lip (in the travel direction) the hip must travel
/// before the walk hands the body to the fall controller, px. The margin keeps
/// the body committed to the drop before the tuck takes over and gives the
/// handover one tick of slack (~7 ticks at 120 px/s).
const CLIFF_HANDOFF_MARGIN: f32 = 10.0;

/// The walk-off exit for one tick.
pub(super) struct CliffExit {
    /// World x of the lip in the travel direction, if the grid sees one. The
    /// placement law may not plant past it.
    pub lip: Option<f32>,
    /// The hand-over request once the hip is past the lip.
    pub handoff: Option<Handoff>,
}

/// Scan for a cliff lip in `travel_sign` and decide whether the body has
/// crossed it.
pub(super) fn cliff_exit(
    terrain: &crate::terrain_grid::TerrainGrid,
    hip_x: f32,
    travel_sign: f32,
    grounded: bool,
    drop_min: f32,
) -> CliffExit {
    let lip = terrain.cliff_lip_ahead(
        hip_x,
        travel_sign,
        drop_min,
        CLIFF_HANDOFF_MARGIN + crate::terrain_grid::GRID_SPACING,
    );
    let handoff = lip.and_then(|lip| {
        ((hip_x - lip) * travel_sign >= CLIFF_HANDOFF_MARGIN).then_some(Handoff {
            mode: LocoMode::Airborne,
            stepping_off: grounded,
        })
    });
    CliffExit { lip, handoff }
}

/// A stance foot within this x-distance (px) of the hip counts as "under the
/// hip"; the machine only hands the body to the jump then.
///
/// This was **6 px**, and that number was calibrated to the old broken walk: the
/// t≈2.2 s stall parked the hip *exactly* over the pinned foot every cycle, so
/// the handoff could only ever fire in double support (`gait == (0,0)`). Once
/// the height law was fixed (`plans/walk-2.5s-stall-findings.md`) the hip leads
/// its stance foot by ~26 px in steady cruise (up to ~68 px at the end of a
/// stance), so the 6 px window was never entered and the jump stopped firing
/// entirely (measured min |dx| 34.4 px against the old 0.4 px).
///
/// 40 px is the gait's real half-stride: the foot is still inside the leg's
/// horizontal working envelope at the walking depth (`sqrt(110² − 88²) ≈ 66`,
/// 0.9 of it ≈ 59), so the stance leg is loaded and a leg extension launches
/// the body plausibly instead of kicking sideways.
const JUMP_ALIGN_TOL: f32 = 40.0;

/// Longest a jump intent may sit ARMED without ever finding an aligned foot
/// before the machine hands over anyway, seconds.
///
/// The alignment wait is a *quality* gate, not a functional one:
/// [`SimpleJumpCtrl`](super::super::jump_gait::SimpleJumpCtrl) seeds each foot's
/// offset from the measured hip and extends the stance leg along that offset,
/// so it does not need the foot under the hip to work — only to launch nicely.
/// Making the handoff depend on it indefinitely leaves a held jump intent
/// silently doing nothing whenever the gait never offers an aligned foot, which
/// is exactly what happened when the stall (the old alignment source) was
/// fixed. Two step cycles is long enough to prefer a clean launch and short
/// enough that a jump always happens.
const JUMP_ALIGN_WAIT_MAX: f32 = 1.0;

/// True when a TOUCHING foot sits under the hip inside the stance envelope —
/// the clean launch base the jump wants. The gait keeps stepping until this
/// holds (or [`JUMP_ALIGN_WAIT_MAX`] hands over anyway).
fn jump_aligned(fiction: &Fiction) -> bool {
    fiction
        .feet
        .iter()
        .any(|f| f.touching && (f.pos.x - fiction.hip.x).abs() <= JUMP_ALIGN_TOL)
}

/// The jump-intent latch: arms on a rising edge, waits for alignment (bounded
/// by [`JUMP_ALIGN_WAIT_MAX`]) and is consumed by the hand-over so a held key
/// does not re-trigger after landing.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct JumpExit {
    /// A jump intent was seen on a rising edge and is waiting for the hip to be
    /// aligned over a stance foot. While armed the gait keeps running; the
    /// hand-over to [`LocoMode::SimpleJump`] consumes it.
    armed: bool,
    /// Seconds the current armed intent has been waiting for alignment.
    wait: f32,
    /// Previous tick's jump intent (rising-edge detect).
    prev: bool,
}

impl JumpExit {
    /// Advance the intent state for this tick; `true` = hand the body to the
    /// standalone jump now.
    pub(crate) fn tick(&mut self, intent: bool, fiction: &Fiction, dt: f32) -> bool {
        if intent && !self.prev {
            self.armed = true;
            self.wait = 0.0;
        }
        if !intent {
            self.armed = false;
            self.wait = 0.0;
        }
        if self.armed {
            self.wait += dt.max(0.0);
        }
        self.prev = intent;
        // Prefer an aligned launch, but never wait forever: `SimpleJumpCtrl`
        // can launch from any stance offset, so a groomed base is a bonus, not
        // a requirement (see `JUMP_ALIGN_WAIT_MAX`).
        self.armed && (jump_aligned(fiction) || self.wait >= JUMP_ALIGN_WAIT_MAX)
    }

    /// The hand-over happened: consume the armed intent.
    pub(crate) fn consume(&mut self) {
        self.armed = false;
    }
}
