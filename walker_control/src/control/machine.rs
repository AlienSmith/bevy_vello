use walker_math::LowerBodyConfig;

use crate::observe::Fiction;

use super::airborne::AirborneCtrl;
use super::boost::BoostStartCtrl;
use super::command::{Command, LocoMode};
use super::config::ControlConfig;
use super::hop::HopCtrl;
use super::jump_gait::SimpleJumpCtrl;
use super::output::ControlOut;
use super::recover::RecoverCtrl;
use super::standing::StandingCtrl;
use super::step::Step;
use super::walk::WalkingCtrl;

/// The four controllers, one shared slot (the component field is this enum).
#[derive(Debug, Clone)]
pub enum Controller {
    Standing(StandingCtrl),
    Walking(WalkingCtrl),
    /// The standalone kinematic walker (2× foot law). Selected for move commands
    /// when [`LowerBodyConfig::kinematic`] is on; reports [`LocoMode::Walking`].
    Kinematic(crate::kinematic::KinematicWalkCtrl),
    BoostStart(BoostStartCtrl),
    Jump(HopCtrl),
    /// The learned policy behind the same seam (`plans/ppo-learned-walker.md`).
    Learned(crate::learned::LearnedCtrl),
    /// The hand-rolled jump stroke — the authored expert for the jump intent
    /// (the `Jumping` mode; only reachable when `use_learned` is off).
    Jumping(crate::jump::JumpCtrl),
    /// The standalone simple jump, fully decoupled from the gait.
    SimpleJump(SimpleJumpCtrl),
    /// The ballistic fall between losing the ground and finding it again —
    /// entered from the gait when no foot touches. Hands back on the first
    /// grounded tick (`plans/` and `airborne.rs` for the contract).
    Airborne(AirborneCtrl),
    /// The **jump residual** — a PPO policy correcting the authored expert in
    /// the polar action space (`plans/jump-ppo-residual-polar-action.md`). Only
    /// built when a residual policy is injected (`WalkerConfig::jump_residual`).
    JumpResidual(crate::jump_residual::JumpResidual),
    /// A mocap action played through the pose seam
    /// ([`MocapActionCtrl`](super::mocap::MocapActionCtrl): the plain clip, the
    /// pick or the pitch). Built by `control_stage` (it needs the clip and the
    /// launch kind); `for_mode` has none.
    Mocap(super::mocap::MocapActionCtrl),
    /// The recovery to the mutual pose ([`RecoverCtrl`](super::RecoverCtrl)):
    /// one support-preserving step at a time after a clip that ended elsewhere.
    Recover(RecoverCtrl),
}

impl Controller {
    /// Build the controller for a mode. `lower` supplies the gait config;
    /// `learned` is the policy slot used for [`LocoMode::Learned`]. A `None`
    /// with a `Learned` request is a wiring bug, so it falls back to Standing
    /// rather than inventing a net.
    pub fn for_mode(
        mode: LocoMode,
        lower: &LowerBodyConfig,
        learned: Option<crate::learned::LearnedCtrl>,
    ) -> Self {
        match mode {
            LocoMode::Standing => Controller::Standing(StandingCtrl::new(lower)),
            LocoMode::Walking => {
                if lower.kinematic {
                    Controller::Kinematic(crate::kinematic::KinematicWalkCtrl::new(lower))
                } else {
                    Controller::Walking(WalkingCtrl::new(lower))
                }
            }
            LocoMode::BoostStart => Controller::BoostStart(BoostStartCtrl::new(lower)),
            LocoMode::Jump => Controller::Jump(HopCtrl::new(lower)),
            LocoMode::Learned => match learned {
                Some(c) => Controller::Learned(c),
                None => Controller::Standing(StandingCtrl::new(lower)),
            },
            LocoMode::Jumping => Controller::Jumping(crate::jump::JumpCtrl::new(lower)),
            LocoMode::SimpleJump => Controller::SimpleJump(SimpleJumpCtrl::new(lower)),
            // Entered from the gait, which supplies its pose through
            // `controller_stage`'s `AirborneCtrl::from_pose`. A bare
            // `for_mode` (no previous pose) latches from the measured feet.
            LocoMode::Airborne => Controller::Airborne(AirborneCtrl::default_from_lower()),
            // No clip available here: stand. `control_stage` builds the real one.
            LocoMode::Mocap => Controller::Standing(StandingCtrl::new(lower)),
            LocoMode::Recover => Controller::Recover(RecoverCtrl::new(lower)),
        }
    }

    /// Dispatch through the enum; one tick of control.
    #[allow(clippy::too_many_arguments)]
    pub fn step(
        &mut self,
        cmd: &Command,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
        facing: f32,
    ) -> ControlOut {
        match self {
            Controller::Standing(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Walking(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Kinematic(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::BoostStart(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Jump(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Learned(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Jumping(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::SimpleJump(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Airborne(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::JumpResidual(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Mocap(c) => c.step(cmd, fiction, cfg, dt, facing),
            Controller::Recover(c) => c.step(cmd, fiction, cfg, dt, facing),
        }
    }

    pub fn mode(&self) -> LocoMode {
        match self {
            Controller::Standing(c) => c.mode(),
            Controller::Walking(c) => c.mode(),
            Controller::Kinematic(c) => c.mode(),
            Controller::BoostStart(c) => c.mode(),
            Controller::Jump(c) => c.mode(),
            Controller::Learned(c) => c.mode(),
            Controller::Jumping(c) => c.mode(),
            Controller::SimpleJump(c) => c.mode(),
            Controller::Airborne(c) => c.mode(),
            Controller::JumpResidual(c) => c.mode(),
            Controller::Mocap(c) => c.mode(),
            Controller::Recover(c) => c.mode(),
        }
    }

    /// Hand the training harness this tick's recorded policy step
    /// ([`crate::learned::LastStep`]) — the observation, sampled action, its
    /// log-prob and the critic value. `None` from any non-learned controller.
    /// The harness closes the transition with the reward/done it computes from
    /// the *next* fiction (plan §4: controller reports, harness collects).
    pub fn take_last(&mut self) -> Option<crate::learned::LastStep> {
        match self {
            Controller::Learned(c) => c.take_last(),
            Controller::JumpResidual(c) => c.take_last(),
            _ => None,
        }
    }

    /// Whether the active jump controller has **completed a landing**: the
    /// authored absorb played out and the body then held a stable grounded
    /// stance for `ControlConfig::jump_land_hold`. `None` from any non-jump
    /// controller, so a harness can tell "no landing concept" from "not yet
    /// landed". Used to end a jump episode on a real landing, not on touchdown.
    pub fn landing_complete(&self, cfg: &ControlConfig) -> Option<bool> {
        match self {
            // Only the authored stroke (`jump::JumpCtrl`) and its residual have
            // a landing window; the legacy `control::HopCtrl` does not.
            Controller::Jumping(c) => Some(c.landing_complete(cfg)),
            Controller::JumpResidual(c) => Some(c.landing_complete(cfg)),
            _ => None,
        }
    }

    /// Whether the landing **grace window** is still open (touchdown → hold
    /// elapsed). The harness keeps the fall gate silent during it, so a body
    /// that is folding/wobbling on impact is not cut down before it can land.
    /// `None` from any non-jump controller.
    pub fn landing_window_open(&self, cfg: &ControlConfig) -> Option<bool> {
        match self {
            Controller::Jumping(c) => Some(c.landing_window_open(cfg)),
            Controller::JumpResidual(c) => Some(c.landing_window_open(cfg)),
            _ => None,
        }
    }

    /// Whether the active jump controller has closed its authored **launch
    /// window** (the power stroke was released and the stroke is now in Flight
    /// or Land). `None` from any non-jump controller. The jump reward consumes
    /// this for the §3 launch-missed termination:
    /// [`crate::jump::JumpCtrl::launch_window_over`].
    pub fn launch_window_over(&self) -> Option<bool> {
        match self {
            Controller::Jumping(c) => Some(c.launch_window_over()),
            Controller::JumpResidual(c) => Some(c.launch_window_over()),
            _ => None,
        }
    }

    /// Whether the active standalone jump has landed and should hand control
    /// back to the gait (`true` only for [`Controller::SimpleJump`] after its
    /// landing event; `false` for every other controller).
    pub fn jump_finished(&self) -> bool {
        match self {
            Controller::SimpleJump(c) => c.done(),
            _ => false,
        }
    }

    /// Whether the active fall has touched down and should hand the body back to
    /// the gait (`true` only for [`Controller::Airborne`]). The machine's
    /// `Airborne` arm already returns to `Walking` on a grounded tick; this is
    /// the belt for the case where the mode is released some other way and
    /// `control_stage` has to decide synchronously.
    pub fn airborne_finished(&self) -> bool {
        match self {
            Controller::Airborne(c) => c.finished(),
            _ => false,
        }
    }

    /// The mocap clip's events that fired on the latest step (empty for every
    /// other controller). Each is returned once.
    pub fn take_mocap_events(&mut self) -> Vec<walker_mocap::Event> {
        match self {
            Controller::Mocap(c) => c.take_events(),
            _ => Vec::new(),
        }
    }

    /// Whether the mocap clip has played out and the body should be handed back
    /// (`true` only for [`Controller::Mocap`]).
    pub fn mocap_finished(&self) -> bool {
        match self {
            Controller::Mocap(c) => c.done(),
            _ => false,
        }
    }

    /// Whether the recovery reached the mutual pose (or its bound) and the body
    /// should be handed back (`true` only for [`Controller::Recover`]).
    pub fn recover_finished(&self) -> bool {
        match self {
            Controller::Recover(c) => c.done(),
            _ => false,
        }
    }

    /// When the standalone jump wants its stance foot un-guarded this tick,
    /// returns that leg index (`0` = left, `1` = right). `None` for every other
    /// controller or when the guard should stay on.
    pub fn jump_guard_disabled(&self) -> Option<usize> {
        match self {
            Controller::SimpleJump(c) if c.guard_disabled() => Some(c.stance_leg()),
            _ => None,
        }
    }
}

impl Default for Controller {
    fn default() -> Self {
        Controller::Standing(StandingCtrl::new(&LowerBodyConfig::default()))
    }
}

// ---------------------------------------------------------------------------
// State machine: decides only WHICH controller runs
// ---------------------------------------------------------------------------

/// The mode machine. It owns no gait state — only the current mode and how
/// long it has held; it reads nothing but the command and the fiction.
///
/// Three states, one per controller:
///
/// ```text
///               move + boost flag
///  Standing ────────────────────────► BoostStart
///    ▲  ▲                                  │  boost flag dropped
///    │  │  command ended (None / stop)     │  (plain move still held)
///    │  │                                  ▼
///    │  └──────────── Walking ◄───────── (leaned stance → gait)
///    │                 ▲   │
///    └─────────────────┘   └── command ended → Standing
///               plain move (no boost) goes Standing → Walking directly
/// ```
///
/// The boost exit is **event-driven, and scheduled**: the launch holds while
/// the `boost` flag is set AND the launch's own schedule has not played out
/// (squash `boost_crouch_ts`, then push `boost_kick_ts`) AND the DCM has not
/// yet reached the gathered front foot ([`boost_handover_due`]). Once all three
/// hold, the handover fires the instant ξ crosses the frontmost foot — the very
/// condition WalkingCtrl's own first `dcm_crossed` liftoff waits for — so the
/// gait opens with a step in place. A timer handover (the old cell-end release)
/// overshoots: the gather sweeps the foot *past* ξ, storing a gap the first step
/// must spend as a giant leap (measured v_filt ran to 220 px/s against a 120
/// command, past the reach envelope). A plain `move` cell (flag drop) still
/// releases as a fallback when the event never fires. Command end — `None`, or a
/// signed speed under [`ControlConfig::move_threshold`] — always returns to
/// Standing from any mode.
///
/// The schedule gate exists because the DCM event can fire *during* the squash
/// or a few ticks into the push: the body is given to the gait before the push
/// has delivered its speed, and the walk then starts from rest against the full
/// planned speed.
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

/// How long the body must be continuously ungrounded before the gait hands over
/// to [`LocoMode::Airborne`], seconds.
///
/// `Fiction::grounded` is debounced at the *body* level but the per-foot
/// `touching` flag feeding it is not, so a touchdown produces one- and
/// two-tick blips (the "landing blips" every run's telemetry shows). Without
/// this hold, each blip bounces `Walking → Airborne → Walking`, which is
/// invisible in the physics but churns the controller (the fall restarts its
/// tuck clock every time, so the legs never actually settle). A real ledge is a
/// sustained loss of ground; 50 ms is ~4.5 ticks at 90 Hz, far longer than a
/// blip and far shorter than any fall.
pub const AIRBORNE_ENTER_DELAY: f32 = 0.05;

/// Longest a jump intent may sit ARMED without ever finding an aligned foot
/// before the machine hands over anyway, seconds.
///
/// The alignment wait is a *quality* gate, not a functional one:
/// [`SimpleJumpCtrl`](super::jump_gait::SimpleJumpCtrl) seeds each foot's offset
/// from the measured hip and extends the stance leg along that offset, so it
/// does not need the foot under the hip to work — only to launch nicely. Making
/// the handoff depend on it indefinitely leaves a held jump intent silently
/// doing nothing whenever the gait never offers an aligned foot, which is
/// exactly what happened when the stall (the old alignment source) was fixed.
/// Two step cycles is long enough to prefer a clean launch and short enough
/// that a jump always happens.
const JUMP_ALIGN_WAIT_MAX: f32 = 1.0;

/// True when a TOUCHING foot sits under the hip inside the stance envelope —
/// the clean launch base the jump wants. The gait keeps stepping until this
/// holds (or `JUMP_ALIGN_WAIT_MAX` hands over anyway).
/// Longest a step-off may hold [`LocoMode::Airborne`] waiting for the feet to
/// actually leave the ground, seconds. The tuck pulls both feet under the hip,
/// which is over the gap, so contact is normally lost within a few ticks; this
/// only stops a pathological case from hanging in the fall forever.
pub const STEP_OFF_MAX: f32 = 0.4;

/// How far ahead of the hip a ledge is looked for, px. About one stride: the
/// point is to know we are about to leave the ground, not to map the map.
const LEDGE_LOOKAHEAD: f32 = 60.0;

/// Is there a real EDGE ahead, according to the terrain grid?
///
/// Contact loss alone is not a fall: on bumpy ground the flag blips. A traced
/// but empty column ([`CellState::Miss`]) is measured ground that is not there;
/// an unsampled column is only `Unknown`. So: does any column ahead read empty,
/// or does the surface drop by more than `drop_min`?
pub fn ledge_ahead(fiction: &Fiction, drop_min: f32) -> bool {
    cliff_lip_x(fiction, drop_min).is_some() || ground_gone_under_hip(fiction)
}

/// The columns ahead are all traced-empty and none is solid under the hip: the
/// pre-lip definition of "the ground is gone" that [`ledge_ahead`] used.
fn ground_gone_under_hip(fiction: &Fiction) -> bool {
    let grid = &fiction.terrain;
    let hip_x = fiction.hip.x;
    grid.surface_near(hip_x).is_none()
        && (0..crate::terrain_grid::GRID_TRACES).any(|i| {
            let k = grid.trace_index(i);
            let x = crate::terrain_grid::TerrainGrid::column_x(k);
            x >= hip_x - 5.0
                && x <= hip_x + LEDGE_LOOKAHEAD
                && matches!(
                    grid.trace(k).map(|c| c.state),
                    Some(crate::terrain_grid::CellState::Miss)
                )
        })
}

/// World x of the LIP of the nearest cliff ahead: the last solid column before a
/// traced-empty column ([`CellState::Miss`](crate::terrain_grid::CellState::Miss))
/// or before a drop of more than `drop_min`. `None` when the ground ahead is
/// continuous. Same scan as [`ledge_ahead`], but it says WHERE the ground ends,
/// which is what lets the machine notice the hip has gone past it while the
/// stance feet are still holding the lip.
pub fn cliff_lip_x(fiction: &Fiction, drop_min: f32) -> Option<f32> {
    let grid = &fiction.terrain;
    let hip_x = fiction.hip.x;
    let mut prev: Option<f32> = grid.surface_near(hip_x);
    // A lip is where solid ground the hip is standing over ENDS. With no solid
    // column under the hip the grid is not describing the ground we are on (it
    // is stale after a fall or still re-sampling), and a Miss in it is not a
    // cliff: the first version fired a false step-off on flat ground right
    // after landing because of exactly this.
    prev?;
    let mut last_solid_x: Option<f32> = None;
    for i in 0..crate::terrain_grid::GRID_TRACES {
        let Some(cell) = grid.trace(grid.trace_index(i)) else {
            continue;
        };
        let x = crate::terrain_grid::TerrainGrid::column_x(grid.trace_index(i));
        // Forward, and only about a stride: a ledge behind us is not a fall.
        if x < hip_x - 5.0 || x > hip_x + LEDGE_LOOKAHEAD {
            continue;
        }
        match cell.state {
            // A traced, empty column ahead: the ground ends at the last solid
            // column before it (or right here if none is in the window).
            crate::terrain_grid::CellState::Miss => return Some(last_solid_x.unwrap_or(x)),
            crate::terrain_grid::CellState::Solid => {
                if let Some(p) = prev {
                    // y-down: a larger y is lower, so a positive delta is a drop.
                    if cell.y - p > drop_min {
                        return Some(last_solid_x.unwrap_or(x));
                    }
                }
                prev = Some(cell.y);
                last_solid_x = Some(x);
            }
            crate::terrain_grid::CellState::Unknown => {}
        }
    }
    None
}

/// Does the grid STILL show a cliff at the latched lip `lip_x`? The lip is
/// behind the hip by the time it matters, so it is re-checked against the live
/// grid every tick instead of being trusted: a stale latch (the grid re-sampled
/// into flat ground since) must never hand a walking body to the fall.
fn lip_still_valid(fiction: &Fiction, lip_x: f32, drop_min: f32) -> bool {
    use crate::terrain_grid::{CellState, TerrainGrid};
    let grid = &fiction.terrain;
    let k = TerrainGrid::anchor_of(lip_x + 0.5 * crate::terrain_grid::GRID_SPACING);
    let (Some(lip), Some(next)) = (grid.trace(k), grid.trace(k + 1)) else {
        // Outside the window: nothing contradicts it.
        return true;
    };
    if lip.state == CellState::Miss {
        return false;
    }
    match next.state {
        CellState::Miss | CellState::Unknown => true,
        CellState::Solid => lip.state == CellState::Solid && next.y - lip.y > drop_min,
    }
}

fn jump_aligned(fiction: &Fiction) -> bool {
    fiction
        .feet
        .iter()
        .any(|f| f.touching && (f.pos.x - fiction.hip.x).abs() <= JUMP_ALIGN_TOL)
}

#[derive(Debug, Clone, Copy)]
pub struct LocoState {
    pub mode: LocoMode,
    /// Seconds in the current mode.
    pub since: f32,
    /// A jump intent was seen on a rising edge and is waiting for the hip to be
    /// aligned over a stance foot. While armed the gait keeps running; the
    /// hand-over to [`LocoMode::SimpleJump`] consumes it.
    jump_armed: bool,
    /// Seconds the current armed intent has been waiting for alignment. Bounded
    /// by [`JUMP_ALIGN_WAIT_MAX`] so the hand-over can never hang.
    jump_wait: f32,
    /// Seconds continuously ungrounded — the debounce behind
    /// [`AIRBORNE_ENTER_DELAY`].
    ungrounded_for: f32,
    /// Previous tick's jump intent (rising-edge detect).
    jump_prev: bool,
    /// Previous tick's mocap command (rising-edge detect: one press plays one clip).
    mocap_prev: bool,
    /// A mocap press is waiting for the standing settle before it launches
    /// (`mocap_launch_gate`). Latched on the press and consumed by the launch, so
    /// a quick tap is not lost while the body finishes settling.
    mocap_armed: bool,
    /// x of the cliff lip last seen ahead while walking. Latched because the
    /// terrain window is hip-centred and the lip is behind the hip by the time
    /// it matters.
    cliff_lip: Option<f32>,
    /// The current [`LocoMode::Airborne`] began as a STEP-OFF: the hip crossed a
    /// cliff lip while a foot still touched. The fall is held until contact has
    /// actually been lost once (or [`STEP_OFF_MAX`]), because the first ticks are
    /// still "grounded" through the feet on the lip.
    stepping_off: bool,
    /// Contact has been lost (for the debounce) since the step-off began.
    left_ground: bool,
    /// Seconds of continuous contact loss during the current fall.
    step_off_air: f32,
}

impl Default for LocoState {
    fn default() -> Self {
        Self {
            mode: LocoMode::Standing,
            since: 0.0,
            jump_armed: false,
            jump_wait: 0.0,
            ungrounded_for: 0.0,
            jump_prev: false,
            mocap_prev: false,
            mocap_armed: false,
            cliff_lip: None,
            stepping_off: false,
            left_ground: false,
            step_off_air: 0.0,
        }
    }
}

impl LocoState {
    pub fn new() -> Self {
        Self::default()
    }

    /// The current fall is a step-off from a cliff lip (feet may still touch).
    pub fn stepping_off(&self) -> bool {
        self.stepping_off && !self.left_ground
    }

    /// Decide the mode for this tick.
    pub fn decide(
        &mut self,
        cmd: Option<Command>,
        fiction: &Fiction,
        cfg: &ControlConfig,
        dt: f32,
    ) -> LocoMode {
        self.since += dt.max(0.0);
        // Debounce the loss of ground (see `AIRBORNE_ENTER_DELAY`).
        if fiction.grounded {
            self.ungrounded_for = 0.0;
        } else {
            self.ungrounded_for += dt.max(0.0);
        }
        // Remember where the cliff lip is while walking toward it.
        match (self.mode, cliff_lip_x(fiction, cfg.airborne_min_drop)) {
            (LocoMode::Walking, Some(x)) => self.cliff_lip = Some(x),
            (LocoMode::Walking, None) => {
                // Forget a lip we are no longer near (stopped, turned round).
                if self
                    .cliff_lip
                    .map_or(false, |x| fiction.hip.x < x - LEDGE_LOOKAHEAD)
                {
                    self.cliff_lip = None;
                }
            }
            _ => {}
        }
        if self.mode == LocoMode::Walking {
            if let Some(x) = self.cliff_lip {
                if !lip_still_valid(fiction, x, cfg.airborne_min_drop) {
                    self.cliff_lip = None;
                }
            }
        }
        // Contact must stay lost for the debounce, not blip: the tucking feet
        // brush the lip for a few ticks after the step-off begins.
        if self.mode == LocoMode::Airborne {
            if fiction.grounded {
                self.step_off_air = 0.0;
            } else {
                self.step_off_air += dt.max(0.0);
                if self.step_off_air >= AIRBORNE_ENTER_DELAY {
                    self.left_ground = true;
                }
            }
        }
        // `Idle` is the zero command (`Command::default()`); the machine treats
        // it exactly like no command. `Pick` / `Throw` are action presses the
        // game host consumes, not locomotion: they filter out of `active` below
        // so the body brakes / stands while the host starts the clip.
        let cmd = cmd.filter(|c| !matches!(c, Command::Idle));
        // A held command; anything else counts as no command at all. A hop or a
        // clip is held even though its speed is zero — `is_move` alone would
        // filter it out and drop the machine straight back to Standing.
        let active = cmd.filter(|c| c.is_loco(cfg.move_threshold));
        // A mocap command plays ONE clip per press: the rising edge starts it.
        // While the command is still held after the clip ends, the body just
        // stands (no re-trigger, and no walking gait on a zero-speed command).
        let mocap_intent = cmd.map_or(false, |c| c.is_mocap()) && cfg.mocap_available;
        let mocap_edge = mocap_intent && !self.mocap_prev;
        self.mocap_prev = mocap_intent;
        // With the launch gate on, a press latches `mocap_armed` and only
        // launches once the body has been standing for the settle window. The
        // latch consumes on launch and drops if the intent is released, so a
        // quick tap is honoured (not lost) and a held key cannot re-trigger.
        if mocap_edge {
            self.mocap_armed = true;
        }
        if !mocap_intent {
            self.mocap_armed = false;
        }
        // The launch is the rising edge (gate off) or a latched press whose
        // settle has elapsed (gate on).
        let mocap_launch = if self.mode == LocoMode::Standing {
            if !cfg.mocap_launch_gate {
                mocap_edge
            } else {
                self.mocap_armed && self.since >= cfg.stand_settle_ts
            }
        } else {
            false
        };
        if mocap_launch {
            self.mocap_armed = false;
        }

        // Jump intent: a rising edge ARMS the jump, and it stays armed until the
        // hip is aligned over a stance foot (the gait keeps stepping meanwhile)
        // or the intent is released. It is consumed when the jump starts, so a
        // held key does not re-trigger after landing.
        let jump_intent = active.map_or(false, |c| c.is_hop() || c.is_jump());
        if jump_intent && !self.jump_prev {
            self.jump_armed = true;
            self.jump_wait = 0.0;
        }
        if !jump_intent {
            self.jump_armed = false;
            self.jump_wait = 0.0;
        }
        if self.jump_armed {
            self.jump_wait += dt.max(0.0);
        }
        self.jump_prev = jump_intent;
        // Prefer an aligned launch, but never wait forever: `SimpleJumpCtrl` can
        // launch from any stance offset, so a groomed base is a bonus, not a
        // requirement (see `JUMP_ALIGN_WAIT_MAX`).
        let jump_ready =
            self.jump_armed && (jump_aligned(fiction) || self.jump_wait >= JUMP_ALIGN_WAIT_MAX);

        // The controller a *move* maps to: the authored gait, or the learned
        // policy when `use_learned` routes it (plan §4). Standing/BoostStart
        // stay authored either way.
        let move_mode = if cfg.use_learned {
            LocoMode::Learned
        } else {
            LocoMode::Walking
        };
        let next = match (self.mode, active) {
            // A finished move while the body is still rolling stays in the
            // gait so the torso servo can brake it (`v_cmd == 0`). Standing
            // would hold the measured pose instead, coasting into a fall.
            (LocoMode::Walking, None)
                if fiction.v_hip.x.abs() > cfg.walk_stop_speed || !fiction.grounded =>
            {
                // Also hold the gait while AIRBORNE: releasing the keys mid-hop
                // must not swap the controller underneath a flying body, which
                // would hand the rest pose to a ballistic CoM. The gait lands
                // and then brakes/stands on the next grounded tick.
                LocoMode::Walking
            }
            // The standalone jump owns the body until it lands; the control
            // stage hands back (see `Controller::jump_finished`). It does not
            // drop to Standing on command end, so a released key mid-flight
            // never swaps the controller under a ballistic body.
            (LocoMode::SimpleJump, _) => LocoMode::SimpleJump,
            // The clip owns the body until it has played out; the control stage
            // hands back (see `Controller::mocap_finished`).
            (LocoMode::Mocap, _) => LocoMode::Mocap,
            // The recovery owns the body while it steps to the mutual pose; the
            // control stage hands back once it converges (see
            // `Controller::recover_finished`).
            (LocoMode::Recover, _) => LocoMode::Recover,
            // Start a clip from a quiet stance: on the press (rising edge), or
            // after the standing settle when the launch gate is on.
            (LocoMode::Standing, Some(_)) if mocap_launch => LocoMode::Mocap,
            // A held mocap command after the clip: stand, do not walk.
            (_, Some(c)) if c.is_mocap() => LocoMode::Standing,
            // The fall owns the body until it lands, for the same reason: a
            // released key mid-fall must not swap a rest pose under a ballistic
            // body. Only a grounded tick releases it.
            (LocoMode::Airborne, _) if !fiction.grounded => LocoMode::Airborne,
            // A step-off is still "grounded" through the feet on the lip: hold
            // the fall until contact has been lost once (bounded).
            (LocoMode::Airborne, _) if self.stepping_off() && self.since < STEP_OFF_MAX => {
                LocoMode::Airborne
            }
            (LocoMode::Airborne, _) => LocoMode::Walking,
            // Command ended (or never started): stand, from any mode.
            (_, None) => LocoMode::Standing,
            // Launch: a boosted move kicks the gait through BoostStart.
            (LocoMode::Standing, Some(c)) if c.is_boost() => LocoMode::BoostStart,
            // A plain move enters the gait directly (already up to speed).
            // With the kinematic gait, a jump is PART of the walk (both feet go
            // to swing), so jump intent stays in the gait instead of the stroke.
            //
            // A hop that ALSO carries a horizontal move (`dir·speed` over the
            // move threshold — the keyboard's direction+jump chord) does the
            // same: it enters the gait, where `WalkingCtrl` inserts the hop and
            // keeps the torso servo driving the horizontal speed through it.
            // Only an in-place hop (`Command::jump()`, speed 0) takes the
            // dedicated `LocoMode::Jump` stroke.
            (LocoMode::Standing, Some(c))
                if c.is_hop() && !cfg.kinematic && !c.is_move(cfg.move_threshold) =>
            {
                LocoMode::Jump
            }
            // The trained vertical jump intent selects the hand-rolled expert
            // stroke directly from standing.
            (LocoMode::Standing, Some(c)) if !cfg.use_learned && c.is_jump() && !cfg.kinematic => {
                LocoMode::Jumping
            }
            (LocoMode::Standing, Some(_)) => move_mode,
            // The impulse hop owns the body until its command is released;
            // landing is inside the stroke, never a hand-back to Standing.
            (LocoMode::Jump, Some(c)) if c.is_hop() => LocoMode::Jump,
            (LocoMode::Jump, Some(_)) => LocoMode::Standing,
            (LocoMode::BoostStart, Some(c)) => {
                // Event handover: hold the launch while the boost flag is
                // set, until the DCM crosses the gathered front foot; the
                // first plain move releases it even if the event never fires.
                if c.is_boost() && !boost_handover_due(&c, fiction, cfg, self.since) {
                    LocoMode::BoostStart
                } else {
                    move_mode
                }
            }
            // A jump intent DURING the walk hands the body to the standalone
            // jump controller once the hip is aligned over a stance foot. Until
            // then the gait keeps stepping (that is the "wait"). The gait never
            // handles jumps; the machine hands back once the jump has landed.
            (LocoMode::Walking, Some(_)) if jump_ready && !cfg.use_learned && !cfg.kinematic => {
                LocoMode::SimpleJump
            }
            // The hip has crossed a CLIFF LIP: the ground it is walking on ends
            // and the body is committed to the drop, whatever the feet say. The
            // gait cannot plan a plant past the lip (every column is empty or
            // out of reach), so it parks both feet in double support on the lip
            // while the hip travels on. Hand over now; the fall tucks both feet
            // under the hip and the machine returns to the gait on landing.
            (LocoMode::Walking, Some(_)) if self.cliff_lip.map_or(false, |x| fiction.hip.x > x) => {
                self.stepping_off = fiction.grounded;
                self.left_ground = !fiction.grounded;
                self.step_off_air = 0.0;
                self.cliff_lip = None;
                LocoMode::Airborne
            }
            // Losing the ground mid-walk (stepping off a ledge) is a ballistic
            // fall, not a gait phase: the stance pins are world ground points
            // and there is no ground under them any more. Hand over to the
            // standalone fall, which inherits this pose, tucks the legs and
            // hands back when a foot touches again.
            //
            // Requires a SUSTAINED loss of ground (`AIRBORNE_ENTER_DELAY`): the
            // per-foot contact flag blips on touchdown, and without the hold
            // every blip bounces the mode in and out within one tick.
            (LocoMode::Walking, Some(_))
                if self.ungrounded_for >= AIRBORNE_ENTER_DELAY
                    && !fiction.grounded
                    && ledge_ahead(fiction, cfg.airborne_min_drop) =>
            {
                self.stepping_off = false;
                self.left_ground = true;
                self.step_off_air = 0.0;
                LocoMode::Airborne
            }
            (LocoMode::Walking, Some(_)) => LocoMode::Walking,
            (LocoMode::Learned, Some(_)) => LocoMode::Learned,
            // The stroke self-clocks and re-hops while the jump intent is held;
            // any non-jump command releases it back to the gait/learned mode.
            (LocoMode::Jumping, Some(c)) if !cfg.use_learned && c.is_jump() => LocoMode::Jumping,
            (LocoMode::Jumping, Some(_)) => move_mode,
        };

        // Consume the armed request when the jump actually starts.
        if next == LocoMode::SimpleJump && self.mode != LocoMode::SimpleJump {
            self.jump_armed = false;
        }
        if next != self.mode {
            if self.mode == LocoMode::Airborne {
                self.stepping_off = false;
            }
            self.mode = next;
            self.since = 0.0;
        }
        self.mode
    }
}
/// The boost release event: has the DCM `ξ ≈ com + v_com·boost_lead_tau`
/// (vello x; the boost body is barely moving, so the CoM term dominates) led
/// past the FRONTMOST foot in travel? Walking's gather sweeps that foot to
/// meet ξ; at the crossing both feet are behind ξ — the state in which the
/// walking gait wants to liftoff the front foot *now* — and the launch
/// converts to the fall.
fn boost_handover_due(cmd: &Command, fiction: &Fiction, cfg: &ControlConfig, since: f32) -> bool {
    // The launch has a SCHEDULE — squash (`boost_crouch_ts`), then push
    // (`boost_kick_ts`) — and the DCM event alone can fire during the squash or
    // a few ticks into the push, which hands the body to the gait BEFORE the
    // push has delivered its speed. The walk then starts from (almost) rest
    // while the plan asks for the full speed, and the first step is a leap.
    // Hold the launch until the schedule has played out.
    let launch_done = cfg.boost_crouch_ts.max(0.0) + cfg.boost_kick_ts.max(0.0);
    if since < launch_done {
        return false;
    }
    // Travel sign: a boost always carries a nonzero vx through the entry gate.
    let s = cmd.vx().signum();
    let xi = fiction.com.x + fiction.v_com.x * cfg.boost_lead_tau;
    // No foot may remain ahead of ξ in the travel direction.
    fiction.feet.iter().all(|f| (f.pos.x - xi) * s <= 0.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::test_support::*;
    use glam::Vec2;
    #[test]
    fn state_machine_starts_standing_and_stays_without_a_command() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        for _ in 0..50 {
            let m = st.decide(None, &f, &cfg, 1.0 / 90.0);
            assert_eq!(m, LocoMode::Standing);
        }
        assert!(st.since > 0.5, "since accumulates while standing");
    }

    #[test]
    fn a_plain_move_starts_the_gait_directly() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Walking, "no boost flag ⇒ no launch window");
    }

    #[test]
    fn losing_the_ground_hands_over_to_the_fall() {
        // Stepping off a ledge must leave the gait for the standalone fall, and
        // come back on the first grounded tick. This is the mode-level half of
        // the "feet pinned to the ledge while airborne" bug.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let dt = 1.0 / 90.0;
        let grounded = centered();
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &grounded, &cfg, dt),
            LocoMode::Walking
        );
        // No foot touches, AND the grid says the ground ahead is gone.
        let falling = Fiction {
            terrain: cliff_terrain(0.0, -90.0, 30.0),
            ..fiction(
                Vec2::new(0.0, -140.0),
                [Vec2::new(-30.0, -90.0), Vec2::new(30.0, -90.0)],
                [false, false],
                0.0,
                Vec2::new(120.0, 0.0),
            )
        };
        // The first ungrounded tick is NOT enough: the per-foot contact flag
        // blips on touchdown, so a single-tick loss of ground must not bounce
        // the mode. The hold is `AIRBORNE_ENTER_DELAY`.
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &falling, &cfg, dt),
            LocoMode::Walking,
            "one ungrounded tick is a contact blip, not a fall"
        );
        let mut handed_over = false;
        for _ in 0..20 {
            if st.decide(Some(Command::walk(120.0)), &falling, &cfg, dt) == LocoMode::Airborne {
                handed_over = true;
                break;
            }
        }
        assert!(
            handed_over,
            "a sustained loss of ground must hand over to the fall"
        );
        // Still falling: the fall keeps the body, even with the command released
        // (a rest pose under a ballistic body is the bug this prevents).
        assert_eq!(
            st.decide(None, &falling, &cfg, dt),
            LocoMode::Airborne,
            "a released key mid-fall must not swap the controller"
        );
        // A foot touches: back to the gait.
        let landed = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-20.0, -90.0), Vec2::new(20.0, -90.0)],
            [true, true],
            0.0,
            Vec2::new(120.0, 0.0),
        );
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &landed, &cfg, dt),
            LocoMode::Walking,
            "landing must hand the body back to the gait"
        );
    }

    #[test]
    fn the_hip_crossing_a_cliff_lip_hands_over_while_the_feet_still_touch() {
        // The ramp-top stall: both feet planted on the lip (so `grounded`), the
        // gait finds no plant over the gap, and the hip walks on past the edge.
        // Crossing the lip must hand over to the fall regardless of contact, and
        // the fall must be held until contact is actually lost.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let dt = 1.0 / 90.0;
        let v = Vec2::new(120.0, 0.0);
        let feet = [Vec2::new(-30.0, -90.0), Vec2::new(20.0, -90.0)];
        // Lip at x = 30 (last solid column); hip approaches from the left.
        let at = |hip_x: f32, touching: [bool; 2]| Fiction {
            terrain: cliff_terrain(hip_x, -90.0, 40.0),
            ..fiction(Vec2::new(hip_x, -140.0), feet, touching, 0.0, v)
        };
        for hip_x in [0.0, 10.0, 20.0, 29.0] {
            assert_eq!(
                st.decide(
                    Some(Command::walk(120.0)),
                    &at(hip_x, [true, true]),
                    &cfg,
                    dt
                ),
                LocoMode::Walking,
                "before the lip the gait keeps walking"
            );
        }
        assert_eq!(
            st.decide(
                Some(Command::walk(120.0)),
                &at(33.0, [true, true]),
                &cfg,
                dt
            ),
            LocoMode::Airborne,
            "hip past the lip, feet still touching: step off"
        );
        assert!(st.stepping_off());
        // Still grounded through the lip: the fall holds, it does not bounce back.
        assert_eq!(
            st.decide(
                Some(Command::walk(120.0)),
                &at(36.0, [true, true]),
                &cfg,
                dt
            ),
            LocoMode::Airborne
        );
        // A brief contact blip (feet brushing the lip) does not release the hold.
        for _ in 0..2 {
            assert_eq!(
                st.decide(
                    Some(Command::walk(120.0)),
                    &at(40.0, [false, false]),
                    &cfg,
                    dt
                ),
                LocoMode::Airborne
            );
        }
        assert_eq!(
            st.decide(
                Some(Command::walk(120.0)),
                &at(42.0, [true, true]),
                &cfg,
                dt
            ),
            LocoMode::Airborne,
            "a 2-tick blip then contact is still the lip, not a landing"
        );
        // Contact lost for the debounce, then regained below: now it is a landing.
        for _ in 0..8 {
            st.decide(
                Some(Command::walk(120.0)),
                &at(44.0, [false, false]),
                &cfg,
                dt,
            );
        }
        assert!(!st.stepping_off());
        assert_eq!(
            st.decide(
                Some(Command::walk(120.0)),
                &at(46.0, [true, true]),
                &cfg,
                dt
            ),
            LocoMode::Walking
        );
    }

    #[test]
    fn a_mocap_press_plays_one_clip_and_a_held_command_does_not_retrigger() {
        let mut cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        let f = centered();
        // Without a clip loaded the command is inert: never a mode with no controller.
        let mut st = LocoState::new();
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Standing
        );
        cfg.mocap_available = true;
        let mut st = LocoState::new();
        // No command yet, then the press: the rising edge starts the clip.
        st.decide(None, &f, &cfg, dt);
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Mocap
        );
        // The clip owns the body while it plays, whatever is commanded.
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Mocap
        );
        // `control_stage` hands back to standing when the clip is done; the
        // command is still held: it must stand (not walk, not restart).
        st.mode = LocoMode::Standing;
        for _ in 0..5 {
            assert_eq!(
                st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
                LocoMode::Standing,
                "a held mocap command must not re-trigger or enter the gait"
            );
        }
        // Release, then press again: a fresh clip.
        st.decide(None, &f, &cfg, dt);
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Mocap
        );
        // Releasing the key mid-clip must not swap the controller under the body.
        assert_eq!(st.decide(None, &f, &cfg, dt), LocoMode::Mocap);
    }

    #[test]
    fn the_launch_gate_holds_a_press_until_the_stand_settles_then_fires() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_available = true;
        cfg.mocap_launch_gate = true;
        cfg.stand_settle_ts = 0.15;
        let dt = 1.0 / 90.0;
        let f = centered();
        let mut st = LocoState::new();
        // A press inside the settle window is latched, not played: the body is
        // still settling, so the clip waits (the residual divergence removed).
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Standing,
            "a press before the settle must not start the clip"
        );
        assert!(st.mocap_armed, "the press is latched while it waits");
        // Hold the key; the launch fires on the first tick the settle has elapsed.
        // `since` resets on entering Mocap, so count ticks to the launch instead.
        let need = (cfg.stand_settle_ts / dt).floor() as u32;
        let mut launched_at = None;
        for tick in 1..=60u32 {
            let m = st.decide(Some(Command::mocap_clip()), &f, &cfg, dt);
            if m == LocoMode::Mocap {
                launched_at = Some(tick);
                break;
            }
            assert_eq!(m, LocoMode::Standing);
        }
        let at = launched_at.expect("the latched press must eventually launch");
        assert!(
            at >= need,
            "and only after the settle elapsed: launched at tick {at}, need >= {need}"
        );
        assert!(!st.mocap_armed, "the latch is consumed on launch");
    }

    #[test]
    fn a_latched_press_is_dropped_when_the_key_is_released() {
        let mut cfg = ControlConfig::default();
        cfg.mocap_available = true;
        cfg.mocap_launch_gate = true;
        cfg.stand_settle_ts = 0.15;
        let dt = 1.0 / 90.0;
        let f = centered();
        let mut st = LocoState::new();
        // Press and release inside the settle: the latch drops, no clip plays.
        assert_eq!(
            st.decide(Some(Command::mocap_clip()), &f, &cfg, dt),
            LocoMode::Standing
        );
        assert!(st.mocap_armed);
        assert_eq!(st.decide(None, &f, &cfg, dt), LocoMode::Standing);
        assert!(!st.mocap_armed, "releasing the key drops the pending press");
        // Even once the settle has elapsed, with no key held nothing plays.
        for _ in 0..30 {
            assert_eq!(st.decide(None, &f, &cfg, dt), LocoMode::Standing);
        }
    }

    #[test]
    fn a_contact_blip_over_a_bump_does_not_enter_the_fall() {
        // The strict rule: losing contact is NOT enough, the terrain must show a
        // real edge. On the fbm map every remaining excursion was a 0.8–3.2 px
        // drop over 1–3 ticks, against a map whose largest adjacent step is 4 px.
        // Those must stay in the gait — swapping to `Airborne` there was what
        // restarted the walk's ramp and produced the intermittent stalls.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let dt = 1.0 / 90.0;
        let rolling = Fiction {
            // Flat ground all the way out: no ledge anywhere ahead.
            terrain: flat_terrain(0.0, -90.0),
            ..fiction(
                Vec2::new(0.0, -140.0),
                [Vec2::new(-30.0, -90.0), Vec2::new(30.0, -90.0)],
                [true, true],
                0.0,
                Vec2::new(120.0, 0.0),
            )
        };
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &rolling, &cfg, dt),
            LocoMode::Walking
        );
        // Contact blips for a while over that flat ground: still walking.
        let blip = Fiction {
            ..fiction(
                Vec2::new(0.0, -140.0),
                [Vec2::new(-30.0, -90.0), Vec2::new(30.0, -90.0)],
                [false, false],
                0.0,
                Vec2::new(120.0, 0.0),
            )
        };
        for _ in 0..60 {
            assert_eq!(
                st.decide(Some(Command::walk(120.0)), &blip, &cfg, dt),
                LocoMode::Walking,
                "an ungrounded tick over solid ground is a bump, never a fall"
            );
        }
    }

    #[test]
    fn a_jump_intent_waits_for_alignment_then_hands_over() {
        // The gait keeps running until a stance foot is under the hip; only then
        // does the machine hand the body to the standalone jump.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        // Feet 70 px ahead and behind: outside the stance envelope, no launch.
        let striding = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-70.0, -90.0), Vec2::new(70.0, -90.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        st.decide(Some(Command::walk(120.0)), &striding, &cfg, 1.0 / 90.0);
        assert_eq!(
            st.decide(Some(Command::walk(120.0)), &striding, &cfg, 1.0 / 90.0),
            LocoMode::Walking
        );
        // Jump pressed, no foot under the hip: keep walking.
        assert_eq!(
            st.decide(
                Some(Command::jump_vertical(120.0)),
                &striding,
                &cfg,
                1.0 / 90.0
            ),
            LocoMode::Walking
        );
        // Held intent stays armed while the gait steps.
        assert_eq!(
            st.decide(
                Some(Command::jump_vertical(120.0)),
                &striding,
                &cfg,
                1.0 / 90.0
            ),
            LocoMode::Walking
        );
        // A stance foot inside the stance envelope ⇒ hand over. This is the
        // real gait's cruise geometry (the foot leads the hip by ~26 px); the
        // old 6 px window was calibrated to the stall that parked the hip
        // directly over the pin.
        let aligned = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-30.0, -90.0), Vec2::new(30.0, -90.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        assert_eq!(
            st.decide(
                Some(Command::jump_vertical(120.0)),
                &aligned,
                &cfg,
                1.0 / 90.0
            ),
            LocoMode::SimpleJump,
            "a stance foot under the hip ⇒ jump"
        );
    }

    #[test]
    fn a_jump_intent_that_never_aligns_still_hands_over() {
        // Regression guard: the handoff must not depend on the gait ever
        // offering an aligned foot. With the stall fixed the hip never sits
        // within a few px of the pin, so the old gate left a held jump intent
        // doing nothing forever.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let striding = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-70.0, -90.0), Vec2::new(70.0, -90.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        st.decide(Some(Command::walk(120.0)), &striding, &cfg, 1.0 / 90.0);
        let dt = 1.0 / 90.0;
        assert_eq!(
            st.decide(Some(Command::jump_vertical(120.0)), &striding, &cfg, dt),
            LocoMode::Walking
        );
        let mut handed_over = false;
        for _ in 0..400 {
            if st.decide(Some(Command::jump_vertical(120.0)), &striding, &cfg, dt)
                == LocoMode::SimpleJump
            {
                handed_over = true;
                break;
            }
        }
        assert!(
            handed_over,
            "a never-aligning jump intent must still reach SimpleJump"
        );
    }

    #[test]
    fn a_jump_intent_selects_the_hand_rolled_stroke() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Jumping, "dir.y < −0.5 ⇒ authored jump");
        // Held jump intent stays in the stroke (it self-clocks and re-hops).
        for _ in 0..90 {
            let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
            assert_eq!(m, LocoMode::Jumping);
        }
        // Command end returns to standing like every other mode.
        let m = st.decide(None, &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Standing);
    }

    #[test]
    fn a_jump_with_a_held_direction_enters_the_gait() {
        // The keyboard's direction+jump chord: the command is a `Hop` AND it
        // carries a real horizontal move. From standing this must open the
        // walking gait (where `WalkingCtrl` integrates the hop), never the
        // in-place `Jump` stroke — that would drop the horizontal command.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        let cmd = Command::Hop {
            dir: 1.0,
            speed: 120.0,
        };
        assert_eq!(
            st.decide(Some(cmd), &f, &cfg, 1.0 / 90.0),
            LocoMode::Walking,
            "a jump that also moves is a gait event"
        );
        // The gait keeps the chord; once the jump intent cannot find an aligned
        // foot inside the wait budget it still hands over (`JUMP_ALIGN_WAIT_MAX`)
        // — a held direction+jump must never silently do nothing.
        let mut handed_over = false;
        for _ in 0..200 {
            if st.decide(Some(cmd), &f, &cfg, 1.0 / 90.0) == LocoMode::SimpleJump {
                handed_over = true;
                break;
            }
        }
        assert!(
            handed_over,
            "a held direction+jump eventually hands over to the jump controller"
        );
    }

    #[test]
    fn a_pure_jump_without_a_move_still_takes_the_stroke() {
        // `Command::jump()` (speed 0) keeps the dedicated hop controller.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        assert_eq!(
            st.decide(Some(Command::jump()), &f, &cfg, 1.0 / 90.0),
            LocoMode::Jump,
            "an in-place hop is not a move command"
        );
    }

    #[test]
    fn releasing_the_keys_airborne_keeps_the_gait() {
        // A hop in flight with the command released must not swap the
        // controller underneath a ballistic body; the gait lands first.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let grounded = centered();
        st.decide(Some(Command::walk(120.0)), &grounded, &cfg, 1.0 / 90.0);
        let airborne = fiction(
            Vec2::new(0.0, -200.0),
            [Vec2::new(-33.0, -90.0), Vec2::new(39.5, -90.0)],
            [false, false],
            0.0,
            Vec2::ZERO,
        );
        assert_eq!(
            st.decide(None, &airborne, &cfg, 1.0 / 90.0),
            LocoMode::Walking,
            "airborne + no command still belongs to the gait"
        );
        // Grounded and stopped ⇒ the command end finally parks it.
        assert_eq!(
            st.decide(None, &grounded, &cfg, 1.0 / 90.0),
            LocoMode::Standing
        );
    }

    #[test]
    fn a_walk_command_mid_stroke_releases_to_the_gait() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        let m = st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(m, LocoMode::Walking, "no vertical intent ⇒ gait");
    }

    #[test]
    fn the_learned_path_keeps_its_own_jump_handling() {
        // With `use_learned` on (training/deploy), the jump intent must NOT
        // route to the authored stroke — `Learned` owns it through the obs.
        let mut cfg = ControlConfig::default();
        cfg.use_learned = true;
        let mut st = LocoState::new();
        let f = centered();
        let m = st.decide(Some(Command::jump_vertical(100.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(
            m,
            LocoMode::Learned,
            "PPO path untouched by the expert gate"
        );
    }

    #[test]
    fn a_boosted_move_hands_over_when_the_boost_flag_drops() {
        // The script (or keyboard) owns the lean window: BoostStart holds the
        // pose exactly while the command carries `boost`; the first plain move
        // — same speed, same direction, flag gone — is the handover tick.
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let rest = centered();
        let dt = 1.0 / 90.0;
        let m = st.decide(Some(Command::boost(120.0)), &rest, &cfg, dt);
        assert_eq!(m, LocoMode::BoostStart);

        // Held boost keeps holding, however long (the pose is as stable as
        // standing; there is no timer to expire).
        for i in 0..900 {
            let m = st.decide(Some(Command::boost(120.0)), &rest, &cfg, dt);
            assert_eq!(m, LocoMode::BoostStart, "tick {i} still leaning");
        }

        // The plain move cell takes over on its very first tick.
        let m = st.decide(Some(Command::walk(120.0)), &rest, &cfg, dt);
        assert_eq!(m, LocoMode::Walking, "boost flag dropped => gait");
    }

    #[test]
    fn the_boost_holds_until_the_dcm_passes_the_front_foot() {
        // Event handover: a foot still AHEAD of ξ = com + v·τ keeps the
        // launch; the instant the frontmost foot falls behind ξ (the gather
        // swept it under, or the body raced past it) the gait takes over —
        // that crossing is exactly WalkingCtrl's first `dcm_crossed` liftoff.
        let cfg = ControlConfig::default();
        let dt = 1.0 / 90.0;
        // Rest-like pose: front (right) foot 39.5 AHEAD of the hip/CoM.
        let holding = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        let mut st = LocoState::new();
        st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        for i in 0..300 {
            assert_eq!(
                st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt),
                LocoMode::BoostStart,
                "tick {i}: a foot ahead of ξ must keep the launch"
            );
        }
        // The gathered front foot sits under the hip — right with ξ: released.
        let arrived = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(0.0, -37.0)],
            [true, true],
            0.0,
            Vec2::ZERO,
        );
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &arrived, &cfg, dt),
            LocoMode::Walking,
            "ξ past every foot => the fall converts to the gait"
        );
        // A zooming body (ξ = 400·0.33 = 132) releases even with feet at hip —
        // but only once the launch SCHEDULE (squash + push) has played out.
        let mut st = LocoState::new();
        st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        let zooming = fiction(
            Vec2::new(0.0, -140.0),
            [Vec2::new(-33.0, -34.0), Vec2::new(39.5, -37.0)],
            [true, true],
            0.0,
            Vec2::new(400.0, 0.0),
        );
        // Right at entry the schedule is not done: even a body that is already
        // past ξ must hold, or the walk starts before the push has delivered.
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &zooming, &cfg, dt),
            LocoMode::BoostStart,
            "the launch schedule outranks the DCM event"
        );
        for _ in 0..40 {
            st.decide(Some(Command::boost(120.0)), &holding, &cfg, dt);
        }
        assert_eq!(
            st.decide(Some(Command::boost(120.0)), &zooming, &cfg, dt),
            LocoMode::Walking,
            "velocity feeds the event through ξ, once the schedule is done"
        );
        // The flag-drop fallback still releases even when the event never
        // fires (front foot stays ahead of ξ):
        let m = st.decide(Some(Command::walk(120.0)), &holding, &cfg, dt);
        assert_eq!(m, LocoMode::Walking, "plain move lifts the flag anyway");
    }

    #[test]
    fn command_end_returns_any_mode_to_standing() {
        let cfg = ControlConfig::default();
        let f = centered();
        // From Walking: command gone ⇒ Standing.
        let mut st = LocoState::new();
        st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        assert_eq!(st.mode, LocoMode::Walking);
        assert_eq!(st.decide(None, &f, &cfg, 1.0 / 90.0), LocoMode::Standing);

        // A sub-threshold command counts as ended, not held.
        let mut st = LocoState::new();
        st.decide(Some(Command::walk(120.0)), &f, &cfg, 1.0 / 90.0);
        let stop = Command::Walk {
            dir: 1.0,
            speed: cfg.move_threshold * 0.5,
        };
        assert_eq!(
            st.decide(Some(stop), &f, &cfg, 1.0 / 90.0),
            LocoMode::Standing,
            "speed under the threshold = command ended"
        );
    }

    #[test]
    fn mode_entry_resets_since() {
        let cfg = ControlConfig::default();
        let mut st = LocoState::new();
        let f = centered();
        for _ in 0..10 {
            st.decide(None, &f, &cfg, 1.0 / 90.0);
        }
        st.decide(Some(Command::boost(120.0)), &f, &cfg, 1.0 / 90.0);
        assert!(
            st.since < 0.02,
            "entering BoostStart restarts the timeout clock"
        );
    }

    #[test]
    fn controller_slot_swaps_with_the_mode_and_dispatches() {
        let low = LowerBodyConfig::default();
        let cfg = ControlConfig::default();
        let mut c = Controller::for_mode(LocoMode::Standing, &low, None);
        assert_eq!(c.mode(), LocoMode::Standing);
        let f = centered();
        let out = c.step(&Command::default(), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::Standing);

        // Swapping the slot is just a reassignment — the enum shares one field.
        c = Controller::for_mode(LocoMode::BoostStart, &low, None);
        assert_eq!(c.mode(), LocoMode::BoostStart);
        let out = c.step(&Command::walk(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::BoostStart);

        c = Controller::for_mode(LocoMode::Walking, &low, None);
        assert_eq!(c.mode(), LocoMode::Walking);
        let out = c.step(&Command::walk(120.0), &f, &cfg, 1.0 / 90.0, 1.0);
        assert_eq!(out.mode, LocoMode::Walking);
    }

    #[test]
    fn control_is_deterministic_for_identical_input_streams() {
        let cfg = ControlConfig::default();
        let low = LowerBodyConfig::default();
        let run = || {
            let mut c = Controller::for_mode(LocoMode::Standing, &low, None);
            let mut st = LocoState::new();
            let mut outs = Vec::new();
            for i in 0..40 {
                let v = Vec2::new(i as f32, 0.0);
                let f = fiction(
                    Vec2::new(i as f32, -140.0),
                    [Vec2::new(-20.0, -90.0), Vec2::new(20.0, -90.0)],
                    [i % 4 != 0, i % 5 != 0],
                    0.01 * i as f32,
                    v,
                );
                let cmd = if i % 3 == 0 {
                    None
                } else if i < 20 {
                    Some(Command::boost(100.0))
                } else {
                    Some(Command::walk(100.0))
                };
                let mode = st.decide(cmd, &f, &cfg, 1.0 / 90.0);
                if mode != c.mode() {
                    c = Controller::for_mode(mode, &low, None);
                }
                let out = c.step(&cmd.unwrap_or_default(), &f, &cfg, 1.0 / 90.0, 1.0);
                outs.push((
                    out.mode,
                    (out.pose.hip.x * 1000.0).round() as i64,
                    (out.pose.upper_angle * 1000.0).round() as i64,
                ));
            }
            outs
        };
        let a = run();
        let b = run();
        assert_eq!(a, b, "same inputs ⇒ same outputs (D1)");
    }
}
