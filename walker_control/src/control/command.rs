use glam::Vec2;

/// One command: what the input asks the walker to do on this tick. Units are
/// px/s and Vello y-down. A `Command` is a **held command** (a script cell's
/// duration); "no command" is `None` in [`crate::walker::Walker::command`],
/// which is what ends a run and returns the machine to standing.
///
/// An enum, not a flag bag: a command is exactly one action. There is no
/// "throw while jumping" — the game does not compose actions, so the type does
/// not either. `Pick` / `Throw` are press levels the game host consumes (it
/// owns the inventory, the scoop and the ball); the state machine treats them
/// as *no locomotion*, so the body brakes / stands while the host starts the
/// clip.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub enum Command {
    /// No command: the machine returns to standing.
    #[default]
    Idle,
    /// Hold a plain horizontal gait move. `dir` is the x sign (`+x` = travel
    /// right), `speed` px/s.
    Walk { dir: f32, speed: f32 },
    /// This move is a **launch**: start it through [`LocoMode::BoostStart`]
    /// instead of entering the gait directly. The launch is an **upright**
    /// held stance — squash, then push the back foot backwards — held while
    /// this command is held; the machine hands over to [`LocoMode::Walking`]
    /// when the launch schedule has played out *and* the DCM has passed the
    /// front foot (see [`boost_handover_due`]).
    Boost { dir: f32, speed: f32 },
    /// This command is an **authored hop**: crouch, extend, fly, absorb.
    ///
    /// With no horizontal move (`dir·speed` at or below the machine's move
    /// threshold, e.g. [`Self::jump`]) it selects [`LocoMode::Jump`] and the
    /// stroke is in place (the loop-2 vertical law,
    /// `plans/raibert-xpbd-2d-walker.md` §5). When the command ALSO carries a
    /// real move, [`LocoState::decide`] keeps the walking gait and
    /// `WalkingCtrl` runs the hop **inside** it, preserving the horizontal
    /// speed — the jump is then a gait event, not a controller handover.
    Hop { dir: f32, speed: f32 },
    /// The trained **vertical jump intent** (the first PPO milestone, plan §0;
    /// vello y-down ⇒ "up" is `dir.y < 0`). Its direction is `(1, −1)`
    /// ([`Self::dir`]); the x sign `1` is what lets [`Self::is_move`] pass so
    /// the FSM routes it, and only `LocoMode::Jumping` consults the loaded
    /// jump residual, so this is the variant that reaches it. The learned
    /// controller reads `dir.y` in its observation as the move intent.
    Jump { speed: f32 },
    /// Play the configured mocap clip ([`LocoMode::Mocap`]) once: a scripted
    /// whole-body action driven from [`walker_mocap::Anim2d`] keys. The host
    /// sets the clip and its [`MocapAction`](super::MocapAction) before the
    /// launch tick; the machine hands back when the clip has finished.
    Mocap,
    /// Pick-up action key held this tick. A **press level**, not a launch: the
    /// game host decides when the body is quiet enough and starts the clip.
    Pick,
    /// Throw action key held this tick. `aim` is the recorded offset from the
    /// ball in hand (`None` = the live cursor).
    Throw { aim: Option<Vec2> },
}

impl Command {
    /// Convenience: play the loaded mocap clip once.
    pub fn mocap_clip() -> Self {
        Self::Mocap
    }

    /// Convenience: a pure horizontal move command (no launch boost).
    pub fn walk(speed: f32) -> Self {
        Self::Walk {
            dir: speed.signum(),
            speed,
        }
    }

    /// Convenience: a boosted launch move — the kick start of the gait.
    pub fn boost(speed: f32) -> Self {
        Self::Boost {
            dir: speed.signum(),
            speed,
        }
    }

    /// Convenience: an in-place vertical hop (`Hop` with no travel).
    pub fn jump() -> Self {
        Self::Hop {
            dir: 0.0,
            speed: 0.0,
        }
    }

    /// Convenience: a **vertical jump intent** — `Jump` carrying the speed;
    /// its direction is `(1, −1)` by definition (see [`Self::dir`]).
    pub fn jump_vertical(speed: f32) -> Self {
        Self::Jump { speed }
    }

    /// True when the command asks for the **trained vertical jump intent**
    /// (the old `dir.y < −0.5` channel).
    pub fn is_jump(&self) -> bool {
        matches!(self, Self::Jump { .. })
    }

    /// True when the command asks for an **authored hop** (the old `jump`
    /// flag: a direction-held or in-place `Hop`).
    pub fn is_hop(&self) -> bool {
        matches!(self, Self::Hop { .. })
    }

    /// True when this command launches through `BoostStart`.
    pub fn is_boost(&self) -> bool {
        matches!(self, Self::Boost { .. })
    }

    /// True when this command plays the configured mocap clip once.
    pub fn is_mocap(&self) -> bool {
        matches!(self, Self::Mocap)
    }

    /// True when this command is a locomotion request the machine may act on:
    /// `Walk` / `Boost` above the move threshold, `Hop`, `Jump`, `Mocap`. The
    /// action presses (`Pick` / `Throw`) and `Idle` are not locomotion.
    pub fn is_loco(&self, threshold: f32) -> bool {
        match self {
            Self::Hop { .. } | Self::Mocap => true,
            Self::Walk { .. } | Self::Boost { .. } | Self::Jump { .. } => self.is_move(threshold),
            Self::Idle | Self::Pick | Self::Throw { .. } => false,
        }
    }

    /// The command's direction channel, as the old `dir` field exposed it to
    /// the learned and jump-residual observations. `Jump` reports the trained
    /// encoding `(1, −1)`; `Walk` / `Boost` / `Hop` report `(dir, 0)`;
    /// `Pick` / `Throw` / `Mocap` / `Idle` report zero.
    pub fn dir(&self) -> Vec2 {
        match *self {
            Self::Walk { dir, .. } | Self::Boost { dir, .. } | Self::Hop { dir, .. } => {
                Vec2::new(dir, 0.0)
            }
            Self::Jump { .. } => Vec2::new(1.0, -1.0),
            _ => Vec2::ZERO,
        }
    }

    /// The commanded speed magnitude, as the old `speed` field exposed it.
    pub fn speed(&self) -> f32 {
        match *self {
            Self::Walk { speed, .. }
            | Self::Boost { speed, .. }
            | Self::Hop { speed, .. }
            | Self::Jump { speed } => speed,
            _ => 0.0,
        }
    }

    /// Signed horizontal command speed (`dir · speed`).
    pub fn vx(&self) -> f32 {
        match *self {
            Self::Walk { dir, speed } | Self::Boost { dir, speed } | Self::Hop { dir, speed } => {
                dir * speed
            }
            // The trained vertical intent carries `dir.x = 1` (see `dir()`).
            Self::Jump { speed } => speed,
            _ => 0.0,
        }
    }

    /// True when this command actually asks for locomotion: a nonzero signed
    /// speed above `threshold`. A command below it counts as *ended* — the
    /// machine treats it exactly like no command (return to standing).
    pub fn is_move(&self, threshold: f32) -> bool {
        self.vx().abs() > threshold
    }
}

/// The coarse locomotion mode. Deliberately **three** entries: one per
/// controller. Finer phases (`GaitPhase`, `VerticalPhase`) belong to the
/// controller that owns them; they are not modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LocoMode {
    /// Balanced quiet stance.
    Standing,
    /// The gait schedule (Raibert / deadbeat DCM).
    Walking,
    /// The swappable launch used to start moving (`plans/walker-control-rewrite.md` §5).
    BoostStart,
    /// The vertical hop: loop 2's crouch → launch → flight → absorb stroke,
    /// driven through the stance chord instead of a leg-PD height target.
    /// See [`HopCtrl`](crate::control::HopCtrl).
    Jump,
    /// The **learned** policy — a `walker_nn` controller behind this same seam
    /// (`plans/ppo-learned-walker.md`). Chosen by [`ControlConfig::use_learned`]
    /// instead of [`Walking`](LocoMode::Walking) for a move command.
    Learned,
    /// The **hand-rolled jump** — a scripted crouch→extend stroke
    /// ([`crate::jump::JumpCtrl`]), the authored expert for the jump intent
    /// (`dir.y < −0.5`). Chosen only when `use_learned` is off; the learned
    /// path keeps its own jump handling through `Learned` untouched.
    Jumping,
    /// The **standalone simple jump** ([`crate::control::SimpleJumpCtrl`]).
    /// Fully decoupled from the gait: on a jump intent during `Walking` the
    /// machine hands the body to it, and it hands back once it has landed.
    SimpleJump,
    /// The **ballistic fall** ([`crate::control::AirborneCtrl`]).
    ///
    /// Entered from `Walking` when no foot touches — stepping off a ledge. It
    /// inherits the pose the gait was commanding, tucks the legs under the hip
    /// so they cannot catch the edge, and hands back to `Walking` on the first
    /// grounded tick. Deliberately narrow: it is *not* the jump's flight phase
    /// (that stays inside `SimpleJump`, which owns its own launch and landing).
    Airborne,
    /// A **mocap clip** ([`crate::control::MocapCtrl`]): a scripted whole-body
    /// action played from 2D keys. Entered from standing/walking on a
    /// [`Command::mocap`], hands back when the clip has played out.
    Mocap,
    /// The **recovery to the mutual pose** ([`crate::control::RecoverCtrl`]):
    /// a support-preserving step routine entered when a mocap clip hands back
    /// from a stance that is not the mutual pose. Owns the body until it
    /// converges, then hands to Standing.
    Recover,
}

impl Default for LocoMode {
    /// A fresh character stands. This also lets [`crate::telemetry::TickRecord`]
    /// derive `Default` without a hand-written initializer.
    fn default() -> Self {
        LocoMode::Standing
    }
}
