use glam::Vec2;

/// Player/script intent, written by the input system. Units are px/s and
/// Vello y-down. A `Command` is a **held move** (a script cell's duration);
/// "no command" is `None` in [`crate::walker::Walker::command`], which is what
/// ends a run and returns the machine to standing.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    /// Commanded horizontal direction, unit-ish (`+x` = travel right).
    pub dir: Vec2,
    /// Commanded speed magnitude, px/s. `0` = stop / stay put.
    pub speed: f32,
    /// This move is a **launch**: start it through [`LocoMode::BoostStart`]
    /// instead of entering the gait directly. The launch is an **upright**
    /// held stance — squash, then push the back foot backwards — held while
    /// this flag is set; the machine hands over to [`LocoMode::Walking`] when
    /// the launch schedule has played out *and* the DCM has passed the front
    /// foot (see [`boost_handover_due`]).
    pub boost: bool,
    /// This command is a **vertical hop**: crouch, extend, fly, absorb. Unlike
    /// `boost` it asks for no horizontal travel — the stroke is in place (the
    /// loop-2 vertical law, `plans/raibert-xpbd-2d-walker.md` §5).
    ///
    /// With no horizontal move (`dir.x·speed` at or below the machine's move
    /// threshold, e.g. [`Self::jump`]) it selects [`LocoMode::Jump`] and
    /// `dir`/`speed` are ignored by the stroke. When the command ALSO carries a
    /// real move, [`LocoState::decide`] keeps the walking gait and
    /// `WalkingCtrl` runs the hop **inside** it, preserving the horizontal
    /// speed — the jump is then a gait event, not a controller handover.
    pub jump: bool,
    /// Play the loaded mocap clip ([`LocoMode::Mocap`]): a scripted whole-body
    /// action (scoop, throw) driven from [`walker_mocap::Anim2d`] keys. The
    /// machine hands back when the clip has finished.
    pub mocap: bool,
}

impl Command {
    /// Convenience: play the loaded mocap clip once.
    pub fn mocap_clip() -> Self {
        Self {
            dir: Vec2::ZERO,
            speed: 0.0,
            boost: false,
            jump: false,
            mocap: true,
        }
    }

    /// Convenience: a pure horizontal move command (no launch boost).
    pub fn walk(speed: f32) -> Self {
        let dir = Vec2::new(speed.signum(), 0.0);
        Self {
            dir,
            speed,
            boost: false,
            jump: false,
            mocap: false,
        }
    }

    /// Convenience: a boosted launch move — the kick start of the gait.
    pub fn boost(speed: f32) -> Self {
        let dir = Vec2::new(speed.signum(), 0.0);
        Self {
            dir,
            speed,
            boost: true,
            jump: false,
            mocap: false,
        }
    }

    /// Convenience: an in-place vertical hop.
    pub fn jump() -> Self {
        Self {
            dir: Vec2::ZERO,
            speed: 0.0,
            boost: false,
            jump: true,
            mocap: false,
        }
    }

    /// Convenience: a **vertical jump intent** (the first PPO milestone, plan
    /// §0). Vello y-down ⇒ "up" is `dir.y < 0`. The x-component is `1` purely
    /// so [`Self::is_move`] passes (`vx = dir.x·speed` gates the FSM on
    /// horizontal speed); the learned controller reads `dir.y` in its
    /// observation as the move intent, so the sign carries the meaning.
    pub fn jump_vertical(speed: f32) -> Self {
        Self {
            dir: Vec2::new(1.0, -1.0),
            speed,
            boost: false,
            jump: false,
            mocap: false,
        }
    }

    /// True when the command's vertical channel asks for a jump: `dir.y <
    /// −0.5` (vello y-down ⇒ up). Only meaningful on commands that already
    /// pass [`Self::is_move`] (the jump carries `dir.x = 1` for exactly that).
    pub fn is_jump(&self) -> bool {
        self.dir.y < -0.5
    }

    /// Signed horizontal command speed (`dir.x · speed`).
    pub fn vx(&self) -> f32 {
        self.dir.x * self.speed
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
