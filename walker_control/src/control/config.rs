// Control tuning knobs. See the item docs below.
/// Tuning for the control layer. Everything here is a *decision* knob;
/// solver hardware (compliance/ζ) lives in [`crate::actuate::ActuatorConfig`],
/// and rig geometry (bone lengths, torso length, hip height, floor) lives in
/// [`walker_math::LowerBodyConfig`] — seeded once from the rig at spawn, never
/// guessed here.
#[derive(Debug, Clone, Copy)]
pub struct ControlConfig {
    /// Max horizontal hip drift toward the foot midpoint while standing, px/s.
    pub stand_settle_rate: f32,
    /// Speed magnitude (px/s) below which a move command means "stop".
    pub move_threshold: f32,
    /// Boost: seconds to slide the FRONT foot (the one ahead of the hip in
    /// travel) to directly under the hip, then hold. The gather only needs to
    /// outlast the handover event (see [`boost_handover_due`]). The back foot
    /// stays planted: support is always BEHIND ξ while walking (see
    /// [`BoostStartCtrl`]).
    pub boost_gather_ts: f32,
    /// Boost→Walking handover lead, seconds: the DCM approximation
    /// `ξ ≈ com + v_com·τ` (τ ≈ 1/ω₀ at standing height). The launch releases
    /// when this leads past the frontmost foot — [`boost_handover_due`].
    pub boost_lead_tau: f32,
    /// Boost crouch time, seconds: the plant depths ease from the blueprint
    /// rest depths to `LowerBodyConfig::hip_height` over this window instead
    /// of stepping there on the first boost tick. A step on a planted chord is
    /// a velocity kick — a 5 px squash (`HIP_HEIGHT=98`) drove the hip
    /// 7→31 px/s DOWN and −11→−61 px/s BACKWARD in a single tick, walked the
    /// hip 9 px behind its start, and because ξ = com + v·τ then never passed
    /// the frontmost foot the launch never released: the boost ran its whole
    /// cell and the gait handed over with the CoM behind both plants.
    pub boost_crouch_ts: f32,
    /// Boost push-off, px: extend the BACK leg's chord (the one pointing
    /// against travel) this far along its own hip→foot direction, ramped in
    /// from half a gather window. The pushing foot is flagged `stance` for the
    /// duration — a swing foot rides the idle 1e-2 tether and has no authority
    /// to push with. Clamped to the reach the leg actually has left
    /// (`thigh + calf − chord`): the v10 back foot already sits at 111 px of a
    /// 110 px leg, so a push only has room AFTER a crouch — crouch first, then
    /// extend, exactly like a real launch. Default **0** (off).
    pub boost_push: f32,
    /// Boost push-off ramp, seconds (smoothstep; a step is a velocity kick).
    pub boost_push_ts: f32,
    /// Boost **step two**: move **both** plant targets this far BACKWARDS along
    /// travel, so both legs extend behind the body and the reaction pushes the
    /// hips FORWARD. 100 % of this displacement is forward travel, unlike the
    /// ~30 % a chord extension gives (the chord is ~18° off vertical).
    ///
    /// The launch is explicitly two steps, in this order:
    /// 1. **squash** — `rest_shift` eases both plant depths toward
    ///    `hip_height` over `boost_crouch_ts` (vertical only, nothing moves in
    ///    x), with both feet support so the HIP is pulled down;
    /// 2. **move both feet backwards** — this knob, starting only once step 1
    ///    has landed, because the legs need the crouch's reach room before they
    ///    can translate: each foot is clamped by its own
    ///    `sqrt(reach² − y²) − |x|` (~50 px for the gathered front foot, ~15 px
    ///    for the back one at `hip_height = 96`, none at the v10 rest depth).
    ///
    /// Release is unchanged: the DCM `ξ = com + v_com·τ` passing the frontmost
    /// foot ([`boost_handover_due`]). Default 15 px, **back foot only** — see
    /// [`Self::boost_kick_front`].
    pub boost_kick: f32,
    /// Boost step two, the **front** foot's share of the backward translation,
    /// px. Default **0**: the gathered front foot is the support the body is
    /// standing on, so dragging it backwards removes that support and tips the
    /// body back (measured: the two-feet version fell backwards). Keep this at 0
    /// and let the back leg do the pushing.
    pub boost_kick_front: f32,
    /// Boost kick-off ramp, seconds. Short = a kick, long = a shove: at 0.04 s
    /// a 15 px drive is ~375 px/s of foot speed, fast enough to beat the slip
    /// that turned the first (0.12 s, 8 px) attempt into a drag.
    pub boost_kick_ts: f32,
    /// Boost **hip thrust**, px/s² (`BOOST_HIP_ACCEL`). While the launch is
    /// pushing (`since ≥ boost_crouch_ts`), `actuate_stage` adds one tick of
    /// horizontal `Δv = dir · accel · dt` to the **hip particle `P3`**, as an
    /// idempotent velocity overwrite (last write wins, so a lost or duplicated
    /// application can never accumulate energy).
    ///
    /// This is the one place the launch puts force where it belongs. Every
    /// pose-level push can only move FEET, and a foot that slides delivers
    /// almost nothing (measured: 6 px of foot drag → 0.6 px of hip travel). The
    /// speed the gait inherits is the speed of the BODY, so it is set directly.
    /// At 300 px/s² over the 0.29 s launch that is ~87 px/s of forward speed —
    /// the cruise the plan asks for. 0 disables it.
    pub boost_hip_accel: f32,
    /// Jump **launch impulse**, px/s: the vertical `Δv_y` applied to the hip
    /// particle `P3` when the jump's power stroke fires, as an idempotent
    /// velocity write (same pattern as [`Self::boost_hip_accel`], on the other
    /// axis).
    ///
    /// This is the jump's *only* real authority. The pose-level strut is a
    /// rest-length servo whose travel is capped by the leg's extension budget:
    /// standing already sits at 104.5 of 110 px, leaving **5.5 px**, so the
    /// measured apex saturated there no matter what the law asked for, and any
    /// crouch deep enough to add stroke tipped the body 91° (see
    /// `plans/walker-jump-findings.md`). The legs keep their job — support and
    /// attitude — but the height comes from this impulse.
    ///
    /// `v0 = sqrt(2·g·apex)`; for `apex = 28 px`, `g = 980` ⇒ ~234 px/s.
    pub jump_launch_impulse: f32,
    /// Jump **Load→Launch gate**, chord ratio (`JUMP_FIRE_R`). Default `0.8`.
    ///
    /// The authored jump clip is a replay: its shape is a pure function of the
    /// stroke clock. The one place that hurt is `Load→Launch` — on a run-up hop
    /// the timer fired the power stroke while the feet were still unplanted, so
    /// the extension pushed into an unbraced stance (measured: apex +0.7 px, a
    /// lunge) instead of lifting the body. `plans/jump-ppo-residual-polar-
    /// action.md` §11's fix: hold the cursor at the crouch key until the
    /// MEASURED chord has actually compressed — `mean(|foot − hip|)/leg_len <
    /// jump_fire_r` over the touching feet — exactly as `Flight→Land` already
    /// waits for contact. The shape keys are untouched; only the advance rule
    /// for `t` gains a gate. `<= 0.0` disables the gate (pure clock replay).
    pub jump_fire_r: f32,
    /// Jump Load→Launch gate fallback, seconds (`JUMP_LOAD_CAP`). Default
    /// `0.30` — a little longer than the clip's natural `0.22 s` load, so a
    /// healthy crouch fires on compression and only a body that never loads
    /// waits for the cap. Never a hang: the stroke always launches.
    pub jump_load_cap: f32,
    /// Jump **landing hold**, seconds (`JUMP_LAND_HOLD`). Default `1.0`.
    ///
    /// Touchdown is the *start* of landing, not the end: the body still has to
    /// absorb the impact, kill its vertical velocity, and stand back up. The
    /// stroke's authored Land segment (`1.04 − 0.79 ≈ 0.25 s`, [`crate::jump_clip`])
    /// plays that absorb, and the controller then holds the **rest stance**
    /// while the body settles. The hold clock runs from **touchdown**, so this
    /// one second includes the absorb — "one second with the feet on the
    /// ground". The episode is only "landed" once the hold has elapsed **and**
    /// the body is finally grounded and upright —
    /// see [`crate::jump::JumpCtrl::landing_complete`].
    ///
    /// `0.0` restores the old behaviour (the stroke is over the moment the Land
    /// segment plays out), which respawned the body the instant it touched down.
    /// A **negative** value disables landing completion entirely, so the stroke
    /// simply re-hops while the jump intent is held (the pre-hold loop).
    pub jump_land_hold: f32,
    /// Jump landing hold **stability gate**, radians (`JUMP_LAND_LEAN`). Default
    /// `0.35`.
    ///
    /// The hold only counts as "landing properly" while the measured lean is
    /// inside this band. A body that lands and then tips over keeps the hold
    /// from completing, so landing is never declared on a toppling body — the
    /// fall gate (elsewhere) owns that failure. `<= 0` disables the check.
    pub jump_land_lean: f32,
    /// Attitude-loop closure: position gain on the MEASURED lean error
    /// (radians → radians). `0.0` keeps `upper_angle` a pure echo of the
    /// solver's model lean — the open loop whose damper (`−kd·ω`) sees fiction
    /// ω≈0 while the gait kicks the real torso, so the wobble grows until the
    /// body falls. Nonzero routes the command through
    /// [`walker_math::attitude_lean_pd`]: model lean = bias, correction PD on
    /// the measured lean/rate. This keeps the model's integral memory;
    /// hard-stamping θ/ω from reality instead is a gain-1 echo (zero restoring
    /// force) and collapsed FASTER (sync120: clamp by t=2.5, down by t=3).
    /// Gains are angle→angle, so they are ~450x smaller than the model's 45/11
    /// acceleration-domain pair. Sweep on walk_in_120 (10s track, same rig):
    /// (0,0) fell at ~9.5s with v_filt runaway 163→209; (0.4,0.2) fell at 5.5s
    /// — hard position feedback destabilizes; (0,0.15) damped wobble but still
    /// ran away to 202 and fell at 11.1s; (0.2,0.3) fell at 4.9s. The baked
    /// (0.1,0.15): v_filt steady ~150 through t=3–11, lean sd 0.02 (10x the
    /// baseline), survived the whole walk cell.
    pub att_closure_kp: f32,
    /// Attitude-loop closure: rate gain on the MEASURED lean rate (rad/s →
    /// radians). Damps the real wobble the fiction damper cannot see.
    pub att_closure_kd: f32,
    /// Stance-foot press, px (`STANCE_DEPTH`). Default **0** (off ⇒ the pose is
    /// bit-identical to the solver output). When nonzero, `WalkingCtrl::step`
    /// extends the STANCE leg's commanded foot a few px FURTHER along the
    /// hip→foot chord as the very last act of the controller, before the
    /// actuator reads the pose. Pressing along the leg axis (not straight down)
    /// loads the foot into the floor the way the strut actually pushes, and
    /// leaves the planner's geometry (`floor_y`, plants, swing targets) and the
    /// vertical loop completely untouched — it is a pure actuation preload.
    ///
    /// Shaped by a stance-phase envelope: mild at touchdown and liftoff,
    /// strongest mid-stance (`sin(π·age/T_stance)`), so it never yanks at the
    /// stance boundaries where the contact is being made/broken.
    pub stance_press_depth: f32,
    /// Stance **pin**, px-free switch (`STANCE_PIN`). Default **false**.
    ///
    /// The walking pose is emitted as `measured_hip + (plant − solver_hip)`, so
    /// every stance target rides the body: the commanded foot travels forward
    /// with the hip for the whole stance, and the actuator drags the real foot
    /// with it (measured: a stance foot moving at up to 1283 px/s while the
    /// body moves ~100). Friction cannot hold a point that is being carried —
    /// see `plans/actuator-frame-divergence.md`.
    ///
    /// When on, [`WalkingCtrl`] latches the stance foot's **world x** the first
    /// tick the leg is flagged stance, and emits every later tick of that
    /// stance at the latched x (released on lift-off). The strut rest length and
    /// the knee angle are both derived from the emitted pose, so the whole
    /// actuation chain then agrees with a foot that is actually planted: the
    /// leg pivots over the pin instead of chasing it. Only x is held — y keeps
    /// the hip-relative mapping, because every vertical re-anchor tried so far
    /// lost the over-extension the body was standing on.
    ///
    /// A physical hold (an external position constraint on the foot particle)
    /// was added on top of this and **reverted**: it does remove the residual
    /// ±13 px of ankle travel around the pin, but the walk loses the speed-
    /// control tendency and stops looking natural, because a foot that cannot
    /// move at all turns every servo error into body load. The command-side pin
    /// alone is the version that walks well. Default **true** (`STANCE_PIN=0`
    /// disables it).
    pub stance_pin: bool,
    /// Simple gait **commanded hip depth**, px below the measured hip to the
    /// foot target (Vello y-down). Smaller than the rig's standing hip→foot
    /// distance ⇒ the leg is asked to fold, the planted foot pushes back, and
    /// the body squats to this depth. The squat is what gives the stance leg
    /// horizontal reach: at `reach = 110` and depth `92`, the hip can travel
    /// `sqrt(110² − 92²) ≈ 60 px` over a pinned foot before full extension.
    /// **Must** stay below `thigh_len + calf_len − margin` or the hip cannot
    /// translate at all (a fully extended leg is a vertical strut).
    ///
    /// This is also the **standing rest depth**: [`super::standing`] holds the
    /// same squat when quiet, so the body does not fold down on the first step
    /// or unfold on a stop/clip hand-back. The old v10 rest stood at full
    /// extension (hip ≈ 103 px over the feet, chord ≈ reach) while this gait and
    /// every mocap clip's ready pose (`mocap_ready_height`, 88) are squashed —
    /// that height change was a visible pop at every transition and left a
    /// re-pressed clip starting from an unstable entry.
    pub walk_hip_height: f32,
    /// Seconds the **stand-up handoff** eases the commanded leg pose into the
    /// rest stance (`STAND_SETTLE`; default `0.15`).
    ///
    /// The walk/clip hands off a narrower stance than the quiet rest, and
    /// applying the splay in one tick is a velocity spike on the body (measured
    /// `P3vy −859 px/s`, a ~50 px pop). Easing over this window keeps the strut
    /// servo inside its rate envelope. It was 0.30 s when the rest also had to
    /// **extend 14 px** from the walk's squat; now the rest sits at
    /// `walk_hip_height`, so only the x-splay remains. A repeatability sweep
    /// (`plans/upper-body-wobble-and-mocap-tracking.md` §6) across a 0.15 s
    /// re-press gap found 0.15 s wins on every group (chest 1.32→1.08, knees
    /// 3.47→1.00, feet 5.46→1.60, hands 2.32→1.93 px) and halves the wait
    /// before a re-pressed clip repeats; the stop transient stays under the
    /// ~40 px/s no-pop line at 0.15 s (38.6 px/s) but reappears at 0.10 s
    /// (71.6 px/s). So 0.15 s is the floor. `0` steps instantly (the old pop).
    /// Also the window a mocap re-press must wait before its entry stance is
    /// repeatable.
    pub stand_settle_ts: f32,
    /// Terrain-climb deadband, px. When the lowest planted foot's surface is
    /// within this of the expected stance line (`hip.y + depth`), the gait is
    /// treated as flat: the hip target equals the measured hip, the swing foot
    /// uses the old hip-relative expression, and the vertical torso drive is
    /// exactly zero. This is what keeps `MAP=flat` bit-identical.
    pub climb_flat_eps: f32,
    /// Minimum terrain drop ahead, px, before a lost contact is believed to be a
    /// fall rather than a bump.
    ///
    /// Entering [`LocoMode::Airborne`] used to require only "no foot touches",
    /// which is unreliable on rough ground: the per-foot contact flag blips every
    /// few steps. Measured on the fbm map every one of the 9 remaining excursions
    /// was a **0.8–3.2 px drop lasting 1–3 ticks**, against a map whose largest
    /// adjacent-column step is 4 px; the stairs cliff is 280 px. A drop this size
    /// is a bump and the gait should just keep walking.
    pub airborne_min_drop: f32,
    /// A mocap clip is loaded, so a [`Command::mocap`](super::Command) may enter
    /// [`LocoMode::Mocap`]. Off until the harness/game installs a clip, so a
    /// mocap command with no clip can never strand the machine in a mode with no
    /// controller.
    pub mocap_available: bool,
    /// Gate a mocap launch on the standing settle: a clip press waits until the
    /// body has been in [`LocoMode::Standing`](super::LocoMode::Standing) for
    /// [`Self::stand_settle_ts`] before it starts.
    ///
    /// A press inside the settle window starts the clip from a disturbed entry
    /// stance and the replay diverges (measured on the throw: an immediate press
    /// gives a −3° launch and ~82 px/s different release speed,
    /// `plans/upper-body-wobble-and-mocap-trailing.md` §6). The squashed stand
    /// already halves that; this removes the residual entirely. Off by default —
    /// it adds a wait before a rapid re-press plays, which is a gameplay-feel
    /// call, not a correctness one (with it off, a rapid press still plays, just
    /// less repeatably).
    pub mocap_launch_gate: bool,
    /// Fraction of the clip's foot fore-aft motion (relative to its first frame)
    /// applied to the planted feet. `0` keeps the feet where they were on entry
    /// and only the chord/height follows the clip (safest: a planted foot
    /// dragged along the floor kicks the torso, see `jump_clip`); `1` follows the
    /// clip fully.
    pub mocap_x_follow: f32,
    /// Gain on the clip's torso lean (relative to its first frame).
    pub mocap_lean_gain: f32,
    /// Playback speed multiplier (`1` = the clip's own timing).
    pub mocap_speed: f32,
    /// Seconds to hold the last frame before handing back.
    pub mocap_hold_end: f32,
    /// Rig arm length (shoulder to hand), px, used to scale the clip's hand keys.
    pub mocap_arm_len: f32,
    /// Command the clip's hands (`false` leaves the arms alone; for isolating the
    /// arms' reaction on the body in QA).
    pub mocap_hands: bool,
    /// Emit the horizontal hip hold servo (`false` for isolating it in QA).
    pub mocap_hold: bool,
    /// Planted feet are fixed world points under a commanded (lowered) hip. `false`
    /// is the older behaviour: feet commanded hip-relative from the live hip.
    pub mocap_pin: bool,
    /// The mutual pose every clip starts and ends from: the hip this far above the
    /// planted feet (px, vertical), spine vertical, arms at the idle pose. The
    /// walk's own hip height, so walk, stand and clip share a posture. `<= 0`
    /// skips the ready pose and uses the entry stance.
    pub mocap_ready_height: f32,
    /// Lowest the hip may be commanded above the planted feet during a clip (px).
    /// The clip's squat is capped to `mocap_ready_height - mocap_min_height` below
    /// the ready pose; folding the legs deeper than ~60 px made both feet hop.
    pub mocap_min_height: f32,
    /// Seconds to ease from the entry state into the ready pose and then the
    /// clip's first frame.
    pub mocap_blend_in: f32,
    /// Seconds to ease from the clip's last frame back to the ready pose before
    /// handing back to Standing.
    pub mocap_blend_out: f32,
    /// Most the hip may be commanded below its entry height by the clip, px (the
    /// clip's own squat can be far deeper than the rig's legs can fold).
    pub mocap_max_drop: f32,
    /// Most a SWING foot may be commanded above its entry offset from the hip, px.
    /// Separate from the squat depth cap: a pitch's stride leg is raised to about
    /// hip height. The chord floor (20 px under the hip) still applies.
    pub mocap_max_lift: f32,
    /// Throw steer, radians: the hand of a limb that has a `release` event is rotated
    /// about its shoulder by this angle (positive = toward the floor, in the clip's
    /// y-down frame), ramped in over `mocap_throw_in` clip seconds before the release
    /// and out over `mocap_throw_out` after it. The hand then leaves in the steered
    /// direction instead of the ball being turned afterwards. `0` = the clip as is.
    pub mocap_throw_rot: f32,
    pub mocap_throw_in: f32,
    pub mocap_throw_out: f32,
    /// Seconds a foot's target takes to ramp from its last commanded position to
    /// the new target when it switches between planted and swing. A planted foot is
    /// re-pinned where it lands; without the ramp the target steps and the stiff
    /// legs turn that into a launch. `<= 0` steps instantly.
    pub mocap_foot_ramp: f32,
    /// A foot the clip lifts more than this many leg lengths above its lower
    /// foot is a free (swing) foot, not a planted one.
    pub mocap_lift_thresh: f32,

    /// Swing-foot terrain clearance, px. The commanded swing foot is never
    /// placed lower (larger y) than the highest traced surface between where it
    /// lifted off and where it is now, minus this margin. Without it the foot
    /// target is a straight line from tread to tread, so it hugs a riser FACE
    /// until the aim jumps a whole riser in one tick (measured: 10 ticks resting
    /// on `y=232` at `x=570`, then `(580, 192)` in a single frame on the stairs
    /// map) — the "kicks the step then slides off" symptom. The margin fades to
    /// zero at touchdown (`∝ sin²(πu)`) so the foot can still land on the tread.
    pub swing_clearance: f32,
    /// Vertical torso-servo ceiling, px/s (`CLIMB_V_MAX`). On terrain the hip
    /// tracks `lowest_planted_surface − depth`; this bounds how fast the body
    /// may rise (up a step, after the foot lands high) or descend (down a
    /// step, during the swing). The rise is real work, so keep it well under
    /// `step_height / swing_ts`.
    pub climb_v_max: f32,
    /// Vertical torso-servo gain, 1/s (`CLIMB_KP`): `α_y = kp·(v_y_target −
    /// v_hip.y)`. Higher = the hip chases the target harder.
    pub climb_kp: f32,
    /// Vertical torso-servo saturation, px/s² (`CLIMB_ACCEL`). Must exceed
    /// gravity so the servo can actually lift the torso up a step.
    pub climb_accel_max: f32,
    /// Pose-prediction velocity blend, weight on the **measured** hip speed at
    /// the START of a swing (`SWING_VBLEND_START`, `0..1`). The landing-pose
    /// prediction uses `v_blend = v_cmd·(1−w) + v_hip·w` with `w` interpolated
    /// from this value at `u = 0` to [`Self::swing_v_blend_end`] at `u = 1`.
    ///
    /// Early in a swing there is ample time to change speed, so the *command*
    /// (the target-moving status) should dominate the prediction — a measured
    /// velocity that is momentarily wrong (a braking tick, a contact spike)
    /// must not drag the plant. Late in the swing the feet must land on time,
    /// so the *measured* speed is the only honest forecast. Default `1.0`
    /// (weight measured) together with [`Self::swing_v_blend_end`] `1.0` is
    /// exactly the old `v_hip`-only prediction — flat stays bit-identical.
    pub swing_v_blend_start: f32,
    /// Pose-prediction velocity blend, weight on the **measured** hip speed at
    /// the END of a swing (`SWING_VBLEND_END`, `0..1`). See
    /// [`Self::swing_v_blend_start`]. A start `< 1` shifts the early prediction
    /// toward the command; keep the end at `1.0` (the landing prediction must
    /// be the measured speed).
    pub swing_v_blend_end: f32,
    /// Target-pose torso drive speed ceiling, px/s (`SWING_TARGET_VMAX`).
    /// Bounds the velocity the pose implies (`(mid − hip.x)/T_remaining`) so a
    /// short remaining time cannot ask for a teleport.
    pub swing_target_v_max: f32,
    /// Squat ramp, seconds. The depth eases from the measured entry depth to
    /// [`Self::walk_hip_height`] over this window; a step is a chord-velocity
    /// kick through the struts (see `boost_crouch_ts`).
    pub walk_crouch_ts: f32,
    /// Double-support dwell, seconds, between one foot's touchdown and the
    /// other's lift-off. Also sets the stance estimate used for the swing lead
    /// (`T_stance ≈ swing_ts + 2·double_ts`).
    ///
    /// Default **0**: the swings run back-to-back (one foot is always the
    /// support) instead of pausing with both planted. A 0.10 s dwell was
    /// measured as 13 frames of double support between every swing; removing
    /// it raised the walking speed 18.7 → 22.8 px/s with the same hip height
    /// and regular plant spacing. The FSM still needs the touchdown tick to
    /// register the new stance pin, so ~1-2 ticks of overlap remain — that is
    /// the discrete handoff, not a dwell.
    pub walk_double_ts: f32,
    /// Torso velocity servo gain, 1/s: `α = kp·(v_ref − v_hip.x)`. The drive
    /// is applied to `P2`+`P3` as a per-tick impulse (see
    /// [`ControlOut::torso_accel`]). This is **the** walking authority in the
    /// simple gait — the legs only place feet and hold height.
    pub walk_force_kp: f32,
    /// Torso drive saturation, px/s². Ground friction is the only reaction, so
    /// an unbounded command just slides the stance foot; keep the requested
    /// acceleration inside what one loaded foot can hold (≈ μ·g).
    pub walk_force_accel_max: f32,
    /// Speed below which a finished move command releases the gait back to
    /// [`LocoMode::Standing`], px/s. Above it the FSM keeps `Walking` alive so
    /// the torso servo can brake to a stop instead of the pose hold coasting
    /// into a fall.
    pub walk_stop_speed: f32,
    /// **Jump reproduction** — stance-leg extension time, seconds
    /// (`JUMP_EXTEND_TS`). Default `0.10`.
    ///
    /// The minimal jump probe (the known jump bug's reproducer): on a jump
    /// command the gait keeps stepping until a touching stance foot sits
    /// directly under the hip, then extends that stance leg **linearly** from
    /// its measured hip→foot depth to just inside full reach over this window.
    /// The controller then holds the extension (still in the walking state)
    /// while the body is airborne, and resumes the gait once the feet land again
    /// after this window plus a fixed `0.2 s` margin. Exposed as `JUMP_EXTEND_TS`
    /// for sweeps.
    pub walk_jump_extend_ts: f32,
    /// Jump launch: vertical **torso velocity servo** P gain, 1/s. During the
    /// first [`Self::jump_torso_ts`] seconds from the extension start the
    /// controller drives the torso pair (`P2`+`P3`) vertically toward
    /// `-v_launch` (`v_launch = sqrt(2·gravity·jump_apex)`) with
    /// `α_y = clamp(kp·(v_target_y − v_hip.y), ±jump_torso_accel_max)`.
    ///
    /// `actuate_stage` applies this as the SAME `Δv` to both torso particles, so
    /// it is a pure translation: the upright couple sees no error and does not
    /// eat it. This pins the launch **speed** independent of the gait phase /
    /// arm wobble / foot contact that made repeated jumps differ in height.
    /// `<= 0` disables the drive (pure leg-extension launch).
    pub jump_torso_kp: f32,
    /// Literal target upward torso speed at launch, px/s (`JUMP_TORSO_SPEED`).
    /// `> 0` overrides the apex-derived `sqrt(2·g·jump_apex)`; `<= 0` uses the
    /// apex-derived value. **Raise this to jump higher** (apex ∝ speed²).
    pub jump_torso_speed: f32,
    /// Jump torso-drive saturation, px/s² (`JUMP_TORSO_ACCEL`). Must exceed
    /// gravity to actually lift the torso.
    pub jump_torso_accel_max: f32,
    /// Jump torso-drive window, seconds from the extension start
    /// (`JUMP_TORSO_TS`). After it the drive stops and the body flies
    /// ballistically.
    pub jump_torso_ts: f32,
    /// Decoration: forward reach of the FREE (swing) leg at full leap, px. During
    /// the extension the free foot eases from its latched hip offset toward
    /// `hip + (facing·forward, depth − lift)`, so the knee swings forward like a
    /// leap. `0` disables.
    pub jump_swing_forward: f32,
    /// Decoration: how far the free foot lifts toward the hip at full leap, px.
    pub jump_swing_lift: f32,
    /// Route move commands through [`LocoMode::Learned`] instead of the authored
    /// [`Walking`](LocoMode::Walking) gait (`plans/ppo-learned-walker.md`).
    /// Off by default so every existing scene/test keeps the DCM pipeline; the
    /// training app and the `POLICY=` deploy path turn it on. The policy itself
    /// lives on `WalkerConfig` (this struct is `Copy`); see
    /// [`crate::walker::WalkerConfig::learned`].
    pub use_learned: bool,
    /// The gait is the standalone kinematic walker (`LowerBodyConfig::kinematic`).
    /// Mirrored here so the FSM can keep jump intent INSIDE the gait (a hop is a
    /// step where both feet swing) instead of routing it to the jump stroke.
    pub kinematic: bool,
}

impl Default for ControlConfig {
    fn default() -> Self {
        Self {
            // 0 ⇒ apex-derived impulse (`sqrt(2·g·apex)`): `JUMP_APEX` alone
            // produces the whole hop, matching `HopCtrl`/`JumpCtrl`. > 0 is a
            // literal launch speed, < 0 disables the impulse.
            jump_launch_impulse: 0.0,
            // Gate the authored Load→Launch on measured compression (§11).
            jump_fire_r: 0.8,
            jump_load_cap: 0.30,
            // Landing is a window, not an instant: 1.5 s of grounded time after
            // touchdown (absorb + a held rest stance) before the landing counts.
            // On touchdown the body is still extended and carries momentum; 1 s
            // was measured too short to settle.
            jump_land_hold: 1.5,
            jump_land_lean: 0.35,
            stand_settle_rate: 40.0,
            move_threshold: 5.0,
            // Deliberately BELOW the gait's own cruise lean (~0.15 rad): the
            // gathered feet already put ξ ahead of both plants at handover, so
            // the lean only needs to nudge, not launch. A hard tilt (0.25)
            // overshoots 120 px/s, sags z_com, and ω₀ = √(g/z_com) inflates
            // x_max — the runaway that collapsed the hip ~100 px. Measured
            // lean 0.05: symmetric steps, bounded sag, avg ~94 px/s.
            // Front foot sweeps 39.5 px inward over this window; the handover
            // event fires partway through it (~0.3 s), so the gather only has
            // to be fast enough to MEET ξ, never overshoot past it.
            boost_gather_ts: 0.4,
            // 1/ω₀ at hip_height ≈ 104 (ω₀ = √(980/104) ≈ 3.07): the DCM's
            // velocity lead over the CoM.
            boost_lead_tau: 0.33,
            // Long enough to be a ramp at 90 Hz (≈ 23 ticks), short enough
            // that the crouch is in place before the handover event.
            boost_crouch_ts: 0.25,
            // Off by default: the launch stays a pure leaned stance until a
            // sweep says the push helps.
            boost_push: 0.0,
            boost_push_ts: 0.3,
            // On by default, but the reach clamp makes it a no-op unless the
            // launch is crouched (see the field docs).
            boost_kick: 15.0,
            boost_kick_front: 0.0,
            boost_kick_ts: 0.04,
            // ~90 px/s of forward speed over the 0.29 s launch.
            boost_hip_accel: 300.0,
            // Validated on the 10s track (see the field docs): full-walk
            // survival + 10x wobble damping vs the open loop.
            att_closure_kp: 0.1,
            att_closure_kd: 0.15,
            // Off by default: the walking pose stays bit-identical to the
            // solver output until a sweep says otherwise.
            stance_press_depth: 0.0,
            // On by default: the stance foot holds its world x.
            stance_pin: true,
            // ~12 px below the QA rig's standing hip→foot depth (~104), so the
            // stance leg has real horizontal reach instead of standing at full
            // extension. Sweepable with WALK_HIP_HEIGHT.
            walk_hip_height: 92.0,
            // The measured handoff window (see the field docs); the rest no
            // longer moves vertically, so this is a splay-only ease now. 0.15 s
            // covers the whole window a re-pressed clip waits for repeatability
            // and stays under the stop-spike line; 0.10 s brings the spike back.
            stand_settle_ts: 0.15,
            // Half a grid cell: below this the surface is indistinguishable
            // from the expected stance line, so the climb path stays inert and
            // flat is bit-identical.
            climb_flat_eps: 2.0,
            // One threshold for both the walk's cliff/step decision and the
            // fall's ledge check: above a walkable stair riser (40 px) so the
            // gait can still step down a stair by squashing, below the ramp-end
            // cliff (~58 px) so that one is a cliff. A contact blip over a bump
            // (fbm adjacent step 4 px) must not hand the body to the fall.
            airborne_min_drop: 48.0,
            mocap_available: false,
            // Off by default: the gate is a gameplay-feel choice (a rapid re-press
            // waits for the stand to settle) and the squashed stand already
            // halves the entry divergence without it.
            mocap_launch_gate: false,
            mocap_x_follow: 0.0,
            mocap_lean_gain: 1.0,
            mocap_speed: 1.0,
            mocap_hold_end: 0.25,
            mocap_arm_len: 110.0,
            mocap_hands: true,
            mocap_hold: true,
            mocap_pin: true,
            mocap_ready_height: 88.0,
            mocap_min_height: 70.0,
            mocap_blend_in: 0.25,
            mocap_blend_out: 0.35,
            mocap_max_drop: 40.0,
            mocap_max_lift: 90.0,
            mocap_throw_rot: 0.0,
            mocap_throw_in: 0.35,
            mocap_throw_out: 0.25,
            mocap_foot_ramp: 0.10,
            mocap_lift_thresh: 0.12,
            // 6 px: enough to keep the boot off a riser face without visibly
            // inflating the arc. Faded by sin²(πu) so it never blocks touchdown.
            swing_clearance: 6.0,
            // ~280 px/s: a 40 px step in one swing, with headroom. Well under
            // the swing's peak foot speed so the rise reads as a stance push,
            // not a teleport.
            climb_v_max: 280.0,
            // Chase the vertical target with a stiff-but-damped servo.
            climb_kp: 8.0,
            // 3·g: enough authority to lift the body up a step in one stance.
            climb_accel_max: 3000.0,
            // Blend the landing-pose velocity prediction from the COMMAND
            // (early swing, plenty of time to change speed) to the MEASURED
            // hip velocity (late swing, the landing must be honest). With the
            // midpoint law and the stride anchor now evaluated on the actual
            // swing clock, the old command-only setting is what let the plant
            // drift when the torso speed was not exactly `v_cmd`.
            swing_v_blend_start: 0.0,
            swing_v_blend_end: 1.0,
            // A modest cap: the pose-implied velocity rarely needs more than a
            // stride per swing, and a larger ask would be a teleport.
            swing_target_v_max: 400.0,
            walk_crouch_ts: 0.25,
            // No double-support dwell: the next swing starts as the previous
            // foot lands (see the field docs). A 0.10 s dwell was 13 frames of
            // both-feet-planted between every swing.
            walk_double_ts: 0.0,
            // 120 px/s of error ⇒ 360 px/s², inside a ~0.35 g foot budget;
            // clamp so a slipped foot is never asked for more than it can hold.
            walk_force_kp: 3.0,
            walk_force_accel_max: 450.0,
            walk_stop_speed: 12.0,
            // A short linear stance-leg extension for the jump probe.
            walk_jump_extend_ts: 0.10,
            // Short vertical torso velocity servo at launch: pins the launch
            // speed so repeated jumps do not differ with gait phase / arm swing.
            jump_torso_kp: 20.0,
            // 0 ⇒ apex-derived (`sqrt(2·g·jump_apex)`); set a literal px/s to
            // override and jump higher/lower.
            jump_torso_speed: 0.0,
            jump_torso_accel_max: 12000.0,
            jump_torso_ts: 0.15,
            // Free-leg leap decoration for the simple jump. The ease is tied to
            // `walk_jump_extend_ts`, not a separate clock.
            jump_swing_forward: 30.0,
            jump_swing_lift: 25.0,
            // The authored gait is the default; the learned path is opted into
            // by the training app / `POLICY=` deploy.
            use_learned: false,
            kinematic: false,
        }
    }
}
