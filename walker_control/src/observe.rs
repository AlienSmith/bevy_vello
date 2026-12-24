//! The **observe** module — physics reality → [`Fiction`] (plan §1: `Observe`).
//!
//! One snapshot per fixed tick. The fiction is *measured input*, never a
//! parallel story (plan Law 2): every field is read from the physics world,
//! filtered for noise, and handed to the controller. The controller may not
//! measure anything itself; the observer may not decide anything.
//!
//! Derivation was audited against every measured-physics consumer in
//! [`walker_math::step_lower_body`](../../walker_math/src/walk.rs):
//!
//! | consumer | fiction field |
//! |---|---|
//! | `CaptureMeasure { com_x, v_com, z_com }` | `com`, `v_com` (height from config floor) |
//! | `RealityVertical { grounded, h_meas, vy_up }` | `grounded`, `hip`, `v_hip` |
//! | `foot_contact[i] { touching, foot_x }` | `feet[i].touching`, `feet[i].pos.x` |
//! | loop-3 PD `(theta_meas, omega_meas)` | `lean`, `lean_rate` |
//! | hip fiction stamp | `hip`, `v_hip` |
//!
//! Deliberately **not** here: swing/stance durations (config), move/jump
//! intent (the `Command` input), waist position (the controller needs the
//! *derived* attitude, not the raw shoulder), contact normals (the old thrust
//! gate retired with the pin architecture).
//!
//! # Frame
//! Vello **y-down** — the raw physics frame, like [`crate::actuate`]. The
//! controller's stamp maps signs/origin when feeding `walker_math`. Attitude
//! convention follows loop 3: the stick axis is `hip(P3) → waist(P2)`;
//! upright is `(0, -1)` ⇒ 0 rad, `+` = forward lean toward `+x`.
//!
//! Ported from [`measure.rs`](../../examples/game_lib/src/lower_body/measure.rs)
//! (CoM mass-weighting, EMA, torso pitch) and
//! [`ground.rs`](../../examples/game_lib/src/lower_body/hip_pin/ground.rs)
//! (foot contact debounce), with the pin-era extras stripped.

use glam::Vec2;

use crate::terrain_grid::TerrainGrid;

// ---------------------------------------------------------------------------
// The fiction: what observe submits to control
// ---------------------------------------------------------------------------

/// One per-tick snapshot of physics status. Pure input data (plan §1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Fiction {
    /// Fixed-step duration this snapshot was taken over, seconds.
    pub dt: f32,
    /// Measured hip (`P3`) position, Vello y-down.
    pub hip: Vec2,
    /// Measured hip velocity, EMA-filtered ([`ObserveConfig::tau`]).
    pub v_hip: Vec2,
    /// Measured stick attitude `θ` (hip→waist axis vs vertical, `+` = lean `+x`).
    pub lean: f32,
    /// EMA-filtered `dθ/dt`, rad/s. The attitude PD needs the rate, not just θ.
    pub lean_rate: f32,
    /// Mass-weighted whole-body CoM position (falls back to `hip` for an empty
    /// sample set, per the §7 P3-heavy budget where CoM ≈ hip anyway).
    pub com: Vec2,
    /// EMA-filtered mass-weighted CoM velocity.
    pub v_com: Vec2,
    /// EMA-filtered whole-body **angular momentum about the CoM**
    /// (px²/s per unit mass), Vello y-down: `L = Σ mᵢ (rᵢ.x·v'ᵢ.y − rᵢ.y·v'ᵢ.x) / Σ mᵢ`.
    ///
    /// Sign: a body whose upper mass is swinging toward `+x` about the CoM
    /// reads **positive** — the same sense as [`Self::lean`]'s `+ = lean +x`.
    /// This is the rotation the plain LIPM placement law ignores
    /// (`plans/raibert-xpbd-2d-walker.md` §5.7): the gait kicks the torso every
    /// step, and a point-mass capture point then aims a foot that the body
    /// rotates straight over. Consumed by [`crate::control::WalkingCtrl`] as
    /// the ALIPM term (`LowerBodyConfig::k_l`), and by the jump residual.
    pub ang_momentum: f32,
    /// EMA-filtered whole-body **spin rate about the CoM**, rad/s (`L / I`),
    /// with `I = Σ mᵢ |rᵢ|² / Σ mᵢ`. The rotational twin of [`Self::v_com`]:
    /// [`Self::lean_rate`] is the hip→waist *stick's* rate, this is the *body's*.
    /// The two diverge in flight, when the torso counter-rotates against the
    /// legs (`plans/jump-ppo-residual-polar-action.md` §10).
    pub omega_com: f32,
    /// Measured foot state `[left, right]`. Velocities are unfiltered (the
    /// math does not consume them; slip telemetry and gates do).
    pub feet: [FootState; 2],
    /// Debounced ground truth: any foot touching this tick or continuously
    /// grounded. NOT the gait clock — the measured failure mode it replaces:
    /// the clock claimed stance while both feet floated 48.9 % of ticks
    /// (`plans/vertical-stabilizer.md` §0).
    pub grounded: bool,
    /// A body part **other than a foot** touches non-character geometry this
    /// tick (knee, hip, torso, arm…). Raw contact, no EMA — the same "this
    /// tick" contract as the per-foot [`FootState::touching`] flag. Consumed by
    /// the jump-reward termination rule (`plans/reward_plan.md` §3): any
    /// non-foot link touching the ground ends the episode.
    pub body_contact: bool,
    /// Per-foot CCD detection hit `[left, right]`: the last detection tick
    /// resolved a contact hit for that foot. Independent of the collision-resolve
    /// submission (which may be suppressed by release_collision).
    pub feet_guarded: [bool; 2],
    /// World-aligned terrain height grid, centred on the hip
    /// ([`crate::terrain_grid`]). Filled one traced column at a time by the
    /// adapter; **all-unknown** until the first sample arrives, which is the
    /// "no terrain information ⇒ today's flat-floor behaviour" state.
    pub terrain: TerrainGrid,
    /// The **visible surface** grid, host-filled (e.g. the drawn snow top), for
    /// actions that must reach what is seen rather than what the feet stand on.
    /// `terrain` is the compressed support under the feet; this is the top a
    /// hand digs. **All-unknown** unless the host fills it; readers fall back
    /// to `terrain`.
    pub surface: TerrainGrid,
    /// Measured arm `[left, right]`: the shoulder and hand particles, when the
    /// rig has arm handles. Filled by `observe_stage`; `None` on a rig without
    /// arms and in every fixture that does not set it.
    pub arms: [Option<ArmSample>; 2],
}

/// One measured arm: the shoulder and hand particle positions (Vello y-down).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ArmSample {
    pub shoulder: Vec2,
    pub hand: Vec2,
}

impl Default for Fiction {
    fn default() -> Self {
        Self {
            dt: 0.0,
            hip: Vec2::ZERO,
            v_hip: Vec2::ZERO,
            lean: 0.0,
            lean_rate: 0.0,
            com: Vec2::ZERO,
            v_com: Vec2::ZERO,
            ang_momentum: 0.0,
            omega_com: 0.0,
            feet: [FootState::default(); 2],
            grounded: false,
            body_contact: false,
            feet_guarded: [false; 2],
            terrain: TerrainGrid::default(),
            surface: TerrainGrid::default(),
            arms: [None; 2],
        }
    }
}

/// One measured foot: position, velocity, raw 1-tick contact flag.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FootState {
    pub pos: Vec2,
    pub vel: Vec2,
    /// Raw contact this tick (no hysteresis — the gait clock compares contact
    /// against phase boundaries, where one tick matters; the hysteretic flag
    /// is the body-level `grounded`).
    pub touching: bool,
}

// ---------------------------------------------------------------------------
// Pure sampling input (built by the Bevy adapter, or by hand in tests)
// ---------------------------------------------------------------------------

/// One body particle for the CoM average. `inv_mass` follows the XPBD
/// convention (`m_i = 1 / inv_mass`); `inv_mass <= 0` ⇒ infinite mass, skipped.
#[derive(Debug, Clone, Copy, Default)]
pub struct ParticleSample {
    pub pos: Vec2,
    pub vel: Vec2,
    pub inv_mass: f32,
}

/// The measured hip particle plus the waist reference (`P2`) that defines the
/// stick axis. Only the *derived* attitude reaches the controller.
#[derive(Debug, Clone, Copy)]
pub struct HipSample {
    pub pos: Vec2,
    pub vel: Vec2,
    pub waist: Vec2,
}

/// One measured foot with its raw contact flag.
#[derive(Debug, Clone, Copy)]
pub struct FootSample {
    pub pos: Vec2,
    pub vel: Vec2,
    pub touching: bool,
    /// The foot CCD detected a contact hit for this foot on the last detection
    /// tick.
    pub guarded: bool,
}

/// One full tick's raw measurements (borrowed body slice — the owned variant
/// is [`OwnedRealitySample`], built by the adapter).
#[derive(Debug, Clone)]
pub struct RealitySample<'a> {
    pub dt: f32,
    pub hip: HipSample,
    pub feet: [FootSample; 2],
    /// All character particles (arms included), for the mass-weighted CoM.
    pub body: &'a [ParticleSample],
    /// A non-foot character collider touched the floor this tick.
    pub body_contact: bool,
}

/// Owned [`RealitySample`]: the adapter builds this from the ECS, then
/// [`Observer::observe`] borrows it for one tick.
#[derive(Debug, Clone)]
pub struct OwnedRealitySample {
    pub dt: f32,
    pub hip: HipSample,
    pub feet: [FootSample; 2],
    pub body: Vec<ParticleSample>,
    pub body_contact: bool,
}

impl OwnedRealitySample {
    /// Borrow as the slice-based sample for one [`Observer::observe`] call.
    pub fn as_sample(&self) -> RealitySample<'_> {
        RealitySample {
            dt: self.dt,
            hip: self.hip,
            feet: self.feet,
            body: &self.body,
            body_contact: self.body_contact,
        }
    }
}

// ---------------------------------------------------------------------------
// Filter + debounce state
// ---------------------------------------------------------------------------

/// Observer tuning. The EMA time constant applies to `v_hip`, `v_com`, and
/// `lean_rate` together (one knob, matching the committed `MEASURE_TAU`).
#[derive(Debug, Clone, Copy)]
pub struct ObserveConfig {
    /// EMA time constant, seconds. Default `0.03` (~3 ticks at 90 Hz): raw
    /// `v_com` carries the ±140 px/s gait-cycle ripple, which rang every
    /// consumer when fed directly (measured, 2026-10-29).
    pub tau: f32,
}

impl Default for ObserveConfig {
    fn default() -> Self {
        Self { tau: 0.03 }
    }
}

/// Ticks of continuous contact before a foot counts as grounded. Two at 90 Hz
/// ≈ 22 ms: rejects single-frame flicker at touchdown without delaying the
/// stance→swing decision noticeably.
pub const CONTACT_ON_TICKS: u32 = 2;
/// Ticks of continuous *no* contact before grounded drops. One: losing support
/// must act immediately, and the asymmetric `on` debounce already prevents
/// chatter.
pub const CONTACT_OFF_TICKS: u32 = 1;

/// Per-foot debounced contact state (ported from
/// [`ground.rs`](../../examples/game_lib/src/lower_body/hip_pin/ground.rs)).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FootDebounce {
    pub grounded: bool,
    pub on_ticks: u32,
    pub off_ticks: u32,
}

/// `alpha = dt / (tau + dt)`; `dt ≤ 0` or `tau ≤ 0` ⇒ `1.0` (snap).
#[inline]
pub fn ema_alpha(dt: f32, tau: f32) -> f32 {
    if dt <= 0.0 || tau <= 0.0 {
        1.0
    } else {
        dt / (tau + dt)
    }
}

/// Mass-weighted CoM over the samples; skips non-finite and `inv_mass ≤ 0`
/// (infinite-mass / static). Returns `(com, total_mass, n)` or `None`.
pub fn center_of_mass(samples: &[ParticleSample]) -> Option<(Vec2, f32, u32)> {
    let mut total = 0.0f32;
    let mut com = Vec2::ZERO;
    let mut n = 0u32;
    for s in samples {
        if !s.pos.is_finite() || !s.inv_mass.is_finite() || s.inv_mass <= 0.0 {
            continue;
        }
        let m = 1.0 / s.inv_mass;
        total += m;
        com += s.pos * m;
        n += 1;
    }
    if total <= 0.0 {
        return None;
    }
    Some((com / total, total, n))
}

/// Mass-weighted CoM velocity; `None` when nothing contributed a finite value.
pub fn com_velocity(samples: &[ParticleSample]) -> Option<Vec2> {
    let mut total = 0.0f32;
    let mut v = Vec2::ZERO;
    for s in samples {
        if !s.vel.is_finite() || !s.inv_mass.is_finite() || s.inv_mass <= 0.0 {
            continue;
        }
        let m = 1.0 / s.inv_mass;
        total += m;
        v += s.vel * m;
    }
    if total <= 0.0 {
        return None;
    }
    Some(v / total)
}

/// Whole-body **angular momentum per unit mass** about the CoM, plus the
/// **moment of inertia per unit mass** used to turn it into a spin rate:
///
/// ```text
/// rᵢ = posᵢ − com ;  v'ᵢ = velᵢ − v_com ;  mᵢ = 1/inv_massᵢ
/// L  = Σ mᵢ (rᵢ.x·v'ᵢ.y − rᵢ.y·v'ᵢ.x) / Σ mᵢ      // px²/s
/// I  = Σ mᵢ |rᵢ|² / Σ mᵢ                           // px²
/// ```
///
/// Same mass-weighted, skip-non-finite contract as [`center_of_mass`] and
/// [`com_velocity`]. `None` when nothing finite contributed; `I` may be `0` for
/// an all-at-CoM sample set, so callers guard the division.
///
/// Sign follows the Vello y-down frame and [`attitude_pitch`]: a body tipping
/// forward (upper mass moving `+x` about the CoM) reads **positive** `L`.
pub fn com_angular_momentum(
    samples: &[ParticleSample],
    com: Vec2,
    v_com: Vec2,
) -> Option<(f32, f32)> {
    let mut total = 0.0f32;
    let mut l = 0.0f32;
    let mut i = 0.0f32;
    for s in samples {
        if !s.pos.is_finite() || !s.vel.is_finite() || !s.inv_mass.is_finite() || s.inv_mass <= 0.0
        {
            continue;
        }
        let m = 1.0 / s.inv_mass;
        let r = s.pos - com;
        let v = s.vel - v_com;
        total += m;
        l += m * (r.x * v.y - r.y * v.x);
        i += m * r.length_squared();
    }
    if total <= 0.0 {
        return None;
    }
    Some((l / total, i / total))
}

/// Stick attitude from the `hip → waist` axis against world vertical, Vello
/// y-down. Upright `(0, -1)` ⇒ 0 rad; `+` = forward lean toward `+x`.
/// Degenerate (zero-length) axes ⇒ `0`.
#[inline]
pub fn attitude_pitch(hip: Vec2, waist: Vec2) -> f32 {
    let axis = waist - hip;
    if axis.length_squared() < 1e-6 {
        0.0
    } else {
        axis.x.atan2(-axis.y)
    }
}

/// Advance one foot's debounce by one raw contact tick. Asymmetric by design:
/// gaining contact needs [`CONTACT_ON_TICKS`], losing it is immediate
/// ([`CONTACT_OFF_TICKS`]).
pub fn debounce_contact(prev: FootDebounce, touching: bool) -> FootDebounce {
    let on_ticks = if touching {
        prev.on_ticks.saturating_add(1)
    } else {
        0
    };
    let off_ticks = if touching {
        0
    } else {
        prev.off_ticks.saturating_add(1)
    };
    let grounded = if touching {
        on_ticks >= CONTACT_ON_TICKS
    } else if prev.grounded {
        off_ticks < CONTACT_OFF_TICKS
    } else {
        false
    };
    FootDebounce {
        grounded,
        on_ticks,
        off_ticks,
    }
}

/// Persistent observer state: EMA filters + foot hysteresis. The first tick
/// **snaps** each filter to its raw value (`primed`), so boot never blends
/// from zero.
#[derive(Debug, Clone, Copy, Default)]
pub struct Observer {
    /// The current snapshot — observe's product, control's input. Lives here
    /// (not as a free component field) because the observer is its only
    /// producer; `Default` is a zeroed fiction until the first tick.
    pub fiction: Fiction,
    v_hip: Vec2,
    v_com: Vec2,
    /// EMA state of [`Fiction::ang_momentum`] / [`Fiction::omega_com`] — the
    /// same filter contract as the velocities (one `tau`, first tick snaps).
    ang_mom: f32,
    omega_com: f32,
    theta_prev: f32,
    omega: f32,
    primed: bool,
    feet: [FootDebounce; 2],
    /// Pre-filter reads of the most recent tick, for the reality telemetry
    /// columns (plan §3b): the CSV must show what the filter smoothed.
    pub raw: RawReality,
    /// The world-aligned terrain grid, maintained once per tick
    /// ([`TerrainGrid::maintain`]) and stamped with whatever the adapter traced
    /// ([`Self::sample_terrain`]). Lives here rather than only in the fiction
    /// because it is *state across ticks* — the fiction is its snapshot.
    pub terrain: TerrainGrid,
    /// The host-published **visible surface** grid (see [`Fiction::surface`]),
    /// kept here so it survives the per-tick fiction rebuild; the host calls
    /// [`Self::publish_surface`] whenever it has something newer.
    pub surface: TerrainGrid,
}

/// The unfiltered signal behind the current [`Fiction`]. Telemetry only;
/// nothing in the control path reads it.
#[derive(Debug, Clone, Copy, Default)]
pub struct RawReality {
    pub v_hip: Vec2,
    pub v_com: Vec2,
    pub lean: f32,
    pub lean_rate: f32,
    pub com: Vec2,
    /// Pre-filter [`Fiction::ang_momentum`].
    pub ang_momentum: f32,
    /// Pre-filter [`Fiction::omega_com`].
    pub omega_com: f32,
}

impl Observer {
    pub fn new() -> Self {
        Self::default()
    }

    /// One observe tick: raw measurements in, [`Fiction`] out.
    ///
    /// Filtering contract (plan D2): velocities and the attitude rate are
    /// EMAs with time constant `cfg.tau`; positions and the raw touch flag
    /// pass through untouched. The first tick snaps each filter to the raw
    /// sample so boot transients cannot smear into the fiction.
    pub fn observe(&mut self, s: &RealitySample, cfg: &ObserveConfig) -> Fiction {
        let alpha = ema_alpha(s.dt, cfg.tau);

        // The terrain window rides the hip: slide it onto this tick's cell and
        // age its samples. Done here (once per tick) so every consumer sees a
        // grid that is aligned to the same hip position as the rest of the
        // fiction.
        self.terrain.maintain(s.hip.pos.x);

        // --- attitude: raw θ, finite-differenced + EMA'd rate ---
        let theta = attitude_pitch(s.hip.pos, s.hip.waist);
        let omega_raw = if self.primed && s.dt > 0.0 {
            (theta - self.theta_prev) / s.dt
        } else {
            0.0
        };
        self.omega = if self.primed {
            self.omega + (omega_raw - self.omega) * alpha
        } else {
            omega_raw
        };
        self.theta_prev = theta;

        // --- filtered velocities ---
        let v_hip_raw = if s.hip.vel.is_finite() {
            s.hip.vel
        } else {
            Vec2::ZERO
        };
        self.v_hip = if self.primed {
            self.v_hip + (v_hip_raw - self.v_hip) * alpha
        } else {
            v_hip_raw
        };

        let v_com_raw = com_velocity(s.body).unwrap_or(v_hip_raw);
        self.v_com = if self.primed {
            self.v_com + (v_com_raw - self.v_com) * alpha
        } else {
            v_com_raw
        };

        // --- CoM position: mass-weighted, hip fallback when degenerate ---
        let com = center_of_mass(s.body)
            .map(|(c, _, _)| c)
            .unwrap_or(s.hip.pos);

        // --- rotational CoM state: L and ω about the mass centre ---
        // Same particle set as the linear channels above, with the FILTERED
        // `v_com` so `L` and `v_com` describe one body motion. A degenerate set
        // (no finite masses, or every particle at the CoM) reads zero spin
        // rather than a NaN. `L` is the term the plain point-mass capture point
        // cannot see — a step injects rotation, and without it the law aims a
        // foot that the body rotates straight over.
        let (l_raw, inertia) = com_angular_momentum(s.body, com, self.v_com).unwrap_or((0.0, 0.0));
        let omega_com_raw = if inertia > 1e-6 { l_raw / inertia } else { 0.0 };
        self.ang_mom = if self.primed {
            self.ang_mom + (l_raw - self.ang_mom) * alpha
        } else {
            l_raw
        };
        self.omega_com = if self.primed {
            self.omega_com + (omega_com_raw - self.omega_com) * alpha
        } else {
            omega_com_raw
        };
        self.primed = true;

        // --- feet + hysteresis ---
        let mut feet = [FootState::default(); 2];
        for i in 0..2 {
            self.feet[i] = debounce_contact(self.feet[i], s.feet[i].touching);
            feet[i] = FootState {
                pos: s.feet[i].pos,
                vel: s.feet[i].vel,
                touching: s.feet[i].touching,
            };
        }
        // Support truth: touching *this tick* (raw — the same way the old
        // `GroundSupport` counted live contacts) or continuously grounded.
        let grounded =
            feet[0].touching || feet[1].touching || self.feet[0].grounded || self.feet[1].grounded;

        self.raw = RawReality {
            v_hip: v_hip_raw,
            v_com: v_com_raw,
            lean: theta,
            lean_rate: omega_raw,
            com,
            ang_momentum: l_raw,
            omega_com: omega_com_raw,
        };

        let fiction = Fiction {
            dt: s.dt,
            hip: s.hip.pos,
            v_hip: self.v_hip,
            lean: theta,
            lean_rate: self.omega,
            com,
            v_com: self.v_com,
            ang_momentum: self.ang_mom,
            omega_com: self.omega_com,
            feet,
            grounded,
            body_contact: s.body_contact,
            feet_guarded: [s.feet[0].guarded, s.feet[1].guarded],
            terrain: self.terrain,
            surface: self.surface,
            arms: self.fiction.arms,
        };
        self.fiction = fiction;
        fiction
    }

    /// Publish the host's **visible surface** grid (e.g. the drawn snow top) for
    /// hand actions; stamped into the current fiction snapshot and kept across
    /// ticks (a grid centred on the hip, like the terrain window). The observer
    /// never traces it — the host owns it — so an unfilled grid stays unknown
    /// and readers fall back to [`Fiction::terrain`].
    pub fn publish_surface(&mut self, surface: TerrainGrid) {
        self.surface = surface;
        self.fiction.surface = surface;
    }

    /// Record the measured arm particles (shoulder + hand) into the current
    /// fiction snapshot; `None` = the rig has no arm handles.
    pub fn publish_arms(&mut self, arms: [Option<ArmSample>; 2]) {
        self.fiction.arms = arms;
    }

    /// Stamp one traced column into the grid and re-expose it through the
    /// current fiction snapshot. Called by the adapter with the answer to a
    /// previous tick's probe (one tick of latency by construction).
    pub fn sample_terrain(&mut self, x: f32, y: Option<f32>) -> bool {
        let stored = self.terrain.sample(x, y);
        self.fiction.terrain = self.terrain;
        stored
    }

    /// The grid itself (state across ticks, not the snapshot).
    pub fn terrain(&self) -> &TerrainGrid {
        &self.terrain
    }

    /// Debounced per-foot support state (telemetry; the fiction exposes only
    /// the aggregate `grounded`).
    pub fn foot_debounce(&self) -> [FootDebounce; 2] {
        self.feet
    }
}

// ---------------------------------------------------------------------------
// Bevy adapter — particles + collision batch → OwnedRealitySample → Fiction
// ---------------------------------------------------------------------------

/// Entity handles for one observer: the hip/waist/foot particles (physics
/// entities) and the foot *collider* entities used to attribute contacts in
/// [`CollisionEventBatch`].
#[derive(Debug, Clone, Copy)]
pub struct ObserveHandles {
    /// Hip particle (`P3`).
    pub hip: bevy::prelude::Entity,
    /// Waist particle (`P2`) — defines the stick axis with the hip.
    pub waist: bevy::prelude::Entity,
    /// Foot particles `[left, right]`.
    pub feet: [bevy::prelude::Entity; 2],
    /// Foot colliders `[left, right]` for contact attribution.
    pub foot_colliders: [bevy::prelude::Entity; 2],
}

/// One observe tick end-to-end: gather from the ECS, filter, submit fiction,
/// and stamp the answer to last tick's terrain probe.
#[allow(clippy::too_many_arguments)]
pub fn observe_tick(
    handles: &ObserveHandles,
    character: bevy::prelude::Entity,
    p_q: &bevy::prelude::Query<&bevy_vello::integrations::physics::VelloParticle>,
    colliders: &bevy::prelude::Query<&bevy_vello::VelloCollider>,
    batch: Option<&bevy_vello::collision::CollisionEventBatch>,
    rays: Option<&bevy_vello::collision::RayTraceBatch>,
    observer: &mut Observer,
    cfg: &ObserveConfig,
    dt: f32,
) -> Fiction {
    let mut owned = sample(handles, character, p_q, colliders, batch);
    owned.dt = dt;
    // `observe` slides the terrain window onto this tick's hip cell and ages it.
    observer.observe(&owned.as_sample(), cfg);
    // The probes were cast last tick; stamp every answer AFTER the slide so each
    // lands in the window the hip is in now (the sample is a world fact, the slot
    // is not). Several columns can be pending at once — the window refills all
    // the columns a fast hip just exposed — so this must be a loop, not a single
    // `find`, or all but the first would be silently dropped and stay Unknown.
    if let Some(batch) = rays {
        for (x, y) in probe_results(batch, character) {
            observer.sample_terrain(x, y);
        }
    }
    observer.fiction
}

/// The first terrain probe this walker cast **last tick** — convenience over
/// [`probe_results`] when only one is of interest.
pub fn probe_result(
    batch: &bevy_vello::collision::RayTraceBatch,
    character: bevy::prelude::Entity,
) -> Option<(f32, Option<f32>)> {
    probe_results(batch, character).next()
}

/// **Every** terrain probe this walker cast last tick: for each, the column x it
/// was cast at and the surface the ray found (`None` = the ray hit nothing).
///
/// The adapter emits one ray per missing grid column per tick, so several can be
/// pending; folding only the first would drop the rest and leave those columns
/// `Unknown`. A single entry only means no ray came back (a dropped/late batch
/// entry).
///
/// Conversion: the raytrace works in **bevy space (y-up, scaled)**, so each hit
/// point is un-scaled exactly as `redistribute_raytrace_results` does, then
/// y-flipped back into the Vello frame the grid lives in.
pub fn probe_results<'a>(
    batch: &'a bevy_vello::collision::RayTraceBatch,
    character: bevy::prelude::Entity,
) -> impl Iterator<Item = (f32, Option<f32>)> + 'a {
    let scale = 1.0 / bevy_vello::collision::VELLO_COLLISION_WORLD_RATIO;
    batch
        .entries
        .iter()
        .filter(move |e| e.command.source_entity == character)
        .map(move |e| {
            let x = e.command.origin.x; // bevy x == vello x
                                        // bevy hit y = -point_y·scale ⇒ vello y = +point_y·scale.
            let y = e.hit_entity.map(|_| e.result.point_y * scale);
            (x, y)
        })
}

/// Gather one tick into the owned sample: read every character particle
/// (mass-weighted CoM body), the hip/waist/foot particles, and the raw
/// per-foot contacts from last tick's [`CollisionEventBatch`].
///
/// The batch is written by `run_gpu_collision` at the end of FixedUpdate and
/// read here at the start of the next tick — the intended 1-tick detect→respond
/// lag, unchanged from the old bridge. `dt` is left `0.0`; the caller stamps it.
pub fn sample(
    handles: &ObserveHandles,
    character: bevy::prelude::Entity,
    p_q: &bevy::prelude::Query<&bevy_vello::integrations::physics::VelloParticle>,
    colliders: &bevy::prelude::Query<&bevy_vello::VelloCollider>,
    batch: Option<&bevy_vello::collision::CollisionEventBatch>,
) -> OwnedRealitySample {
    let touching = batch
        .map(|b| contacts_for_feet(b, colliders, handles.foot_colliders))
        .unwrap_or([false; 2]);
    let body_contact = batch
        .map(|b| contacts_for_body(b, colliders, handles.foot_colliders))
        .unwrap_or(false);

    // Whole-character particle sweep (CoM body). `VelloParticle.root_entity`
    // identifies the character, so no game-side component types are needed.
    let mut body = Vec::new();
    for p in p_q.iter() {
        if p.root_entity != character {
            continue;
        }
        let part = p.particle;
        body.push(ParticleSample {
            pos: part.pos,
            vel: part.velocity,
            inv_mass: part.inv_mass,
        });
    }

    let g = |e: bevy::prelude::Entity| p_q.get(e).ok().map(|p| p.particle);
    let (hip_pos, hip_vel) = g(handles.hip)
        .map(|p| (p.pos, p.velocity))
        .unwrap_or((Vec2::ZERO, Vec2::ZERO));
    let waist = g(handles.waist).map(|p| p.pos).unwrap_or(Vec2::ZERO);
    let mut feet = [
        FootSample {
            pos: Vec2::ZERO,
            vel: Vec2::ZERO,
            touching: touching[0],
            guarded: false,
        },
        FootSample {
            pos: Vec2::ZERO,
            vel: Vec2::ZERO,
            touching: touching[1],
            guarded: false,
        },
    ];
    for i in 0..2 {
        if let Ok(vp) = p_q.get(handles.feet[i]) {
            feet[i].pos = vp.particle.pos;
            feet[i].vel = vp.particle.velocity;
            feet[i].guarded = vp.ccd_hit;
        }
    }

    OwnedRealitySample {
        dt: 0.0,
        hip: HipSample {
            pos: hip_pos,
            vel: hip_vel,
            waist,
        },
        feet,
        body,
        body_contact,
    }
}

/// Raw-contact attribution: does any **non-foot** soft collider touch the floor
/// this tick? The twin of [`contacts_for_feet`], returning true for any
/// character collider that is not one of the two foot colliders — the
/// "knee/hip/torso hit the deck" signal the jump reward terminates on
/// (`plans/reward_plan.md` §3).
pub fn contacts_for_body(
    batch: &bevy_vello::collision::CollisionEventBatch,
    colliders: &bevy::prelude::Query<&bevy_vello::VelloCollider>,
    foot_colliders: [bevy::prelude::Entity; 2],
) -> bool {
    for entry in &batch.entries {
        let ev = &entry.event;
        let a_soft = colliders
            .get(ev.entity_a)
            .map(|c| c.is_soft_body())
            .unwrap_or(false);
        let b_soft = colliders
            .get(ev.entity_b)
            .map(|c| c.is_soft_body())
            .unwrap_or(false);
        if a_soft == b_soft {
            continue; // character vs character (or static vs static)
        }
        let soft_entity = if a_soft { ev.entity_a } else { ev.entity_b };
        if !foot_colliders.contains(&soft_entity) {
            return true;
        }
    }
    false
}

/// Raw-contact attribution for the two foot colliders from last tick's batch:
/// a foot counts when its soft body collided with a NON-soft entity (floor).
/// Same-side or soft-vs-soft pairs are ignored (mirrors the old ground layer).
pub fn contacts_for_feet(
    batch: &bevy_vello::collision::CollisionEventBatch,
    colliders: &bevy::prelude::Query<&bevy_vello::VelloCollider>,
    foot_colliders: [bevy::prelude::Entity; 2],
) -> [bool; 2] {
    let mut out = [false; 2];
    for entry in &batch.entries {
        let ev = &entry.event;
        let a_soft = colliders
            .get(ev.entity_a)
            .map(|c| c.is_soft_body())
            .unwrap_or(false);
        let b_soft = colliders
            .get(ev.entity_b)
            .map(|c| c.is_soft_body())
            .unwrap_or(false);
        if a_soft == b_soft {
            continue; // character vs character (or static vs static)
        }
        let soft_entity = if a_soft { ev.entity_a } else { ev.entity_b };
        for (slot, foot) in out.iter_mut().zip(foot_colliders) {
            if soft_entity == foot {
                *slot = true;
            }
        }
    }
    out
}

// ---------------------------------------------------------------------------
// Tests (pure core; the adapter is exercised at the harness level)
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn standing_body() -> Vec<ParticleSample> {
        // Hip-heavy budget (§7): P3 carries most of the mass.
        vec![
            ParticleSample {
                pos: Vec2::new(0.0, -140.0),
                vel: Vec2::new(10.0, 0.0),
                inv_mass: 1.0 / 8.0,
            },
            ParticleSample {
                pos: Vec2::new(0.0, -180.0),
                vel: Vec2::new(10.0, 0.0),
                inv_mass: 1.0 / 2.0,
            },
            ParticleSample {
                pos: Vec2::new(-20.0, -120.0),
                vel: Vec2::new(10.0, 0.0),
                inv_mass: 1.0,
            },
        ]
    }

    fn sample_at(
        dt: f32,
        hip: Vec2,
        v_hip: Vec2,
        waist: Vec2,
        touching: [bool; 2],
        body: &[ParticleSample],
    ) -> RealitySample<'_> {
        RealitySample {
            dt,
            hip: HipSample {
                pos: hip,
                vel: v_hip,
                waist,
            },
            feet: [
                FootSample {
                    pos: Vec2::new(-20.0, -90.0),
                    vel: v_hip,
                    touching: touching[0],
                    guarded: false,
                },
                FootSample {
                    pos: Vec2::new(20.0, -90.0),
                    vel: v_hip,
                    touching: touching[1],
                    guarded: false,
                },
            ],
            body,
            body_contact: false,
        }
    }

    #[test]
    fn first_tick_snaps_filters_to_raw_values() {
        let mut o = Observer::new();
        let cfg = ObserveConfig::default();
        let f = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::new(0.0, -140.0),
                Vec2::new(100.0, 0.0),
                Vec2::new(0.0, -180.0),
                [false, false],
                &standing_body(),
            ),
            &cfg,
        );
        // Snap, not blend-from-zero: a boot step at 100 px/s reads 100, not ~3.
        assert!((f.v_hip.x - 100.0).abs() < 1e-6, "v_hip {}", f.v_hip.x);
        assert_eq!(f.lean_rate, 0.0, "no rate can exist on the first tick");
    }

    #[test]
    fn ema_smooths_gait_ripple_in_com_velocity() {
        let mut o = Observer::new();
        let cfg = ObserveConfig { tau: 0.1 };
        let base = ParticleSample {
            pos: Vec2::ZERO,
            vel: Vec2::ZERO,
            inv_mass: 1.0,
        };
        let dt = 1.0 / 90.0;
        let mut last = Fiction {
            dt,
            hip: Vec2::ZERO,
            v_hip: Vec2::ZERO,
            lean: 0.0,
            lean_rate: 0.0,
            com: Vec2::ZERO,
            v_com: Vec2::ZERO,
            ang_momentum: 0.0,
            omega_com: 0.0,
            feet: [FootState::default(); 2],
            grounded: false,
            body_contact: false,
            feet_guarded: [false; 2],
            ..Fiction::default()
        };
        // Ripple: alternating 400 / 200 → true average 300.
        for i in 0..90 {
            let speed = if i % 2 == 0 { 400.0 } else { 200.0 };
            let body = [ParticleSample {
                vel: Vec2::new(speed, 0.0),
                ..base
            }];
            last = o.observe(
                &sample_at(
                    dt,
                    Vec2::ZERO,
                    Vec2::new(speed, 0.0),
                    Vec2::ZERO,
                    [false, false],
                    &body,
                ),
                &cfg,
            );
        }
        assert!(
            (last.v_com.x - 300.0).abs() < 40.0,
            "EMA must center the ripple on its mean, got {}",
            last.v_com.x
        );
        assert!(
            (last.v_com.x - 400.0).abs() > 50.0,
            "the filtered signal must not be the raw ripple"
        );
    }

    #[test]
    fn ema_alpha_formula_and_guards() {
        assert!((ema_alpha(1.0, 1.0) - 0.5).abs() < 1e-6);
        assert_eq!(ema_alpha(0.0, 1.0), 1.0);
        assert_eq!(ema_alpha(1.0, 0.0), 1.0);
        assert_eq!(ema_alpha(-1.0, -1.0), 1.0);
    }

    #[test]
    fn com_mass_weights_and_skips_statics() {
        let samples = [
            ParticleSample {
                pos: Vec2::new(0.0, 0.0),
                vel: Vec2::new(0.0, 0.0),
                inv_mass: 1.0, // m = 1
            },
            ParticleSample {
                pos: Vec2::new(10.0, 0.0),
                vel: Vec2::new(0.0, 0.0),
                inv_mass: 0.5, // m = 2, twice the pull
            },
            ParticleSample {
                pos: Vec2::new(500.0, 500.0),
                vel: Vec2::new(f32::NAN, 0.0),
                inv_mass: 0.0, // infinite mass — skipped
            },
        ];
        let (com, total, n) = center_of_mass(&samples).unwrap();
        assert_eq!(n, 2);
        assert!((total - 3.0).abs() < 1e-5, "total {total}");
        assert!((com.x - 20.0 / 3.0).abs() < 1e-4, "com {com}");
    }

    #[test]
    fn com_angular_momentum_sees_spin_and_ignores_pure_translation() {
        // Plan §10: a two-mass dumbbell spinning about its CoM. Top mass (above
        // the CoM, y-down ⇒ r.y < 0) moving +x reads POSITIVE L — a forward tip.
        let spin = [
            ParticleSample {
                pos: Vec2::new(0.0, -10.0),
                vel: Vec2::new(10.0, 0.0),
                inv_mass: 1.0,
            },
            ParticleSample {
                pos: Vec2::new(0.0, 10.0),
                vel: Vec2::new(-10.0, 0.0),
                inv_mass: 1.0,
            },
        ];
        let (l, i) = com_angular_momentum(&spin, Vec2::ZERO, Vec2::ZERO).unwrap();
        assert!(
            (l - 100.0).abs() < 1e-4,
            "forward-tip L must be positive, got {l}"
        );
        assert!(
            (i - 100.0).abs() < 1e-4,
            "I is the mass-weighted |r|², got {i}"
        );

        // The same dumbbell translated rigidly carries NO spin: subtracting the
        // CoM velocity kills every relative velocity.
        let drift = [
            ParticleSample {
                pos: Vec2::new(0.0, -10.0),
                vel: Vec2::new(250.0, -40.0),
                inv_mass: 1.0,
            },
            ParticleSample {
                pos: Vec2::new(0.0, 10.0),
                vel: Vec2::new(250.0, -40.0),
                inv_mass: 1.0,
            },
        ];
        let v_com = com_velocity(&drift).unwrap();
        let (l, _) = com_angular_momentum(&drift, Vec2::ZERO, v_com).unwrap();
        assert!(
            l.abs() < 1e-4,
            "pure translation must read zero spin, got {l}"
        );

        // Nothing finite contributes ⇒ None (the observe() caller maps it to 0).
        assert!(com_angular_momentum(&[], Vec2::ZERO, Vec2::ZERO).is_none());
    }

    #[test]
    fn attitude_upright_is_zero_and_forward_lean_is_positive() {
        // y-down frame: waist above the hip is (0, -L) ⇒ 0 rad.
        assert!(attitude_pitch(Vec2::new(0.0, -140.0), Vec2::new(0.0, -180.0)).abs() < 1e-6);
        // Waist tilted toward +x (forward lean) ⇒ positive θ.
        let t = attitude_pitch(Vec2::new(0.0, -140.0), Vec2::new(20.0, -180.0));
        assert!(t > 0.0, "forward lean must be positive, got {t}");
        // Degenerate axis ⇒ 0, never NaN.
        assert_eq!(attitude_pitch(Vec2::splat(7.0), Vec2::splat(7.0)), 0.0);
    }

    #[test]
    fn lean_and_rate_reach_the_fiction() {
        let mut o = Observer::new();
        let cfg = ObserveConfig { tau: 1e-3 };
        let body = [ParticleSample::default()];
        // Snap the axis upright.
        o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::new(0.0, -40.0),
                [false, false],
                &body,
            ),
            &cfg,
        );
        // Tip it forward by ~0.2 rad in one tick: θ follows, ω reads positive.
        let f = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::new(8.0, -40.0),
                [false, false],
                &body,
            ),
            &cfg,
        );
        assert!(f.lean > 0.15 && f.lean < 0.25, "lean {}", f.lean);
        assert!(f.lean_rate > 0.0, "rate {}", f.lean_rate);
    }

    #[test]
    fn contact_debounce_arms_after_two_ticks_and_drops_at_once() {
        let mut o = Observer::new();
        let cfg = ObserveConfig::default();
        let body = [ParticleSample::default()];
        let f1 = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                [true, false],
                &body,
            ),
            &cfg,
        );
        // One tick of flicker still counts as support (raw path), but the
        // per-foot debounced flag has not armed.
        assert!(f1.grounded, "raw contact must count as support");
        assert!(
            !o.foot_debounce()[0].grounded,
            "1 tick must not arm debounce"
        );
        let _ = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                [true, false],
                &body,
            ),
            &cfg,
        );
        assert!(o.foot_debounce()[0].grounded, "2 ticks must arm debounce");
        // Loss of contact is immediate.
        let f3 = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::ZERO,
                Vec2::ZERO,
                Vec2::ZERO,
                [false, false],
                &body,
            ),
            &cfg,
        );
        assert!(!f3.grounded, "support must drop the tick contact is lost");
    }

    #[test]
    fn feet_pass_positions_and_raw_touch_through_untouched() {
        let mut o = Observer::new();
        let cfg = ObserveConfig::default();
        let body = [ParticleSample::default()];
        let f = o.observe(
            &sample_at(
                1.0 / 90.0,
                Vec2::new(5.0, -140.0),
                Vec2::new(30.0, 0.0),
                Vec2::ZERO,
                [true, false],
                &body,
            ),
            &cfg,
        );
        assert!(f.feet[0].touching);
        assert!(!f.feet[1].touching);
        assert_eq!(f.feet[0].pos, Vec2::new(-20.0, -90.0));
        assert_eq!(f.dt, 1.0 / 90.0);
        assert_eq!(f.hip, Vec2::new(5.0, -140.0));
    }

    #[test]
    fn empty_body_falls_back_to_hip_for_com_and_raw_velocity() {
        // The §7 P3-heavy budget makes CoM ≈ hip; a degenerate sweep must not
        // poison the fiction with zeros.
        let mut o = Observer::new();
        let cfg = ObserveConfig::default();
        let hip = Vec2::new(0.0, -140.0);
        let f = o.observe(
            &sample_at(
                1.0 / 90.0,
                hip,
                Vec2::new(12.0, 0.0),
                Vec2::ZERO,
                [false, false],
                &[],
            ),
            &cfg,
        );
        assert_eq!(f.com, hip);
        assert!((f.v_com.x - 12.0).abs() < 1e-6);
    }

    #[test]
    fn raw_telemetry_exposes_the_pre_filter_signal() {
        // Plan §3b: the reality CSV columns must show what the filter smoothed.
        let mut o = Observer::new();
        let cfg = ObserveConfig { tau: 0.1 };
        let body = [ParticleSample {
            pos: Vec2::new(1.0, 2.0),
            vel: Vec2::new(400.0, 0.0),
            inv_mass: 1.0,
        }];
        let dt = 1.0 / 90.0;
        o.observe(
            &sample_at(
                dt,
                Vec2::ZERO,
                Vec2::new(400.0, 0.0),
                Vec2::ZERO,
                [false, false],
                &body,
            ),
            &cfg,
        );
        // Prime once so the second tick blends.
        let body2 = [ParticleSample {
            vel: Vec2::new(200.0, 0.0),
            ..body[0]
        }];
        let f = o.observe(
            &sample_at(
                dt,
                Vec2::ZERO,
                Vec2::new(200.0, 0.0),
                Vec2::ZERO,
                [false, false],
                &body2,
            ),
            &cfg,
        );
        assert!(
            (o.raw.v_hip.x - 200.0).abs() < 1e-3,
            "raw = the tick's sample"
        );
        assert!(f.v_hip.x > 200.0, "filtered still pulling down from 400");
        assert!((o.raw.com.x - 1.0).abs() < 1e-6);
    }

    #[test]
    fn fiction_is_deterministic_for_identical_sample_streams() {
        let mk = |o: &mut Observer| {
            let cfg = ObserveConfig::default();
            let body = standing_body();
            for i in 0..30 {
                let touching = [i % 3 != 0, i % 5 != 0];
                let v = Vec2::new(50.0 + i as f32, 0.0);
                let _ = o.observe(
                    &sample_at(
                        1.0 / 90.0,
                        Vec2::new(i as f32, -140.0),
                        v,
                        Vec2::new(2.0, -180.0),
                        touching,
                        &body,
                    ),
                    &cfg,
                );
            }
            o.observe(
                &sample_at(
                    1.0 / 90.0,
                    Vec2::new(30.0, -140.0),
                    Vec2::new(80.0, 0.0),
                    Vec2::new(3.0, -180.0),
                    [true, false],
                    &body,
                ),
                &cfg,
            )
        };
        let a = mk(&mut Observer::new());
        let b = mk(&mut Observer::new());
        assert_eq!(
            a, b,
            "same inputs ⇒ same fiction (D1 determinism prerequisite)"
        );
    }
}
