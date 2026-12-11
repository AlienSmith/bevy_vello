# Terrain foot plan — reasoning, V1 scope, open decisions

Status: **the grid is built; the gait is not wired to it yet.** Revision 4, and
the architecture is now decided by the user: a **world-aligned height grid plus a
per-frame rating of its cells** (§8). Revision history, so the dead ends stay
readable:

- rev 2 corrected the stance analysis (the strut already climbs — §1.2) and
  answered whether the fixed swing/stance clock has to go (§4.2, answer: no).
  **Both still hold.**
- rev 3 replaced the lift-off fan with an *aim-following* probe, because the
  plant x is `hip_lift + 1.5·travel` and `travel` is only measured during the
  swing (§2.1). **Superseded by §8: a world-aligned grid removes the prediction
  problem entirely** — cells are re-scored every tick against the *current* hip,
  so no landing position is ever predicted.
- **rev 4 (adopted)**: fixed swing time, one foot lifted the moment the other
  lands, a world-aligned grid of 14 traced columns bounding 13 scored cells, and
  a per-frame score over those 13 cells driven by the hip velocity and the
  remaining swing time. Implemented so far:
  [`walker_control/src/terrain_grid.rs`](../walker_control/src/terrain_grid.rs)
  (+ 12 unit tests).

Applies to: [`WalkingCtrl`](walker_control/src/control/walk.rs:63), the observe
layer ([`Fiction`](walker_control/src/observe.rs:43)), the walker plugin
([`plugin.rs`](walker_control/src/plugin.rs:1)), and the QA maps
([`walker_qa/src/maps`](walker_qa/src/maps/mod.rs:11)).

Working assumption for V1: **no feature smaller than 10 px** — treads, rises and
obstacles are all ≥ 10 px. That single number sets the probe spacing (§2.2) and
the tread/refusal thresholds (§3.3).

---

## 1. What the gait assumes today, and what actually breaks

### 1.1 The plan is two pure functions of the measured hip

- stance: `stance_foot(pin_x, hip_y, depth) = (pin_x, hip_y + depth)`
  — [`walk.rs:28`](walker_control/src/control/walk.rs:28)
- swing/plant: `free_foot(hip, dx, depth − lift) = (hip.x + dx, hip.y + depth − lift)`
  — [`walk.rs:36`](walker_control/src/control/walk.rs:36)

`pin_x` is a world latch of **x only** ([`walk.rs:82`](walker_control/src/control/walk.rs:82));
`depth` is the crouch-ramped [`walk_hip_height`](walker_control/src/control/config.rs:210).
`Fiction` carries no surface height, no normal, no lookahead — the controller is
floor-blind by construction (Law 2 forbids it querying colliders itself).

### 1.2 The strut already climbs — the failure is the swing aim

The pose is a **chord command**: the strut's rest length is
`|pose.hip − pose.foot|` ([`actuate.rs:259`](walker_control/src/actuate.rs:259)).
Two consequences, and the second one is the correction to the first draft:

1. The *vertical* component of the chord is exactly `depth`, so the strut is a
   rest-length servo that wants the hip `depth` above the foot target — it is
   the load path, and it is what holds the body up.
2. Therefore, **once a foot is physically planted on a higher surface, the body
   climbs by itself.** Take a 20 px step: hip still at `h`, boot on the tread at
   `h + 79`, commanded chord `√(dx² + 92²)` while the real chord is
   `√(dx² + 79²)`. Rest > current ⇒ the strut pulls the hip toward the foot
   until the real chord reaches rest, i.e. until the hip sits `depth` above the
   tread. No controller change is needed to *lift* the body over a step.

So the stance needs **no terrain term at all in V1** (and a "stance clamp"
would actually *remove* this pull, because it shortens the rest chord). What
breaks on a 20 px platform is only:

- the **swing aim**: the plant is aimed at `hip.y + depth`, which is 13 px
  *below* the tread, so the boot is driven into the tread/riser instead of
  landing on it; and
- the **clearance**: the y interpolation toward that aim passes through the
  riser face, so the boot catches the corner on the way.

Terrain awareness is therefore a **swing-side problem**: where to put the swing
foot in y, and how to get it there without hitting the corner.

### 1.3 What must not change

- Law 2: observe measures, control decides. Surface data arrives as a `Fiction`
  field with provenance.
- Law 1: the pose stays a chord command; no new forces, no position
  constraints ([`actuate.rs:1`](walker_control/src/actuate.rs:1)).
- Stance `y` stays hip-relative — every absolute vertical re-anchor tried so far
  lost the over-extension the body was standing on
  ([`config.rs:185`](walker_control/src/control/config.rs:185)).
- Flat ground must be bit-identical while the new path is off, and near-identical
  when on (`min(hip.y + depth, surface)` is the identity on flat ground because
  `surface ≈ hip.y + (measured entry depth) > hip.y + depth`).

---

## 2. Measurement: probe where the aim is going, not where the hip is

### 2.1 Why a lift-off fan cannot work

The neutral plant is `x_n = hip_now + ½·travelled`, with
`travelled = hip_now − hip_lift` measured every tick
([`walk.rs:254`](walker_control/src/control/walk.rs:254)). Substituting
`hip_now = hip_lift + Δ`:

```
x_n = hip_lift + 1.5·Δ        // Δ = hip travel over one swing
```

With the real defaults — `swing_duration_ts = 0.28` ([`types.rs:349`](../walker_math/src/types.rs:349)),
`walk_hip_height = 92`, `reach = 110` ⇒ `max_dx ≈ 54 px`
([`walk.rs:176`](walker_control/src/control/walk.rs:176)):

| cruise | Δ = v·swing_ts | plant x vs lift-off hip | inside a hip-anchored `[0, max_dx]` window? |
|---|---|---|---|
| 60 px/s | 16.8 px | 25 px | yes |
| 120 px/s | 33.6 px | **50 px** | barely (edge) |
| 200 px/s | 56 px | **84 px** | **no** |
| 250 px/s | 70 px | 105 px | no |

So a fan anchored on the lift-off hip covers the plant only at low speed, and
`Δ` is not knowable at lift-off anyway — that is the whole point of the existing
law: it uses *measured* travel precisely because the commanded speed is a poor
predictor here (measured 71 → 34 px/s from a plant-law change alone,
[`walk.rs:200`](walker_control/src/control/walk.rs:200)). Any lift-off fan must
therefore either predict `Δ` (and bracket the prediction, since the realized
speed is the least reliable quantity in this gait) or be wide enough to cover
[0, 1.5·Δ_max].

### 2.2 The aim is already known exactly — probe it

`x_n` is **exact and known every tick**. It sweeps monotonically from the hip
at lift-off (`plant_dx = ½·travelled = 0`) to `x_n = hip_lift + 1.5·Δ` at
touchdown. So the controller does not need to predict anything: it can probe the
aim itself, and the samples it collects *are* the profile of the foot's future
path, at whatever density its own cadence sets.

```
probe x = x_n + s·lead          // lead ≈ 5–10 px: covers the 1-tick batch latency
origin  = (probe x, hip.y − PROBE_RISE)      // 1.25·reach above the hip
dir     = straight down, max_distance = PROBE_RISE + reach + PROBE_DROP
fire    = while WalkPhase::Swing, at most one ray per tick, and only when
          |probe x − last_probed x| ≥ min_tread/2
```

Properties, all of them consequences of anchoring on the aim:

- **No prediction.** `x_n` is a function of measurement, exactly like the plant
  it feeds; the probe always sits where the foot is about to land.
- **Self-adapting density.** At cruise the aim sweeps 50 px in 25 ticks, so a
  `min_tread/2 = 5 px` trigger fires ≈ 10 times per swing; at 200 px/s it fires
  ≈ 17 times. The bound is one ray per tick.
- **Coverage is exactly the possible plant set.** The aim's sweep
  `[hip_lift, hip_lift + 1.5Δ]` *is* the interval every plant this swing can take,
  at the speed the body actually achieves. No bracket, no fallback window.
- **The clearance profile comes for free.** The samples collected so far are the
  surface under the foot's remaining path, so
  `max_ground_between(foot_x, x_n)` is a running max over them — which is exactly
  what the two-phase arc needs to clear a riser corner.
- **Obstacle (refusal) detection leads the foot** by `lead` plus the remaining
  sweep, i.e. the refusal is decided mid-swing from samples *ahead* of the aim,
  not at lift-off.

Cost: ≈ 10 rays/swing at cruise (≤ 25). For scale, the joint guard already
spends one ray per guarded particle per frame — 2 guarded feet ⇒ 50 rays per
swing ([`joint_guard.rs:177`](src/collision/joint_guard.rs:177)). The probe
adds ~20 %.

What it is *not*: a per-frame trace of everything the foot passes. Rays are
only cast at aim positions, so nothing is sampled that the gait will not
consider standing on.

### 2.3 Storage: a bounded, incrementally-filled profile

The samples are monotone in x (the aim sweeps one way), so a ring of the last
`PROFILE_MAX = 32` samples is both the recent profile and the running-max
window (~0.36 s of sweep at cruise):

```rust
/// Down-ray samples at aim positions, world frame (Vello y-down).
/// Samples arrive one per tick at most, in increasing |x|; older ones are
/// overwritten, so this is a trailing profile, not a map.
#[derive(Debug, Clone, Copy)]
pub struct Profile {
    xs: [f32; PROFILE_MAX],
    ys: [f32; PROFILE_MAX],   // NAN = miss / self-hit filtered out
    n: u8,                    // filled entries, ≤ PROFILE_MAX
    head: u8,                 // next write slot (ring)
}

impl Profile {
    pub fn push(&mut self, x: f32, y: f32);
    /// Newest sample with |x − query| ≤ tol (tread runs make this a snap).
    pub fn surface_at(&self, x: f32, tol: f32) -> Option<f32>;
    /// y of the flat run containing x, plus that run's [lo, hi] — a tread.
    pub fn tread_at(&self, x: f32, flat_eps: f32) -> Option<(f32, f32, f32)>;
    /// Highest (smallest y) surface between two x's, skipping misses.
    pub fn max_ground_between(&self, lo: f32, hi: f32) -> Option<f32>;
}
```

`Profile` is `Copy` (~300 B) and rides in [`Fiction`](walker_control/src/observe.rs:43)
as `terrain: Profile` (default `n = 0` ⇒ "no profile ⇒ today's flat-floor
behaviour", which is also the fallback whenever a lookup misses).
Every `Fiction { .. }` literal (~10 sites: `control/test_support.rs:14`,
`walker.rs:434`, `control/hop.rs:509`, `learned.rs:386`, `jump_residual.rs:456`,
`jump.rs:508`, `telemetry.rs:525`, `observe.rs:503`, `observe.rs:796`,
`walker_ppo/src/reward.rs:273`) gets a trailing `..Fiction::default()`.

**Classification without normals.** The GPU result carries no surface normal
([`raytrace.rs:149`](src/collision/raytrace.rs:149)) and the engine substitutes
the ray direction ([`systems.rs:190`](src/collision/systems.rs:190)), which is
useless here. V1 does not need it: the *shape of the profile* classifies the
terrain — a tread is a run of equal `y`, a riser is a large `Δy` between
neighbours, a miss is `NAN`. This removes the "expose `resolve_hit_plane`"
change from V1 entirely. Limitation, stated up front: a heightfield sees
**overhangs and ceilings as nothing**; a stairwell with a low ceiling needs
normals, which is V3+.

### 2.4 Plumbing (thin, no extra entities)

- The controller writes the request into its output: `ControlOut::probe:
  Option<f32>` — the world x to probe (Vello), `None` for every other
  controller. Origin/direction/length are derived in the adapter from
  `LowerBodyConfig` (`reach`) and the measured hip.
- `probe_stage` in the walker's **Actuate** set ([`plugin.rs:108`](walker_control/src/plugin.rs:108))
  emits at most one `VelloRayTraceCommand` per tick, `source_entity` = the
  walker entity, `ignore_collision_group` = the character's own group. Ordering
  is already right: the walker sets run `.after(arm_particle_guards).before(
  update_constraint_world)` ([`plugin.rs:17`](walker_control/src/plugin.rs:17)),
  upstream of `collect_raytrace_commands → run_gpu_raytrace`
  ([`physics/plugin.rs:91`](src/integrations/physics/plugin.rs:91)).
- Next tick, `observe_stage` ([`walker.rs:163`](walker_control/src/walker.rs:163))
  takes `Res<RayTraceBatch>`, takes the (at most one) entry whose
  `source_entity` is this walker, converts back to Vello y-down, and pushes it
  into `Observer::terrain` at the x recorded in `entry.command.origin`. A miss
  pushes `NAN`, so "no hit here" is a fact the gait can see rather than a stale
  value.

Latency is **1 tick** (the batch is written at the end of the fixed tick). The
probe x is `aim + lead`, so the sample lands a tick late but also `lead` px
ahead: at cruise the aim moves ~2 px per tick, so a `lead` of 5–10 px more than
covers the lag — the sample the gait reads is always *at or ahead of* the aim it
is about to command. Two traps, both real: ray commands/results are **bevy
y-up** (flip on emit and on read, as
[`joint_guard.rs:162`](src/collision/joint_guard.rs:162) does), and without
`ignore_collision_group` the ray hits the character's own boot/leg colliders.

---

## 3. Gait changes

### 3.1 Stance: unchanged

No terrain term. The strut's rest chord does the lifting (§1.2), the stance `y`
stays hip-relative, and dropping a stance clamp keeps flat ground bit-identical.
The only stance-side item is *telemetry* (`tGround`), so the QA plots can show
the surface the plan believed in.

### 3.2 Swing: aim at the tread, leave vertically

**(a) Plant y** — the surface at the *current* neutral plant x, read from the
profile each tick (the profile is a function, so a moving target is free):

```rust
let x_n   = hip.x + plant_dx;                       // today's neutral point
let y_lin = hip.y + depth;                          // today's aim
let y_to  = profile.surface_at(x_n).map_or(y_lin, |s| s.min(y_lin));
```

On flat ground `surface ≈ hip.y + entry_depth > hip.y + depth`, so `min` keeps
`y_lin`: identical behaviour. On a step the aim moves onto the tread.

**(b) Corner clearance** — a **two-phase arc** instead of a single interpolation:

```
u < lift_frac      : rise to  y0 − step_height  (vertical, x barely moves)
mid                : hold that height while x traverses the riser
u > 1 − drop_frac  : descend onto (x_n, y_to)
```

with `lift_frac ≈ 0.30`, `drop_frac ≈ 0.25`. Reasons this beats "interpolate then
subtract a bell":

- the clearance is measured against the *take-off* surface, so the foot is above
  the tread **before** its x reaches the riser — a linear y interpolation is
  still below the tread at that moment, which is exactly the collision;
- the vertical speed at touchdown is set by `drop_frac`, and the existing
  `sin²` bell's lesson ([`walk.rs:257`](walker_control/src/control/walk.rs:257):
  `sin` left ~230 px/s of vertical speed into touchdown and the foot snapped
  down a tick later) says the arrival must be slow *and* monotonically
  decelerating. A 25 % linear descent with a smootherstep ease gives both;
- on flat ground `y0 ≈ y_to`, so the two-phase arc collapses to "lift, hold,
  set down" — the shape the current bell already produces; A/B it before
  making it the default.

**(c) In-band refinement, not retargeting.** Once `x_n` has passed into the
window's last tread, `y_to` may still depend on a sample that turns out to be a
riser edge. Allow **one** correction per swing, in the second half
(`u ∈ [0.5, 0.9]`), bounded by `refine_y` (±3 px) and only upward (a tread that
was mis-read as lower). No correction after `u > 0.9`, and never an x retarget
mid-air: the last-tick snap is the documented vertical-speed bug.

### 3.3 Feasibility: refuse, do not thrash

Because the probe follows the aim (§2.2), feasibility is *not* decided at
lift-off — it is decided as the aim sweeps forward, from samples that lead the
aim by `lead` plus the remaining sweep. The plan is infeasible when the samples
ahead show **no tread** that (i) rises ≤ `step_up_max` from the take-off
surface, (ii) is at least `min_tread` wide, and (iii) stays within `±max_dx` of
the measured hip. With `reach = 110`, `walk_hip_height = 92`: the leg has ~18 px
of vertical room, so `step_up_max ≈ 14` (leaving margin for the lift and the
body's rise), and the "no feature < 10 px" assumption sets `min_tread = 10`.

Two exits, by how late the bad news arrives:

- **before the commit point** (`u ≤ ~0.35`, the aim is still behind the
  obstacle): do not swing at all — `WalkPhase` stays `DoubleSupport`, the pin is
  unchanged, nothing advances.
- **after it** (the obstacle only becomes visible as the foot rises): **false
  start** — bring the swing foot back down on the take-off surface
  (`y_to = y0`, `plant_dx = swing_from_dx`), do not latch a new pin, and end the
  swing with `steps` unchanged. On flat ground and on real stairs this branch
  never runs; it exists so a mis-read profile costs one stutter, not a fall.

In both cases the controller also:

1. sets `v_cmd = 0`, so the existing torso servo brakes
   ([`walk.rs:276`](walker_control/src/control/walk.rs:276)) and the body rolls
   to a stop with both feet planted;
2. reports it: `ControlOut::blocked = Some(BlockedStep { rise, x })`.

This is the answer to "what if it runs into a wall": **the walk controller does
not exit and does not switch modes.** The mode machine owns modes — it "decides
only WHICH controller runs" ([`machine.rs:186`](walker_control/src/control/machine.rs:186)),
and there is already a precedent for controllers *reporting* rather than
deciding (`jump_finished`, `jump_guard_disabled`, `landing_complete`, all in
[`machine.rs:123`](walker_control/src/control/machine.rs:123)). So:

| situation | owner | behaviour |
|---|---|---|
| plan infeasible, command still held | walk controller | stay in double support, brake, publish `blocked` |
| command released | machine | returns to `Standing` on the existing `walk_stop_speed` path ([`walk.rs:240`](walker_control/src/control/config.rs:240)) |
| obstacle < jump height, V3 | machine | arm the jump from `blocked` + `rise` using the existing `jump_armed`/`jump_aligned` machinery ([`machine.rs:230`](walker_control/src/control/machine.rs:230)) |
| obstacle > jump height | machine | stand and wait for input — never a fall, never a boot inside the wall |

The invariant worth writing down: **a blocked walk is a *stopped* walk, not a
failed one.** Nothing in the episode ends; the body is upright, grounded and
loaded on two feet, which is also the state a jump wants to launch from.

---

## 4. The two open questions, answered

### 4.1 When should a ray be traced — every frame, or at the start of a swing?

**Every tick while swinging, aimed at where the plant is about to be — one ray
per tick, gated by `min_tread/2` of aim movement** (§2.2). Not a fan at lift-off
(the plant is not inside a hip-anchored window, §2.1), and not a full scan of
the foot's surroundings either.

| cadence | rays / swing | buys | costs |
|---|---|---|---|
| one ray at lift-off, at the hip | 1 | minimal | the plant is `hip + 1.5Δ` (50 px at cruise, 84 px at 200 px/s), i.e. **outside** the sampled window — §2.1 |
| fan at lift-off, anchored on the *predicted* plant | 11 | one burst; deterministic | needs a speed prediction and a bracket around it, in a gait whose measured speed is its least reliable quantity; a plant outside the bracket silently degrades to the flat aim |
| **aim-following ray (1/tick, triggered by `min_tread/2` of aim movement)** | **≈10 (≤25)** | no prediction; samples exactly the possible plant set at the speed actually achieved; clearance from the running max; obstacle detection leads the aim | ≈1 ray/tick at 50 % duty (`+20 %` over what the joint guard already traces); the plan reads samples 1 tick late (≤ 2 px of aim movement) |
| every frame everywhere (a full profile scan per tick) | ~25×11 | nothing the aim-following ray does not | 10× the cost for x's the gait will never stand on |

Why the aim-following ray wins: every consumer in this gait is a lookup at the
*aim*, and the aim is a measured quantity that is known exactly at every tick —
`surface_at(x_n)` for the plant, the tread run for the refusal test, the running
max for the clearance. Probing the aim means never predicting the hip's landing
position, which is the one thing this controller deliberately refuses to
predict.

Two cheap add-ons, deliberately *not* in V1:

- **stance probe** (1 ray every ~6 ticks at the stance pin's x): the only way to
  see the ground *vanish* under a planted foot (walking off a ledge) before the
  body has begun to fall. 66 ms is still earlier than the fall itself, so it is
  worth having — but it is drop-detection, not climbing, and it needs its own
  design (what does the gait *do* with 66 ms of warning?).
- **refresh** (1 ray mid-swing at the committed plant x) only if the profile's
  nearest sample is `NAN` — pure loss recovery, no new information otherwise.

### 4.2 Should the foot placement be adjusted dynamically — and does that kill the fixed swing/stance clock?

Three different "dynamic" things are being conflated; separate them:

| adjustment | what it does | V1? | why |
|---|---|---|---|
| **y modulation** (aim height from the profile) | foot lands *on* the tread instead of inside it | **yes** | it is the entire climbing mechanism; costs one `min` |
| **x snapping** (aim the plant at the nearest safe tread inside the reachable window) | foot lands on a tread instead of an edge | **no — V2** | changes the stride; must be clamped by `max_dx` and A/B'd, because stride is what the torso servo's neutral plant is built on |
| **mid-swing retarget** (re-aim after committing) | recovers from a bad sample | **no — one bounded correction only** (§3.2c) | retargeting in the last ticks is the documented 230 px/s touchdown snap |

**The fixed clock should stay.** Notes from the code and its history:

- the step *displacement* is already measured, not scheduled: `plant_dx` is
  `½·(hip_now − hip_lift)` ([`walk.rs:254`](walker_control/src/control/walk.rs:254)),
  so the stride is emergent today. Only the *timing* is fixed, and the timing is
  what the torso servo and the swing arc are tuned against.

### 4.3 Swing velocity blend + target-pose torso drive (2026-12-11)

The stairs run showed the aim **chattering** between tread and floor (`AIM_TRACE`
over one walk: 16 tread↔floor flips) because the landing prediction used only the
measured hip speed, which is noisy early in a swing (`96→36 px/s` in one tick flips
the chosen column). Two independent levers, both off by default so `MAP=flat` stays
bit-identical:

1. **Velocity blend** (`swing_v_blend_start`/`_end`, `SWING_VBLEND_START`/`_END`).
   The prediction velocity is `v_cmd·(1−w) + v_hip·w` with `w` interpolated
   linearly in `u`: early swing leans on the **command** (time to change speed),
   late swing on the **measurement** (the landing must be honest). Defaults
   `1.0/1.0` reproduce the old `v_hip`-only law exactly.
2. **Target-pose torso drive** (`swing_target_drive`, `SWING_TARGET_DRIVE`). While
   a climb aim is live, the torso x-servo is fed `(½(pin+aim.x) − hip.x)/T_remaining`
   instead of `v_cmd` — the body is pulled to the pose the plan committed to, not
   to a speed. Flat (`plant_y == None`) never enters this branch.

Measured on `MAP=stair STEP_HEIGHT=60` after this change:

| run | hip x (max) | hip vello-y min | tread-1 stance plants | aim flips |
|---|---|---|---|---|
| base | 409 | 231 | 0 | 16 |
| blend `START=0.2` | 415 | 230 | — | — |
| blend + target drive | **474 / advances to 441 in last 1 s** | **183.3** (tread-1 stand = 184) | **19** | **7** |

`cargo test -p walker_control`: 190 pass. Flat regression `MAP=flat`: hip
`173.5 → 1012.8` at 64.6 px/s, no stall, ≤5.4 px penetration.
- the tuning record says the schedule is load-bearing: removing a 0.10 s
  double-support dwell raised the cruise 18.7 → 22.8 px/s
  ([`config.rs:218`](walker_control/src/control/config.rs:218)), and using the
  commanded speed instead of measured travel dropped the walk 71 → 34 px/s
  ([`walk.rs:200`](walker_control/src/control/walk.rs:200)). Replacing the clock
  with "land when you touch" would re-open exactly those two questions, on top
  of a 2-tick contact debounce ([`observe.rs:220`](walker_control/src/observe.rs:220))
  and a 1-tick detect→respond lag ([`plugin.rs:24`](walker_control/src/plugin.rs:24)).
- stairs do **not** require variable timing. They require (a) a landing height,
  (b) clearance over a corner, (c) a way out when the plan is infeasible. All
  three fit inside a fixed clock.

What the clock *should* gain is two **event overrides**, each a bounded early/late
exit that never fires on flat ground (so the flat-ground gait stays
bit-identical):

1. **land-early**: `u ≥ 0.55` **and** the swing foot is measured touching **and**
   the arc has passed its apex ⇒ end the swing this tick. On flat ground the
   scheduled touchdown *is* the contact tick (±1 tick), so this is inert; on a
   step-up it stops the remaining ticks from driving the boot into a tread it is
   already standing on.
2. **lift-more / extend**: at `u = 1` the swing foot is *still touching*
   (it scraped the riser) ⇒ hold the swing for up to `swing_extend_max` (~0.15 s)
   with the target lifted, instead of pinning a foot that never left the ground.
   If the extension expires ⇒ refuse (§3.3).

Both overrides are *reactive to measurement* (contact), not to a new ray, so
they add no trace cadence.

If V2's x snapping proves insufficient on real stairs (tread < ~30 px at a
120 px/s cruise step ~48 px), the next lever is the **stride**, not the clock:
`plant_dx` already gets the `max_dx` guard, and the commanded speed is the
natural knob. Dumping the clock is the last resort, not the first.

---

## 5. V1 file-by-file scope

| file | change |
|---|---|
| `walker_control/src/terrain.rs` | **new, pure**: `Profile` (ring + `push` / `surface_at` / `tread_at` / `max_ground_between`) and `choose_plant(profile, x_n, max_dx, step_up_max, min_tread) -> Plan` — all unit-testable without ECS |
| `walker_control/src/observe.rs` | `Fiction::terrain: Profile`; a `push_probe(&RayTraceBatch, Entity) -> Option<(x, y)>` helper in the adapter section |
| `walker_control/src/control/output.rs` | `ControlOut::probe: Option<f32>` and `ControlOut::blocked: Option<BlockedStep>` (both `Default` = `None`); one construction site per controller (~10, all mechanical) |
| `walker_control/src/control/walk.rs` | request `x_n + s·lead` while swinging (gated by `min_tread/2` of aim movement); `y_to` from the profile (§3.2a); two-phase arc (§3.2b); bounded correction (§3.2c); refusal + brake (§3.3); `plan` already exports the aim |
| `walker_control/src/control/config.rs` | `terrain: bool` (master gate, env `WALK_TERRAIN`, default **false** until A/B'd), `step_up_max` (14), `min_tread` (10), `probe_lead` (5–10), `probe_rise`, `probe_drop`, `lift_frac`/`drop_frac` |
| `walker_control/src/walker.rs` | `probe_stage` (emit rays, Actuate set); `observe_stage` takes `Res<RayTraceBatch>` |
| `walker_control/src/plugin.rs` | pass the batch into `observe_system`; register `probe_stage`; `AttachWalker`/`WalkerRig` gain `collision_group` (the spawner already has it — [`walker_qa/src/main.rs:486`](walker_qa/src/main.rs:486)) |
| `walker_control/src/telemetry.rs` | `tGround` (profile surface at the plan x), `blocked` (0/1) — 2 columns, header 43 → 45 |
| `walker_qa/src/maps/stairs.rs` | **new** map `Stairs { x0, step_w, step_h, n }` from `spawn_slab` (tread top `FOOT_SURFACE_Y − i·step_h`) |
| `walker_qa/src/maps/mod.rs` | `Map::Stairs`, `MAP=stairs`, env `STEP_W`, `STEP_H`, `STEP_N` |
| `plans/stairs_walk_script.json` | stand → walk through the flight → stop |

Explicitly **not** in V1: stance terrain term, risk-of-drop detection, x
snapping, `resolve_hit_plane` exposure, ceiling/overhang handling, learned-policy
observations.

---

## 6. Staging

- **S0 — profile proof, no behaviour change.** Emit the aim-following probe,
  fold it into `Fiction`, export `tGround`. Gate: `MAP=flat` shows
  `tGround == floor` (±1 px)
  for the whole run; `MAP=platform` shows a step from 312 to 292 at the tread
  and `NAN` on the riser.
- **S1 — swing y** (`WALK_TERRAIN=1`, flat A/B). Gate: flat ground unchanged
  within noise (`p3y`, `v_filt`, stride, `tP3vy`); `MAP=platform` climbs 20 px
  from a walk-in; `planLy` sits on the tread (±2 px).
- **S2 — two-phase clearance + bounded correction.** Gate: no boot-vs-riser
  contact in the platform trace (the guard/collision events at the riser go to
  zero), and the touchdown vertical speed stays under the `sin`-era ~230 px/s.
- **S3 — refusal + `blocked`.** Gate: `MAP=stairs STEP_H=34` refuses (brakes,
  upright, both feet planted, no boot inside the riser) instead of thrashing.
- **S4 — `MAP=stairs STEP_H=14`, `STEP_W=10`.** Gate: the flight is climbed at
  the scripted speed; `p3y` is a staircase; stance depth stays within a rig
  constant of `walk_hip_height` (the strut is doing the lifting, not the angular
  servos).
- **S5 — event overrides** (land-early, extend), then V2 x snapping, then the
  machine-level obstacle hand-off.

Regression set at every stage: `MAP=flat` at 60/120/200 px/s,
`walk_in_120.json`, `long_walk_script.json`, jump-during-walk, the 10 s survival
run — the set already used in [`tools/physics-qa/`](tools/physics-qa/README.md).

---

## 7. Risks and traps

1. **y-up vs y-down.** Ray commands and results are bevy y-up; `Fiction` and
   every pose are Vello y-down. One missed flip looks like a physics bug.
2. **Self-hits.** The ray starts above the hip, so without
   `ignore_collision_group` it hits the character's own colliders first.
3. **1-tick latency.** Fine for the plan (`lead` covers it), not fine for
   anything that must react *within* a tick. Event overrides therefore read
   contact, not rays.
4. **A heightfield cannot see an overhang or a ceiling**, and a vertical ray
   grazing a riser face returns a point on the face. V1 relies on the profile's
   *shape* (run detection) rather than on normals; document the limitation
   before anyone builds a stairwell.
5. **Do not add a stance terrain term** (§1.2, §3.1). It looks like the obvious
   fix and it removes the strut's lift.
6. **Do not retarget late in the swing.** The `sin` vs `sin²` note
   ([`walk.rs:257`](walker_control/src/control/walk.rs:257)) is the measured
   cost of a late vertical jump in the target.
7. **`Fiction` literal churn.** ~10 sites; `..Fiction::default()` keeps tests
   honest.
8. **CPU breadcrumb.** If the GPU round trip is awkward in the harness, the same
   grid can be filled from `VelloCollisionBroadPhase::ray_cast`
   ([`broad_phase.rs:118`](src/collision/broad_phase.rs:118)) plus a CPU
   ray/shape test — the seam (`Fiction::terrain`) is chosen so either producer
   works, and `terrain_grid.rs` stays pure either way.

---

## 8. Adopted architecture: world-aligned grid + per-frame rating

Implemented: [`walker_control/src/terrain_grid.rs`](../walker_control/src/terrain_grid.rs)
(12 unit tests, `cargo test -p walker_control --lib terrain_grid`).

### 8.1 Geometry — 13 cells, 14 traces

Columns sit at fixed world x's `k · 5 px`. The **scored unit is the cell between
two columns** (`[k·5, (k+1)·5)`), because that is what a foot stands in and
because a cell's two bounding traces are what distinguish a tread from a riser:

```
 trace:   k−6  k−5  …  k−1   k   k+1  …  k+7     14 columns
 cell:      └─[k−6]─┴…─┴─[k−1]─┴─[k]─┴─[k+1]─…─┘  13 cells
                              ▲ hip cell
```

`GRID_BEHIND = 6`, `GRID_AHEAD = 6`, plus the hip's cell ⇒ `GRID_CELLS = 13`,
`GRID_TRACES = 14`. The window is anchored on the hip's cell
(`anchor = floor(hip.x / 5)`) and slides by one cell as the hip crosses a column,
**world-preserving**: a column that stays inside the window keeps its sample
*and* its world index.

30 px of lookahead is sufficient because the plant is `½·travelled` ahead of the
*current* hip — ≈17 px at 120 px/s, ≈28 px at 200 px/s — and the rating is redone
every tick, so no landing position is ever predicted. `GRID_AHEAD` must grow if
the cruise ever exceeds ~200 px/s.

### 8.2 Measurement budget — only when a column is missing

`TerrainGrid::next_probe(hip_x)` offers **at most one x per tick, and only for a
column whose sample is absent** (never traced, newly exposed by the window
sliding, or retired by `GRID_HOLD_TICKS = 45`). There is no re-probe timer: a
fresh sample is never traced again.

So the sampler is *event-driven*, not periodic:

| situation | rays |
|---|---|
| window first exposed (boot, teleport, new ground at the front) | a burst of ≤ 14, one per tick |
| every column fresh | **none** |
| oldest samples retire (every 0.5 s per column, staggered) | a few, as they go missing |

The nearest missing column wins, with a column **ahead** of the hip beating one
behind at equal distance (the ahead half is what the next plant is chosen from).

This is the answer to "every frame or once per swing": **neither** — the grid is
traced on demand, and the demand is set by what the gait has not looked at yet.
On flat ground in a straight line that is a burst every half second; standing
still it is one burst and then silence.

**Visualisation** (`walker_qa`, gizmos, on by default, `TERRAIN_DEBUG=0` off):
a green cross at each traced column's surface point (the "collision point" of
that line trace), a blue bar across each flat cell (tread), an orange tick where
a cell's two columns disagree (riser), a red dash for a trace that hit nothing.
An untraced column draws nothing, so the demand-driven fill is visible.

### 8.3 Fixed timing, immediate hand-off

`swing_ts` stays fixed (0.28 s default) and the other foot lifts the moment one
lands — which is already the shipped behaviour: `walk_double_ts = 0`
([`config.rs:358`](walker_control/src/control/config.rs:358)) and the swing leg
alternates on the touchdown tick ([`walk.rs:225`](walker_control/src/control/walk.rs:225)).
No schedule change; the terrain only steers *where* the foot lands.

### 8.4 The rating (next step, spec)

Each tick, over `grid.cells()` (13 items), score with the state the controller
already has: `hip`, `v_hip`, `depth`, and `T_remaining = swing_ts − timer`.

1. **Predicted landing hip**: `x_land = hip.x + v_hip.x · T_remaining`
   (the same measured-travel idea as the neutral plant, evaluated as a
   prediction only because the *rating* needs a horizon; the aim itself stays
   re-scored every tick).
2. **Eligibility** (hard gates, `-∞` if any fails):
   - tread: `cell.ground(flat_eps)` is `Some` — a riser cell is never a plant;
   - reach at landing: `|cell.x_mid() − x_land| ≤ max_dx`;
   - rise: `(hip.y + depth) − cell.ground(...)` ≤ `step_up_max` — the leg cannot
     span more, and the body has to be able to climb the rest;
   - not occupied: a cell under the *stance* pin is excluded (no stepping on your
     own foot).
3. **Score** among eligible cells: `−|cell.x_mid() − x_neutral|` with
   `x_neutral = hip.x + ½·travelled` (the shipped neutral-plant law). Terrain
   therefore *steers* the aim to the tread closest to where the speed-neutral law
   wanted to land — it never invents a stride of its own.
4. **Hysteresis**: keep the previously chosen cell unless it becomes ineligible
   or another beats it by `switch_margin` (≈ half a cell). Without this the aim
   flickers between two adjacent flat cells every tick at 5 px resolution.
5. **No eligible cell** ⇒ refuse: don't lift the swing foot (or false-start, §3.3),
   `v_cmd = 0`, publish `ControlOut::blocked`. The machine decides what happens
   next — never the gait (§3.3).

The aim's y is the chosen cell's `ground(...)`; the swing arc keeps the two-phase
"lift over the take-off surface, then descend" shape from §3.2(b), with the
clearance reference taken from `max_ground_between(foot_x, cell.x_hi())`.

### 8.5 Remaining work, in order

1. **Sampler plumbing** — `Fiction::terrain: TerrainGrid` (+ `..Fiction::default()`
   at the ~10 literals), `Observer::terrain` maintained once per tick, a
   `probe_stage` that emits `next_probe`'s ray (bevy y-up, `ignore_collision_group`
   from `VelloCharacterPhysicsRoot`), and the fold back into the grid in
   `observe_stage`.
2. **S0 gate** — with no gait change, `MAP=flat` must show every trace solid at
   the floor y, `MAP=platform` a tread/riser boundary at the platform edge.
3. **Rating + aim** (§8.4) behind `WALK_TERRAIN`, A/B'd on flat ground.
4. **`MAP=stairs`** (`step_w ≥ 10`, `step_h = 14`) and the refusal gate.
