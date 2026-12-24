# Plan: stance/swing lower-body driver, terrain-referenced mutual pose, recovery swap

Status: **design, not implemented.** Written after the repeat-throw QA
(`THROWS=n` in [`run_throw_scene.sh`](../tools/physics-qa/run_throw_scene.sh))
exposed that the handoff into the standing rest slides both loaded feet at once
and only works from the one lunge the pitch happens to leave.

Area: [`walker_control/src/control/`](../walker_control/src/control.rs) —
[`mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs),
[`mocap/terrain.rs`](../walker_control/src/control/mocap/terrain.rs),
[`standing.rs`](../walker_control/src/control/standing.rs),
[`walk.rs`](../walker_control/src/control/walk.rs),
[`walker.rs`](../walker_control/src/walker.rs) — plus the QA harness.

Related reading: [`plans/pitch-end-jump-handover.md`](pitch-end-jump-handover.md)
(hop 1 / hop 2 measurements, before the mocap root-y hold),
[`plans/mocap-terrain-play.md`](mocap-terrain-play.md).

## 0. Why now (measured)

The repeat scene (`cf8eab4`) throws three times on flat ground, and the first
throw is bit-identical to the old single-throw baseline. After the pitch clip
ends, the body is in a lunge:

| | world px (y down) | offset from hip |
| --- | --- | --- |
| hip | (235.1, 220.9) | — |
| left foot | (285.2, 310.5) | (+50.2, +89.6) |
| right foot | (224.1, 308.5) | (−11.1, +87.6) |

The mutual rest layout is left `−33`, right `+39.5` from the hip, i.e. plants
at `(202, 309.5)` / `(274.5, 309.5)` — the left foot has to travel 83 px and the
right 50 px.

- With `holding_from` (the exit lunge held), the second clip started from the
  lunge and added the clip's whole stride: feet ended 211 px apart, the hip fell
  to y 283–300, `grounded` 0.99 → 0.97 → 0.60; release 1393 / 1243 px/s, wall
  impact y 259 / 272 instead of ~160.
- With `settling_from` (current `cf8eab4`) the throws repeat (release
  1123 / 1149 / 1159 px/s; burst 1358 / 1370 / 1376 px/s at (703,188) /
  (706,161) / (702,160)), **but** the handoff eases both loaded feet to the rest
  simultaneously over `stand_settle_ts` = 0.15 s. Both feet slide across each
  other with nothing planted; on the third handoff the body leaves the floor for
  6 ticks (`t=16.07–16.12`).
- The body also advances ~70 px per throw (hip x 167 → 246 → 318 → 387): the
  pitch clip's stride is played forward each time, so ~7 throws reach the wall
  at x=700 (a separate question from this plan).

The rest stance itself is kinematic ([`rest_offsets`](../walker_control/src/control/standing.rs:96)):
`y = 88` from the hip for both feet, hip = the measured hip. On a ramp, a stair
tread or snow that places a foot inside the floor or the hip at the wrong
height. And [`LowerPart`](../walker_control/src/control/mocap/lower.rs:126)
derives the hip target from the planted pin surfaces while
[`choose_stance_support`](../walker_control/src/control/mocap/terrain.rs:30)
scores a plan against the hip target — the hip→plant→hip dependency loop the
discussion called out.

Everything below replaces the blind handoff with **one shared lower-body driver
that only knows stance and swing**, and defines the mutual pose on the local
support.

## 1. Model: a leg is stance or swing

A leg action is exactly:

```
LegAction {
    state: Stance | Swing,
    foot:  Vec2,      // stance: the world anchor; swing: the plant to reach
}
```

plus a hip intent (`hip` target / root velocity) and the facing sign. A
**source** (mocap clip, walking gait, standing, recovery) only produces these
targets. The **driver** owns everything physical: pins, contacts, reach, rate
limits, terrain sampling, swing arcs, landing.

### Invariants (enforced by the driver, not the source)

1. **I1 — one stance foot while grounded.** At least one leg is stance (in
   contact) whenever the body is grounded. Both-swings is allowed only when
   neither foot touches (a real flight).
2. **I2 — stance is a world pin.** While stance, a leg's world position never
   changes. A target change is ignored; the source must request `Swing` to move
   it. This is what makes "never slide both feet" structural.
3. **I3 — contact is truth.** A leg becomes stance only when contact is
   confirmed (`pressing`, `touching` or `feet_guarded` per [`Fiction::feet`](../walker_control/src/observe.rs:80)).
   The pin `(x, y)` is the measured position; a snap to the traced surface is
   allowed only inside a deadband.
4. **I4 — the terrain grid is a hint.** The grid may reject a riser, prefer a
   flat tread, gate reach, and raise the swing arc. It never sets a pin and
   never sets the hip height of an unlanded foot.
5. **I5 — no back-edge in a tick.** Per tick the order is strictly
   `stance pins -> hip target -> swing plant -> emit`. A planned, unlanded foot
   never feeds the hip.

The current footage already respects I1 structurally in two places: the mocap
`lifted = lowest - foot_y` rule always leaves the lower foot planted, and the
gait schedule always has a stance leg. The driver makes it a checked invariant
instead of an accident of each source.

## 2. Dataflow per tick

```mermaid
flowchart LR
  A[measured: hip, feet, contacts, terrain grid] --> B[stance set: latch pins on contact]
  B --> C[hip target: source intent, depth law over stance pins, reach clamp, rate limit]
  C --> D[swing plant: hip target plus layout offset, grid hint chooses the support cell]
  D --> E[emit Pose plus plan, TorsoVel]
  E -. next tick only .-> B
```

1. **Read** `Fiction`: hip, feet pos + contact (`touching`, `feet_guarded`),
   `grounded`, `terrain`, `dt`.
2. **Stance set first.** For a leg that was asked to land: if contact is
   confirmed, latch `pin = measured position` (snap to the traced cell only
   within a few px deadband) and mark it stance. For a leg asked to swing: only
   if I1 allows it; record `swing_from` (last commanded / measured position) and
   clear the pin.
3. **Hip target** (no grid read):
   - `x`: the source's intent (gait placement, clip root reconstruction from
     the stance pin, recovery `hold_x`, standing hold).
   - `y`: `support_ref_y - depth`, where `support_ref_y` is the **lower** stance
     pin's surface (the walk's law), or the source's relative squat delta from
     that reference (a clip's `drop`), clamped to the reach envelope of every
     stance pin and rate-limited (`climb_v_max`-style).
   - drive through `Impulse::TorsoVel` (already used by the mocap root drive).
4. **Swing plant** (grid read here only):
   - desired `plant_x` = `hip_target_x + layout_offset[leg]` (mirrored by
     `facing`), or an explicit plant from the source;
   - score candidate grid cells by the **hip→foot vector** (distance and
     direction to `desired`), flat-tread preference, reach gate — the existing
     [`choose_stance_support`](../walker_control/src/control/mocap/terrain.rs:30)
     logic, lifted into a shared helper;
   - **latch the plant when the swing starts**, never re-derive it every tick
     (a grid refresh must not move a chosen plant);
   - arc: lift to clear `TerrainGrid::max_ground_between(from_x, plant_x)`
     plus `swing_clearance`, travel, descend toward the hint y, and hand back to
     stance on contact. Unknown column ⇒ don't invent a y: descend toward the
     stance line / last measured level and land on contact.
   - infeasible (beyond reach / no legal cell) ⇒ shorten the step or defer;
     never teleport a pin.
5. **Emit** `Pose` (`hip`, per-foot `FootPose { pos, stance }`, `stance_split`
   off outside the gait), `plan` = the latched plants (so the QA CSV shows the
   aims), `impulse`.

## 3. Terrain-referenced mutual pose

One definition, used by standing, cross-clip entry, and the recovery:

| part | definition |
| --- | --- |
| foot layout | authored x spread, mirrored by facing: left `-33`, right `+39.5` |
| foot y | each leg's **own support** — the grid cell chosen by the hip→foot score, confirmed by contact |
| hip y | `support_ref_y - depth`; on a step, the **lower** stance surface (same law as walking) |
| hip x | the body's anchor (standing: the held hip; recovery: `hold_x`) |
| spine / arms | vertical / idle (`upper_angle = 0`, hands `None`) |

- **One `depth`.** `walk_hip_height` and `mocap_ready_height` are the same
  mutual height in the clips' contract; collapse them into one config value
  (`depth`) so walking, standing and clips share the law by construction, and
  update the call sites/tests that read the old names.
- **Ground-referenced rest.** The quiet rest is no longer "hip + (offset x, 88)";
  it is the mutual pose on the local support: both legs stance on their plants,
  hip at `support_ref_y - depth`, held. On flat ground this reproduces today's
  numbers exactly (left `(-33, 88)`, right `(+39.5, 88)`, hip 88 px above the
  floor), so the flat QA baselines stay valid.
- **Unreachable layout on steep terrain.** If a plant would exceed the leg's
  reach from the hip target, the helper picks the nearest legal support cell
  (shorter step) or lowers the depth; it never drives a foot into a tread.
- **On a slope**, the layout stays world-horizontal (the walk's behaviour):
  the feet sit on their own surfaces, the hip over the lower one.

## 4. Recovery: the swap, two swings, never two at once

A source (`Recovery`) that turns the current stance into the mutual pose. With
the pitch exit numbers above:

| step | pivot (stance) | swing | from -> to | pivot chord |
| --- | --- | --- | --- | --- |
| 1 | right `224` (closer to its plant: 50 px vs left's 83 px) | left | `285 -> 202` | hip 11 px ahead of pivot ⇒ 88 px |
| 2 | left `202` (just landed) | right | `224 -> 274.5` | hip 33 px ahead of pivot ⇒ 94 px |
| done | both legs stance at the mutual layout around `hold_x`, hip at ready height over the lower support | | | |

The swing foot passing the stance leg is ordinary gait motion (lifted arc; the
rig's legs do not collide with each other). The reverse order (front foot back
first, then rear foot forward) is equally valid; the pivot is the stance leg
closer to its mutual plant, or the grounded one when the other is already in
the air.

Algorithm (one pass per tick):

1. `hold_x` = the hip x at handoff; the hip target holds it (`hold_x` P-servo,
   like the mocap root drive) at `ready_height` over the pivot's surface.
2. Mutual plants = `mutual_plant(grid, hip_target, offset[leg])` for both legs.
3. If both legs are stance, both offsets are within `RECOVER_TOL_X` of their
   mutual offsets and the hip height is within `RECOVER_TOL_Y`: **done**; hand
   to standing with the same targets (standing holds the mutual pose).
4. Pivot = the stance leg with the smaller offset error (or the grounded leg
   when the other is airborne). Request `Swing` on the other leg, latch its
   plant and `swing_from`, with the land left to the contact truth.
5. On contact of the swing leg, latch its pin, swap pivot, go to 2.

Bounds and edge cases:

- **Bounds**: at most `RECOVER_MAX_STEPS` (e.g. 4) steps or `RECOVER_MAX_TS`
  (e.g. 2.0 s). On timeout, hand to standing holding the current stance (never
  slide both, never loop).
- **Tolerances**: `RECOVER_TOL_X` ~ half a grid cell (5–6 px) per offset,
  `RECOVER_TOL_Y` ~ 3 px.
- **One foot in the air** (clip ends mid-step): pivot = the grounded leg, the
  airborne one swings straight to its plant.
- **Hip overrun / wide split**: the reach clamp brings the hip within the
  pivot's reach before the swing; if the plant is still unreachable, take an
  intermediate plant (a shorter step) and let the loop finish in more steps.
- **Crossed / narrow / wide stances**: same loop; plants are per leg, step
  length capped by reach.
- **Different treads / snow**: each plant takes its own support; the hip uses
  the lower; the grid must already include the snow support colliders (verify in
  Step 2).
- **Facing −1**: mirror the layout offsets.
- **Unknown / stale cells**: grid never invents a y; landing is by contact.

The recovery is also the natural **clip entry**: if a clip is pressed while the
body is not in the mutual pose, run the same swap first (the clip's motion
assumes the mutual stance as its delta base; today `entry_off` is whatever the
body happens to be in).

## 5. Code map and interfaces

Proposed new shared module (name up to the implementation): a
`lower`/`stance` unit under `walker_control/src/control/`:

- `LowerDriver` — the stance/swing state: `pins: [Option<Vec2>; 2]`,
  `swing_from: [Option<Vec2>; 2]`, `plants: [Option<Vec2>; 2]`, `support_y`,
  `hip_hold_x`, `steps`, `since`; and `step(&mut self, target: LowerTargets,
  fiction, cfg, dt) -> LowerOut`.
- `LowerTargets { hip_x: HipIntent, legs: [LegAction; 2] }` where `LegAction`
  is `Stance` (hold the pin), `Swing { plant: Option<Vec2> }` (the driver scores
  and latches the plant from the layout offset when `None`), or `Place { x }`
  (request a plant at a layout offset).
- `mutual_offsets(cfg, facing) -> [Vec2; 2]` and `depth(cfg) -> f32` — the one
  definition of the mutual pose shape.
- `support::choose_plant(grid, hip_target, desired, max_chord) -> Option<Vec2>`
  — moved/generalised from
  [`mocap/terrain.rs::choose_stance_support`](../walker_control/src/control/mocap/terrain.rs:30),
  plus `support::surface_ref(grid, x, fallback)`.
- `Recovery` source — the loop of §4; owns the step count, `hold_x`, pivot
  choice, tolerances.

Reuse, do not re-derive:

- [`walk.rs`](../walker_control/src/control/walk.rs): `pin_y` latched from the
  traced surface, `hip_target_y = low_y - depth`, `max_ground_between`
  clearance, `plant_class`, the height servo/`climb_v_max`.
- [`mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs): world pins
  for planted feet, lifted/swing classification, reach clamp, `TorsoVel` root
  drive, `HIP_SLEW_V_MAX`/`ROOT_V_MAX` rate limits.
- [`standing.rs`](../walker_control/src/control/standing.rs): the rest offsets
  become `mutual_offsets`; its rest hold becomes a driver source.
- [`walker.rs`](../walker_control/src/walker.rs): the module handoff
  (`control_stage`, `settle_from`, `MocapCtrl::new`); a recovery mode/phase
  goes here (see Step 4).

Sources after the refactor:

- **Mocap** → clip keys become hip + per-leg targets; stance/swing from the
  clip's lift rule; feet anchored on the mutual layout (not on the measured
  entry stance). Its own pin/terrain/reach code goes away.
- **Walking** → gait plan targets; its pin/height/arc code moves into the
  driver last (it is the most tuned).
- **Standing** → mutual targets, both stance, ground-referenced rest.
- **Recovery** → the swap loop.

## 6. Migration steps

1. **Support helpers (pure, unit-tested).** `mutual_offsets`, `depth`,
   `choose_plant`, `surface_ref` in a new module; tests: flat plant equals the
   rest offsets; a riser cell loses to a flat cell; sparse/unknown grid returns
   `None`; reach gating. No behaviour change yet.
2. **Ground-referenced standing rest.** Port `StandingCtrl`'s rest to the
   mutual targets on the local support (still no stepping). Check flat spawn /
   idle is bit-identical to today; then run on `MAP=fbm`, `stairs`,
   `slope_stairs` with `SNOW=1` and confirm the feet sit on their own surfaces
   and the hip follows the lower one. Also verify the snow support is visible to
   the terrain grid.
3. **`LowerDriver` core.** Pins, contact-latched stance/swing transitions,
   hip target (depth law, reach clamp, rate limit), swing plant latch + arc +
   contact landing, and the invariants I1–I5 as checked rules with unit tests
   over synthetic `Fiction` fixtures (both-swing request vetoed while grounded;
   stance target change ignored; unknown grid lands by contact).
4. **Recovery + handoff.** `Recovery` source and the mocap→standing handoff
   (new `LocoMode::Recover` controller, or a recovery phase owned by the
   handoff in `control_stage` — pick at implementation after seeing how
   `LocoMode`/telemetry read). Validate: `THROWS=3` flat — no airborne ticks
   after a clip, no stance slide, recovery in ≤ 2 steps; repeat consistency as
   in `cf8eab4`; then the same on `fbm`, `stairs`, `slope_stairs`, `SNOW=1`.
5. **Port `MocapCtrl`'s lower body** onto the driver: clip entry requests the
   mutual pose (recovery) if the body is not in it; feet anchored on the mutual
   layout; remove the duplicated pin/terrain code. Validate `THROWS=1` (flat
   baseline unchanged within noise) and `THROWS=3`.
6. **Port `WalkingCtrl`** onto the driver last, behind a config/env switch for
   A/B against the current gait; keep the walk's tuned laws (placement, height
   servo, climb) as the driver's inputs.
7. **QA + docs.** Update [`tools/physics-qa/README.md`](../tools/physics-qa/README.md),
   [`plans/pitch-end-jump-handover.md`](pitch-end-jump-handover.md) (hop-2 is
   superseded by the recovery), and add recovery telemetry (`stance` flags /
   step count) to the CSV if it helps the plots.

## 7. Verification and acceptance

Measured on `tools/physics-qa/run_throw_scene.sh` (defaults: `MAP=flat`,
`BALL=1 BALL_BURST=1 SNOW=1`, `WALL_X=700`, `BALL_TARGET=700,160`):

- **Repeat consistency** (flat, `THROWS=3`, and `THROWS=5`): release speed
  within a few px/s across throws; burst position on the wall face near
  `(700, 160)`; snow budget conserved per throw.
- **Handoff**: after each clip, stance foot slide ≤ 1 px while stance; no
  airborne tick (`grounded` stays 1) during the recovery; recovery converges in
  ≤ 2 steps for the pitch exit; hip within leg reach of both pins throughout.
- **Terrain**: same scene on `MAP=fbm`, `stairs`, `slope_stairs` with `SNOW=1`:
  feet on their own supports, hip `depth` over the lower support, recovery
  converges, no pin jump, no penetration into risers.
- **Unit tests**: sparse/stale/unknown grid — plants do not flip between ticks;
  contact-latched pins; unknown column lands by contact; both-swing veto while
  grounded; stance target change ignored; the `mutual_plant` on flat equals the
  rest offsets.
- **Telemetry**: `planL/R` carry the latched plants (so the QA plots show the
  aims); optional `stanceL/R` columns.

## 8. Risks and open questions

- **Walking port is the risk.** It is heavily tuned (`walk.rs`); keep it last,
  behind a switch, and compare `flat_vec2`/`stairs_vec2`/`run_turn_penetration`
  baselines before/after.
- **One `depth`** touches defaults and tests in several crates; do it as its own
  commit and update the tests in the same change.
- **Contact debounce.** `touching` vs `feet_guarded` vs debounced `grounded`:
  the stance/land gate must say which one confirms a landing; the walk's
  current hover band (3–7 px) is part of the tuned behaviour.
- **Snow support and the grid.** Confirm the snow support colliders are what the
  terrain probes hit; if the snow layer sits outside the grid, the mutual pose
  needs a support query from the snow field too.
- **`mocap_pin=false` / `mocap_x_follow` A/B paths**: keep or retire in the
  driver step.
- **The pitch advances the body ~70 px per throw.** The recovery keeps the hip
  where the clip left it; whether a pitch should translate the body (or the
  throw QA should move the wall / respawn) is a separate decision.
- **`pitch-end-jump-handover.md`**: its hop-2 analysis and the
  `holding_from`/`settling_from` history are superseded once the recovery lands;
  update the plan when implementing step 4.
