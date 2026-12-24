# Mocap actions: pick and pitch as their own controllers

Status: design agreed, not yet implemented.

The **mocap clip** controller ([`MocapCtrl`](../walker_control/src/control/mocap/mod.rs:56))
plays a clip. The **pick** and the **pitch** each add action logic on top of that
playback, and the adaptive pickup needs the hand target to see the world (the snow
surface). This plan splits the two actions into their own controllers over a shared
clip core, keeps the state machine and the scripted `Clip` path untouched, and then
teaches the pick's hand to reach the snow.

## 0. Why (today's shape)

- `MocapCtrl` is a composite: [`Timeline`](../walker_control/src/control/mocap/timeline.rs:47)
  + clip frames + the clip lower source [`LowerPart`](../walker_control/src/control/mocap/lower.rs:57)
  (already a thin source on the [`LowerDriver`](../walker_control/src/control/lower.rs:119))
  + [`UpperPart`](../walker_control/src/control/mocap/upper.rs:27). Only
  [`UpperPart::steer`](../walker_control/src/control/mocap/upper.rs:47) is
  pitch-specific; everything else is "display a clip".
- The pick's logic lives outside the controller:
  [`game_step`](../walker_qa/src/game.rs:316) launches the clip, tracks
  `acting`/`was_mocap`, and opens/closes `scoop.window`;
  [`dig_hands`](../walker_qa/src/snow.rs:1238) detects the dig positionally from the
  measured hand particle with [`DigLatch`](../walker_qa/src/snow.rs:1196); the dig arm
  is chosen by the `SNOW_DIG_HAND` env ([`SnowLayer::dig_hand`](../walker_qa/src/snow.rs:270)).
- The pitch's logic is split: the hand rotation around the release is in the
  controller (`UpperPart::steer`), while the ball attach/release/aim is in
  [`ball.rs`](../walker_qa/src/ball.rs:942) reacting to the `Release` event.
- The consequence: **the pose target cannot see the world.** The pickup clip is
  authored for a known flat height (`pickup_02_06`: 34 frames @ 30 fps, 1.10 s, no
  events; the left hand runs from `(0.10, 0.93)` to `(-0.65, 0.52)` arm lengths around
  frame 24, the lean to ~1.0 rad). On thin/deep snow, `fbm` or `stairs` the authored
  hand either floats above the snow (nothing inside, no dig: `DIG_ENTER_EPS`) or
  buries; the dig only happens if the hand particle happens to be inside drawn snow.

Baselines to preserve through the split (`719f3ac`):
`run_throw_scene.sh` flat `THROWS=3` → releases 1072 / 1094 / 1087 px/s, bursts
(712,213) / (713,177) / (710,161); game scene auto (`GAME_AUTO=3:pick,10:throw,...`)
→ pick +244 / +120 px², releases 1005 / 1043 px/s.

## 1. Principles

1. **The controller is the pose source; the host supplies world truth and reacts to
   events** — the same split the lower body already uses (grid as hint, contact as
   truth).
2. **A hand target is the authored clip key plus an action offset**; an action never
   rewrites the clip.
3. **Events are the controller's only outbound signal** (`Release`, `Dig`, done); the
   host attaches/releases the ball and applies the dig from them.
4. **Shared clip core; actions are additive hooks, not forks.** The plain `Clip`
   action must stay bit-identical (the scripted QA scenes use it via `MOCAP_CLIP`).

## 2. The shared clip core

Split [`mocap/mod.rs`](../walker_control/src/control/mocap/mod.rs:1) into:

- **`ClipPlay`** — the clip, its first frame, the reach/rig, [`Timeline`](../walker_control/src/control/mocap/timeline.rs:47),
  and building [`Ctx`](../walker_control/src/control/mocap/mod.rs:42) (frames, scaled
  frames, blends, `fwd`, `dt`). Owns `done()` and the clip's own events.
- **`ClipLower`** — today's [`LowerPart`](../walker_control/src/control/mocap/lower.rs:57):
  the clip-driven source on the `LowerDriver` (mutual anchor, `Track`/`Settle`,
  squat, root reconstruction). Unchanged.
- **`ClipUpper`** — today's `UpperPart` **minus the steer**: entry lean + clip lean
  change, and the authored hand keys (`hand_key(ctx, limb) -> Vec2`, shoulder-relative,
  facing-mirrored, arm-length scaled).
- **`MocapCtrl`** = `ClipPlay` + `ClipLower` + `ClipUpper`; the `Step` impl is today's
  plain clip (`LocoMode::Mocap`, mode `mocap`).

Action hooks (the only action-specific seams):

```rust
/// Modify the authored hand target (shoulder-relative, facing-mirrored) this tick.
fn hand_offset(&mut self, c: &Ctx, limb: usize, authored: Vec2) -> Vec2 { authored }

/// Events the action synthesizes this tick (e.g. `Dig`), merged into `take_events`.
fn action_events(&mut self, c: &Ctx) -> Vec<walker_mocap::Event> { Vec::new() }
```

The hand hook runs on the `ClipUpper` hands while the clip plays (same
`mocap_hands` / `playing()` gate as today), so an action can never command a hand
outside the clip window. Synthesized events go through the existing pipeline:
[`Walker::pending_events`](../walker_control/src/walker.rs:110) →
[`FiredEvent`](../walker_control/src/walker.rs:119) with the **measured** hand
position/velocity, telemetry `write_event`, and the `release` consumer.

## 3. Launch parameter: `MocapAction` (keep `LocoMode::Mocap`)

The state machine only cares "a clip owns the body until it plays out":
[`machine.rs`](../walker_control/src/control/machine.rs:44) has ~8 `Mocap` arms and
tests for the launch edge / launch gate / hand-back; none of them depend on *which*
clip or action is playing.

- Keep `LocoMode::Mocap` as the mode. No new `LocoMode` variants.
- Add to [`WalkerConfig`](../walker_control/src/walker.rs:45), next to the existing
  `mocap: Option<Arc<Anim2d>>` ([line 61](../walker_control/src/walker.rs:61)):

  ```rust
  pub enum MocapAction {
      Clip,                      // plain display (default; scripted QA scenes)
      Pick(PickSpec),            // hand: 0|1, plus adaptive-pick params (step 3)
      Pitch(PitchSpec),          // release steer (+ future hold/size adaptation)
  }
  pub struct PickSpec { pub hand: usize, /* adaptive: hand_radius, phase window, ... */ }
  pub struct PitchSpec { pub steer: Option<f32>, /* None = read cfg.mocap_throw_rot live */ }
  ```

  `PitchSpec::steer = None` keeps `ControlConfig::mocap_throw_rot` live (the game's
  mouse aim updates it every tick; `GAME_AIM=fix`/`BALL_TARGET` set it at startup), so
  the split cannot snapshot it stale.

- `Controller::Mocap(MocapActionCtrl)`, an enum of `Clip(MocapCtrl)` /
  `Pick(PickCtrl)` / `Pitch(PitchCtrl)` that delegates `step`, `mode`, `done`,
  `take_mocap_events`. `Controller::for_mode` is unchanged (it still returns a
  `Standing` placeholder for `Mocap`; `control_stage` builds the real one).
- [`control_stage`](../walker_control/src/walker.rs:385) builds the action controller
  from `config.mocap` + `config.mocap_action` when the mode becomes `Mocap`.
- [`game_step`](../walker_qa/src/game.rs:425) already sets `walker.config.mocap` on
  launch; it also sets `walker.config.mocap_action` (`Pick` / `Pitch`) there.
  Scripted scenes (`run_throw_scene.sh`, `MOCAP_CLIP`) leave the default `Clip`.
- Telemetry: the mode column stays `mocap`; no new column is required. Event strings
  gain `dig` (see §6).

## 4. PitchCtrl

Move the pitch-specific hand logic out of `ClipUpper` into `PitchCtrl::hand_offset`:

```rust
// find the Release event on this limb, weight it over mocap_throw_in/out
// around the event time (exactly today's smoothstep), rotate the authored
// hand offset about the shoulder by weight * steer.
```

- The steer math lives in one shared helper (`upper::release_steer`). The clip
  core's **default** hook applies it with `ControlConfig::mocap_throw_rot`, so the
  plain `Clip` action still steers — the scripted `MOCAP_CLIP` throw scene has no
  `MocapAction` and must stay bit-identical. `PitchCtrl` implements the same hook
  explicitly (`spec.steer` or the live config), leaving room for per-launch options.
- Identical math, identical weights → zero visual change from the split.
- The release timing stays the clip's `Release` event; `ball.rs` keeps the ballistic
  launch/aim (`aim_ball`, `steer_for` is the ball-side trim) and reacts to the
  `FiredEvent` as today.
- Later (optional, out of the first cut): hold/size adaptation — offset the carry
  hand by the held ball's radius / snow lump, or give the wind-up a clearance from
  the snow, using the same `hand_offset` hook and the `Fiction` arm data from §6.

## 5. PickCtrl (split, before the adaptive step)

- `PickCtrl` wraps the same `ClipPlay` + `ClipLower` + `ClipUpper`; its `hand_offset`
  is the identity for now, so the split is **behavior-identical**.
- `PickSpec { hand }` replaces `SNOW_DIG_HAND` as the source of truth inside the
  controller; the QA host builds the spec from the env when loading the game clips
  (keep the env name for compatibility).
- The dig stays QA-side positional in this step (`scoop.window`,
  [`DigLatch`](../walker_qa/src/snow.rs:1196), `dig_hands`) so nothing moves yet.
- The pick clip has no events; the clip end is still observed by `game.rs`
  (`was_mocap`/`acting`) for now. (Replacing that with a controller event/done is a
  cleanup, not part of the split.)

## 6. Adaptive pickup (the new behavior)

### 6.1 Inputs

- **Arm world positions.** `Fiction` ([`observe.rs`](../walker_control/src/observe.rs:45))
  carries `hip`, `lean`, `feet`, `terrain` — no shoulder or hand. Add the measured
  arm to the observation:
  - [`observe_system`](../walker_control/src/plugin.rs:258) already queries `WalkerRig`
    (which holds `arms: Option<(ArmHandles, ArmHandles)>`, [`emit.rs`](../walker_control/src/emit.rs:43));
    pass it to [`observe_stage`](../walker_control/src/walker.rs:199) →
    [`observe_tick`](../walker_control/src/observe.rs:585) and sample
    `ArmHandles::live` (waist/shoulder/elbow/hand, [`emit.rs`](../walker_control/src/emit.rs:60)).
  - Extend the sample/`Fiction` with e.g. `arms: [Option<ArmSample>; 2]` (shoulder,
    hand; `None` on a rig without arms, so every existing no-arm test/fixture
    defaults unchanged).
- **Surface.** The feet stand on the **compressed** support (`Fiction.terrain`,
  traced from the `Scenery` snow colliders); the **visible** snow top is higher (a
  `SOFT_CAP_DEPTH` soft layer plus the hard cap, and the local footprint). So the
  host publishes a second grid: `Fiction::surface`, filled each tick by the QA
  (`snow.rs::fill_snow_surface`) from `Snow::column_depth` on the terrain outline
  (`visible_top(x)`), and kept across ticks by `Observer::publish_surface`. Columns
  with no snow stay unknown, so the reader falls back to `Fiction::terrain`.
  - `Fiction::arms: [Option<ArmSample>; 2]` (shoulder + hand) is sampled in
    `observe_stage` from `WalkerRig.arms` (`ArmHandles::live`); `None` on a rig
    without arms, so every existing no-arm fixture is unchanged.

### 6.2 Hand-to-surface

During the **dig phase** of the clip (a spec window in clip seconds around
`PickSpec::dig_t`, default the clip's deepest body bend — the bottom of the reach —
faded in over `dig_in` and out over `dig_out`):

1. `authored` = the clip hand key (px, character frame) → world target
   `world_x = shoulder.x + authored.x * fwd`, `authored_y = shoulder.y + authored.y`
   (the measured shoulder from `Fiction::arms`).
2. `surface` = `surface_at(world_x)`: `Fiction::surface` if published, else
   `Fiction::terrain`, else `hip.y + depth`; `want = surface + PickSpec::dig_depth`.
3. **Never below the surface** (deep snow): `capped = min(authored_y, want)` — the
   hand stops at the snow top instead of burying.
4. **Reach it from above** (thin snow / bare floor): during the phase the hand is
   pulled down to `want` from `capped` by the phase weight `w`.
5. The y offset is **rate-limited** (`HAND_SLEW_V_MAX`) and the chord **clamped to
   the arm reach** (`arm_len * 0.98`), so the hand cannot step.
6. **Latch the surface once the dig is armed** (`w >= 0.5`) and hold it: the dig
   empties the snow under the hand, so a live re-query would chase the hole.

If the required drop exceeds the arm reach, the deficit is left to the body (torso
lean / hip lowering) in a follow-up; the first cut keeps the authored lean and clamps
the hand.

### 6.3 Dig event

- `EventKind::Dig` in [`walker_mocap/src/anim.rs`](../walker_mocap/src/anim.rs:82)
  (serde `"dig"`; backwards compatible — clips without it are unaffected).
- `PickCtrl` synthesizes one `Dig` event per clip when the **measured** hand reaches
  the latched surface during the armed phase (`w >= 0.5`, `arm.hand.y >= surface`) —
  contact is truth. It flows through the existing `FiredEvent` path, so it carries
  the measured hand position/velocity and logs like `Release`.
- Telemetry [`write_event`](../walker_control/src/telemetry.rs:384) maps
  `(Dig, Some(0))` → `dig_l`, `(Dig, Some(_))` → `dig_r`, `(Dig, None)` → `dig`.
- QA [`dig_hands`](../walker_qa/src/snow.rs:1238) is now a listener: it digs at the
  event's measured `hand_pos` (the `DigLatch` positional hysteresis is gone — the
  controller's one-shot latch owns "once per clip"). `scoop.window` / `PickScoop`
  still credit the scoop at the apply point, and `game.rs` keeps the launch and
  inventory accounting (`resolve`).

### 6.4 Verification

- Flat snow (baseline): the hand reaches the snow where it already did; `scoop.taken > 0`;
  picked up px² in the same ballpark (+244 / +120 measured before); release speeds
  unchanged within noise.
- Thin and deep snow (`SNOW_LAYER` sweep): the hand reaches the surface in both
  (dig succeeds, one dig per clip), never buries past the latch.
- `MAP=fbm`, `stairs`: the surface under the hand column is the local snow/ground;
  the hand reaches it; with `SNOW=0`/no snow the pick finds nothing (scoop 0, "the
  hand found no snow") as today.
- Unit tests: the hand offset moves toward the surface and is reach-clamped; the
  surface latches at entry and is not re-queried mid-dig; the `Dig` event fires
  exactly once; the other hand is untouched; the plain `Clip` and `Pitch` paths are
  unchanged.

## 7. Code map

| Where | Change |
|---|---|
| [`walker_mocap/src/anim.rs`](../walker_mocap/src/anim.rs:82) | `EventKind::Dig` |
| [`walker_control/src/control/mocap/mod.rs`](../walker_control/src/control/mocap/mod.rs:1) | `ClipPlay` + `MocapCtrl` (plain clip) |
| [`walker_control/src/control/mocap/upper.rs`](../walker_control/src/control/mocap/upper.rs:27) | `ClipUpper`: lean + authored hands, steer removed |
| [`walker_control/src/control/mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs:57) | unchanged |
| `walker_control/src/control/mocap/action.rs` (new) | `MocapActionCtrl` dispatch, `MocapAction`/specs |
| `walker_control/src/control/mocap/pick.rs` (new) | `PickCtrl`: dig phase, hand-to-surface, latched surface, `Dig` event |
| `walker_control/src/control/mocap/pitch.rs` (new) | `PitchCtrl`: release steer (`hand_offset`), future hold/size |
| [`walker_control/src/walker.rs`](../walker_control/src/walker.rs:45) | `WalkerConfig.mocap_action`; `control_stage` builds the action controller; `observe_stage` passes the arms |
| [`walker_control/src/observe.rs`](../walker_control/src/observe.rs:45) | sampled shoulders/hands in `Fiction` |
| [`walker_control/src/plugin.rs`](../walker_control/src/plugin.rs:258) | `observe_system` hands `rig.arms` to the observe stage |
| [`walker_control/src/control/machine.rs`](../walker_control/src/control/machine.rs:19) | `Controller::Mocap(MocapActionCtrl)`; dispatch unchanged |
| [`walker_control/src/telemetry.rs`](../walker_control/src/telemetry.rs:384) | `dig` event strings |
| [`walker_qa/src/game.rs`](../walker_qa/src/game.rs:425) | sets `mocap_action` at launch; `PickSpec.hand` from the env |
| [`walker_qa/src/snow.rs`](../walker_qa/src/snow.rs:1238) | `dig_hands` listens to the `Dig` event |
| [`tools/physics-qa/`](../tools/physics-qa/README.md) | game-scene docs for the action kind / dig event |

## 8. Order of work

1. **This document.**
2. **Split, zero behavior change:**
   - Extract `ClipPlay`/`ClipUpper`; `MocapCtrl` stays the plain `Clip`.
   - `WalkerConfig.mocap_action` + `MocapActionCtrl`; `control_stage` builds by kind.
   - `PitchCtrl` receives the steer math; `PickCtrl` wraps the clip with `hand` only.
   - Verify: `cargo test` (`walker_control`, `walker_mocap`, `walker_qa`);
     `run_throw_scene.sh` flat `THROWS=3` matches the `719f3ac` numbers;
     `run_game_scene.sh` auto pick/throw matches (+244 / +120, releases ~1005 / 1043).
   - Commit.
3. **Adaptive pickup:** `EventKind::Dig`, `Fiction` arms, `PickCtrl` hand-to-surface +
   latched surface + `Dig` event, QA listener; verify flat/thin/deep/`fbm`/`stairs` +
   the game scene; commit.
4. **Cleanup / optional:** pitch hold/size adaptation; drop `scoop.window`/`DigLatch`
   if the `Dig` event fully owns the trigger; README.

## 9. Risks and open questions

- **Measured shoulder vs commanded hand.** The shoulder comes from `Fiction` (a tick
  of latency); the surface is world. The same pattern as the lower body holds: grid
  as hint, contact as truth; the latched surface + rate limit keep it stable.
- **Arm reach.** Deep snow may need more drop than the arm can reach; the next lever
  is leaning the torso (`upper_angle`), which the pitch/lean already owns — keep out
  of the first cut and measure.
- **Snow outside the probe window.** `TerrainGrid` is centred on the hip; the dig
  hand is ~60–80 px ahead (inside the 25-cell window). If a future clip reaches
  further, a host surface probe (snow field directly) is the fallback.
- **`EventKind` serialization.** New variant is backward compatible; existing clips
  (pitch `release`, pick no events) parse unchanged.
- **The pick's clip phase.** The dig window default is derived from the clip's hand
  minimum; a `PickSpec` override keeps it tunable without editing the clip.
- **Untouched:** the standing/gait/recovery lower body, the `Clip` scripted path,
  and the `LocoMode` state machine.
