# A standalone bevy_ui HUD plugin (event-driven)

Status: **v1 shipped** — the snowball counter. `walker_qa/src/hud/` (`mod.rs`,
`state.rs`), the `publish_hud` bridge in [`game.rs`](../walker_qa/src/game.rs), and the
`default_font` feature in [`Cargo.toml`](../Cargo.toml:24). Future interactive/scene UI
(inventory/package screens) is deferred to a dedicated scene, as noted below.

## Goal

A small, reusable game HUD for the `walker_qa` snow scene that shows the two
things the game currently only implies (the hand *is* the inventory; there is no
readout — see [`game.rs`](../walker_qa/src/game.rs:35)):

- **snowball count** (`Game::snowballs` / `GAME_MAX_BALLS`), and
- **mode / status** (the walker's `LocoMode`: standing, walking, mocap action…).

The point of this plan is the *shape*: the HUD is a **standalone plugin**. It does
**not** read `Game` or `Walker` directly. Game code pushes values in as **events**;
the UI only renders. That keeps the widget kit usable by any scene and keeps the
game free of layout code.

## Why a standalone, event-driven plugin

- **One-way data flow.** The game owns truth; the HUD owns presentation. Game
  systems `trigger`/`send` update events; a HUD system folds them into a
  `HudState` resource and redraws. No game system ever touches a `Node`.
- **Reusable.** A future menu, a boss bar, or the PPO training app can add the same
  plugin and emit the same events without pulling in `walker_qa`'s game types.
- **Testable.** The fold (`events → HudState`) is a pure function; it unit-tests
  without a renderer or a window.
- **Cheap to disable.** One `HudPlugin::default()` line; delete it and the scene
  is exactly as today.

## UI crate decision

**Use Bevy's built-in `bevy_ui`. No new crate.**

- `bevy_ui` is already enabled in [`Cargo.toml`](../Cargo.toml:31), and the game
  binary already pulls `bevy` with `DefaultPlugins` ([`main.rs`](../walker_qa/src/main.rs:270)),
  so a HUD needs **zero new dependencies** — `Node`, `Text`, `TextFont`,
  `BackgroundColor`, `BorderColor`, `BorderRadius`, absolute/flex positioning,
  `ZIndex`. This is a normal retained HUD/menu toolkit, not a debug panel.
- `bevy_egui` (already a dep) stays for *dev/tuning* overlays only — that is the
  "hovering config window" style we are deliberately not shipping.
- No `bevy_lunex`/`kayak_ui` for now: they are extra deps for styling we can do
  with plain nodes. Revisit only if we want CSS-grade theming for a full menu.

**Text/font caveat (the one real gotcha).** Our Bevy is
`default-features = false` and the `default_font` feature is **not** enabled
(verified: no `default-font`/`default_font` in the workspace features). So
`Text` will render **blank** unless we supply a font asset. ⇒ we must load a font
or enable the feature; see *Assets* below. This is the only asset requirement.

## Assets needed

- **Font: required, unless we flip the feature.** Two options:
  1. **Feature (no asset):** add `"default_font"` to the `bevy` feature list in
     [`Cargo.toml`](../Cargo.toml:24) and use `Text` with no explicit font. Smallest
     change; gives Bevy's embedded Fira mono. Good enough for a debug-ish HUD.
  2. **Asset (nicer):** import a TTF into the scene's asset root and set
     `TextFont::from_font(asset_server.load(path))`. Candidate already in the repo:
     [`Rubik-Medium.ttf`](../examples/collision_detection/assets/fonts/Rubik-Medium.ttf).
     More work (asset path plumbing through `assets.root_string()`), but a real
     game font. **Recommendation for v1: option 1 (feature),** flip to option 2
     when the HUD graduates from prototype.
- **Icons/images: not needed for v1.** Snowball count can be `● × 3` glyphs or a
  plain "Snowballs: 3". If we later want a snowball sprite, we add one SVG/PNG to
  the asset root and a `ImageNode`; the plan leaves a clean seam for it but does
  not depend on it.
- **No layout images** (panels are solid `BackgroundColor` + `BorderRadius`).

## Architecture

New crate-level module `walker_qa/src/hud/` (or a tiny `walker_hud` crate later —
see *Open questions*). It contains:

```
hud/
  mod.rs      // HudPlugin, HUD root spawn/despawn, the render systems
  events.rs   // the update events (the plugin's public "API")
  state.rs    // HudState resource + the pure fold: apply(events) -> HudState
```

### Events (the plugin's public surface)

Everything the HUD can display is set by events. Two flavours:

```rust
// Discrete facts, sent by game systems when they change.
#[derive(Event)] pub struct SnowballCountChanged(pub u32, pub u32); // (have, max)
#[derive(Event)] pub struct WalkerModeChanged(pub HudMode);          // small, game-agnostic enum
#[derive(Event)] pub struct HudStatusText(pub String);              // a free line ("aiming", "picking up")

// Lifecycle.
#[derive(Event)] pub struct HudShow(pub bool);                      // toggle
```

`HudMode` is a *HUD-owned* enum (`Idle / Moving / Action / Airborne / Hidden`) —
the bridge maps `LocoMode` onto it. This is what keeps the plugin game-agnostic: it
never imports `walker_control`.

### State

```rust
#[derive(Resource, Default)]
pub struct HudState {
    pub snowballs: u32,
    pub max_snowballs: u32,
    pub mode: HudMode,
    pub status: String,
    pub visible: bool,
}
```

### Systems

- **Spawn** on `OnEnter(WalkerState::Game)` (or a `HudConfig`-gated `Startup`):
  build the root `Node` (top-left anchored, absolute, high `ZIndex`).
- **Fold** in `Update`: drain the events into `HudState` via a pure `apply` fn.
- **Render** in `Update` (after fold): write counts/mode/status into the `Text`
  spans, toggle `Display`/`Visibility` from `HudState.visible`. Only touch spans
  when the fold reports a change (dirty flag) to avoid per-frame layout churn.
- **Despawn** on `OnExit(WalkerState::Game)`.

### Wiring in the game (the only game-side code)

A thin **bridge** in `walker_qa` (not in the plugin) translates game truth into HUD
events:

- In `game.rs`, wherever `Game::snowballs` mutates (pick resolves, throw decrements
  — [`game.rs`](../walker_qa/src/game.rs:499)), send `SnowballCountChanged`. Or, to
  avoid scattering sends, one `publish_hud` system diffing last-frame `Game` vs now.
- Read `w.state.mode` (already read in [`game.rs`](../walker_qa/src/game.rs:315)),
  map to `HudMode`, send on change.
- Add `HudPlugin` to the app after `GamePlugin`.

The engine/`walker_control` change count: **zero.** The HUD consumes only the
existing `Walker::state.mode` and `Game` fields that `walker_qa` already reads.

## Behaviour spec (v1)

- Top-left pill: `Snowballs  ●●●○  2/3` (filled/empty glyphs by ratio).
- Under it: a status line = mode label (`Standing`, `Walking`, `Pick up`, …).
- Hidden (display none) when `HudState.visible == false`; a key toggles it.
- No interaction, no buttons in v1 (menus come separately, same plugin shape).

## Testing

- `state.rs`: table tests for `apply` — count clamp, mode transitions, visibility
  toggles, unknown events ignored.
- A headless `App` test: add plugin, send events, assert the fold produced the
  `HudState` we expect (no window needed).
- The actor tests in `walker_qa` stay untouched; the HUD is side-effect free.

## Steps

1. `events.rs` + `state.rs` + `apply` fn, with unit tests. (pure, no Bevy window)
2. `mod.rs`: `HudPlugin`, spawn/despawn, fold + render systems.
3. Enable `default_font` in [`Cargo.toml`](../Cargo.toml:24) (option 1) **or** add
   the Rubik font asset (option 2).
4. Bridge in `walker_qa/src/game.rs` + add `HudPlugin` in [`main.rs`](../walker_qa/src/main.rs:299).
5. Headless smoke (`run_game_scene.sh head`) + a visible run.

## Open questions

- **Crate boundary:** keep `hud/` inside `walker_qa` for v1, or lift it to its own
  `walker_hud` workspace crate now? The plugin is dependency-light; lifting later
  is a copy. *Recommend: inside `walker_qa` first, lift when a second consumer exists.*
- **Font:** embedded `default_font` (fast) vs Rubik asset (nicer)? *Recommend embedded first.*
- **State source:** per-mutation sends vs one diff-publish system? *Recommend one
  diff-publish system in `walker_qa`* — the plugin stays event-only, the game
  stays uncluttered.