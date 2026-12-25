<div align="center">

# Bevy Vello

**A vector graphics rendering integration for [Bevy game engine](https://bevyengine.org) using [Vello](https://vello.dev).**

[![Linebender Zulip](https://img.shields.io/badge/Linebender-%23gpu-blue?logo=Zulip)](https://xi.zulipchat.com/#narrow/stream/197075-gpu)
[![MIT/Apache 2.0](https://img.shields.io/badge/license-MIT%2FApache-blue.svg)](#license)
[![Vello](https://img.shields.io/badge/vello-v0.2.0-purple.svg)](https://crates.io/crates/vello)
[![Following released Bevy versions](https://img.shields.io/badge/bevy%20tracking-released%20version-lightblue)](https://bevyengine.org/learn/quick-start/plugin-development/#main-branch-tracking)\
[![Dependency status](https://deps.rs/repo/github/linebender/bevy_vello/status.svg)](https://deps.rs/repo/github/linebender/bevy_vello)
[![Crates.io](https://img.shields.io/crates/v/bevy_vello.svg)](https://crates.io/crates/bevy_vello)
[![Docs](https://img.shields.io/docsrs/bevy_vello)](https://docs.rs/bevy_vello)
[![Build status](https://github.com/linebender/bevy_vello/workflows/CI/badge.svg)](https://github.com/linebender/bevy_vello/actions)

</div>

`bevy_vello` is a cross-platform, 2D compute-centric vector graphics rendering library for Bevy. There is default support for rendering text and scenes, with additional opt-in features for SVG and Lottie. Experimental support for dotLottie is coming.

Quickstart to run the demo:

```shell
cargo run -p demo
```

![Alt text](image.png)

## Bevy version support

|bevy|bevy_vello|
|---|---|
|0.14|0.5, main|
|0.13|0.1-0.4|
|< 0.13| unsupported |

## Cargo features

> [!WARNING]
> The support of SVG and Lottie is limited. If there is an SVG-related issue, please file the issue in [`vello_svg`](https://github.com/linebender/vello_svg). If there is a Lottie-related issue, please file the issue in [`velato`](https://github.com/linebender/velato). Please see the respective backends for for more information about limitations.

|Cargo feature|Description|Default?|
|---|---|----|
|`svg`|Render `.svg` files with [`vello_svg`](https://github.com/linebender/vello_svg)|Yes|
|`lottie`|Render `.json` Lottie files with [`velato`](https://github.com/linebender/velato)|Yes|
|`experimental-dotLottie`|Render `.lottie` Lottie files. **Work in Progress**|No|

## Examples

### Cross platform (Bevy)

```shell
cargo run -p <demo name>
```

### Web platform

Because Vello relies heavily on compute shaders, we rely on the emerging WebGPU standard to run on the web.
Until browser support becomes widespread, it will probably be necessary to use development browser versions (e.g. Chrome Canary) and explicitly enable WebGPU.

This uses [`cargo-run-wasm`](https://github.com/rukai/cargo-run-wasm) to build the example for web, and host a local server for it

```shell
# Make sure the Rust toolchain supports the wasm32 target
rustup target add wasm32-unknown-unknown

# The binary name must also be explicitly provided as it differs from the package name
cargo run_wasm -p text
```

There is also a web demo [available here](https://linebender.github.io/bevy_vello) on supporting web browsers.

> [!WARNING]
> The web is not currently a primary target for Vello, and WebGPU implementations are incomplete, so you might run into issues running this example.

## Community

Discussion of Vello development happens in the [Linebender Zulip](https://xi.zulipchat.com/), specifically the [#gpu stream](https://xi.zulipchat.com/#narrow/stream/197075-gpu). All public content can be read without logging in.

Contributions are welcome by pull request. The [Rust code of conduct](https://www.rust-lang.org/policies/code-of-conduct) applies.

## License

Licensed under either of

- Apache License, Version 2.0
   ([LICENSE-APACHE](LICENSE-APACHE) or <http://www.apache.org/licenses/LICENSE-2.0>)
- MIT license
   ([LICENSE-MIT](LICENSE-MIT) or <http://opensource.org/licenses/MIT>)

at your option

The files in subdirectories of the [`examples/assets`](/examples/assets) directory are licensed solely under
their respective licenses, available in the `LICENSE` file in their directories.

## Contribution

Unless you explicitly state otherwise, any contribution intentionally submitted
for inclusion in the work by you, as defined in the Apache-2.0 license, shall be
dual licensed as above, without any additional terms or conditions.

## Project notes (physics / character controller work)

Custom physics work lives in `study_vello/integrations/vello_physics` (sibling
repo, branch `transmission`) and is wired up under
`src/integrations/physics/`. Design docs and session handoff notes are in
[`plans/`](plans/):

- [`plans/one_way_coupling_and_collision_channel.md`](plans/one_way_coupling_and_collision_channel.md)
  — **latest change**: skeleton drives body parts one-directionally
  (`skeleton_drives_body` JSON knob); collision reaches the skeleton only
  through the kinematic channel (`apply_collision_correction`, now hardened
  with a single `apply_kinematic_delta` choke point, px / px-per-tick units
  contract, safety clamps, tunable `collision_damping`/`rotation_resistance`).
  Includes headless test results and the **GPU-side test checklist that has
  not been run yet**.
- [`plans/xpbd_spine_collision_audit.md`](plans/xpbd_spine_collision_audit.md)
  — full audit of the XPBD skeleton solver, body soft bodies, and the
  two-level collision resolution pipeline (findings F1–F10, ranked fixes).
- Headless probe (no GPU): `examples/collision_detection/examples/headless_ctrl.rs`
  — runs the real character + controller + XPBD physics; env knobs
  `OUT_CSV`, `SYNTH_HIT`, `ROT_GAIN`, `V_SCALE`, `BRAKE`.
  Capture/QA tooling: `tools/physics-qa/`.

### Recording and replaying a keyboard session

The playable snow scene (`GAME=1`) is driven by the keyboard (A/D walk, W jump,
Shift boost, E pick, F throw, mouse aim). `RECORD=path.json` records that
session as a script in the `SCRIPT` format — `stand`, `move`, `boost`, `move`
with `jump`, `jump`, `pick`, `throw` (the throw cell carries the aim offset, so
a replay throws where the cursor did) — and `SCRIPT=path.json` replays it with
the same scene env. `RECORD` is ignored while `SCRIPT` is set; a replay exits
when the track ends.

```bash
# play with a window; the session is flushed every ~1 s and on exit
tools/physics-qa/run_game_scene.sh rec RECORD=tmp/walker_qa/game_play.json

# replay it (headless): the run exits when the script ends
tools/physics-qa/run_game_scene.sh replay SCRIPT=tmp/walker_qa/game_play.json WIN_HIDDEN=1
```

Keyboard input and the script both produce the same `Command` enum
(`walker_control::control::Command`: `Walk`, `Boost`, `Hop`, `Jump`, `Mocap`,
`Pick`, `Throw { aim }`); the recorder samples the resolved command each fixed
tick, so the replay drives the game through the same path as the keys. Design
notes: [`plans/keyboard-record-replay.md`](plans/keyboard-record-replay.md);
QA details: [`tools/physics-qa/README.md`](tools/physics-qa/README.md).
