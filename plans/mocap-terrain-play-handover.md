# Handover: terrain-adaptive mocap play (first pass)

Branch: `gstar` · Area: `walker_control/src/control/mocap/*` · Status: **uncommitted first pass**

## What is implemented (current source)

- New [`walker_control/src/control/mocap/terrain.rs`](../walker_control/src/control/mocap/terrain.rs):
  `choose_stance_support()` picks a support cell from the measured terrain grid
  (cell centre `x_mid`, `surface`) by the hip→foot vector error against the
  mocap-implied foot, with slope and reach penalties. Returns `None` when the
  grid has no solid cell.
- Unit tests in `terrain.rs`: flat nearest, riser loses to flat, reach
  preference, unknown grid.
- [`walker_control/src/control/mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs):
  - On swing→stance (clip `lifted` transition), chooses a terrain support cell
    near the clip-implied landing point and latches `pin_x` **and** `pin_y` to
    it (fallback: old `prev_cmd.x`).
  - Stance foot target is the world terrain anchor, no longer a reach-clamped
    `pin − hip_t` target.
  - Hip height is clamped to the reach of all planted anchors:
    `y ≥ pin_y − sqrt(max_chord² − dx²)`.
  - `HIP_SLEW_V_MAX = 320 px/s` limits per-tick hip-y changes.
  - Blend-in/out, ready pose, swing caps, foot ramp and `mocap_pin=false`
    fallback are preserved.
- [`walker_control/src/control/mocap/tests.rs`](../walker_control/src/control/mocap/tests.rs):
  terrain landing, reach-feasible hip height, hip-y slew (19 mocap tests pass;
  `cargo test -p walker_control control::mocap`).

## Measured pitch results (no-hit throw scene)

| hop | old `hit.csv` | current (`pitchtest.csv`) |
| --- | --- | --- |
| small blip | — | `t=3.400–3.567`, rise 3.24 px (mocap) |
| hop 1 | `4.122–4.789`, rise 55.31 px | `4.122–4.467`, rise **15.86 px** |
| hop 2 | `5.044–5.500`, rise 25.00 px | `5.033–5.667`, rise **49.17 px** |

`pitchtest`/`hopdiag` were produced by the current source. `landtest`,
`landtest2`, `pitchtest2` are reverted experiments (see below).

## What we learned

- **Mocap contact pattern** (clip `feet`, scaled by reach 110, threshold 13.2 px):
  - `clip 0.00–0.03`: left lifted; `0.03–0.90`: both stance.
  - `0.90–1.83`: left lifted, right stance.
  - `1.83–2.00`: both stance (left lands).
  - `2.00–2.77`: right lifted, left stance.
  - `2.77–3.00`: both stance (right lands).
  The clip always has a stance foot.
- **Small blip (`3.400–3.567`, clip `2.14–2.31`)**: the left stance foot
  physically leaves the floor (`PLLLy 308.4 → 296.1`), while the clip keeps it
  stance; hip target stays ~235 but measured hip rises 230→215. `hopdiag.log`
  shows `L armed` drops `1→0` at CSV `t≈3.33` and stays 0 through the blip;
  the right foot is swinging. On this branch a `contact_guarded` particle is
  excluded from soft collision always, but the line-trace guard only arms on
  ray hits (`joint_guard.rs`), so the stance foot has no ground hold and the
  swing/throw pulls it up.
- **`GUARD t` clock offset**: `GUARD` log `t` is `Time<Fixed>` elapsed, about
  `0.234 s` ahead of the CSV `t` in the pitch run (align with the release
  event: guard `t≈3.59` = CSV `t=3.3555`).
- **Hop 1 residual (15.86 px)**:
  - Controller marks right foot stance at `t=4.0` when clip relative height
    falls below `0.12·reach` (12.3 px) — still ~12 px above the left in clip.
  - Left stance anchor is `tPLLLx=239.1`, measured left foot `PLLLx=251.9`
    (~13 px ahead). The hip feasibility clamp uses the anchor, allowing
    `tP3y≈232`, while the real body sits at `P3y≈245.5`.
  - The right landing strut rest length is computed from the commanded pose
    (`|tP3y − right anchor| ≈ 80 px`) while the actual right leg is ~5–7 px
    shorter. Compliance switches `1e-2 → 1e-6` at that tick, so the stiff strut
    preloads and launches the body (`P3vy −220 px/s` at `4.03`).
  - Guard log at the hop: left `armed=1` at CSV 4.0, left drops and right arms
    for one sample at CSV 4.03, both 0 at 4.06 while airborne.
- **Measured-landing anchor experiment (reverted)**: anchoring to
  `fiction.feet[i].pos` made things worse because the physical stance foot has
  already drifted 10–20 px (guard gap) and widens the stance:
  - no y fallback: blip 12.92, hop 1 81.04, hop 2 146.48;
  - with floor-y fallback: blip 22.21, hop 1 16.64, hop 2 109.03.
  The clip rarely slides a stance foot, so the clip-implied terrain support
  cell is the right anchor; the drift itself is the bug to fix.

## Next steps (in order)

1. **Keep the stance foot held while loaded**: make the joint guard stay armed
   on a stance foot (reuse the last resolved plane / always-arm, except the
   jump `guard_disabled` window). This should remove the small blip (left foot
   lifted while `L armed=0`) and stop the stance-foot drift.
2. **Seat the landing strut from the measured chord**: on swing→stance,
   initialize the strut rest length and IK target from the measured
   `|hip − foot|` chord, then ramp to the clip target; gate stiff compliance on
   measured contact instead of only the clip relative-height threshold.
   This removes the hop-1 preload.
3. **Hop 2 / standing handoff**: `StandingCtrl` still eases the lunge to the
   hardcoded right-ahead rest while both feet touch. Preserve the exit stance
   or use a real recovery step. This is the remaining 49 px hop.
4. **Hip x / root reconstruction**: hip x is still `fiction.hip.x` + entry
   x-hold; the in-place clip's root motion over planted feet is not
   reconstructed. This is why the physical left anchor sits at 239 while the
   clip's relative foot offset changes.
5. Re-test the pitch and a slope/stairs map after 1–2; check `grounded`,
   `P3vy`, foot vs anchor gap and guard arming.

## Reproduce

```bash
cargo test -p walker_control control::mocap
tools/physics-qa/run_throw_scene.sh pitchtest WIN_HIDDEN=1 GUARD_LOG=1
# hop extractor: plans/pitch-end-jump-handover.md §6
# artifacts: tmp/walker_qa/{pitchtest,hopdiag}.{csv,log}
```

Working tree is uncommitted: modified `mocap/lower.rs`, `mocap/mod.rs`,
`mocap/tests.rs`; new `mocap/terrain.rs`, `plans/mocap-terrain-play.md`,
`plans/pitch-end-jump-handover.md`. (No commit was requested.)
