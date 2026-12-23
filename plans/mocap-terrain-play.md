# Mocap terrain-adaptive play (lower body, first pass)

Status: **in progress** · Branch `gstar` · Scope: lower body only (hip, knees, feet).
The upper body stays the hip-relative follower (`UpperPart`); the lower body
decides the hip and the legs, per the split agreed in the discussion.

## 1. Goal

Stop the mocap pitch from hopping without leaving the reference pose. The clip
is hip-relative and in-place; playing it by independently fixing an absolute hip
height and stale foot pins over-constrains the two-leg chain. We want the feet
to stand on the terrain grid near the mocap foot vectors, while the hip stays
close to the reference and never jumps vertically.

## 2. What we know (from `hit.csv`, the no-hit pitch run)

- At `t=3.9` the controller commands hip `(169.6, 221.0)` and left foot
  `(238.0, 302.9)`; the measured left foot is on the floor at `(249.2, 309.5)`.
  With the commanded hip, the actual foot puts the left leg at ~118.9 px chord
  against a ~110 px reach. The measured hip sits at `237.5` — the only feasible
  height for the leg chord (`~107 px`) at that foot x.
- The right foot then lands and becomes stance: its strut rest length is taken
  from the impossible commanded pose (~89.6 px) while the actual leg is ~73 px,
  and the stiff strut pair launches the body (`P3vy ≈ −465 px/s` at `4.07`).
- Contributing details in `LowerPart`:
  - `hip_t.y` is open-loop (`hip0_y + (ready_y − hip0_y)*w_in + drop*(1−w_out)`),
    and `drop` only follows the clip's vertical foot delta, clamped at `[0, max_drop]`.
  - `pin_y` is seeded at entry and never refreshed at landing; `pin_x` is taken
    from the last *command*; the parked foot target is built as `pin − hip_t` and
    then clamped by reach, which moves the target off the floor.
- The clip's 2D `feet` offsets are feasible in its own frame (last-frame chords
  ≈ 0.97 / 0.91 of leg length). The infeasibility is introduced by the retarget.

## 3. First-pass design

Keep the existing `MocapCtrl` split and the blend/ready-pose behaviour. Add a
terrain-aware stance layer inside `LowerPart`:

1. **New module `walker_control/src/control/mocap/terrain.rs`.**
   `choose_stance_support(terrain, hip, desired, max_chord, flat_eps)` iterates
   the terrain-grid cells in the current window and scores each candidate
   `(cell.x_mid(), cell.surface())` by:
   - squared error between the candidate hip→foot vector and the mocap desired
     hip→foot vector (distance **and** direction in one term);
   - slope penalty (avoid riser-face cells; flat cells preferred);
   - reach penalty for chords beyond `max_chord` (soft, so a nearby candidate
     is still chosen if the fixture/terrain has no strictly reachable one).
   Returns `None` when the grid has no solid cell (all-unknown => old behaviour).
2. **Landing selects a terrain anchor.** When a foot transitions swing→stance,
   compute the clip-implied landing point from `prev_hip + clip offset`
   (existing caps + reach clamp for the *search target only*), ask
   `choose_stance_support`, and set `pin_x` **and** `pin_y` to the chosen terrain
   point. The anchor is latched while the foot stays stance. No terrain solid
   cell => fall back to the existing re-pin (`prev_cmd.x`, existing `pin_y`).
3. **Stance foot target is the world anchor.** For a stance foot, the commanded
   target is `pin_x + dx_planted` / `pin_y` (no reach clamp that pulls it off the
   floor). Swing targets remain hip-relative with their existing caps and reach
   clamp; the switch ramp (`ramp_from` / `mocap_foot_ramp`) is unchanged.
4. **Hip height is clamped to the stance geometry.** Keep the existing
   ready/drop blend target, then compute the reach-feasibility lower bound for
   every stance anchor:
   `y >= pin_y − sqrt(max_chord² − (pin_x − hip_x)²)`.
   Take the most restrictive bound and clamp the hip target to it (y-down:
   larger y = lower). This is the piece that turns the infeasible `221` target
   into the physically feasible `~238` height instead of letting the struts
   fight on landing.
5. **Slew-limit the hip target y.** Apply a fixed px/s cap to the per-tick hip
   height change so a landing/terrain change cannot slam the strut rest length.
   The blend-in/out targets still drive the same path, just rate-limited.
6. **Leave hip x / `hold_v` as is in this pass.** The root-x reconstruction
   from the clip's in-place foot motion is a follow-up; this pass only prevents
   the vertical/landing conflict. The clip's full 2D vector is still used for
   support selection and the chord in the feasibility bound.

## 4. Files touched

- `walker_control/src/control/mocap/terrain.rs` (new): support selection + tests.
- `walker_control/src/control/mocap/mod.rs`: `mod terrain;`.
- `walker_control/src/control/mocap/lower.rs`: terrain landing anchors,
  stance target = anchor, feasibility clamp, hip-y slew.
- `walker_control/src/control/mocap/tests.rs`: keep existing behaviour tests;
  add terrain/stance/hip-height tests as needed.

## 5. Handoff (for a low-context continuation)

**State:** first pass implementation + targeted unit tests (`19 passed`).
Run `tools/physics-qa/run_throw_scene.sh pitchtest WIN_HIDDEN=1` and the hop
extractor from `plans/pitch-end-jump-handover.md` §6.

**Measured on the pitch scene (`pitchtest` vs the old `hit` reference):**

| hop | old `hit.csv` | first pass |
| --- | --- | --- |
| small blip | — | `t=3.400–3.567`, rise 3.24 px (new, mocap) |
| hop 1 (mocap) | `4.122–4.789`, rise 55.31 px | `4.122–4.467`, rise **15.86 px** |
| hop 2 (standing) | `5.044–5.500`, rise 25.00 px | `5.033–5.667`, rise **49.17 px** |

So this pass cuts hop 1 by ~70 %, but hop 2 is still the standing-handoff issue
(and got larger because the pre-handoff state changed); it remains the next
fix. Adding the measured foot to the hip-feasibility bound was tried and
reverted: hop 1 rose to 28.77 px.

**Measured-landing-anchor experiment (reverted).** Anchoring the landing foot
to `fiction.feet[i].pos` instead of the terrain support cell chosen from the
clip-implied landing point made things worse:
- no y fallback: small blip 12.9, hop 1 81.0, hop 2 146.5;
- with terrain-y fallback: small blip 22.2, hop 1 16.6, hop 2 109.0.
The clip rarely slides a stance foot, but in this run the physical foot has
already drifted 10–20 px from its landing point by the lunge (the joint guard
drops out during the blip, see `hopdiag.log`), so using the measured foot as
the anchor widens the stance and makes the standing handoff worse. The
clip-implied terrain support cell stays. The real fix for the remaining hop-1
residual is to stop the stance foot drifting (guard arming / measured-chord
strut seating), not to follow the drift.

**Guard log note.** `GUARD t` uses `Time<Fixed>` elapsed, which in the pitch run
is ~0.234 s ahead of the CSV `t` (align via the release event: guard
`t≈3.59` = CSV `t=3.3555`). In `hopdiag`, the left stance guard goes
`armed 1→0` at CSV `t≈3.33`, stays 0 through the small blip and landing, and
the right guard is 0 at most landing ticks: the stance foot is not welded while
it is loaded.

**What this pass should fix:**
- stance foot targets sit on selected terrain cells (no stale `pin_y`, no
  reach-clamped stance foot target);
- the hip height target is no longer above the reach-feasible height for the
  actual stance anchors;
- hip-y changes are slew-limited at a landing.

**Known limitations / next steps after this pass:**
- Hop 2 (mocap → standing handoff): `StandingCtrl` still eases the lunge to the
  hardcoded right-ahead rest stance while both feet are touching. It needs the
  exit-stance preservation or a real recovery step; unchanged here.
- Hip x is still `fiction.hip.x` + the entry x-hold; the in-place clip's
  root-x reconstruction (allow the hip to move over planted feet) is not done.
  If the left foot stays pinned at its lunge x while the clip later brings it
  back toward the hip, the hip y feasibility clamp still has to lower the hip
  more than the source did; the next step is to derive the hip x from the
  stance anchors + clip 2D vectors, smoothed, with the same feasibility clamp.
- Terrain raises (higher steps) do not yet lift the hip target: the existing
  `drop` is `[0, max_drop]` and the feasibility clamp only lowers. A terrain
  offset or an allowed rise (`drop` negative) can be added once the flat pitch
  is clean.
- Support selection is cell-centre based (10 px grid) and uses `cell.surface()`
  (both bounding traces solid). Consider the walk's `plant_class` / cell support
  law for stairs and boot width; currently slope + reach penalties are the only
  guards.
- No new telemetry columns yet; the existing CSV `t*`/measured columns plus
  the `P3y` hop extractor are enough for the first check.

**Useful references:**
- Root cause + numbers: `plans/pitch-end-jump-handover.md` §§2–3.
- Terrain grid API: `walker_control/src/terrain_grid.rs` (cells, `x_mid`,
  `surface`, `slope`, 10 px spacing, 25-cell window around the hip).
- Controller split: `walker_control/src/control/mocap/{mod,lower,upper}.rs`;
  `Fiction.terrain` in `walker_control/src/observe.rs`.
- QA scene: `tools/physics-qa/run_throw_scene.sh` (default rig v10,
  `JOINT_GUARD=1`, `WALK_HIP_HEIGHT=88`); hop extractor in the handover doc.
