# Mocap side-view projection — out-of-plane arm spins

Status: **diagnosed, plan only** (no implementation yet).

## Summary

In the `pitch` mocap QA run (`pitch_124_01.anim2d.json`), the **left (non-throwing) arm**
visibly sweeps counter-clockwise very fast around the shoulder during the wind-up
(clip ≈1.5–2.0 s), while the right (throwing) arm rotates clockwise through the release
as expected.

This is **not** a bug in `MocapCtrl`, the arm IK, or the actuator. It is an artifact of
flattening a 3D mocap take into the orthographic 2D side view used by the converter:

- In the source CMU take the left arm is **almost perpendicular to the side-view plane**
  (91–97% lateral) during the wind-up. The 2D projection of that arm is a tiny residual
  vector whose **direction** is ill-conditioned; as the arm crosses the view plane the
  residual direction flips and the projected angle wraps/rotates quickly.
- The converter's `restore()` keeps the direction of that tiny residual and restores its
  length; the per-frame facing also lets the view plane swing with the body (~150° over the
  take). The result is a fast 2D rotation of the left hand target, even though the 3D arm
  is simply abducting sideways (the glove arm's fast motion in the transverse plane).
- The simulator faithfully follows the clip: the left hand angle sweep and peak angular
  speed in the CSV match the clip (with the expected small lag). There is no extra rotation
  injected by the IK or physics.

The proposed fix is a **converter-side, per-limb confidence/continuity filter** for the
projected hand direction (hold/relax toward a tuck when the in-plane fraction is low,
re-acquire when in-plane again) combined with the existing foreshortening. Bone lengths
stay fixed; the hand target gets shorter and the elbow IK folds the arm. No teleport, no
JSON schema change, no controller/physics change.

## Context

Pipeline (see `walker_mocap/src/lib.rs:50`):

```
BVH → forward kinematics → project (orthographic side view) → retarget (proportion-free Frame2d)
    → process (smooth, trim, resample, mirror, clamp) → Anim2d
```

- **Projection** (`walker_mocap/src/project.rs`):
  - `Facing::PerFrame` (default) derives a heading per frame from the hips and shoulders
    (`facing_angle`, ~line 124) and uses an orthographic side plane (x forward, y down).
  - `restore()` (~line 258) projects a 3D vector `d` onto the plane:
    `l2 = |in-plane projection|`, `l3 = |d|`, `r = l2 / l3`.
    The 2D direction is the in-plane direction `v2 / l2` whenever `l2 > 1e-5`.
    Length is restored only when `r` is high: full length at `r >= 0.8`, blend to projected
    length at `r <= 0.3`. (Direction is never restored or filtered.)
  - `quality` is one scalar per frame: `1 - mean(|lateral|/|vector|)` over 9 limb/torso
    vectors, not per limb.
- **Retarget** (`walker_mocap/src/retarget.rs`): hands are `(hand - shoulder) / arm_len`
  (3D chord, not necessarily the straight arm length) and clamped to length `<= 1`;
  `arm_len` is the straight upper+forearm length from the skeleton.
- **Process** (`walker_mocap/src/process.rs`): Gaussian smoothing with `sigma_s = 0.04 s`
  at source rate, trim/resample to 30 fps, clamp reach. This smoothing cannot remove a
  direction flip when the projected direction itself is near zero-length/noisy.
- **Controller** (`walker_control/src/control/mocap.rs`, ~line 301): the clip's
  `hands[i]` becomes a shoulder-relative `HandPose` (`offset = hands[i] * arm_len`,
  mirrored by facing). `MocapCtrl` adds no smoothing or joint limits on the hand target.
- **Actuator / IK** (`walker_control/src/actuate.rs`): `ik_elbow_target` (~line 338) aims
  the hand at `shoulder + offset` and places the elbow on the posterior side of the chord.
  The live upper/forearm lengths are fixed bones; the hand target length can be shorter
  than full reach (the elbow folds). The elbow side choice does not change the hand target.
- `--side left` means rig limb 0 = actor's left; rig limb 1 = actor's right. The converter's
  `Release` event is `limb Some(1)` (right), matching the observed throwing arm.

## Reproduction

Data and clip commands (from `tools/physics-qa/README.md`, mocap section):

```bash
cargo build --release -p walker_mocap
mkdir -p tmp/mocap/bvh
U=https://raw.githubusercontent.com/una-dinosauria/cmu-mocap/master/data
curl -fL -o tmp/mocap/bvh/02_06.bvh  $U/002/02_06.bvh
curl -fL -o tmp/mocap/bvh/124_01.bvh $U/124/124_01.bvh

target/release/mocap_convert tmp/mocap/bvh/02_06.bvh  tmp/mocap/pickup_02_06.anim2d.json \
    --start 0.3 --end 1.4 --fps 30 --side left --name pickup_02_06
target/release/mocap_convert tmp/mocap/bvh/124_01.bvh tmp/mocap/pitch_124_01.anim2d.json \
    --start 1.6 --end 4.6 --fps 30 --side left --name pitch_124_01
```

Command track:

```bash
echo '{"script":[{"stand":{"dur":1.0}},{"mocap":{"dur":4.0}},{"stand":{"dur":1.5}}]}' \
    > tmp/mocap/mocap_script.json
```

Runs (`WIN_HIDDEN=0` keeps the render window visible if desired):

```bash
COMMON="WIN_HIDDEN=0 WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=tmp/mocap/mocap_script.json"
tools/physics-qa/run_walker_qa.sh pickup $COMMON MOCAP_CLIP=tmp/mocap/pickup_02_06.anim2d.json
tools/physics-qa/run_walker_qa.sh pitch  $COMMON MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json
```

Clip time 0 is at run time **1.25 s** (1 s stand + 0.25 s ease-in); the pitch clip is 3.0 s
(91 frames at 30 fps, source 1.6–4.6 s of the 120 fps BVH). Release event is at clip 2.10 s.

The README expectations for comparison:

- **Pickup:** hip y 209–242 px; no tick with both feet off the floor; left hand within
  ~11 px of the floor, right hand reaches it; after the clip the arms return idle and ring
  for ~1 s.
- **Pitch:** release row at t ≈ 3.36 s with `PRLAvx/PRLAvy ≈ (890, 70)` px/s; physical hand
  peaks near 1450 px/s at ≈3.46 s; two small hops in the follow-through.

Measured on the current run (out of the box):

- pickup: hip y **209.05–242.22** px; left hand max y **301.38** (floor ≈311.5), right
  hand **315.61**; standing summary sane.
- pitch: `release_r` at **t = 3.3555 s**, `PRLAvx = 891.81`, `PRLAvy = 69.75`; peak right
  hand speed **1451.7 px/s at 3.4555 s**.

## Evidence

All coordinates below are in the body-frame used by `project()` (hip-centred; forward,
lateral-left, up) unless noted; clip time `t` is the output clip time (source − 1.6 s).

### 1. The raw 3D take has a laterally moving left arm, not a sagittal spin

From a forward-kinematics pass over `tmp/mocap/bvh/124_01.bvh` (120 fps, frames 192–552
for the 1.6–4.6 s window), the left hand-from-shoulder unit direction has:

| clip t (s) | fwd | lateral | up | in-plane share `r` |
|---|---|---|---|---|
| 1.50 | 0.61 | 0.74 | 0.30 | 0.68 |
| 1.55 | 0.46 | 0.82 | 0.33 | 0.57 |
| 1.60 | 0.31 | 0.89 | 0.33 | 0.45 |
| 1.65 | 0.14 | 0.94 | 0.32 | 0.35 |
| 1.70 | -0.01 | 0.96 | 0.27 | 0.27 |
| 1.75 | -0.13 | 0.97 | 0.18 | 0.22 |
| 1.80 | -0.25 | 0.97 | 0.03 | 0.25 |
| 1.85 | -0.34 | 0.92 | -0.18 | 0.39 |
| 1.90 | -0.40 | 0.79 | -0.46 | 0.61 |
| 1.95 | -0.34 | 0.59 | -0.74 | 0.81 |

So during clip **1.60–1.85 s** the left arm is **89–97% lateral** — it points nearly
straight out of the side-view plane. The in-plane residual is small and its direction
changes fast. This is the non-throwing (glove) arm abducting sideways as the torso opens;
the take genuinely moves it fast in 3D (3D hand speed peak ≈8.2 arm lengths/s at clip
1.95), but **not** by rotating in the sagittal plane.

The right arm is more in-plane around its release: at clip 2.10 its direction is
(forward 0.35, lateral -0.82, up 0.45), `r ≈ 0.57`; its 3D hand speed peaks at ≈17 arm
lengths/s at clip 2.10.

The per-frame facing heading itself changes by roughly **150°** over the clip (about
-109° at the start to +42° near the end) as the body turns during the pitch. The side-view
plane rotates with it.

### 2. The 2D clip and the simulation faithfully reproduce the 2D projection

In the converted clip (`pitch_124_01.anim2d.json`, per-frame facing):

- **Left (limb 0):** net 2D hand direction rotation **−227°** over clip 1.2–2.4 s, peak
  **1040°/s at clip 1.77 s**. 2D hand speed peak ≈6.4 arm lengths/s at 1.87 s.
- **Right (limb 1):** net **+489°** over 1.2–2.4 s, peak **1247°/s at clip 2.10 s**
  (the release); 2D hand speed peak ≈12.5 arm lengths/s at 2.10 s.
- `quality` min **0.41** (around the low-confidence frames), mean 0.72.

In the `pitch` run CSV (`tmp/walker_qa/pitch.csv`):

- **Left:** hand angle net **−255°** over run 2.2–3.7 s (clip 0.95–2.45), peak **879°/s**
  at run 3.08 s (clip 1.83); it tracks the clip's left-hand angle with a small lag.
- **Right:** net **+458°**, peak **1039°/s** at run 3.40 s (clip 2.15).
- Release row: t = 3.3555 s, `PRLAvx = 891.81`, `PRLAvy = 69.75`; peak 1451.7 px/s at
  3.4555 s — matching the README expectations.

The hand target is the clip's hand offset (`MocapCtrl`), and the IK has no way to alter the
hand direction; the simulator's agreement with the clip is therefore expected and confirms
the spin is in the clip's 2D projection, not added by the controller.

### 3. The `--facing` alternatives do not solve it on their own

Re-converting the same BVH with other existing facing options (left/right net rotation
over clip 1.2–2.4 s, peak 2D angular speed, quality min):

| `--facing` | left net | left peak | right net | right peak | quality min / mean |
|---|---|---|---|---|---|
| `frame` (default) | −227° | 1040°/s @1.77 | +489° | 1247°/s @2.10 | 0.41 / 0.72 |
| `clip` | +117° | 1592°/s @1.83 | +500° | 1100°/s @2.20 | 0.42 / 0.63 |
| `hand` | −32° | 4873°/s @1.23 (one-frame flip) | +496° | 1052°/s @2.10 | 0.29 / 0.62 |

The right arm is stable across planes; the left still needs temporal/confidence handling.

### 4. Visual confirmation

Rendered from the raw BVH for this investigation (under git-ignored `tmp/mocap/`):

- `pitch_bvh_side_strip.png` — raw BVH side / front / top views in the body frame.
  At clip 1.61–1.86 s the left arm is fully horizontal in the front view
  (`L lat 91–97%`); in the side view it collapses to a near-dot at the shoulder and its
  residual projection swings.
- `pitch_bvh_vs_clip_side.png` — same side-view representation as the converter:
  top row = raw 3D take projected onto the converter's side plane; bottom row = the
  converted clip. The rows match; the left-arm spin is already in the raw projection.
- `pitch_bvh_3d.gif` / `.mp4` — oblique 3D view of the whole clip.
- `pitch_bvh_side.gif` / `.mp4` — animated side view, raw vs clip.

(The one-off renderer scripts used for these were `/tmp/render_bvh.py` and
`/tmp/render_side.py`; they are not part of the repo. If repeatable diagnostics are wanted,
move a cleaned-up version to `tools/mocap/` as a follow-up, not part of the fix.)

## Root cause

Not a control or physics bug. `project()` maps a 3D hand offset to 2D by keeping the
direction of the in-plane residual and restoring its length by the in-plane fraction `r`.
When a limb points nearly along the view axis (`r` small):

1. the residual direction is noise / rotates fast as the limb crosses the plane, and
2. the per-frame view plane itself turns ~150° with the body.

At `r ≈ 0.25` (clip 1.75–1.80 s for the left arm) the unit direction is dominated by
which side of the view plane the arm is on; the direction wraps around the shoulder.
The converter's Gaussian smoothing (0.04 s) only blurs the coordinates slightly; it does
not resolve the direction ambiguity. The 2D clip format has no
depth or per-limb confidence, so `MocapCtrl` simply tracks the resulting 2D offset, which
is the visible spin.

## Policy options

1. **Do nothing / accept the spin.** Fast action arms are sometimes stylized in 2D games,
   but here it is the non-throwing arm and is visibly distracting. Not recommended for the
   QA/reference clips.
2. **Change the view plane (`--facing clip|hand`).** Measured above; the left arm remains
   ill-conditioned (and `hand` introduces a one-frame spike). It can be a secondary
   ingredient, not the whole fix.
3. **Make the arm length variable physically.** Rejected for the physics: the rig's links
   are fixed rigid bones and the IK uses their live lengths. The correct 2D analogue is
   **foreshortening**: shorten the hand target when the limb points out of plane, and let
   the elbow fold (the existing clip format already clamps hand offsets to ≤1 arm length
   and `restore` already shrinks lengths at low `r`).
4. **Teleport the arm / pop.** Rejected: visible pop, risks constraint/energy discontinuities
   and is unnecessary. Teleport/swaps are only reasonable when a limb is occluded or when
   art layers swap; a procedural stick rig can tuck instead.
5. **Confidence-aware temporal direction filter (chosen).** Per-limb, stateful handling in
   the converter: follow the projected 2D direction while the limb is in plane; when the
   in-plane fraction is low, stop trusting the residual direction (hold the last direction,
   optionally relax toward a neutral tuck) and foreshorten; blend back smoothly when the
   limb returns in plane. This is the 2D analogue of standard rig/animation practice
   (joint-angle limits + temporal coherence + foreshortening). It is continuous, and the
   left arm reads as pulling in/tucking during the wind-up — closer to the actual 3D motion.
6. **Retarget to 2D joint angles with limits (alternative).** More invasive; similar
   effect. The current format is endpoint-based; the endpoint filter in (5) is smaller and
   keeps the existing clip schema.

## Proposed implementation (not yet done)

### Where

Prefer `walker_mocap/src/project.rs` (the converter), before `retarget` — it has the 3D
data needed to compute per-limb `r`, and the output remains the same `Anim2d` JSON.
`process.rs` can remain as-is (or be reordered later if its Gaussian blur interferes).

### Mechanism

For each hand limb independently, add a stateful sequential pass over the projected frames
(after the per-frame `project` loop, before returning `Projected`). Keep the existing legs
path unchanged initially; evaluate whether legs need the same treatment in other clips.

Per frame and limb, input from the 3D→2D projection:

- 3D hand-from-shoulder chord `d3` (`l3 = |d3|`),
- in-plane residual `v2` (`l2 = |v2|`), and the residual direction if `l2` is not tiny,
- `r = l2 / l3` (same measure already computed in `restore`, but per limb and exposed for the
  state pass; `Pf` is internal and can carry a per-hand `r`/`l2`/`l3` tuple or the pass can
  run inside `project()` before `Pf` is returned).

State per limb:

- `phi`: unwrapped filtered 2D direction angle (radians), seeded from the first frame's
  raw projected direction;
- thresholds `r_lo`, `r_hi` (initial proposal: `r_lo ≈ 0.30`, `r_hi ≈ 0.50`; the pitch's
  left minimum is ≈0.22–0.25 and the right release is ≈0.57, so the band separates them —
  tune against pickup as well);
- optional angular rate/relaxation time constants.

Update sketch:

- Confidence weight `w = smoothstep((r - r_lo) / (r_hi - r_lo))`, clamped 0..1.
- When `w > 0` and `l2` is usable: target angle = unwrap of the raw projected angle nearest
  `phi`; move `phi` toward it with the confidence weight (and/or a finite rate) so the
  previous direction carries through the ambiguous window.
- When `w == 0` / residual too small: do not read the residual direction. Hold `phi`
  (default) or relax it slowly toward a tuck angle (suggested starting point: the idle hand
  direction `IDLE_HAND_REL = (0.12, 0.9)` in `actuate.rs`, which is the controller's idle
  pose, converted to the clip's y-down angle). A tuck relaxation is likely to look more
  natural than a frozen angle; make the rate slow enough not to read as a spin.
- Apparent length: keep the existing foreshortening rule from `restore` (or compute the
  length as the projected `l2` with the existing blend); when held/tucked, do **not**
  restore the full 3D length. This makes the arm shorten/fold toward the shoulder instead
  of keeping full length while its direction is artificial. The existing clamp to one arm
  length remains.
- Re-acquisition: unwrap-difference blending when `w` rises again (or a short fixed blend
  of a few frames), so there is no rotational pop at the edge of the band.
- Keep `quality` unchanged (still the frame average) unless we decide later to add a
  per-hand confidence field; no JSON schema change is required for the state pass.

### Tests to add (`walker_mocap`)

- A synthetic clip whose 3D hand vector rotates through the view plane (in-plane `r`
  dropping from high to near 0 and back) must produce a 2D hand direction with bounded
  angular change and no wrap flip; in-plane frames must match the raw projection direction
  within a small tolerance.
- A fully in-plane hand must be unchanged by the filter (except existing smoothing).
- A transition high→low→high must be continuous, re-acquire without a pop, and shorten
  the hand offset in the low-confidence region.
- Existing converter tests in `walker_mocap/src/tests.rs` and `walker_mocap/src/process.rs`
  must continue to pass.

### No changes planned in

- `MocapCtrl` / `Pose` / controller (`walker_control/src/control/mocap.rs`): stays as the
  clip follower. If a later clip still has issues, the converter fix should cover it.
- Arm IK / actuator (`walker_control/src/actuate.rs`): fixed bone lengths and posterior
  elbow stay as-is; no target teleporting.
- `Anim2d` JSON schema and clips consumers: no new required fields.
- Default `--facing` (`PerFrame`) and the documented converter command lines: no changes
  for the fix; keep the ability to A/B with existing flags.

## Verification / acceptance criteria

Re-run the same converter commands and both QA runs after implementation; compare against
the current baseline.

### Pickup (must not regress)

- Hip y range **209–242 px** over the mocap phase.
- No tick with both feet off the floor.
- Left hand within ~11 px of the floor; right hand reaches the floor (current: left max
  301.4, right 315.6, floor ≈311.5).
- After the clip, arms return to idle and ring for ~1 s; standing summary sane.
- Any change in these numbers means the filter is touching in-plane hands and needs its
  thresholds/rate adjusted.

### Pitch (intended change + no regression on the throw)

- Right arm / release unchanged: `release_r` row at **t ≈ 3.36 s** with
  `PRLAvx/PRLAvy ≈ (890, 70)`; hand speed peak ≈**1450 px/s** at **≈3.46 s**; both small
  hops in the follow-through remain.
- Left arm: the fast counter-clockwise sweep during clip **1.5–2.0 s** must be gone.
  Add a numeric assertion in the QA script or a unit/integration check, for example:
  - no frame of the left hand 2D direction in the clip changes by more than a chosen
    bound (e.g. ≤15°/frame at 30 fps, ≤450°/s) during the low-confidence window;
  - left-hand net direction rotation across clip 1.2–2.4 s is small (e.g. well under
    ~60° instead of −227°), with no angle wrap/jump;
  - left-hand offset length is visibly reduced (foreshortened/tucked) during the window.
  The exact numeric bounds should be set once the first implementation is tuned; the
  intent is no fast rotation and no wrap flips, while allowing the slow tuck.
- The rest of the pitch run (feet stride, hops, standing finish) is unchanged.
- Visual checks: regenerate `tmp/walker_qa/pitch.*` plots (`mocap_body.png`,
  `upper_body.png`, `body.png`) and the raw-vs-clip side comparison; the left arm should
  read as tucking/shortening, not spinning. No need to change README commands, and the
  documented pickup/pitch numeric expectations should remain valid.

### Commands / artifacts

- `cargo test -p walker_mocap`.
- Re-run the two converters, then both `tools/physics-qa/run_walker_qa.sh` commands above.
- Inspect `tmp/walker_qa/pickup.csv` / `pitch.csv` and the regenerated PNGs; if wanted,
  re-run the diagnosis render (`tools/mocap`-style side strip) to confirm the left-hand
  lateral window now shows a held/tucked direction rather than a rotating one.

## Risks / open questions

- **Threshold and tuck tuning:** `r_lo/r_hi` and the tuck direction/rate are heuristic;
  they need checking on both clips and ideally other out-of-plane actions. The right arm
  at release has `r ≈ 0.57`, so the high threshold must stay comfortably below that; the
  left arm's minimum is `r ≈ 0.22–0.25`.
- **Hold vs tuck:** freezing the angle is deterministic but can look stiff; relaxing toward
  the idle/tuck pose is more natural but needs a time constant that doesn't become its own
  visible rotation.
- **Smoothing order:** `process::smooth` runs after `project`; blurring the held vector
  may reintroduce small direction changes or length artifacts. Check whether applying the
  filter after smoothing (or in `process` with per-frame confidence carried from `project`)
  is cleaner.
- **Other clips:** pickup has the arms more in-plane, but verify the confidence pass is
  inert there; future clips with both arms out of plane may need per-limb handling of legs
  as well eventually.
- **No physical 3D recovery:** a 2D side view cannot represent the true lateral motion;
  any filter is a visual choice. The legitimate right-arm wrist/arm whip (peak 2D angular
  speed 1247°/s) must not be suppressed by a global rate limit.
- **Render scripts not committed:** the diagnostic images/scripts live under git-ignored
  `tmp/` and `/tmp`; if these diagnostics are useful long-term, add a small
  `tools/mocap` renderer in a separate change.

## Out of scope

- Changing `MocapCtrl`, arm IK, physics, or projectile/release handling.
- Changing bone lengths or allowing stretchy arms.
- Adding a `z`/depth axis or 2.5D rendering to the walker model.
- Re-authoring the CMU BVH take.
- Making `--facing hand`/`--facing clip` the default (may be evaluated later as an
  additional improvement, but the temporal confidence pass is the primary fix).
