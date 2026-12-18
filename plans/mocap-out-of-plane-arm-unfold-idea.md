# Out-of-plane arm: what the problem is, what others do, and an "unfold" idea

Status: **idea and discussion notes, not implemented.** Companion to
[`mocap-side-view-out-of-plane-arm.md`](mocap-side-view-out-of-plane-arm.md), which diagnoses the
problem and proposes a hold/tuck filter in the converter. This note adds a reframing, a survey of
what the literature does, one alternative (per-limb "unfold") with a first numeric trial, and the
measurements that should decide between them.

## 1. The problem, restated

The pitch clip's non-throwing (glove, left) arm swings sideways (out of the side-view plane) during
the wind-up. The converter keeps the 2D direction of the tiny in-plane residual, so that angle
whips around, and the simulated arm follows it.

Two points the first document does not stress:

- **The 2D hand *position* path is continuous and is the correct orthographic projection.** What is
  ill-conditioned is its *angle about the shoulder*: the hand passes close to the shoulder point, and
  an angle around a point you pass near swings fast. A horizontal arm sweeping forward -> sideways ->
  backward projects to a hand that goes *through* the shoulder; the faithful 2D picture really does
  flip direction by ~180 deg there.
- **A rigid two-bone arm turns that angle swing into a visible spin.** With the hand target near the
  shoulder the arm is a folded "V", and the elbow sits at a fixed radius (one bone length, ~55 px)
  on the posterior side of the chord. As the chord direction rotates the whole V rotates about the
  shoulder.

Measured in the simulated pitch (`pitch6`, window 2.4-3.7 s, angles of elbow/hand about the chest
`P1`, from `P10/PLLA` and `P13/PRLA`):

| | elbow net | elbow peak rate | hand peak rate | hand radius from `P1` |
|---|---|---|---|---|
| left (glove) | +270 deg | **924 deg/s** @ 3.11 s | 865 deg/s | 30-105 px |
| right (throwing) | -448 deg | 926 deg/s @ 3.41 s | 1018 deg/s | 60-109 px |

So the glove elbow turns **as fast as the throwing arm's elbow**, which is the visual problem: a
secondary arm moving as violently as the one doing the throw.

In the clip itself (unit directions from the first document's table, body frame fwd/lateral/up) the
amplification is easy to see: between clip 1.75 s and 1.85 s the left arm moves **25 deg in 3D** but
its 2D angle jumps **82 deg**, a factor of about 3.

### Why it cannot be removed, only moved

An arm direction is a point on a sphere; the side view keeps two of its three coordinates (forward,
up). The two poles (arm exactly left or exactly right) map to the zero vector, and no continuous map
from the sphere to a plane avoids having a zero somewhere. (This is my own reasoning, the usual
hairy-ball argument, not something I found in a source.) Every approach below therefore chooses
*where* the singular region is and *what the consumer sees there*; none removes it.

Fixed view planes do not help either. Re-converting the same BVH with `--facing <degrees>` (left /
right net rotation of the 2D hand direction over clip 1.2-2.4 s, peak rate, minimum hand length in
arm lengths):

| plane | left | right |
|---|---|---|
| per-frame (default) | -226 deg, 1040 deg/s | +488 deg, 1247 deg/s |
| -110 deg | -298 deg, 739 deg/s | +74 deg, 4333 deg/s, min length 0.04 (broken) |
| -80 deg | -264 deg, 2611 deg/s | +486 deg, 1484 deg/s |
| -50 deg | +124 deg, 1207 deg/s | +499 deg, 1077 deg/s, min length 0.71 (best right) |
| -20 deg | +322 deg, 4280 deg/s | +488 deg, 1124 deg/s |
| +10 deg | +322 deg, 1321 deg/s | +385 deg, 1532 deg/s |
| +40 deg | +316 deg, 876 deg/s | +338 deg, 3086 deg/s |

No single plane gives a calm left arm and a good right arm together. (`clip` and `hand` modes are in
the first document.)

## 2. What others do

Sources below were read as search results/snippets only, not in full; treat the one-line summaries as
leads, not verified claims.

- **Keep 3D, project at render time.** The usual route to 2D-looking games from mocap (from my
  memory, not looked up). Not available here: our physics and rig are 2D.
- **Twisted perspective.** Animating children's drawings retargets mocap with the "twisted
  perspective" of children's drawings, validated in a perceptual study
  ([paper](https://ar5iv.labs.arxiv.org/html/2303.12741)). The Animated Drawings discussion says limb
  orientations are projected onto planes defined relative to the skeleton, as pins for an
  as-rigid-as-possible mesh deformation
  ([issue](https://github.com/facebookresearch/AnimatedDrawings/issues/224)). My reading (unverified)
  is that each limb is shown in its own best view. That is the closest published idea.
- **No foreshortening on purpose.** Same issue thread, and the paper above: foreshortening a long limb
  makes it read as a short limb.
- **View-dependent 2.5D rigs.** Rivers et al. 2010 (2.5D cartoon models) and a 2025 paper that
  retargets full 3D skeletal motion, including rotation about the vertical axis, onto a 2.5D rig
  ([arXiv](https://arxiv.org/html/2502.17866v1)). They need depth in the rig.
- **Template per view.** Hornung, Dekkers, Kobbelt (2007): reconstruct a camera and 3D pose, pick a 2D
  template by view to handle occlusion, deform it with the projected motion
  ([page](https://www.graphics.rwth-aachen.de/publication/0366/)). I could not read how a limb
  pointing at the camera is treated.
- **Learned view factor.** Aberman et al. 2019 decompose 2D pose sequences into motion, skeleton and
  camera view angle, noting 2D trajectories are view-dependent and ambiguous
  ([arXiv](https://arxiv.org/pdf/1905.01680.pdf)). 2D to 2D and learned.
- **Hand authoring / depth ordering.** A patent says artists estimate foreshortening by hand in 2D
  workflows, and orders parts so nearer ones draw later
  ([patent](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9196076)).
- **Other direction (2D to 3D).** Jain et al. borrow mocap z-depth to resolve 2D-3D ambiguity
  ([paper](https://la.disneyresearch.com/wp-content/uploads/Augmenting-Hand-Animation-with-Three-Dimensional-Secondary-Motion-Paper.pdf)).
  Not applicable.

I found no paper on holding or filtering the projected direction near the singularity. The first
document's filter is engineering practice, not a published method.

## 3. The idea: unfold the limb into the plane

Instead of dropping the lateral component, **rotate the arm about the vertical axis through the
shoulder into the view plane** when it is out of plane. With body-frame hand-from-shoulder vector
`d = (df, dl, du)` (forward, lateral, up), horizontal reach `rho = sqrt(df^2 + dl^2)` and in-plane share
`r = sqrt(df^2 + du^2) / |d|`:

```
w   = 1 - smoothstep((r - r_lo) / (r_hi - r_lo))        # 1 when out of plane, 0 when in plane
x2d = df + w * c * (rho - |df|)                          # c = +1: lateral reach shown forward
y2d = du
```

Properties:

- `w = 0` gives the existing side projection exactly, so in-plane frames (and the throwing arm at its
  release, r ~ 0.57) are untouched.
- With `w = 1` and `df = 0` the 2D vector has the full 3D length: the arm is rotated into the plane,
  not shortened.
- The unfolded part depends only on `rho` and `du`, which do not change when the view heading turns,
  so it is insensitive to the ~150 deg swing of the per-frame heading.
- Continuous everywhere. With `c = +1` and `w = 1` the 2D vector vanishes only for a *horizontal* arm
  (`du = 0`) at azimuth +/-120 deg from forward (derived from `rho = 2|df|`): the singularity moved from
  the sideways poles, which the pitch crosses, to a pose it should rarely visit.

## 4. First numeric trial (indicative only)

Applied to the 10 rows of the first document's table for the left arm (rounded values, 0.05 s steps),
`r_lo = 0.30`, `r_hi = 0.50`, `c = +1`. "Step" is the change since the previous row:

| t | r | w | plain 2D angle | unfold 2D angle | unfold length | 3D step | plain step | unfold step |
|---|---|---|---|---|---|---|---|---|
| 1.50 | 0.68 | 0.00 | 26 | 26 | 0.68 | | | |
| 1.55 | 0.57 | 0.00 | 36 | 36 | 0.57 | 10 | 9 | 9 |
| 1.60 | 0.45 | 0.14 | 47 | 40 | 0.52 | 10 | 11 | 4 |
| 1.65 | 0.35 | 0.85 | 66 | 21 | 0.89 | 10 | 20 | 19 |
| 1.70 | 0.27 | 1.00 | 92 | 16 | 0.98 | 9 | 26 | 5 |
| 1.75 | 0.22 | 1.00 | 126 | 14 | 0.74 | 9 | 34 | 2 |
| 1.80 | 0.25 | 1.00 | 173 | 3 | 0.50 | 11 | 47 | 11 |
| 1.85 | 0.39 | 0.61 | -152 | -75 | 0.19 | 13 | 35 | **78** |
| 1.90 | 0.61 | 0.00 | -131 | -131 | 0.61 | 18 | 21 | **56** |
| 1.95 | 0.81 | 0.00 | -115 | -115 | 0.81 | 20 | 16 | 16 |

Reading (angles in degrees):

- **Entry is much calmer.** The steps over 1.60-1.80 s are at most 19 deg against 47 deg for the plain
  projection.
- **The exit is worse.** At 1.85-1.90 s the unfolded arm is still "forward" (c = +1) but the in-plane
  data says the arm has gone *backward*-down (`df = -0.34, -0.40`), so the weight handing back to the
  plain projection swings it ~130 deg in 0.1 s (steps 78 and 56 deg, against 35 and 21 for plain).
- The cause is physical: this arm sweeps forward -> sideways -> backward, so the sign of "forward"
  genuinely disagrees at the two ends and a fixed `c` cannot match both. The singularity was moved to
  the exit edge of the band, not removed.

So the unfold alone is **not** an improvement on this clip. It would need `c` to follow the arm
(for example, signed by the in-plane data on each side of the out-of-plane segment, found offline),
and then the arm must still cross from forward to backward somewhere, which in 2D means passing near
the shoulder again. This is a result worth keeping: the first instinct (rotate it into view) trades one
discontinuity for another when the limb sweeps through the whole horizontal half-plane.

## 5. Options compared

| option | where | what the viewer sees at the singular moment | cost |
|---|---|---|---|
| A. hold direction + foreshorten, relax to a tuck (first document) | converter | arm folds toward the body and re-extends; no spin | thresholds, tuck rate; may look stiff |
| B. unfold with fixed `c` | converter | arm stays long and swings forward; calm entry, abrupt exit | needs sign logic; moved, not removed |
| C. unfold with `c` from look-ahead | converter | arm stays long, may still pass near the shoulder once | offline sign pass; more code |
| D. limit the folded arm's rotation in the actuator (minimum hand reach, or elbow/target angular-rate limit) | controller | arm never folds into a fast "V" | changes the controller; the first document rules it out |
| E. treat the glove arm as secondary: replace its projected track with a simple rule (for example a damped counter-swing driven by the trunk lean or the throwing arm) | converter or controller | a plausible, calm counterbalance | not mocap-faithful; hides the problem |

A is the smallest change and matches the plan already written. B/C are only worth building if A looks
too stiff. D is the right place if the real defect is "a rigid arm cannot fold fast" rather than "the
clip is wrong", and is worth a look because the amplification happens at the IK (a hand 30 px from the
shoulder swings an elbow 55 px out).

## 6. Experiments to decide

All on the same clips and QA runs as the first document.

1. **Amplification metric** (clip level): `A = max over the window of (2D angular step) / (3D angular
   step)` for the left arm. Currently ~3 at the worst step in the table; the target is `A <= 1.5` without
   losing the arm's slow tuck. Needs the 3D directions per frame (the first document's FK pass).
2. **Sim metric** (`pitch` CSV): peak angular rate of the left elbow about `P1` from `P10`/`P1`. It is
   924 deg/s now (equal to the right elbow's 926). Target: well under the right elbow's, for example
   below half, with the right arm unchanged.
3. **Right arm bit-for-bit:** frames with `r > r_hi` must be identical to the current clip; the release
   event (`t = 2.10 s`) and the measured release velocity (~895 px/s) must not move.
4. **Pickup unchanged:** hip y 209-242 px, no tick with both feet off the floor, hands as in the README.
5. **Visual:** the dense strip (`<tag>.mocap_body.png`) for the pitch; the glove arm should read as
   tucking or counterbalancing, not whirling.
6. **Controller-side probe (option D), cheap to try first:** run the pitch with a minimum hand reach in
   `actuate_arms` and read metric 2 without touching the converter. If the elbow rate drops enough, the
   converter filter may not be needed.

## 7. Open questions

- Is the fault in the clip (2D angle swing) or in the rig (a rigid V cannot fold fast)? Experiment 6
  separates them.
- A per-limb confidence (the in-plane share `r`) is computed anyway; storing it as an optional clip
  field would let a controller or a learned policy see it. Not needed for the fix.
- Legs: the pitch's legs are mostly in plane; the same treatment may matter for other clips.
- Per-frame heading (150 deg swing over the take) is a separate error source; the unfold is
  insensitive to it but the plain projection is not.
- The measured elbow rate is from one run; repeat after any change since the physics adds lag and
  small noise.
