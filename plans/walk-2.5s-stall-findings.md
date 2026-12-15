# The 2.5 s stance stall — findings

Status: **FIXED** on the flat walk (see "The fix and its measurement" below).

## Knock-on: the jump handoff was riding on the stall

Fixing the stall **broke the jump during a walk**, and the reason is the same
mechanism seen from the other side. The walk→jump handoff in
[`machine.rs`](../walker_control/src/control/machine.rs) waits for
`jump_aligned`: a touching foot within `JUMP_ALIGN_TOL`. That tolerance was
**6 px**, and 6 px only ever happened because the stall parked the hip *exactly*
over the pinned foot (measured baseline: min |dx| **0.4 px** at t=6.97, in
`gait == (0,0)` double support — i.e. **the stall was the alignment source**).

With the height law serving depth 92 the hip leads its stance foot by ~26 px in
cruise and ~68 px at the end of a stance, so the 6 px window was never entered
again (min |dx| **34.4 px**) and the jump silently stopped firing.

The gate had been masking a second problem, visible in the same telemetry: the
stance pin lags the foot by **19–29 px** and grows monotonically within a
stance (`dx` 35 → 68 px), so the foot creeps forward and is never re-anchored
from the pin side. That is the existing stance-slide issue.

Fix: the tolerance is now **40 px** (the gait's real half-stride, inside the
leg's horizontal envelope at depth 88), plus a `JUMP_ALIGN_WAIT_MAX = 1.0 s`
safety net because alignment is a *quality* gate — `SimpleJumpCtrl` seeds each
foot's offset from the measured hip and extends the stance leg along it, so it
launches from any offset. Measured after the fix, `jumper.csv`'s own script:

| | baseline | after |
|---|---|---|
| jumps | 6.06 s, 10.93 s (rise 90.0 px) | 6.01 s, 10.91 s (rise 92.2 px) |
| longest walking double support | 0.422 s | 0.233 s |
| DS ticks over the reach limit | 80 | 18 |
The diagnosis below is kept because it explains *why* the height law had to
change, and because the remaining open item (the vertical impulse authority) is
recorded there.

This is the "nice stall" seen at t≈2.2–2.6 s in the jump-during-walk run
(`tmp/walker_qa/jumper.csv`) and, identically, in `tmp/walker_qa/walk_flat.csv`.
It is a **walk-controller** problem, not a jump problem.

## The fix and its measurement

The height law's target is now the POSE, eased across the whole swing with the
same `u`/`smootherstep` clock the swing foot uses, rate-limited per tick by
`climb_v_max`; the vertical velocity request rides along with it in the
`PlanVel` impulse so the MASS follows the fold instead of the foot lifting off.

Measured on the flat walk (`walk240_script.json`, `WALK_HIP_HEIGHT=88`):

| run | longest double support | stance-foot hover (mean/max) | grounded | cruise hip osc | distance |
|-----|------------------------|------------------------------|----------|----------------|----------|
| before | **0.422 s (the stall)** | 2.6 / 11.6 px | 0.94 | 13.4 px | 593 px |
| pose-only (no vertical impulse) | 0.522 s | 9.5 / 29.9 px | 0.59 | 19.7 px | 624 px |
| **final** | **0.233 s (startup squat only)** | 3.7 / 21.8 px | 0.96 | **4.4 px** | 580 px |

The 0.42 s t≈2.2 s stall is gone; what remains is the 0.245 s startup squat that
every baseline run also has, and the pose depth now holds `88.0` (the commanded
value) instead of riding to `~110`.

One intermediate result worth remembering: folding the pose ALONE is not enough.
The shortened stance chord gets resolved by the foot lifting off its surface
(hover 2.6 → 9.5 px, grounded 0.94 → 0.59), so the vertical impulse is required
to move the body into the squat the pose asks for.

## Confirmed against `walk_flat.csv` (re-verified)

The same stall exists in the plain flat-walk telemetry. Exact rule found:

> **`pose_score::choose` returns `None` ⇔ measured `depth = floor − P3y > 105.6`.**
> Because every imagined end-pose puts the hip at `(pin+x_p)/2` at the
> *current* height and the foot on the traced surface, the shortest possible
> chord over all candidates is exactly `depth` itself. So when the hip vaults
> above `0.96·reach = 105.6`, **every** column is rejected and the gait freezes.

Observed (`walk_flat.csv`, floor `y=312` from the `.terrain.csv`):

| stall | window | dur | peak depth | resumes at |
|-------|--------|-----|-----------|-----------|
| early | 1.011 → 1.244 s | 0.233 s | 109.45 px | depth 104.2 (t=1.256) |
| 2.5 s | 2.222 → 2.644 s | 0.422 s | 110.94 px | depth 105.6 (t=2.633) |

Both stalls are **double support while `mode==walking`**, both freeze the plan
(`planLx/planRx` stop moving), and both end on the tick depth drops back under
`0.96·reach`. Commanded depth is `walk_hip_height` (default 92; the jumper run
used 88) — the hip is riding ~20 px higher than commanded.

## TL;DR

At t≈2.2–2.6 s the gait **freezes in double support** (`gait_l == 0 &&
gait_r == 0`) for ~0.42 s while the body keeps translating. The controller
cannot start a swing because `pose_score::choose` returns `None`: the measured
hip has **vaulted too high**, so every candidate plant fails the hard
`FeetReach` gate (`chord > 0.96·reach`). The gait resumes only when the passive
forward vault brings the hip back under the reach limit.

Root cause is two-fold and both live in the walk controller:
1. **No active vertical authority** keeps the hip at the commanded depth — the
   stance leg is a near-rigid IK strut that rides up as the body vaults over the
   world-pinned foot.
2. **Inconsistent depth between the cheap pre-filter and the hard reach gate**,
   so a transient hip rise collapses the whole gait to a freeze instead of a
   weaker/slower step.

## Evidence (numbers from `jumper.csv`)

Geometry: `reach = thigh_len + calf_len = 55 + 55 = 110 px`;
`FeetReach limit = 0.96·reach = 105.6 px`. Flat floor top `y = 312`
(y-down; smaller y = higher). Commanded walk depth `WALK_HIP_HEIGHT = 88`.

```
t      gl gr  depth(px)  chord(px)   note
1.60   1  0    90.7       91.3       normal stance
2.00   0  1    95.5       95.5       hip rising
2.13   0  1   106.0      106.0       > limit, but still mid-swing
2.20   0  1   110.9      111.5       near full reach
2.22   0  0   110.8       ~110       STALL starts (both feet stance)
2.30   0  0   109.7       ~110       plan frozen at planLx=270 / planRx=315.7
2.40   0  0   109.7       ~111       hip 20 px AHEAD of the "pinned" foot
2.53   0  0   108.3       ~116       hip 42 px ahead; leg at full reach
2.60   0  0   106.5       ~118       hip 51 px ahead
2.656  1  0   104.8       ~105       a plant passes again -> gait resumes
```

- `depth = 312 − P3y` (measured hip height above floor). It reaches **110–111 px**
  against a commanded **88 px**.
- Stall band **t≈2.22–2.64 s** (`grounded` mostly 1, `mode == walking` the whole
  time).
- Verified feasibility reconstruction: at t=2.222 / 2.30 / 2.456 / 2.60 **every**
  traced column (336, 346, 356, 366) is `REJECT(reach)`; only at t=2.656
  (depth 104.8) does column 335.7 pass → exactly matches the observed window.

During the stall the "pinned" stance foot is also dragged forward:
`PLLLx` slides 264 → 325 across the interval; the hip is 20–51 px ahead of it.
So the stance is also **not** world-anchored — the foot skates forward.

## Where it comes from (code map)

### 1. The vertical height law is disarmed; the strut rides the measured hip
[`walker_control/src/control/walk.rs`](../walker_control/src/control/walk.rs):

- Height target: `v_ref_y = (hip_target_y − fiction.hip.y)/HEIGHT_TAU`
  (position→velocity, `HEIGHT_TAU = 0.25`), then
  `alpha_y = climb_kp·(plan_v.y − v_hip.y)`. This `alpha_y` is the ONLY active
  term that would fold the stance knee to hold depth.
- **`alpha_y` is carried only in `torso_accel`**; it is delivered by
  `actuate_stage` only through the `Impulse::TorsoAccel` channel. But
  `WalkingCtrl` emits `Impulse::PlanVel(plan_v)` — so its own `alpha_y` is
  **never applied**. The only vertical command left is the raw `plan_v.y`
  setpoint pushed as a per-particle velocity impulse.
- The hip joint reference is `hip_ref = fiction.hip + plan_v·dt` — a
  ~1 px/tick lead from the **measured** hip. The knees are rebuilt by IK from
  `(hip_ref, foot)`; with `hip_ref ≈ measured hip`, the IK keeps regenerating
  the CURRENT (straight) leg. Nothing commands the stance knee to fold.
- Result: the stance leg behaves as a near-rigid strut pinned at the foot. As
  the body translates at ~120 px/s past the pinned foot, the required
  `depth = √(reach² − dx²)` grows toward full reach (the vault). The hip goes UP
  to ~110 px depth instead of holding the commanded 88 px.

(Side note: this "walk plan-velocity owns the impulse, so `alpha_y` is
suppressed" situation was *introduced* by the recent change that routes every
controller's own impulse via `ControlOut::impulse`. Before that, `WALK_HIP_VEL`
also suppressed `torso_accel`. So the vertical servo has been effectively
disarmed under the plan-velocity walk for a while — it is not new to the enum
refactor, only clearer now.)

### 2. Pre-filter vs hard gate disagree on depth
- Cheap reject: `max_dx = 0.9·√(reach² − depth²)` uses the **commanded** depth
  (`walk_hip_height = 88`) → `max_dx ≈ 59 px`, so it looks feasible.
- Hard gate `FeetReach` (`scoring.rs`) builds the imagined pose from the
  **measured** hip y (`pose_score.rs`, `PoseState { hip: (hip_x, hip_y) }`) and
  measures `√(dx² + (hip.y − floor)²)`. With the hip 111 px up, every candidate
  is ≥ 111 > 105.6 → `∞` → rejected.

Because the pre-filter says "room" and the gate says "no", the disagreement
turns a transient hip rise into a **total freeze** (`choose` → `None` →
`WalkingCtrl` holds `DoubleSupport`, `planLx` stops updating) rather than a
weaker step.

## Why it looks like a "gap"

In `plot_p3.py` the hip flattens and the plan (`planLx/planRx`) stops moving at
270 / 315.7 for ~0.42 s — a visible horizontal gap in the foot plan while the
body coasts forward. `gait_l == gait_r == 0` for the whole window.

## Hypotheses for the fix (not yet implemented)

Ordered roughly cheapest→deepest; needs validation:

1. **Give the walk an active vertical hold.** Either
   - deliver the walk's `alpha_y` (e.g. emit `Impulse::TorsoAccel` for the
     vertical component even when driving horizontally with `PlanVel`), or
   - make the strut rest length track the *planned* depth rather than the
     measured hip, so the stance knee is actively folded toward 88 px.
   The goal: stop the passive vault from lifting the hip to full reach.

2. **Use the measured depth in the pre-filter** (`max_dx`) so the cheap check
   and `FeetReach` agree. Then a high hip yields "no plant fits at this depth"
   consistently, and the controller can respond (e.g. fold the leg) instead of
   silently freezing.

3. **Have `choose()==None` degrade gracefully** instead of hanging in double
   support: e.g. re-scoring with a relaxed reach margin, or a bounded
   "hold + recover depth" substate that actively lowers the hip until a plant
   fits. Today "no fallback law" is deliberate (see `pose_score.rs` docs) — so
   this is a design decision, not just a bug fix.

4. **Anchor the stance foot in world x.** The stall also shows the pinned foot
   skating forward (PLLLx 264→325). If the stance foot were truly world-pinned,
   the vault geometry (and thus depth growth) would be well-defined and the
   reach gate predictable. See `plans/stance-delivery-is-the-brake.md`,
   `plans/actuator-frame-divergence.md`, `plans/floor_anchor_live_stance.md`.

## Ruled out earlier (so we don't re-investigate)

- **Not jump bleed.** The first `SimpleJump` is at t≈6.06 s; at 2.2–2.6 s
  `mode == walking` the entire time. The (now-removed) `WALK_HIP_VEL` /
  `WALK_HIP_DRIVE` / `SWING_TARGET_DRIVE` env flags did not cause it: the same
  stall shape reproduces with the plain `walk240_script.json` run (`flat.csv` /
  `flater.csv` show a shorter version of it at t≈1.66–1.77 s).
- **`SWING_TARGET_DRIVE` was vestigial** — defined in config but never read in
  `walk.rs`; it has since been removed along with the other two flags.
- The jump-vs-walk **impulse fight** is a separate, already-fixed issue
  (`ControlOut::impulse` enum now; see `plans/` and the code comments in
  `walker.rs::actuate_stage`).

## Repro

```
tools/physics-qa/run_jump_during_walk.sh jumper           # current defaults
# or the plain walk that shows the same shape (shorter):
RUN_SECS=20 tools/physics-qa/run_walker_qa.sh flat \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 \
  WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0
```

Inspect the stall with:
```python
import csv
rows = list(csv.DictReader(open('tmp/walker_qa/jumper.csv')))
f = lambda r,k: float(r[k]) if r[k] not in ('', 'nan') else float('nan')
# double-support runs while walking
prev=None
for r in rows:
    if int(f(r,'gait_l'))==0 and int(f(r,'gait_r'))==0 and r['mode']=='walking':
        t=f(r,'t')
        if prev is None or t-prev>0.05: print('stall start', round(t,3))
        prev=t
# depth vs reach limit
for r in rows:
    t=f(r,'t')
    if 2.1<=t<=2.7: print(round(t,3), 'depth', round(312-f(r,'P3y'),1))
```

## Related plan docs
- `plans/vertical-stabilizer.md`
- `plans/stance-delivery-is-the-brake.md`
- `plans/actuator-frame-divergence.md`
- `plans/floor_anchor_live_stance.md`
- `plans/terrain-foot-placement-scoring.md`
- `plans/walk-law-rebuild-progress.md`