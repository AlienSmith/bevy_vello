# Handover: the pitch clip ends in two hops (mocap → standing)

Status: **investigation, no fix applied.** Everything below is measured from a
`hit.csv` of the throw scene; the one attempted fix (mocap out-blend restoring
the entry foot layout) was reverted at the user's request. The snowball work in
this session is committed separately (`7e41639`, free `BALL_SPAWN`), and the
mocap files are back to their original state.

Area: `walker_control/src/control/mocap/*` ↔ `walker_control/src/control/standing.rs`
↔ `walker_control/src/walker.rs` (mode handoff) ↔ `walker_qa` throw scene.

Repro scene: `MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json`,
`SCRIPT=tmp/mocap/mocap_script.json` (stand 1 s, play the pitch, stand 1.5 s),
`MAP=flat`, `WALK_HIP_HEIGHT=88`, `SWING_TS=0.28`, `JOINT_GUARD=1`,
`KINEMATIC=0` — the defaults in [`run_throw_scene.sh`](../tools/physics-qa/run_throw_scene.sh).

## 0. The defect

After the throw, the walker leaves the floor **twice**:

| hop | airborne (`grounded=0`) | rise (`base − min P3y`) | apex | `mode` |
| --- | --- | --- | --- | --- |
| 1 | `t=4.122–4.789` (61 ticks) | **55.3 px** (210.1 → 154.8) | `t≈4.44` | `mocap` |
| 2 | `t=5.044–5.500` (42 ticks) | **25.0 px** (207.5 → 182.5) | `t≈5.27` | `standing` |

They are separate: `grounded` is `1` from `4.80` to `5.03`. Everything is in
the Vello y-down frame, so a jump apex is a **minimum** `P3y` (see
[`CSV_USAGE.md`](../tools/physics-qa/CSV_USAGE.md)). `grounded` is
foot-contact, not "control and physics agree": it reads `1` while the body is
still descending/compressing and while the standing handoff is about to launch.

## 1. Phase timing (where the hops sit)

From the `mode` column and the mocap timeline defaults
([`config.rs`](../walker_control/src/control/config.rs) lines 523, 539–554;
[`timeline.rs`](../walker_control/src/control/mocap/timeline.rs) line 75):
`mocap_speed=1.0`, `hold_end=0.25`, `ready_height=88`, `blend_in=0.25`,
`blend_out=0.35`, `stand_settle_ts=0.15`.

- `mode`: `standing@0.011 → mocap@1.011 → standing@4.867`.
- Clip clock anchor: the `release_r` event is at `t=3.3555` = clip t `2.10 s`
  (the log prints `release_r` and `ball: released at clip t 2.10`), so clip t=0
  is at `1.256`, clip t=3.0 at `4.256`.
- Clip: 91 frames @ 30 fps = `3.0 s`.

| phase | time | controller | what happens |
| --- | --- | --- | --- |
| mocap blend-in | 1.01–1.26 | `MocapCtrl`, standing→ready | normal |
| **clip playback** | **1.26–4.26** | pitch clip frames | **hop 1 launches at 4.04–4.12** (clip t ≈2.78–2.86) |
| last-frame hold | 4.26–4.51 | holds the clip's last frame | hop 1 apex at 4.44 |
| blend-out to ready | 4.51–4.86 | `w_out` 0→1 | hop 1 lands at ~4.80 |
| handoff to standing | 4.87–5.02 | `StandingCtrl::settling_from`, 0.15 s | **hop 2 launches at 4.98–5.04** |
| standing | 5.02+ | shape-only quiet stance | hop 2 apex at 5.27, lands ~5.55 |

So: **hop 1 is launched during the mocap clip itself** (its flight merely
overlaps the hold/blend-out), and **hop 2 happens after mocap is completely
over**, during the handoff/settle into Standing. Neither is caused by the
mocap blend-out: the clip's squat `drop` is already ~0 by ~3.5 (there is only a
~1.5 px `tP3y` blip at 4.0–4.07 as the clip's last foot change finishes), and
the out-blend (`w_out`, 4.51–4.86) only multiplies `drop` — with `drop≈0` the
lower-body target is the same during hold and blend-out.

## 2. Hop 1 — single-support sag, then pop on the second foot's landing

Telemetry (`hit.csv`):

- From `t≈3.47` the mocap command is at the ready height: `tP3y = 221.0`,
  left foot pinned `tPLLLy≈303`, right foot pinned `tPRLLy=308.5`, and those
  stay constant through the clip tail + hold + blend-out.
- The **measured** hip sinks: `P3y = 224.4` at 3.47 → `238.2` at 4.00.
  `P3y − tP3y` grows `+3.4 → +17.0 px`.
- The clip's follow-through has the **right** foot as the swing foot (it lifts
  and steps back; left foot planted forward). While it is swinging, only the
  planted left strut is active; its commanded chord is ~82 px while the
  measured left foot offset is `P3y→foot ≈ 72 px` at 3.96 — the leg is ~10 px
  compressed.
- At `t≈4.0–4.07` the right foot lands (`tPRLLy` back to 308.5; the measured
  right chord goes ~68 → ~89). Over two ticks `P3vy` jumps `0 → −336 → −465
  px/s` (4.04, 4.07). `grounded` goes 0 at 4.12.
- Once airborne, the commands stay at the floor (`tP3y=221`,
  `tPLLLy≈303`, `tPRLLy=308.5`) but measured hip **and** feet rise together
  preserving the commanded offsets: at 4.44 hip `154.8`, feet `237.2` /
  `242.2` → offsets `82.4` / `87.4` px, matching the command offsets
  `82.3` / `87.5`. The body flies as a unit; control never pulls it back.

Reading: the mocap hip target is an **open-loop world height**
(`hip_t.y = hip0_y + (ready_y − hip0_y) * w_in + drop * (1 − w_out)` in
[`lower.rs`](../walker_control/src/control/mocap/lower.rs), `hip_t` at
line 145), while the only actuation is the hip↔stance-foot strut rest length
([`actuate.rs`](../walker_control/src/actuate.rs) line 503–512, rest =
`|pose.hip − foot.pos|`, `strut_active = 1e-6`, `strut_idle = 1e-2`). With one
foot swinging, the body sags 17 px under gravity/strut compliance; when the
swing foot lands the second active strut engages and the stored compression
turns into a launch. There is no vertical hold: the existing horizontal hold
`hold_v` explicitly sets `y = 0` with the comment "gravity and the legs own y"
([`lower.rs`](../walker_control/src/control/mocap/lower.rs) line 201).

`tP3y` / `P3y` around the launch:

| t | P3y | tP3y | P3y−tP3y | P3vy | L offset target / measured | R offset target / measured | grounded |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 3.47 | 224.4 | 221.0 | +3.4 | +74.2 | 80.6 / 84.1 | 48.6 / 49.1 (swing) | 1 |
| 3.73 | 236.3 | 221.0 | +15.3 | +2.2 | 81.9 / 73.2 | 27.6 / 30.2 | 1 |
| 3.96 | 238.0 | 221.0 | +17.0 | −10.8 | 81.9 / 71.5 | 67.3 / 56.7 | 1 |
| 4.00 | 238.2 | 222.5 | +15.8 | +2.2 | 81.4 / 71.3 | 71.2 / 67.6 | 1 |
| 4.04 | 233.3 | 221.3 | +11.9 | **−335.6** | 82.6 / 76.2 | 82.8 / 75.2 | 1 |
| 4.07 | 226.3 | 221.0 | +5.2 | **−464.9** | 83.1 / 80.5 | 86.9 / 82.2 | 1 |
| 4.44 | 154.8 | 221.0 | −66.2 | +0.2 | 82.3 / 82.4 | 87.5 / 87.4 | 0 |

(The 4.07 row is from `hit.csv`; values rounded.)

Attempted fix (reverted): in the mocap out-blend, ease the feet back to the
entry x layout and floor heights over `w_out` (and mark both feet stance at
`w_out=1`). It reduced hop 2 from 25 px to an ~8 px landing bounce in the run
`hit2`, but did not address hop 1 and moved the feet while the body was
airborne. Reverted per user; that run is not the fix for anything by itself.

## 3. Hop 2 — the standing settle swaps a reversed stride

- After hop 1's landing (`feet contact ≈4.80`), the body compresses and
  rebounds (`P3vy −71…−150 px/s` at 4.86–4.90). `mode` becomes `standing` at
  4.867.
- [`StandingCtrl`](../walker_control/src/control/standing.rs) is **shape-only**:
  `hip = fiction.hip`, `left_foot = hip + left_off`,
  `right_foot = hip + right_off` (lines 208–210). The CSV shows this exactly:
  in every standing row `tP3y == P3y` (e.g. 5.011: 212.34/212.34; 5.267:
  182.51/182.51), and in the air `tPLLLy ≈ tPRLLy ≈ P3y + 88`. It has no
  world-floor height target and no vertical feedback.
- The handoff starts the settle from the previous controller's last *commanded*
  pose ([`walker.rs`](../walker_control/src/walker.rs) lines 343–392,
  `settle_from` at 349). The pitch clip ends in a lunge:
  - at 4.87 the mocap foot targets are left `x=238.4` = **+68 px ahead of the
    hip**, right `x=150.5` = **−20 px behind**, with y targets `310.4` /
    `315.5` (the right target is ~7 px **below** the ~308.5 floor);
  - the natural/rest stance is the mirror: `REST_LEFT_FOOT = (−33, 106)` and
    `REST_RIGHT_FOOT = (39.5, 103)` ([`standing.rs`](../walker_control/src/control/standing.rs)
    lines 70–100), with the walk depth overriding y to `88`: left `x=−33`,
    right `x=+39.5` — **right foot ahead**.
- `settle_from` eases those offsets over `stand_settle_ts = 0.15 s`
  ([`config.rs`](../walker_control/src/control/config.rs) line 523). The left
  foot target moves ~−101 px, the right ~+60 px; the measured feet follow and
  cross: left x `240 → 141`, right x `144 → 210` over 4.87–5.07. The target
  foot y starts below the floor, and the body is still bouncing from hop 1.
- In that settle window the upward velocity spikes again: `P3vy = −225.4` at
  4.98 and `−261.7` at 5.01. The hip rises `207.5 → 182.5`, the feet lift at
  5.04, and the targets ride up with the hip (`tPfeet = P3y + 88`). It lands
  at ~5.55 and settles by ~5.6.

The clip itself produces the reversed stance: the left foot steps forward during
the wind-up and plants ahead (`t≈2.2–3.1`, clip t ≈0.94–1.85, x ≈ 238–250),
then the right foot lifts and lands behind (`t≈3.2–4.1`, clip t ≈1.9–2.85,
x ≈ 150). So a clip trim after the release would still leave the lunge.

## 4. Code map

- [`walker_control/src/control/mocap/timeline.rs`](../walker_control/src/control/mocap/timeline.rs):
  `advance` (lines 62–87) — `w_in`, `w_out`, `t_end`, `done`.
- [`walker_control/src/control/mocap/lower.rs`](../walker_control/src/control/mocap/lower.rs):
  entry seed/pins/`ready_y` (lines 99–115); lifted/planted and pins (117–198);
  `hip_t` (145–152); `hold_v` (201–205, x only, y = 0); feet command ramp
  (~195).
- [`walker_control/src/control/mocap/upper.rs`](../walker_control/src/control/mocap/upper.rs):
  lean uses `w_out` (line 69–70), hands are `None` outside `ph.playing()`.
- [`walker_control/src/control/standing.rs`](../walker_control/src/control/standing.rs):
  rest offsets (70–100), `StandingCtrl::step` shape-only output (143–238).
- [`walker_control/src/walker.rs`](../walker_control/src/walker.rs): mocap
  hand-back (323–341), `settle_from` (349–358), controller swap (388–392).
- [`walker_control/src/actuate.rs`](../walker_control/src/actuate.rs): strut
  rest length and compliance gate (503–512); `ActuatorConfig` defaults
  (`strut_active = 1e-6`, `strut_idle = 1e-2`).
- [`walker_control/src/control/config.rs`](../walker_control/src/control/config.rs):
  defaults (523, 539–554).
- [`tools/physics-qa/CSV_USAGE.md`](../tools/physics-qa/CSV_USAGE.md): y-down
  rule, `P3y` apex, `t*` vs measured columns, `event` column.

## 5. Open questions / candidate directions (undecided)

1. **Mocap single-support vertical authority (hop 1).** The hip target is a
   world height but the only actuation is the strut rest length; physics owns
   the actual hip position and sags 17 px in single support. Options:
   - add a grounded vertical hip hold/servo (mirror `hold_x`, currently
     `hold_v.y = 0`);
   - let `hip_t.y` follow the measured hip while grounded instead of pinning to
     `ready_y`;
   - stiffen/clamp the stance strut or soften the swing foot's landing
     engagement so the accumulated compression does not release as a launch;
   - decide the authority model first: should physics own vertical position and
     the controller only command leg shapes, or should the controller hold the
     hip height?
2. **Stance orientation at the handoff (hop 2).** The rest pose insists on
   right-foot-ahead; the pitch ends left-foot-ahead. Options:
   - make the mocap out-blend return the feet to the ready stance (tried:
     hop 2 25 → 8 px, but moved feet while airborne and was reverted);
   - make the standing handoff/rest accept or mirror the current stance;
   - a recovery step (one foot lifts and replants) instead of sliding both;
   - change the clip so it ends in the rest stance (it currently ends with the
     follow-through lunge).
3. **Standing has no floor anchor by design.** Adding a grounded vertical
   target/damping would also absorb the landing bounce — decide whether that is
   in keeping with "standing holds the rigid rest pose".
4. **`grounded` is feet-contact only.** It stays 1 through 4.80–5.03 and
   through the second launch's first ticks; do not read it as "control and
   physics agree".
5. **Free-ball hits shove the walker.** `BALL_SPAWN=1 BALL_LAYER=enemy
   BALL_HIT_FORCE=3` moves the hip x (~173 → ~148 at the hit) and changes the
   later hop behaviour; use a no-hit throw scene run for hop measurements.

## 6. Reproduce / extract

```bash
# no-hit reference (hand-held ball at the wall, same pitch clip):
tools/physics-qa/run_throw_scene.sh hit
# artifacts: tmp/walker_qa/hit.{csv,log,hips_feet.png,mocap_body.png}

# free ball hitting the walker (needs BALL_LAYER=enemy; the script defaults player):
tools/physics-qa/run_throw_scene.sh hit4 BALL_SPAWN=1 BALL_LAYER=enemy BALL_HIT_FORCE=3
```

```python
import csv, math

rows = list(csv.DictReader(open("tmp/walker_qa/hit.csv")))


def f(r, k):
    try:
        return float(r.get(k, ""))
    except (TypeError, ValueError):
        return math.nan


runs, start = [], None
for i, r in enumerate(rows):
    air = f(r, "grounded") == 0
    if air and start is None:
        start = i
    elif not air and start is not None:
        runs.append((start, i - 1))
        start = None
if start is not None:
    runs.append((start, len(rows) - 1))

for i0, i1 in runs:
    hip = [f(r, "P3y") for r in rows[i0 : i1 + 1]]
    apex = min(hip)
    base = f(rows[i0 - 1], "P3y") if i0 > 0 else hip[0]
    rise = base - apex
    if rise > 2.0:
        print(
            f"jump t={f(rows[i0], 't'):.3f}-{f(rows[i1], 't'):.3f} "
            f"rise={rise:.2f} apex={apex:.2f} mode={rows[i0]['mode']}"
        )
```

Output on the reference `hit.csv`:

```text
jump t=4.122-4.789 rise=55.31 apex=154.78 mode=mocap
jump t=5.044-5.500 rise=25.00 apex=182.46 mode=standing
```
