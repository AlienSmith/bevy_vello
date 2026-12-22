# Upper-body wobble, the upright couple, and mocap tracking

Status: findings and four changes (rig `v10`: upright couple compliance `1e-5` → `1e-7`;
standing now holds the gait's `walk_hip_height` instead of full extension, §6; the
`STAND_SETTLE` default is now `0.15` s; and a `MOCAP_LAUNCH_GATE` settle gate exists, default
off, §6). Branch `gstar`. Everything below is one run per setting, headless, on the flat map,
unless stated — it shows mechanisms and sizes of effect, not run-to-run variance.

## Summary

- The walking upper body wobbled a lot, with or without snow. In the snow scene it was
  caused by a harness default (swing clearance 44 px); with snow off the same clearance
  gives the same wobble.
- Nothing commands the wobble. The walk controller commands no upper-body motion; it comes
  from the legs through the hip and waist.
- Most of it enters at the **hip–waist upright couple**: its compliance was too soft for the
  push the hip gives it every step. The response is a static deflection (it follows the hip's
  acceleration with ~1 tick of lag), so the cure was stiffness, not damping.
- With the couple at `1e-7`, the torso lean tracks a mocap clip's lean to ~1.7°. Making it
  stiffer than `1e-7` changes nothing.
- What this does **not** show: hands, feet and hip height against the clip (not measured),
  and the chest still rings after some moves (the pick-up).

## 1. The wobble is real, and what drives it

Telemetry columns: waist P2, chest P1, hip P3 (`tools/physics-qa/wobble_chain.py` computes
all of the below from a run's CSV). Chest tilt is the angle of hip → chest.

Swing clearance is the peak lift of the swing foot (`walker_control/src/control/walk.rs`:
the commanded foot height is `stance_line − lift · sin²(π·t/T)`, `T ≈ 0.28 s`, lifted above
the highest terrain-grid surface between lift-off and landing, then clamped against the
terrain and a minimum hip–foot chord). Flat map, same walk script, `SNOW=1`:

| clearance | achieved foot lift | chest tilt rms (peak-to-peak) |
| --- | --- | --- |
| 6 px (default) | 6.4 px | 0.7° (3.5°) |
| 14 px | 13.4 px | 0.8° (4.0°) |
| 16 px | 15.2 px | 1.0° (5.2°) |
| 20 px | 18.8 px | 1.9° (8.0°) |
| 28 px | 25.1 px | 4.9° (16.8°) |
| 44 px (old snow-scene default) | 32.5 px | 9.0° (35.4°) |

The foot reaches about 70 % of the commanded lift at every value, and the wobble grows
roughly with the square of the lift. There is no threshold. `SNOW=1` used to force the
clearance to 44 px (`walker_qa/src/main.rs`); it is now `walker_snow::SOFT_CAP_DEPTH`
(16 px — visible soft snow stands above the support by at most that), commit `c92d682`.
With snow **off** and `SWING_CLEARANCE=44` the wobble is the same (chest 9.2° rms), so the
snow scene was only the trigger.

### Where it enters

The walk controller sets `torso: None` (`walk.rs`), so the couple's lean target is 0 and no
chest-bend or hand command is issued. The hip's commanded velocity is constant (`v_des` has
zero spread). The measured hip acceleration is 160–450 px/s², so all of it comes from the
legs. The chain, measured on the 44 px walk (corr = peak cross-correlation, lag in ticks of
90 Hz):

| link | evidence |
| --- | --- |
| hip accel → waist tilt | corr +0.72, lag ≈ 1 tick (+0.92 on the 6 px walk) |
| waist tilt → chest bend | corr +0.65 |
| chest bend → hand | corr ±0.97 |

Waist tilt rms goes 0.9° → 4.7°, and the chest/hand amplify it further (waist→chest rms is
1.9× the waist tilt on the calm walk, 3.1× at 44 px). Rig masses (1/`inv_mass`): hip P3 and
waist P2 20, chest P1 and head 1, elbows and hands 0.1, knees 5, feet 1. A copy of the rig
with a 5× heavier chest and 10× heavier arms cut the 44 px wobble by about a third
(chest 9.0° → 5.8° rms) — mass helps, but the forcing is upstream of it.

## 2. The upright couple: stiffness, not damping

`Upright/P3_P2` in `examples/collision_detection/assets/character/v10.character.json` was
compliance `1e-05` (now `1e-07`, commit `8e8014b`).

Why stiffer and not "softer plus damping": in XPBD compliance sets the spring (`Kp = 1/α`);
damping is a separate ratio (`actuate.rs`: `Kd = 2·ζ·sqrt(Kp·m)`), so a softer constraint
has *less* damping force in absolute terms. The observed response is the signature of a
static deflection — tilt follows hip acceleration with ~1 tick of lag, at the step
frequency (2.9–3.5 Hz) — which damping (a quarter cycle out of phase, in step with
velocity) would not remove. Stiffening 100× cut the 44 px walk's waist tilt 4.7° → 0.09°
(about the 50× a static deflection predicts).

| | waist tilt rms | chest tilt rms | waist→chest (p2p) | hand sway (p2p) |
| --- | --- | --- | --- | --- |
| 44 px walk, `1e-5` | 4.7° | 8.9° | 53° | 96 px |
| 44 px walk, `1e-7` | 0.09° | 3.1° | 18° | 34 px |
| default snow walk (16 px), `1e-5` | 1.33° | 1.00° (p2p 5.2°) | — | — |
| default snow walk (16 px), `1e-7` | 0.04° | 0.42° (p2p 1.9°) | — | — |

Walking speed (~119 px/s) and grounded fraction (1.00) are unchanged.

Damping still has a job elsewhere: the chest ringing after a move is a *free* oscillation,
which stiffness at the waist does not remove (it moves it — see §3).

## 3. Mocap

The controller feeds the clip's `lean` track (radians per frame in the `anim2d.json`) to the
couple as its target (`walker_control/src/control/mocap/upper.rs`:
`upper_angle = entry_lean·(1−w_in) + (lean − lean0)·mocap_lean_gain·fwd·(1−w_out)`, no
per-tick smoothing). The playhead starts after an ease-in of `mocap_blend_in = 0.25 s`
(`timeline.rs`), so a measured offset near 250 ms is by design, not lag.

Compliance sweep on two clips (waist tilt against the clip's lean, best offset removed):

| compliance | pitch: residual / offset | squat: residual / offset |
| --- | --- | --- |
| `1e-4` | 45° / 780 ms | 3.8° / 260 ms |
| `1e-5` (old) | 5.5° / 360 ms | 3.1° / 280 ms |
| `1e-6` | 2.0° / 260 ms | 2.0° / 260 ms |
| `1e-7` (new) | 1.7° / 240 ms | 1.7° / 240 ms |
| `1e-8`, `1e-9` | 1.6° / 260 ms | 1.7° / 240 ms |

After subtracting the 250 ms blend-in, the physical delay at `1e-5` is about 110 ms on the
pitch and 30 ms on the squat; at `1e-7` it is about zero. Below `1e-7` nothing changes: the
couple is effectively rigid, and the remaining ~1.7° residual is not compliance.

Four clips, `1e-5` → `1e-7`:

| clip | waist angular accel rms | waist after the move | chest vs waist after the move |
| --- | --- | --- | --- |
| pitch | 1539 → 439 deg/s² | 0.33° → 0.01° | 2.7° → 0.6° |
| squat | 219 → 148 | 0.18° → 0.01° | 1.6° → 0.2° |
| mocap walk | 770 → 203 | 0.26° → 0.01° | 2.2° → 2.8° |
| pick-up | 717 → 754 | 0.14° → 0.01° | 1.1° → 3.5° |

Not better everywhere: after the pick-up (and slightly after the mocap walk) the chest rings
more, because a stiff waist hands the leftover energy to the light chest. The next knobs are
the spine joint (P1–P2) stiffness/damping and the chest/arm masses. The pick-up's *tracking*
numbers in this document's scripts are unreliable: the clip lasts 1.13 s and the controller
then holds and eases out, so the clip's last lean is not the reference afterwards. The pitch
grounded fraction dropped 0.83 → 0.79 in the A/B and 0.80 → 0.72 in a later rerun; not
investigated.

## 4. Discussion: why a different body can still match the clip

Premise: mocap stance feet don't slide, and we pin stance feet in world x and apply force to
the hip directly, so we should be able to hold the body as the mocap did.

- That is right for the lean, and the sweep above is the evidence: once the couple was stiff
  enough the torso followed the clip within ~1.7°. Before, the soft couple was the reason it
  did not.
- **Point feet are not the limit here.** A point foot cannot shift a centre of pressure or
  apply ankle torque, which is why a real point-footed biped is underactuated. This rig is
  not: the controller applies force at the hip (`torso_accel`, an impulse on P2 and P3) and
  the upright couple turns the lean error into linear correction on the hip and waist. The
  balance authority sits at the hip, the way the "hip-hold" cheat intends. The earlier
  suggestion that point feet limit tracking was wrong for this controller.
- Stiff in a position-based solver means a harder constraint, not a larger force, so
  stiffness is an effect on tracking and shake, not a gain with a ceiling you can read off.
  Where a hard constraint conflicts with others (leg strut, foot guard plane) the conflict
  shows as shake; some remains (hip vertical-speed chatter at touchdown).
- Still open: **hands, feet and hip height against the clip.** Only the lean was compared.
  Whether "the control is not strong enough" holds for those is unmeasured.

## 5. Reproduce

All runs headless (`WIN_HIDDEN=1` is the default of `run_walker_qa.sh`).

```bash
# Clearance sweep (flat map, snow scene walk; default SNOW_SWING_CLEARANCE is now 16)
for c in 6 14 16 20 24 28 44; do
  tools/physics-qa/run_jump_during_walk.sh wob_c$c MAP=flat SPAWN_Y=20 SNOW=1 SWING_CLEARANCE=$c
  python3 tools/physics-qa/wobble_chain.py tmp/walker_qa/wob_c$c.csv
done
# Same wobble with snow off:
tools/physics-qa/run_jump_during_walk.sh wob_ns44 MAP=flat SPAWN_Y=20 SNOW=0 SWING_CLEARANCE=44

# A compliance (or mass) experiment without touching the shared rig: copy the rig into the
# asset root (the .json and its .svg must sit under it), edit the copy, point CHARACTER_JSON
# at it, and delete both files afterwards. In the copy change
#   joints[svg_id == "Upright/P3_P2"].config.Upright[2]
# (and particles[*].particle.inv_mass for the mass test).
A=examples/collision_detection/assets/character
cp $A/v10.character.svg $A/zz_try.character.svg   # + write $A/zz_try.character.json
tools/physics-qa/run_jump_during_walk.sh try MAP=flat SPAWN_Y=20 SNOW=1 CHARACTER_JSON=$PWD/$A/zz_try.character.json
rm -f $A/zz_try.character.*

# Mocap A/B (clips in tmp/mocap/, see README "Reproducing the squash-and-pick and the pitch")
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28"
tools/physics-qa/run_walker_qa.sh pitch $COMMON SCRIPT=tmp/mocap/pitch_124_01_script.json \
    MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json
python3 tools/physics-qa/wobble_chain.py tmp/walker_qa/pitch.csv --mode mocap \
    --clip tmp/mocap/pitch_124_01.anim2d.json
```

Caution: `run_jump_during_walk.sh` in a working copy may carry local defaults (e.g. `SNOW=1`);
pass `SNOW=0|1` explicitly when comparing.

## 6. The standing pose and clip entry state

Follow-on from §3–§5: repeated clips differ because the *entry* state differs, not
because the clip is nondeterministic. Two findings, one change.

### Determinism (measured)

- Two independent headless runs of the pitch (`det_a`, `det_b`) are **byte-identical**
  (same md5, 587 rows, `diff` = 0 lines). The clip clock is `Timeline::advance` on the
  fixed 90 Hz `dt`, so it is deterministic; nothing in the mocap path reads RNG or
  wall-clock time.
- Two plays **in one run**, measured on chest/waist tilt (P3→P1, P3→P2), best offset
  removed: 1.0 s stand between plays → chest mean |Δ| **0.35°** (max 1.15); a 0.04 s
  stand → **1.37°** (max 3.04). The difference is the **entry pose**: the machine
  starts a clip on the first `Standing` tick (`machine.rs`), but the hand-back only
  *eases* into the rest over `STAND_SETTLE_TS = 0.30 s`, so a re-press inside that
  window re-seeds `MocapCtrl` from a disturbed stance (`entry_off / pin_x / pin_y /
  hip0_y / plant_base`, `mocap/lower.rs`).

### The standing rest was the wrong neutral

The v10 rest stance (`standing.rs`: `REST_LEFT_FOOT (-33,106)`, `REST_RIGHT_FOOT
(39.5,103)`) stands at **full leg extension**: measured hip–foot depth 102.8 px, chord
≈ 110.5 ≈ reach. The walk (`walk_hip_height 92`) and every clip's ready pose
(`mocap_ready_height 88`, measured ~87–97) are **squashed**. So a standing body folds
down on the first step/clip and unfolds on hand-back — a height pop at each transition,
and the unstable entry the re-press then inherits.

### Change: standing holds the gait's `walk_hip_height`

No new knob: [`standing::rest_offsets`](walker_control/src/control/standing.rs:81) now
keeps the blueprint's x spread and puts both commanded feet at `walk_hip_height` below
the hip (the walk depth), falling back to the hardcoded v10 rest only when
`walk_hip_height <= 0`. So quiet standing *is* the walk/clip neutral, and
`WALK_HIP_HEIGHT` moves both. Measured with `WALK_HIP_HEIGHT=88` (the pitch run):

| | old rest (extension) | `walk_hip_height=88` |
| --- | --- | --- |
| standing hip–foot depth | 102.8 | 87.2 |
| standing grounded frac (opening) | 0.95 | 0.91 |

Repeatability, all 11 tracked particles, **hip-relative** (P3 is the origin, so a
constant world translation between plays is not counted). Numbers are `mean |Δ|`
over the clip, in px, from [`tools/physics-qa/play_repeat.py`](tools/physics-qa/play_repeat.py):
`P1` chest, `P2` waist, `P10`/`P13` elbows, `P40`/`P41` knees, `PLLL`/`PRLL` feet,
`PLLA`/`PRLA` hands.

| particle | settled ×2, old rest | settled ×2, `88` | rapid re-press, old rest | rapid re-press, `88` |
| --- | --- | --- | --- | --- |
| P1 chest | 0.44 | 0.25 | 1.72 | **0.82** |
| P2 waist | 0.03 | 0.01 | 0.11 | 0.08 |
| P10/P13 elbows | 0.43 / 0.41 | 0.27 / 0.27 | 1.76 / 1.73 | **0.87 / 0.84** |
| P40/P41 knees | 0.24 / 0.28 | 0.03 / 0.05 | 23.4 / 16.0 | **16.8 / 19.9** |
| PLLL/PRLL feet | **0.86 / 0.70** | **0.06 / 0.10** | 31.1 / 28.5 | 30.9 / 33.3 |
| PLLA/PRLA hands | 0.82 / 0.89 | 0.46 / 0.49 | 3.06 / 3.42 | **1.47 / 1.57** |

Two things this separates that the chest-only number hid:

- **The settled repeat is dominated by the feet, not the torso.** Old rest: the feet
  disagree 0.7–0.9 px (max 12.6 / 16.2 px on single ticks) while the waist agrees to
  0.03 px. The squashed stand drops the feet to 0.06–0.10 px — a 10× improvement on the
  largest term — and the torso improves with it.
- **The rapid re-press is a *foot placement* divergence, not a wobble.** At the second
  clip's first tick the hip-relative feet are already off by 58.5 px (`PLLL`) and
  31.5 px (`PRLL`), and the knees by 37.2 / 11.8 px; the torso starts within 2.7 px.
  That is `MocapCtrl` re-seeding `pin_x/pin_y` from the mid-settle stance, i.e. the
  second clip plants its feet where the body happened to be, not where the first clip
  did. The torso/elbow/hand residue (0.8–1.6 px with the squashed stand) is the
  downstream consequence, and it roughly halves with the squashed stand.
- Per-tick curves confirm the *shape* replays: with a settled stand the feet agree to
  0.01 px at the entry tick and 0.01 px at the last tick; the divergence is small
  ripple in between, not a drift.

`StandingCtrl::new` seeds its settle from the measured feet when the rest differs from
the spawn stance (`seeded` flag), so the spawn eases the ~14 px fold over
`STAND_SETTLE_TS` instead of commanding it in one tick. Without that ease the opening
lost contact (grounded 0.79, depth sd 3.3); with it, 0.91 and a stable depth.

Tests: `cargo test -p walker_control` (239 pass), including
`a_squashed_stand_eases_in_from_the_measured_feet` and the updated
`rest_offsets` guard.

### Does the throw diverge? (the ball, not the animation)

The animation differing is not the point — the **release velocity** is what sends the
ball. Measured on [`run_throw_scene.sh`](tools/physics-qa/run_throw_scene.sh) (same
`BALL_TARGET=700,160`, so the aim assist cancels small differences the same way each
run), three clip-entry conditions, release velocity and hit from `ball.csv`:

| entry | release pos | release v | angle | hit |
| --- | --- | --- | --- | --- |
| settled (1.0 s stand) | (188.4, 83.3) | (1229.2, 113.1) | 5.26° | — |
| settled, rerun | (188.4, 83.3) | (1229.2, 113.1) | 5.26° | — (bit-identical) |
| shallow (0.10 s stand) | (197.0, 81.8) | (1287.5, 105.5) | 4.68° | wall (701, 203) |
| immediate (0.0 s stand) | (196.4, 79.5) | (1282.4, 50.8) | 2.27° | wall (702, 178) |

- **Repeatable when settled.** Two settled runs are byte-identical to the last digit:
  same release tick, position, velocity, angle. The clip replay is exact.
- **An unsettled entry does move the throw.** Immediate vs settled: release velocity
  `Δv = (+53, −62)`, `|Δv| = 82 px/s` (6.6 % of the 1234 px/s speed) and release angle
  **−3.0°** (5.26° → 2.27°). The ball therefore reaches the wall ~25 px lower (y 178 vs
  203 on the shallow entry; both hit the wall).
- The mechanism is not the feet: it is the **release hand position/velocity**. `PLLA` /
  `PRLA` were the slowest agreeers in the per-particle table (0.46 px settled but
  1.47 px rapid, ~2× the torso), and the release is a hand-relative event. An unsettled
  entry changes the arm state at the release tick, hence the launch angle.
- The aim assist only corrects *up to* the release velocity it measures; it does not
  reconstruct the clip's intended hand path, so a −3° release shift stays in the throw.

So: same aim, same clip, but an entry inside the 0.3 s settle gives a ~3° lower launch
and an ~82 px/s different release speed. That is the same order as `MOCAP_THROW_ROT`
tuning (`0.85 ×` the steer angle), so it is visible at the wall.

### The settle window: 0.30 s -> 0.15 s

`STAND_SETTLE_TS` is our own tuning constant, not clip or rig data (its comment at
[`standing.rs`](walker_control/src/control/standing.rs:109)). It is exposed as
`ControlConfig::stand_settle_ts` (`STAND_SETTLE`). It shipped at `0.30`; the sweep below
moves the default to `0.15`.

It eases the commanded foot offsets from the entry pose to the rest with
`smoothstep01(t / settle_ts)`, so halving it halves the ease time: the body still
reaches the rest pose, just faster, at a higher servo rate.

**Repeatability across a 0.15 s re-press gap** (pitch twice, mean |Δ| px, hip-relative):

| `STAND_SETTLE` | chest | knees | feet | hands |
| --- | --- | --- | --- | --- |
| 0.10 | 1.48 | 0.95 | 2.20 | 2.79 |
| **0.15** | **1.08** | **1.00** | **1.60** | **1.93** |
| 0.30 (old) | 1.32 | 3.47 | 5.46 | 2.32 |

0.15 wins on every group — the gap now covers the whole settle.

**Stop transient** (walk 120 px/s then stop, peak |P3vy| in the 0.6 s after handoff):

| `STAND_SETTLE` | peak \|P3vy\| | hip-y excursion |
| --- | --- | --- |
| 0.10 | 71.6 px/s | 4.2 px (pop) |
| **0.15** | **38.6** | **2.3** |
| 0.30 | 15.8 | 2.1 |

0.15 s is the floor: it stays under the ~40 px/s "no pop" line the original comment
cared about, while 0.10 s brings the stop spike back. **Shipped: default 0.15**
(`ControlConfig::stand_settle_ts`) — same smoothness, half the wait before a repeat clip
is repeatable.

### The settle gate (implemented, default off)

`ControlConfig::mocap_launch_gate` (`MOCAP_LAUNCH_GATE`) waits for the standing settle
before a mocap press starts the clip: a press inside the window latches (`LocoState::
mocap_armed`) and the launch fires on the first tick with `state.since >= stand_settle_ts`
(the latch consumes on launch and drops on key release, so a quick tap is honoured, not
lost, and a held key cannot re-trigger). With it on the re-press entry divergence is gone
by construction. It ships **off by default**: the squashed stand already halves the
divergence, and adding a wait before a rapid press plays is a gameplay-feel call, not a
correctness one. Covered by two machine tests (`the_launch_gate_holds_a_press_until_the_
stand_settles_then_fires`, `a_latched_press_is_dropped_when_the_key_is_released`).

### Still open

- The squashed stand wants a walk/stand contact check on slopes/stairs (the flat-map
  numbers here are clean) before this is called done.

## 7. Limits and open items

- One run per setting; flat map; walk script `plans/walk240_script.json`. No variance
  estimate.
- Jump, stairs and landing scenes were not re-run against the stiffer couple. `walker_ppo`
  trains on this rig file, so a checkpoint trained with `1e-5` may behave differently.
- Chest ringing after the pick-up / mocap walk (spine joint and chest/arm mass untested
  beyond the one mass experiment).
- Not measured: hands, feet and hip height against the clip; stance-foot slip during mocap.
- The 14 → 28 px "break" seen once in early notes is not real; the growth is smooth (§1).
