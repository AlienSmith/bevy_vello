# Upper-body wobble, the upright couple, and mocap tracking

Status: findings and one change (rig `v10`, upright couple compliance `1e-5` → `1e-7`).
Branch `gstar`. Everything below is one run per setting, headless, on the flat map, unless
stated — it shows mechanisms and sizes of effect, not run-to-run variance.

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

## 6. Limits and open items

- One run per setting; flat map; walk script `plans/walk240_script.json`. No variance
  estimate.
- Jump, stairs and landing scenes were not re-run against the stiffer couple. `walker_ppo`
  trains on this rig file, so a checkpoint trained with `1e-5` may behave differently.
- Chest ringing after the pick-up / mocap walk (spine joint and chest/arm mass untested
  beyond the one mass experiment).
- Not measured: hands, feet and hip height against the clip; stance-foot slip during mocap.
- The 14 → 28 px "break" seen once in early notes is not real; the growth is smooth (§1).
