# Reading a walker telemetry CSV

The jump-during-walk run writes one CSV per tag:

```bash
tools/physics-qa/run_jump_during_walk.sh jumpwalk
# -> tmp/walker_qa/jumpwalk.csv
```

`tools/physics-qa/run_walker_qa.sh` also draws the hip/feet plot with
`plot_p3.py`, but the CSV is plain text — open it with `csv.DictReader` and you
have the controller's own signals.

## Reading the phase shading in `*.hips_feet.png`

Four states, all distinguishable — the plot legends them under the y panel:

| colour | meaning |
| --- | --- |
| pink | left foot swinging |
| blue | right foot swinging |
| **grey** | **double support** — both feet in stance. Normal: ~6 % of a flat walk, and the handover seam is one tick wide |
| **red hatch** | **no support** — `grounded == 0` while a gait phase is still assigned. A fault trace: a foot is supposed to be carrying the body and is not |

White means none of the above (outside the gait controller, e.g. standing).

The distinction matters because a *wide* grey band and a red band look alike if
the plot only draws the two swing signals. On flat the grey is 32 runs of median
1 tick; on `MAP=slope_stairs` it is 42 runs of median 6 ticks, which is the
visible "white between the steps". Red is the one to worry about.

## Frame: Vello **y-down**

Everything is in the physics world frame:

- `+x` is forward for `facing > 0`;
- `+y` points **down**. A *smaller* `y` means *higher*.
- There is no universal floor `y`: the surface is a terrain heightfield. On the
  flat map the slab top happens to be `y = 312`, with a standing foot near
  `305–310`.

So the **apex of a jump is the minimum `P3y`** (not the maximum).

## Columns

### Time and command

| column | meaning |
| --- | --- |
| `t` | simulation time, seconds |
| `cmd_vx` | commanded hip velocity x, px/s |
| `v_filt` | measured CoM velocity x (filtered), px/s |
| `v_des` | desired speed from the command, px/s |

### Gait / mode

| column | meaning |
| --- | --- |
| `gait_l`, `gait_r` | `0` = stance, `1` = swing |
| `mode` | `standing`, `walking`, `boost`, `jump`, `learned` |
| `grounded` | `1` = supported, `0` = airborne |

### Measured attitude

| column | meaning |
| --- | --- |
| `meas_theta` | measured lean, radians (pre-filter) |

### Commanded lower-body targets

The `t*` columns are what the actuator was asked for, per tick:

| group | columns |
| --- | --- |
| hip | `tP3x, tP3y, tP3vx, tP3ax` |
| left knee | `tP40x, tP40y, tP40vx, tP40vy, tP40ax, tP40ay` |
| right knee | `tP41x, tP41y, tP41vx, tP41vy, tP41ax, tP41ay` |
| left foot | `tPLLLx, tPLLLy, tPLLLvx, tPLLLvy, tPLLLax, tPLLLay` |
| right foot | `tPRLLx, tPRLLy, tPRLLvx, tPRLLvy, tPRLLax, tPRLLay` |

`tP3` has no vertical velocity/acceleration columns because the hip target's
vertical channels are never commanded.

`planLx/planLy/planRx/planRy` are the placement **law's** swing targets. They are
`nan` outside the gait controller.

`ang_mom` and `omega_com` are the whole-body angular momentum about the CoM and
its spin rate (ALIPM).

`event` is the mocap clip event that fired on this tick: `release_l` or
`release_r` (a throw's release, left or right hand), empty on every other row. It
fires once per clip, when the clip clock crosses the event's marker. Read the hand
columns (`PLLAvx/vy`, `PRLAvx/vy`) on that row for the release velocity; the app
log also prints a `walker event ...` line with the hand position, velocity and
speed.

### Measured particles

These are the live physics particles, not commands:

| particle | channels |
| --- | --- |
| `P3` hip | `P3x, P3y, P3vx, P3vy` |
| `P40` left knee | `P40x, P40y` |
| `P41` right knee | `P41x, P41y` |
| `PRLL` right foot | `PRLLx, PRLLy, PRLLvx, PRLLvy` |
| `PLLL` left foot | `PLLLx, PLLLy, PLLLvx, PLLLvy` |
| `P1` chest (shoulder pivot) | `P1x, P1y` |
| `P2` waist | `P2x, P2y` |
| `P10` left elbow | `P10x, P10y` |
| `P13` right elbow | `P13x, P13y` |
| `PLLA` left hand | `PLLAx, PLLAy, PLLAvx, PLLAvy` |
| `PRLA` right hand | `PRLAx, PRLAy, PRLAvx, PRLAvy` |

The upper-body particles (`P1` to `PRLA`) are the last columns. The chest, waist
and elbows carry **position only**, like the knees; the two hands also carry
**velocity** (px/s, the physics particle's own velocity, the same source as the
feet), because a throw's release speed is the hand's velocity. They are sampled at the actuate tick from the
same snapshot the arm commands use. On a rig without arm handles (or before the
rig is attached) they read `0.00`, so treat an exact `0,0` as "not recorded",
not as a position. The torso chain is `P3` (hip) → `P2` (waist) → `P1` (chest),
and each arm is `P1` → elbow → hand. Useful derived values (y-down): torso tilt
`atan2(P2x - P3x, -(P2y - P3y))`, chest tilt `atan2(P1x - P3x, -(P1y - P3y))`,
and hand offset from the shoulder `(PLLAx - P1x, PLLAy - P1y)`. There are no
commanded-target (`t*`) columns for these yet, so there is no tracking error to
read for the arms or torso.

Tracking error is the `t*` value minus the matching particle value, e.g.
`tPLLLx - PLLLx`.

## Simple Python example

This finds the jump apex and the rise of each airborne segment. Remember the
y-down sign convention.

```python
import csv
import math

CSV = "tmp/walker_qa/jumpwalk.csv"


def num(row, key):
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return math.nan


rows = list(csv.DictReader(open(CSV)))

# Whole-run apex. y-down => the smallest P3y is the highest point.
apex_y = min(num(r, "P3y") for r in rows)
print(f"apex hip y = {apex_y:.1f}")

# Airborne segments: consecutive grounded == 0 runs.
runs, start = [], None
for i, r in enumerate(rows):
    airborne = num(r, "grounded") == 0.0
    if airborne and start is None:
        start = i
    elif not airborne and start is not None:
        runs.append((start, i - 1))
        start = None
if start is not None:
    runs.append((start, len(rows) - 1))

shown = 0
for i0, i1 in runs:
    hip_ys = [num(r, "P3y") for r in rows[i0 : i1 + 1]]
    apex = min(hip_ys)
    base = num(rows[i0 - 1], "P3y") if i0 > 0 else hip_ys[0]
    rise = base - apex  # positive = went up
    if rise <= 2.0:  # ignore contact flicker
        continue
    shown += 1
    print(
        f"jump {shown}: t={num(rows[i0], 't'):.2f}-{num(rows[i1], 't'):.2f}s  "
        f"rise={rise:.1f} px  apex_y={apex:.1f}  mode={rows[i0]['mode']}"
    )
```

Typical output from `verify_cleanup.csv`:

```
apex hip y = 180.1
jump 1: t=4.13-4.56s  rise=16.9 px  apex_y=180.1  mode=walking
jump 2: t=8.41-8.56s  rise=3.6 px  apex_y=193.5  mode=walking
```

## Other quick checks

- **Jump kept the gait?** `mode` should stay `walking` through the flight.
- **Foot depth?** compare `PLLLy`/`PRLLy` against the local terrain surface;
  there is no fixed floor `y`.
- **Swing clearance?** compare `PLLLy`/`PRLLy` against the terrain surface (or
  against `tPLLLy`/`tPRLLy` for tracking).
- **Speed tracking?** compare `v_filt` and `cmd_vx`; `v_des` is the script's
  requested speed.

## Columns that do not exist anymore

The old always-zero columns were removed from the header rather than exported
as zeros: the harness playhead/classifier block, the loop-3/DCM internals,
`vphase`, `ext_pin`, the rest basis, `P0`/`PH`, and the knee velocities. (`P1`,
`P2`, the elbows and the hands are back, position only.) If an old analysis script asks for one of those, it is stale.

## Burst outlines (`BALL=1 BALL_BURST=1`)

`tmp/walker_qa/burst_rings.csv`: `t,id,k,x,y`, every walker tick from the release on. `id` 0 is
the ball, 1.. the pieces in spawn order; `k` is the index in the closed ring of fine particles
(points `2i, 2i+1, 2i+2` of the ring are one quadratic Bezier), physics px, y down. Drawn by
`tools/splash/rings.py`.

`tmp/walker_qa/burst_bits.csv`: `t,i,a,b,c,d,e,f`, 20 rows-groups per second while the snow
particle effect exists: each bit's instance matrix (vello affine coefficients, physics y-down; `e,f` is the
position, `a..d` the scale/rotation, so a stuck bit shows flattened), flying and stuck alike.

## Ball telemetry (`BALL=1`)

`walker_qa` with `BALL=1` holds a circle collider in the throwing hand and lets it
go on the clip's `release` event (`BALL_RADIUS` px, default 12; `BALL_HAND=right|left`,
default right). It writes a separate `tmp/walker_qa/ball.csv` (the run script leaves it
there, not renamed to the tag): one row per walker tick from the spawn,
`t,state,x,y,vx,vy` with `t` on the walker CSV's clock, `state` `held` or `flying`
(`spawned` for the ticks before it is bound), position and velocity of the ball
centre in px and px/s, physics y-down. Velocity is the difference of the centre between
ticks, so the first row is 0.
