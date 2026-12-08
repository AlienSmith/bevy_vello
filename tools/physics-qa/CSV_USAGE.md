# Reading a walker telemetry CSV

The jump-during-walk run writes one CSV per tag:

```bash
tools/physics-qa/run_jump_during_walk.sh jumpwalk
# -> tmp/walker_qa/jumpwalk.csv
```

`tools/physics-qa/run_walker_qa.sh` also draws the hip/feet plot with
`plot_p3.py`, but the CSV is plain text — open it with `csv.DictReader` and you
have the controller's own signals.

## Frame: Vello **y-down**

Everything is in the physics world frame:

- `+x` is forward for `facing > 0`;
- `+y` points **down**. A *smaller* `y` means *higher*.
- On the flat map the floor surface is `y = 312`; a standing foot sits near
  `305–310`.

So the **apex of a jump is the minimum `P3y`** (not the maximum), and the hip's
height above the floor is `312 - P3y`.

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

### Measured particles

These are the live physics particles, not commands:

| particle | channels |
| --- | --- |
| `P3` hip | `P3x, P3y, P3vx, P3vy` |
| `P40` left knee | `P40x, P40y` |
| `P41` right knee | `P41x, P41y` |
| `PRLL` right foot | `PRLLx, PRLLy, PRLLvx, PRLLvy` |
| `PLLL` left foot | `PLLLx, PLLLy, PLLLvx, PLLLvy` |

Tracking error is the `t*` value minus the matching particle value, e.g.
`tPLLLx - PLLLx`.

## Simple Python example

This finds the jump apex and the rise of each airborne segment. Remember the
y-down sign convention.

```python
import csv
import math

CSV = "tmp/walker_qa/jumpwalk.csv"
FLOOR_Y = 312.0  # flat-map slab top, Vello y-down


def num(row, key):
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return math.nan


rows = list(csv.DictReader(open(CSV)))

# Whole-run apex. y-down => the smallest P3y is the highest point.
apex_y = min(num(r, "P3y") for r in rows)
print(f"apex hip y = {apex_y:.1f}, height above floor = {FLOOR_Y - apex_y:.1f} px")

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
        f"rise={rise:.1f} px  apex_above_floor={FLOOR_Y - apex:.1f} px  "
        f"mode={rows[i0]['mode']}"
    )
```

Typical output from `verify_cleanup.csv`:

```
apex hip y = 180.1, height above floor = 131.9 px
jump 1: t=4.13-4.56s  rise=16.9 px  apex_above_floor=131.9 px  mode=walking
jump 2: t=8.41-8.56s  rise=3.6 px  apex_above_floor=118.5 px  mode=walking
```

## Other quick checks

- **Jump kept the gait?** `mode` should stay `walking` through the flight.
- **Foot penetration?** `max(0, PLLLy - 312, PRLLy - 312)` should stay near zero.
- **Swing clearance?** compare `PLLLy`/`PRLLy` against the floor (or against
  `tPLLLy`/`tPRLLy` for tracking).
- **Speed tracking?** compare `v_filt` and `cmd_vx`; `v_des` is the script's
  requested speed.

## Columns that do not exist anymore

The old always-zero columns were removed from the header rather than exported
as zeros: the harness playhead/classifier block, the loop-3/DCM internals,
`vphase`, `ext_pin`, the rest basis, the upper-body particles, and the knee
velocities. If an old analysis script asks for one of those, it is stale.
