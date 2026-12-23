# Reading walker QA telemetry

A QA run writes several companion files for one tag. They are separate streams,
not one export:

| file | contents |
| --- | --- |
| `tmp/walker_qa/<tag>.csv` | the walker's per-tick telemetry (the main CSV described below) |
| `tmp/walker_qa/<tag>.terrain.csv` | terrain-grid **discovery events**, one row per world column whose measured surface is new or changed (`t,char,k,x,state,y`) — see **Terrain-grid telemetry** below |
| `tmp/walker_qa/<tag>.log` | app stdout/stderr, ANSI-coloured: snow trigger/support lines, joint-guard misses, perf, asset load — see **The QA log** below |
| `tmp/walker_qa/<tag>.hips_feet.png` | `plot_p3.py` output: hip/feet curves + gait/ground shading, and (with `--terrain`) a spatial terrain-profile panel |
| `tmp/walker_qa/<tag>.upper_body.png`, `<tag>.body.png` | upper-body plot and whole-body snapshots (`plot_upper.py`, `plot_body.py`) |
| `tmp/walker_qa/ball.csv`, `burst_rings.csv`, `burst_bits.csv` | separate ball/burst telemetry (see the sections at the end) |

The binary writes fixed `tmp/walker_qa/walk.csv` and `tmp/walker_qa/terrain.csv`;
`run_walker_qa.sh` renames them to `<tag>.csv` and `<tag>.terrain.csv`. The
snowfall analysis script `run_snowfall_during_walk.sh <tag> MAP=...` additionally
reads `<tag>.csv` and `<tag>.log` to build its rise table.

```bash
tools/physics-qa/run_jump_during_walk.sh jumpwalk
# -> tmp/walker_qa/jumpwalk.csv (+ .terrain.csv, .log, .hips_feet.png)
```

The walker CSV is plain text — open it with `csv.DictReader` and you have the
controller's own signals. `plot_p3.py` also draws the hip/feet plot from it.

## Reading the phase shading in `*.hips_feet.png`

Four states, all distinguishable — the plot legends them under the y panel:

| colour | meaning |
| --- | --- |
| pink | left foot swinging (`gait_l == 1`) |
| blue | right foot swinging (`gait_r == 1`) |
| **grey** | **double support** — both feet in stance (`gait_l == 0 && gait_r == 0`). Normal: ~6 % of a flat walk, and the handover seam is one tick wide |
| **red hatch** | **no support** — `grounded == 0`, drawn over the gait bands regardless of mode |

White means none of the above (outside the gait controller, e.g. standing).

**Purple is not a legend entry.** The swing fills are transparent, so when
`gait_l == 1` and `gait_r == 1` on the same tick, pink + blue overlap and read
purple. That is the two-swing state — in the QA scenes the controller's
`Airborne` mode, where both legs are assigned a swing. Pair it with the red
hatch: purple + `grounded == 1` means the controller is in the two-swing mode
while physics still reports support (the cliff-lip step-off path); purple + red
hatch means the body is really ungrounded. In the final `cover1` snowfall run the
only purple runs were the startup standing fall (`t = 0.011..0.233`,
`grounded = 0`); there were no walking purple runs.

The distinction matters because a *wide* grey band and a red band look alike if
the plot only draws the two swing signals. On flat the grey is 32 runs of median
1 tick; on `MAP=slope_stairs` it is 42 runs of median 6 ticks, which is the
visible "white between the steps". Red is the one to worry about.

The optional fourth panel (`plot_p3.py --terrain <terrain.csv>`) is **spatial**:
world x across, y up-positive; it overlays the hip and foot paths on the
discovered terrain/support profile.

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
| `grounded` | `1` = supported (a foot collider is in contact, debounced), `0` = airborne. This is the CSV's support flag, **not** the joint guard's `armed` state — see **Joint guard** below |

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

## Terrain-grid telemetry (`<tag>.terrain.csv`)

`walker_control`'s world-aligned terrain grid is an event log keyed by world
column, written to its own file (`walker_control/src/terrain_telemetry.rs`). It
is **not** per tick and **not** a whole-map dump.

| column | meaning |
| --- | --- |
| `t` | physics `Time<Fixed>` elapsed, seconds — **see the clock note below** |
| `char` | character entity index (for multi-walker scenes) |
| `k` | world column index (`world x = k · 10`, `GRID_SPACING = 10`) |
| `x` | world x of that column, px |
| `state` | `solid` (a trace hit a collider) or `miss` (no hit; `y` is `nan`) |
| `y` | measured support surface y, px, physics **y-down**; `nan` on `miss` |

How a row is born:

- The grid probes 26 traces / 25 cells around the hip (`GRID_BEHIND = 6`,
  `GRID_AHEAD = 18` 10-px cells) and slides with the walker. Only columns inside
  that window exist in a tick; older columns stay in the file until a later
  trace changes them.
- A row is appended the first time a world column `k` is discovered and again
  only when a later trace of that same `k` reports a **different** surface: a
  different state, or a solid `y` that moved by more than `Y_QUANTUM = 0.5 px`.
  A rediscovery of the same position is suppressed. So a missing row means
  "unchanged", not "not measured".
- A `miss` is a real trace answer (no collider hit inside the probe span); the
  grid keeps it for `GRID_HOLD_TICKS = 45` and then re-probes. A `miss` row
  followed by a `solid` row for the same `k` is a re-discovery after the hold; a
  single-tick `miss` can be a transient raytrace no-hit and is not proof the
  surface is gone.
- Under `SNOW=1` the measured collider is the snow ground support, not the bare
  map height: `y` rises (gets smaller) as snow accumulates, so this is the
  stream to inspect for the steps the controller sees.

**Two clocks.** The terrain CSV's `t` is `Time<Fixed>` elapsed inside
`terrain_telemetry_system`; the walker CSV's `t` is the walker telemetry clock.
They can differ by a fixed startup offset: in `tmp/walker_qa/stairwalk.*` the
terrain CSV was **9 ticks (0.1000 s) ahead** of the walker CSV. Check the offset
before joining the two by `t`; don't assume rows with the same printed `t` are
the same tick.

Reconstructing a profile at a time `T` (a fixed-time support snapshot):

```python
import csv, math

rows = list(csv.DictReader(open("tmp/walker_qa/cover1.terrain.csv")))
T = 9.10
latest = {}  # k -> (t, state, y)
for r in rows:
    t = float(r["t"])
    if t > T:
        continue
    k = int(r["k"])
    if k not in latest or t >= latest[k][0]:
        latest[k] = (t, r["state"], float(r["y"]))

solid = sorted((k * 10.0, y) for k, (_, st, y) in latest.items() if st == "solid")
print("misses at T:", sorted(k * 10 for k, (_, st, _) in latest.items() if st == "miss"))
for (x0, y0), (x1, y1) in zip(solid, solid[1:]):
    if y1 - y0 > 20.0:  # y-down: larger y = lower surface
        print(f"drop {y1 - y0:.1f} px at x={x1:.0f} (a >20 px step)")
```

`plot_p3.py --terrain` takes a simpler shortcut: it keeps the **last row per
`x` over the whole file**, not a time cut. That is fine for a static base map,
but under snowfall the surface moves, so the panel mixes times; use the cutoff
loop above when the exact height at a time matters.

## The QA log (`<tag>.log`)

`run_walker_qa.sh` redirects the app's stdout/stderr to `<tag>.log`; the log is
ANSI-coloured, so strip escapes or match plain substrings. Useful lines for
snow/terrain work (`walker_qa/src/snow.rs`):

| line | meaning |
| --- | --- |
| `snow: trigger window t=W0..W1 (from tick N): cover\|deposit\|dig AMOUNT px²/tick ...` | the trigger/snowfall window and rate; `run_snowfall_during_walk.sh` parses `W0..W1` from this line |
| `snow: trigger t=T.TTT: N op(s), AREA px², support moved (blocks rebuilt)` | one line per applied trigger tick; `support held` means the batch changed no cell (e.g. a deposit/dig that found no room) |
| `snow: support rose X.XX px in one rebuild (new maximum)` | logged only when a rebuild's support step sets a new maximum; the snowfall script reports the maximum of these. A multi-px jump means a chunk moved the support in one tick; uniform cover keeps it around 0.1 px |
| `snow: deposit backlog building (budget N px²/tick): K op(s) waiting` / `snow: deposit backlog drained` | `DEPOSIT_BUDGET` gating; both `Deposit` and `Cover` are area requests in the backlog |
| `snow: deposited ...`, `snow: piece deposited ...`, `snow: splash deposited ...` | local ball/piece/bit landings |
| `snow: hand dig ...`, `snow: foot compaction ...` | hand scoop and foot press |
| `joint guard miss #N: ...` | a motion-ray crossing whose traced hit was rejected (plane/height reject), so no plane was armed that tick; not a count of swing/airborne or every unarmed tick — see **Joint guard** below |

Counting `snow: trigger` lines: `grep -c "snow: trigger"` also counts the
`snow: trigger window` line, so the per-tick count is
`grep -c "snow: trigger t="`. In `cover1` that was 1081 per-tick lines, all
`support moved` (one `Cover` per tick; the window line made 1082 total
`snow: trigger` matches).

`tools/physics-qa/run_snowfall_during_walk.sh <tag> MAP=slope_stairs` does this
reading for you: it runs `run_walker_qa.sh`, reads `W0..W1` and the `support
rose` / `support moved` / `support held` lines from the log, and computes the
feet/hip rise and airborne fraction from the walker CSV (`P3y`,
`(PLLLy+PRLLy)/2`, `grounded`). It exits non-zero if the feet rise is below
`RISE_MIN` (default 20 px) or the airborne fraction exceeds `MAX_AIR` (default
0.30); `--stand` switches to the standing scenario.

### Joint guard: `marked`, `disabled`, and `armed` (`GUARD_LOG=1`)

The main CSV has **no per-tick guard columns**. Per-tick guard state comes from
the log when `GUARD_LOG=1`; `walker_qa::log_foot_guards` prints it every 3rd
fixed tick:

```text
GUARD t=3.600 L armed=0 disabled=0 marked=1 R armed=0 disabled=0 marked=1
```

A foot has only **two** collision paths to choose from: the collider-based
(non-CCD) soft-collision response, or the joint guard (a line-trace CCD contact
plane on a `contact_guarded` particle). The choice is **static**: in the v10
rig both feet (`PLLL`/`PRLL`) are marked `contact_guarded`, so the
collider-based path is skipped for them on every frame; `JOINT_GUARD=1` enables
the guard, and the only runtime release is the controller's `guard_disabled`
(set only by the simple jump near full extension, `jump_guard_system`). The
three log fields are different things:

| field | source | meaning |
| --- | --- | --- |
| `marked` | `Particle.contact_guarded` | static rig flag: this particle is assigned to the joint-guard path |
| `disabled` | `VelloParticle.guard_disabled` | controller release for this tick (jump near full extension); `0` throughout mocap and walking |
| `armed` | `VelloParticle.guard_armed` | a line-trace contact plane resolved and was armed for this particle **this tick** |

**Do not conflate `armed` with `marked`/`disabled`, and do not read `armed=0`
as "the foot switched to collider collision" or "the guard is off".**

- `armed` is a *contact-plane presence* bit, not a collision-mode switch. The
  guard is one-shot per frame: `arm_particle_guards` arms only from a ray hit
  resolved that tick, and `emit_particle_guard_rays` traces a motion segment
  only when the particle moves. A swing foot or a body in flight has no ground
  plane to arm — `armed=0` there is expected and says nothing about the guard
  being disabled. The feet are still on the CCD path.
- `grounded` is debounced foot-**collider** contact (`contacts_for_feet` →
  `Fiction::grounded`), not `guard_armed`. `grounded=1` does not imply
  `armed=1`, and `armed=0` does not mean the foot is airborne.
- A planted foot can also read `armed=0` on ticks its ray does not cross a
  surface (a resting foot emits a zero-length motion segment and the one-frame
  anchor ray can miss). On this engine checkout the static `contact_guarded`
  skip means such a frame has no ground response for that joint at all (the
  guard "limbo" in `plans/snow-ground-handover.md`). That is still the
  CCD-assigned path, not the collider path.
- For "is the guard enabled on the foot?", read `marked=1` and `disabled=0`.
  Use `armed` only for "is a traced contact plane present this tick?".
- `joint guard miss #N` is separate again: it counts motion-ray crossings whose
  traced hit was rejected, not swing/airborne ticks and not every unarmed tick.
- The arm pass also logs `[guard t=N] armed=K states=S ...`; `K` counts all
  guarded particles armed that tick (v10 marks 4: both feet and both knees, so
  `states=4`), not a per-foot boolean.

## Cross-file timing and plotting notes

- **Clock offset** — terrain CSV `t` and walker CSV `t` are different clocks
  (9 ticks / 0.1000 s apart in `stairwalk`); `ball.csv` uses the walker clock.
  Set the offset by a shared event (e.g. the first `snow: trigger window` tick)
  before joining.
- **Plot vs CSV sign** — the CSV is physics y-down (`+y` down, so a smaller
  `P3y` is higher). `plot_p3.py` flips the y axis (`up +`) in its panels,
  including the terrain panel.
- **Plot shading overlap** — pink + blue overlap is purple = `gait_l` and
  `gait_r` both 1; the red hatch is `grounded == 0` alone. Do not read purple as
  a legend entry or red as a mode flag.
- **Terrain dedupe** — `<tag>.terrain.csv` omits unchanged rediscoveries; a
  column with snow accumulating gets a new row only when `y` crosses a 0.5 px
  quantum. Rows are appended in per-tick discovery order, not sorted by `k` or
  `t`; sort/filter yourself.
- **Window, not map** — the terrain grid holds only 25 cells (26 traces) around
  the hip; the terrain CSV is a trail of what the walker measured, not a map
  export. For the base map, read the map's height function/provider.
- **`plot_p3.py` options** — `plot_p3.py <csv> [out.png]`; `--terrain
  <terrain.csv>` adds the spatial panel (`run_walker_qa.sh` passes it
  automatically when the terrain CSV exists); `--targets` draws the commanded
  foot targets; `--plan` draws the placement law's `planLx/planRy` aims;
  `--range T0 T1` zooms a time window.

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
