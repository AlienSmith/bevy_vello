# Snowfall on staircases — handover (false cliff lip)

Working dir: `/home/ubuntu/bender/bevy_vello`.
Area: `walker_snow` (snow field + support), `walker_qa/src/snow.rs` (QA snowfall
trigger), read through `walker_control/src/terrain_grid.rs` and
`walker_control/src/control/machine.rs`.

**Current tree state:** the continuous-snowfall implementation described in §4 has
been applied (`walker_snow/src/ops.rs` `GroundOp::Cover` + `Snow::cover`,
`walker_snow/src/ground.rs` riser lift, `walker_qa/src/snow.rs` fall trigger and
backlog), together with the terrain-grid probe constants
(`PROBE_RISE_ABOVE_HIP = 120`, `PROBE_DROP_FRAC = 3.0`). A trial with the probe
defaults reverted (`cover2`) passed the script but reintroduced 34 late `miss`
rows and brief `airborne` bands — the wider probe span is needed under deep
snow. See §5 for the implementation and the QA results.

Original run:

```bash
tools/physics-qa/run_snowfall_during_walk.sh stairwalk MAP=slope_stairs
```

Artifacts: `tmp/walker_qa/stairwalk.csv`, `stairwalk.terrain.csv`,
`stairwalk.hips_feet.png`, `stairwalk.log`.

---

## 1. What was observed

### 1.1 Terrain CSV "misses" are a red herring

`stairwalk.terrain.csv` has two `miss` rows after startup:
`k=131, x=1310, t=9.1444` and `k=132, x=1320, t=9.2222`.

- **The terrain CSV clock is 9 fixed ticks (0.1000 s) ahead of the walker CSV
  clock** (the fixed clock starts before the walker attaches). So the rows are
  walker `t = 9.0444 / 9.1222`, one tick after the window slid so `anchor = 112 /
  113`; `k = 131 / 132` is then the far-edge trace `anchor + 19`.
- They are single-tick "no hit" answers. `TerrainGrid` keeps a `Miss` for
  `GRID_HOLD_TICKS = 45`, then re-probes; the CSV shows the same columns turning
  `solid` exactly 46 ticks later (`9.6556 / 9.7333`). The grid bookkeeping is
  correct.
- Reach is not the cause: at that tick `hip.y ≈ 65.9`, the probe spans Vello
  `y ≈ -54 … 399`, and the support at `x = 1310` is `≈ 264–282`.
- Probes ask for `Scenery` only; the snow `ground_blocks` are the only Scenery
  colliders (character parts are `Player`), so they really measure the snow support.
- A 5-run rerun with per-probe instrumentation saw ~920 probe rays and 0 misses.
  The two misses are a transient raytrace no-hit, not a grid bug and not what made
  the controller misbehave. (The startup batch of 26 misses is the same transient:
  the first walker tick's probe batch all came back miss, then aged out.)

### 1.2 The purple bands in `stairwalk.hips_feet.png`

`plot_p3.py` shades only:

| colour | signal |
|---|---|
| pink | `gait_l == 1` (left swing) |
| blue | `gait_r == 1` (right swing) |
| grey | both 0 (double support) |
| red hatch | `grounded == 0` (no support) |

**Purple is not a legend entry — it is pink + blue on the same tick**, i.e.
`gait_l == 1 && gait_r == 1`. In `stairwalk.csv` that only happens in
`mode = airborne`, from `t = 9.033` on, in 0.39 s blocks (`STEP_OFF_MAX = 0.4 s`).
Every one of those ticks has `grounded == 1`: the fall controller was running while
the feet still touched the ground. That is the behaviour change at ~9 s.

Path into it (`walker_control/src/control/machine.rs`):

1. `cliff_lip_x(fiction, cfg.airborne_min_drop)` scans the terrain grid from the hip
   `60 px` ahead and returns a lip when a solid column drops by `> 20 px`
   (`airborne_min_drop`) from the previous column (or a `Miss` column exists).
2. While walking it latched that lip.
3. When the hip crossed the latched lip, the `(LocoMode::Walking, Some(_)) if
   cliff_lip.map_or(false, |x| hip.x > x)` arm entered `Airborne` with
   `stepping_off = fiction.grounded`, regardless of contact, and held it until contact
   was lost or `STEP_OFF_MAX` expired.

That branch also violates "airborne means both feet are in the air". It is a
separate controller-semantics decision (not made here); it is what turned the grid
reading into the purple bands.

### 1.3 Was the cliff real?

**Not in the map. Yes in the snow support — the terrain grid measured a real
collider.**

- `slope_stairs` geometry: 40 px treads, 15 px risers (12 steps per leg, legs
  up/down/up, `x0 = 460`). Adjacent 10 px grid columns differ by at most 15 px.
- Reconstructed measured support vs base height at fixed `t ≈ 9.1`, same tread
  (base `y = 237`): `k=119` lift `13.6 px`, `k=120` lift `56.2 px`, `k=121` lift
  `12.9 px`. One 10 px column is 43 px taller than its neighbours in the actual
  collider.
- Support model: `visible = soft + hard`, `compressed = hard + soft/10`
  (`walker_snow/src/lib.rs:12`, `grid.rs:89-90`). `cap()` keeps at most
  `SOFT_CAP_DEPTH = 16 px` soft per column and converts the excess to hard at 1/10
  of the soft area; **hard counts 1:1 in both visible and compressed height**. So
  56 px of compressed lift is ~56 px of hard snow (+ ≤16 px soft above), not 560 px
  of soft. The QA storm is heavy: `SNOW_TRIGGER_AREA = 1200 px²/tick` for 12 s.
- `airborne_min_drop = 20 px` (`walker_control/src/control/config.rs`) is only 5 px
  above the 15 px stair riser. Even perfectly uniform snow on the stairs gives
  `15 px riser + a few px lift variation ≈ 20.4 px`, so the threshold is marginal
  by construction. That is a second, smaller issue; the 43 px column is the snow's
  fault.

---

## 2. Root cause: the snowfall deposit model

The snow grid is continuous in cells, but the snowfall operation was not continuous
in height.

1. **Support is a per-column integral on a 10 px cell grid.** One extra full hard
   cell adds 10 px of support to one column and 0 to its neighbours.
2. **"Continuous" snowfall was 71 point deposits/tick.** `trigger_landing`'s
   `SNOW_TRIGGER_MODE=fall` branch emitted `1200/71 ≈ 17 px²` per point at
   `(base.x + dx, base.y)` — a **constant** `base.y` (the lower foot particle's y) —
   with `salt = 0x7113 + i`. `deposit_rough` seeds a 5×5 cell window around the
   contact and puts the whole 17 px² into **one** nearest eligible cell (a cell holds
   100 px², so it never spreads).
   - **Flat:** every contact sits at the local surface, so each point fills its own
     column; the 20 px-spaced points sweep the columns uniformly as the walker
     advances → uniform lift (standalone: 16 px uniform, 0 drops).
   - **Stairs:** the surface under the strip changes by tens of px. The constant
     contact y is inside solid/snow on the higher ground (deposit dropped) or far
     above the surface lower down, and the nearest cell is then chosen by **height
     proximity**, not by the column under `x` → some columns take most of the area.
3. **Fixed salt per strip point.** `deposit_rough`'s jitter (in `push_node`) is a
   pure function of `(ix, iy, salt)`, so the same strip point made the same choice
   every tick instead of averaging out like independent flakes. Snow never flows
   (`plans/snow-layer-design.md`), and `cap()` removes soft while preserving
   compressed height, so a winning column's lead is permanent.
4. **Arithmetic.** One 17 px² deposit into a 10 px column adds
   `17/100 = 0.17 px` of compressed support. A column that wins several deposits
   per tick over 700 ticks is tens of px ahead of one that loses them: the measured
   43 px differential.

### Standalone reproduction (no engine, no raytrace, no terrain grid)

`walker_snow` + `walker_terrain` only: build a 40/15 staircase heightfield, fill
60 px soft per column (`fill_layer`), `cap()`, then 720 ticks of the fall strip
(71 deposits of 1200/71 px², foot advancing 120 px/s, release at the lower foot's
y), then sample the support the same way `ground::build` does
(`snow.march(s.p, s.n).compressed` at each floor-like outline sample, folded to
10 px columns) and count adjacent support differences > 20 px.

| case | adjacent drops >20 | max spike | lift near foot |
|---|---|---|---|
| flat, old trigger | 0 | 0 | uniform 16 |
| stairs, old trigger, `SNOW_ROUGH=0.5` | 4 | 58.0 | 33, 33, 33, 76, 39, 29, 31, 62 |
| stairs, old trigger, `SNOW_ROUGH=0` | 4 (max 40.0) | 36.6 | constant-height release alone does it |
| stairs, release at local column top, `SNOW_ROUGH=0` | 0 | 20.4 (= 15 riser + lift) | 63–68, flat across treads |
| stairs, local-top release, fixed salt, `0.5` | 8 | 108.8 | single-column pillar survives |

Takeaway: the snowfall deposit model is the root cause. The terrain grid is a
faithful measurement; `airborne_min_drop = 20` vs a 15 px riser is a brittle second
link.

---

## 3. Approaches tried and reverted (do not redo blindly)

1. **Controller-only fix:** gate `LocoMode::Airborne` on `!fiction.grounded`, remove
   `STEP_OFF_MAX`, the cliff-lip latch, and `stepping_off`/`SteppingOffFromPose`.
   Result: 0 airborne ticks, 0 purple bands, feet still climbed +169 px — it masks
   the symptom but leaves the snow surface jagged and the cliff reading in place.
   Reverted. (The "airborne must mean both feet off the ground" contract is still a
   separate decision to revisit.)
2. **Trigger-only quick fix:** release each point at the local column's snow top
   (`snow_top_at`) and vary `salt` per tick. With `SNOW_ROUGH=0` the standalone
   stairs became smooth (only the 15 px riser + ≤5 px lift = 20.4 px max); with
   `SNOW_ROUGH=0.5` the nearest-cell jitter still built single-column pillars
   (109 px spike). Reverted.
3. **Raytrace missing-result warning:** count encoded pairs without a result slot
   in `run_gpu_raytrace` and warn. Useful diagnostics for the transient misses, but
   not the snowfall fix. Reverted with the rest.
4. **`GroundOp::Cover` design draft** (uniform cover) was started and reverted
   before completion; see the design discussion below.

---

## 4. Design discussion for the proper snowfall implementation

Constraints/invariants to keep (`plans/snow-layer-design.md`, `walker_snow`):

- area conservation: `Snow::total_area` counts `soft + hard` per cell;
- `cap()` preserves compressed height (settles soft >16 px into hard at 1/10);
- `GroundOp` batch: one `apply_ops`, one `cap` at the end, one dirty box, one
  `support_moved` flag; `moves_support()` drives collider rebuilds;
- ground blocks keep stable ids/entities across rebuilds; support is sampled from
  terrain floor-like outline samples lifted by `compressed`;
- `SNOW_ROUGH` stays for **landings** (ball/piece/bit/foot: real local contacts);
- determinism: no RNG; anything random-looking must be a pure function of world
  position/time;
- budget/backlog (`DEPOSIT_BUDGET`) must still bound area per tick.

Options:

### Option A — explicit uniform cover op (recommended direction)

Add `GroundOp::Cover { lo_x, hi_x, area }` and
`Snow::cover(lo_x, hi_x, area) -> (Option<Bounds>, f32)`:

1. Clip `[lo_x, hi_x]` to the grid's x columns; collect columns that have ground or
   snow.
2. Each column gets `area / n_columns` px² at **its own top** (partially filled top
   snow cell, else the air cell above a full top cell, spilling upward if a column's
   share exceeds one cell). No nearest-cell selection, no jitter, no salt.
3. Return dirty bounds and the area actually placed.

The QA `fall` trigger then emits one `Cover` per walker over
`[base.x - SNOW_FALL_BEHIND, base.x + SNOW_FALL_AHEAD]` with `area =
SNOW_TRIGGER_AREA`. `DEPOSIT_BUDGET`/backlog should treat `Cover` like `Deposit`
(backlog it, split by area when only part fits). `Cover` counts as
`moves_support()`. Non-fall deposits, digs and compaction are unchanged.

Open questions for the discussion:
- Is per-column share `area` (px²) or a vertical thickness (px)? Area keeps
  `total_area` bookkeeping and the budget comparable to `Deposit`.
- Should snowfall also have a terrain/catch model (e.g. less snow on steep risers,
  wind drift)?
- Do we want a **bounded** roughness for snowfall (e.g. a deterministic low-frequency
  noise on the per-column share, tied to world x, amplitude ≪ a cell and not growing
  over time), or keep snowfall smooth?
- Should `Cover` be the primitive and `Deposit` be a lumpy special case, or stay
  separate?
- How should it interact with the `SNOW_TRIGGER` harness vs a future real game
  snowfall (same op, different rate)?

### Option B — one per-column deposit

Keep `Deposit` and have the fall trigger emit one deposit per 10 px column at that
column's top with `area = amount / columns`, roughness disabled. Simpler (no new
op) but still goes through `deposit_rough`'s nearest-cell heap: any roughness or
spill can move mass to a neighbour, and the `salt` semantics are easy to get wrong
again. Acceptable only as a stopgap.

### Option C — real flakes

Model N flakes/tick with small areas (e.g. 1 px²) released above the local surface
and placed in the column under each flake. This is Option A plus a per-flake
distribution; at aggregate it is the same uniform cover (with optional deterministic
noise). Worth it only if the snowfall needs per-flake visuals/timing.

### Option D — level the field

Diffuse/relax the snow laterally after deposit. This contradicts "snow is sticky,
does not flow" and risks changing all landing/burst behaviour; not recommended.

### Acceptance tests (for whichever option)

- `walker_snow` unit tests:
  - `cover` conserves area (`total_area` delta == area placed).
  - flat terrain: lift is uniform across columns; no adjacent drop.
  - a 40/15 staircase: lift is uniform across treads (relative to base steps);
    adjacent support difference ≤ 15 px (only the map riser); no >20 px drops.
  - batch equality (`apply_ops(&[Cover])` == direct `cover` + `cap`) and
    `moves_support() == true`.
- QA scenario: `tools/physics-qa/run_snowfall_during_walk.sh <tag> MAP=slope_stairs`
  still passes its `RISE_MIN` check, and the terrain profile has no >20 px adjacent
  drops; the controller should no longer latch a false cliff.
- Separately (controller): decide whether `Airborne` may ever be entered while
  `grounded` and whether `airborne_min_drop = 20` should be raised above the
  `slope_stairs` riser + snow variation.

---

## 5. Implementation (applied)

### 5.1 `GroundOp::Cover` + `Snow::cover`

- `walker_snow/src/ops.rs`: new `GroundOp::Cover { lo_x, hi_x, area }`.
  `Snow::cover(lo_x, hi_x, area) -> Outcome` selects the in-bounds cell columns
  whose centre lies in `[lo_x, hi_x)` and gives each `area / n` px². A column's
  share is placed at its own top: scan the 2D column from the top for the first
  solid or snow cell (so the space under an overhang stays empty), fill a partial
  snow cell's room first, then spill upward. No contact, normal, heap, salt or
  roughness. `moves_support()` includes `Cover`; `apply_ops` marks `landed` so the
  end-of-batch `cap()` settles the soft snow and reports `outcome.amount = placed`.
- `walker_snow/src/ground.rs`: riser samples keep their x but take the vertical
  snow lift of the higher adjacent floor sample; `build` takes one context sample
  on each side of a block cut so the shared boundary riser agrees between adjacent
  blocks.
- `walker_qa/src/snow.rs`: `SNOW_TRIGGER_MODE=fall` emits one `Cover` per walker
  per tick over `[base.x - SNOW_FALL_BEHIND, base.x + SNOW_FALL_AHEAD]` with
  `area = SNOW_TRIGGER_AREA`. `apply_ground_changes` budgets and splits both
  `Deposit` and `Cover` as area requests. `SNOW_ROUGH` still affects only local
  `Deposit`s.

### 5.2 Tests and QA result

- `cargo test -p walker_snow`: 47 pass (new cover tests: area conservation and flat
  uniformity, linearity in area, topmost-surface landing over a roof, staircase
  column uniformity after cap, support-moved batch, unplaceable area; ground test
  for the riser riding with the upper tread and blocks agreeing at the shared
  cut).
- `cargo test -p walker_qa`: 47 pass.
- `tools/physics-qa/run_snowfall_during_walk.sh cover1 MAP=slope_stairs`
  (with the raised probe constants):
  - 1200 px²/tick as one `Cover` per tick (1081 per-tick trigger lines);
  - feet climbed **+215.2 px**, **airborne 0.00**;
  - support rebuilds: 1081 moved, 0 held, **largest single-rebuild rise 0.09 px**
    (was 9.03 px with the old trigger);
  - `cover1.terrain.csv`: 753 rows, all `solid` (0 misses);
  - the only purple runs are the startup standing fall (`t = 0.011..0.233`,
    `grounded = 0`), not the walking phase.
- Trial with the probe constants reverted to `12` / `1.0`
  (`run_snowfall_during_walk.sh cover2 MAP=slope_stairs`): the script still
  passed (`+218.9 px`, `airborne 0.05`, 1081 moved, largest rise `0.09 px`) but
  `cover2.terrain.csv` had **34 late `miss` rows** (`x ≈ 1110..1590`,
  `t ≈ 7.8..11.3`) and short `airborne` bands at `t ≈ 9.9..11.4`. Under ~70 px
  of snow the hip-to-support gap on the descending flight exceeds the default
  `1.0 × leg reach` drop, so the forward probes miss and the controller sees
  Miss columns as lips. The wider probe span is therefore kept.

The controller semantics (`Airborne` while grounded, `STEP_OFF_MAX`,
`airborne_min_drop = 20`) remain untouched and are still a separate decision.

## 6. File / function map

- `walker_qa/src/snow.rs`
  - `trigger_landing` (~998): `SNOW_TRIGGER_MODE=fall` emits one `Cover` per
    walker per tick; per-foot `deposit`/`dig` fallback below it.
  - `apply_ground_changes` (~660): queue → backlog (`DEPOSIT_BUDGET`) → batch →
    `apply_ops` → `rebuild_view`; handles `Deposit` and `Cover` as area requests.
  - `fill_layer` (~527): startup 60 px soft fill per column.
  - `setup_snow` (~347): layer construction, `GROUND_BLOCK_COLS = 10` (100 px
    blocks), `SNOW_BOUNDS`, `rebuild_view` (~861) block colliders.
- `walker_snow/src/ops.rs`: `GroundOp` (~89), `moves_support` (~127), `apply_ops`
  (~177), `deposit`/`deposit_rough` (~237/270), `cover` (~393), `eligible` (~466),
  `compact` (~497), `cap` (~640), `grow`/`cell_box` (~863/867).
- `walker_snow/src/lib.rs`: compressed/visible/composition docs (top ~12, ~30),
  `COMPRESS = 10` (~58), `SOFT_CAP_DEPTH = 16` (~67).
- `walker_snow/src/grid.rs`: `Cell` (`compressed = hard + soft/10`, `capacity`).
- `walker_snow/src/ground.rs`: `build` (~137) — floor-like samples lifted by
  `snow.march(s.p, s.n).compressed`; risers keep x and follow the higher adjacent
  floor sample's vertical lift.
- `walker_snow/src/terrain.rs`: `heightfield` rasterisation, `OutlineSample`,
  `floor_like = n.y < FLOOR_LIKE_NY`.
- `walker_qa/src/maps/slope_stairs.rs`: geometry (tread 40, rise 15, 12 steps/leg,
  legs up/down/up, x0=460); `walker_terrain/src/stairs.rs` `MultiFlightHeightMap`.
- `walker_control/src/terrain_grid.rs`: `GRID_SPACING 10`, `GRID_HOLD_TICKS 45`,
  `probes`/`sample`; probe constants `PROBE_RISE_ABOVE_HIP = 120`,
  `PROBE_DROP_FRAC = 3.0` (kept: the defaults miss under deep snow, see §5.2).
- `walker_control/src/terrain_telemetry.rs`: `t,char,k,x,state,y` discovery log
  (deduped by world column).
- `walker_control/src/control/machine.rs`: `ledge_ahead` (~335), `cliff_lip_x`
  (~363), `STEP_OFF_MAX` (~323), step-off branch (~700); `airborne_min_drop` in
  `walker_control/src/control/config.rs` (~531).
- `tools/physics-qa/run_snowfall_during_walk.sh`, `plot_p3.py` shading (~230),
  `CSV_USAGE.md`.

## 7. Artifacts / commands

- Original artifacts (kept): `tmp/walker_qa/stairwalk.{csv,terrain.csv,log,hips_feet.png,upper_body.png,body.png}`.
- Reproduce: `tools/physics-qa/run_snowfall_during_walk.sh <tag> MAP=slope_stairs`
  (rebuilds release `walker_qa`, exits non-zero if feet rise < 20 px or airborne
  fraction > 0.30).
- Plot: `python3 tools/physics-qa/plot_p3.py tmp/walker_qa/<tag>.csv <out.png> --terrain tmp/walker_qa/<tag>.terrain.csv`.
- Remember the two clocks when cross-referencing CSVs: walker `t` is the walker
  telemetry clock; terrain CSV `t` is `Time<Fixed>` elapsed, **+9 ticks (0.1000 s)**
  ahead in the `stairwalk` run.
- `tmp/walker_qa/stairfix*` and `sw_dbg_*` are scratch runs from the reverted
  experiments; ignore them.
