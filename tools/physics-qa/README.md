# physics-qa — jump-during-walk telemetry pipeline

The only QA pipeline still in use is the **integrated jump-during-walk** run.
Everything else (the old per-parameter sweeps, vision judge, X11 capture, and
the dozen stand-alone analysis scripts) has been removed.

## Files

| file | role |
| --- | --- |
| `run_jump_during_walk.sh` | one-command scripted run of the integrated hop inside `WalkingCtrl`, then a jump-flight analysis |
| `run_snowfall_during_walk.sh` | one-command **continuous snowfall under the walker** (`SNOW_TRIGGER_MODE=fall`): the ground rises while walking, plus a feet-rise analysis (`--stand` for the standing variant) |
| `run_throw_scene.sh` | one-command **snowball against the wall**: pitch + burst + snow layer, with `--visible` frame capture, `--rings` outline strip, and a deposit/roundness summary |
| `run_game_scene.sh` | one-command **playable** snow scene: keyboard pick-up and throw, mouse aim, snowball inventory (`GAME_AUTO=1` replays it headless; `RECORD=path.json` records the keys as a `SCRIPT`) |
| `run_turn_penetration.sh` | one-command repro of the **feet-penetrate-the-floor** bug on hard direction changes — snow-free, single collider, with a penetration budget it exits non-zero against |
| `run_kneel_lottery.sh` | runs the snowball scene N times and counts tickets where a foot ends up **stuck deep** below the surface (the knee-stuck failure), reporting the guard-miss tally per ticket |
| `run_walker_qa.sh` | build + run the headless `walker_qa` scene, move the tagged CSV, call `plot_p3.py`, print a standing summary |
| `plot_p3.py` | hip (`P3`) and both feet (`PLLL`/`PRLL`) x/y over time, with gait-phase shading |
| `CSV_USAGE.md` | column reference, frame conventions, and Python examples (jump apex, airborne runs) |
| `physics_tuning_progress.md` | historical tuning log (kept for context; not part of the run) |
| `fixtures/` | a committed legacy-format CSV + character snapshot (read-only history) |

## Requirements

- Rust toolchain + a GPU/X11 display for the hidden `walker_qa` window. The
  QA scripts build and run `walker_qa` in **release** mode (`target/release`)
  so the render loop is not debug-build slow.
- `python3` with `numpy` and `matplotlib` (only `plot_p3.py` needs them)

## Usage

```bash
tools/physics-qa/run_jump_during_walk.sh [TAG] [KEY=VALUE ...]
```

Defaults live in `run_jump_during_walk.sh`; any `KEY=VALUE` argument is appended
after them and wins. Example:

```bash
tools/physics-qa/run_jump_during_walk.sh jumpwalk WALK_HIP_HEIGHT=84
```

Artifacts land in `tmp/walker_qa/<TAG>.{csv,hips_feet.png,log}`.

The QA window (or the headless run's log) shows `fps` (Update rate) and `sim`
(FixedUpdate Hz, target 90); the app logs a `perf:` line once a second and the
script prints the last one. With `WIN_HIDDEN=0` the same values are in the
window title. Look there first if the motion shows a pattern that might be
cadence (FPS vs physics tick rate) rather than a controller issue.

### Reproducing the flat walk (`flat_vec2`)

The pose-score walk (`WalkingCtrl`) owns the body impulse: its planned hip
velocity (`ControlOut::hip_vel`, a 2-D vector) is delivered as a **mass-scaled
impulse** (`CharacterPivotImpulseEvent`, `J = (v_plan − v_now)/inv_mass`) — the
same consumed-once force primitive the jump launch uses — so the walk starts
immediately and tracks the command. Every other controller (notably
`SimpleJumpCtrl`) drives the body through `torso_accel` instead, so the two
impulses never fight. On flat the vector is horizontal, so this is the plain
command-speed walk. Regenerate with:

```bash
RUN_SECS=20 tools/physics-qa/run_walker_qa.sh flat_vec2 \
  SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 WALK_HIP_HEIGHT=88 \
  SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0
```

Output: `tmp/walker_qa/flat_vec2.hips_feet.png`. Over t=2–9 s (before the walker
reaches the 2400 px slab edge) expect settled `v_filt` ≈225–231 px/s and measured
`P3vx` ≈226–235 px/s against the 240 command, a flat hip ≈89 px above the floor,
and negligible penetration. The hip-x trace is a straight line from t≈0.5 s — no
slow start. (The big dip at the end of the plot is walking off the slab, not
instability.)

### Reproducing the stairs climb (`stairs_vec2`)

The same 2-D vector, but on a climb the target y is `hip_target_y` and the vector
is **capped DOWN** (never up) to the command speed, so the horizontal component
drops as the direction tilts up and it does not ram the riser. Regenerate with:

```bash
RUN_SECS=20 tools/physics-qa/run_walker_qa.sh flat \
  MAP=flat SCRIPT=plans/walk240_script.json WALK_FORCE_KP=2000 \
  WALK_HIP_HEIGHT=88 SWING_TS=0.28 STEP_HEIGHT=60 JOINT_GUARD=1 KINEMATIC=0 \
  WIN_HIDDEN=1
```

Output: `tmp/walker_qa/stairs_vec2.hips_feet.png`. Expect a **clean partial
climb** (no chopper): hip rises 90→~290 px over ~5 treads, foot penetration
≤~2.3 px, then it stalls/oscillates near x≈600 (the known stance-edge jam — see
`plans/stairs-climb-handoff.md`).

**Do NOT** scale the vector UP to the full command speed along the climb
direction. That over-drives the riser and choppers (hip → ~9000 px, v → ±3000;
the old `spd_stairs`). The command speed is a ceiling, not a set-point.

**Do not** deliver the plan velocity with `queue_connect_particle_velocity`
either: that absolute velocity overwrite bypasses the positional solve and pumps
energy against a competing constraint (the "chopper"). The impulse path above is
the supported one — and the walk owns it unconditionally.

### Reproducing the squash-and-pick and the pitch (mocap clips)

`MocapCtrl` plays a converted CMU mocap clip through the same actuator as the
walk: planted feet are pinned world points, the hip is commanded over them, and
the arms are solved by the two-bone IK. Clips live in `tmp/mocap/` (git-ignored),
so regenerate them:

```bash
# 1. The converter (a standalone crate; it never touches the physics).
cargo build --release -p walker_mocap

# 2. Fetch the two CMU takes into their own directory. They are downloaded
#    data: keep them out of the source tree and never run anything from there.
mkdir -p tmp/mocap/bvh
U=https://raw.githubusercontent.com/una-dinosauria/cmu-mocap/master/data
curl -fL -o tmp/mocap/bvh/02_06.bvh  $U/002/02_06.bvh     # forward bend + pick-up
curl -fL -o tmp/mocap/bvh/124_01.bvh $U/124/124_01.bvh    # baseball pitch

# 3. Convert. --start/--end cut the window (seconds into the BVH). The pick-up
#    take also has a throw-like arm raise after 1.4 s that we do not want.
target/release/mocap_convert tmp/mocap/bvh/02_06.bvh  tmp/mocap/pickup_02_06.anim2d.json \
    --start 0.3 --end 1.4 --fps 30 --side left --name pickup_02_06
target/release/mocap_convert tmp/mocap/bvh/124_01.bvh tmp/mocap/pitch_124_01.anim2d.json \
    --start 1.6 --end 4.6 --fps 30 --side left --name pitch_124_01
# The converter filters each hand's 2D direction where the arm points out of the
# view plane (the pitch's glove arm during the wind-up): the direction is held and
# relaxes toward hanging, the arm shortens, and it re-acquires at a capped rate.
# In-plane hands are bit-identical. `--no-hand-filter` gives the raw projection;
# `--hand-r LO HI`, `--hand-tuck-rate`, `--hand-max-rate` tune it. In the sim the
# pitch's left elbow peak rate about the chest is ~430 deg/s with the filter
# against ~930 without; the throwing arm and the release (~880 px/s) are unchanged.
# The converter also prints the clip's events. The pitch has
#   event Release limb Some(1) at 2.10 s (hand speed 12.5 arm lengths/s)
# and the pick-up has none (its hand peaks far below the 4 arm lengths/s threshold).

# 4. A command track: stand 1 s, play the clip, stand again.
echo '{"script":[{"stand":{"dur":1.0}},{"mocap":{"dur":4.0}},{"stand":{"dur":1.5}}]}' \
    > tmp/mocap/mocap_script.json

# 5. Run. The settings are the standard walk benchmark settings.
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=tmp/mocap/mocap_script.json"
tools/physics-qa/run_walker_qa.sh pickup $COMMON MOCAP_CLIP=tmp/mocap/pickup_02_06.anim2d.json
tools/physics-qa/run_walker_qa.sh pitch  $COMMON MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json

# With the snow layer the pick digs: while the walker is in `LocoMode::Mocap`, a hand
# that enters the drawn snow removes one handful (soft first) and the support rebuilds.
# There is no clip event for the pick, so the trigger is positional. The pickup's
# acting hand (the right; `SNOW_DIG_HAND=left` switches it) digs once per descent;
# `SNOW_DIG_RADIUS` (default 16 px) and `SNOW_DIG_VOLUME` (default 400 px²) size the
# handful. Expect one `snow: hand dig ...` line in the log.
tools/physics-qa/run_walker_qa.sh dig_pickup $COMMON \
    MOCAP_CLIP=tmp/mocap/pickup_02_06.anim2d.json SNOW=1 SNOW_LAYER=60
```

The scene draws two layers — the snow shape over the map's own terrain — and the
engine's collider debug pass is suppressed on both (`ColliderDebugHidden`). With
`SNOW_DEBUG` on (default) the snow's only debug mark is a red line tracing the
support surface; it dips where a dig lowers the support. `SNOW_DEBUG=0` (add
`TERRAIN_DEBUG=0` to drop the walking terrain grid) gives the clean two-layer view.

**Bursting the ball (`BALL_BURST=1`, with `BALL=1`).** On its first hit at >= 350 px/s after
the release the ball is replaced by pieces: `walker_fracture` cuts its live outline
(`VelloConstraintWorld::fine_info`) with a Voronoi fracture, and each chunk is spawned as a free
soft-body collider carrying the ball's velocity there, damped (`BURST_KEEP_T` tangential
keep 0.4, `BURST_E` restitution 0.15) plus a splash (`BURST_SPLASH` 0.35 x impact speed).
On a burst the non-collider snow is a particle effect (`walker_qa/src/splash.rs`: a smear driven into the
surface, a spray, the crumbs); bits that reach the floor or the wall face stick flattened and are kept in the
effect's persistent buffer (800), which is what leaves the paint on the wall. With `SNOW=1`
that buffer is bypassed: a stuck bit deposits into the snow layer instead (see the switches
below). Crumbs are not colliders (`BURST_CRUMBS=collide` spawns them as tiny
colliders; they come out broken). The run writes `tmp/walker_qa/burst_rings.csv`; render the
strip of snapshots with `python3 tools/splash/rings.py [--after S --fps F --cols C]`
(also reads `burst_bits.csv`, -> `tmp/walker_qa/burst_strip.png`; `--wall X` draws the wall). `WALL_X=<px>` (with `WALL_H`, default 220)
adds a 40 px thick wall standing on the floor to any map, left face at that x. `tools/splash/fracture.py` is the Python preview.

**Throwing a ball.** Add `BALL=1` to the pitch run: a circle (`BALL_RADIUS`, default 12 px)
is held in the throwing hand (`BALL_HAND=right|left`) and let go at the clip's `release`
event; `tmp/walker_qa/ball.csv` has its path (see `CSV_USAGE.md`). `BALL_TARGET=x,y`
(physics px, y down; the floor is about y 312, so a floor target for the ball centre is
y 300) steers the throw **in the animation**: the throwing hand's clip path is rotated
about the shoulder (`MOCAP_THROW_ROT`, set from the target; ramped in over `MOCAP_THROW_IN`
= 0.35 s before the release and out over `MOCAP_THROW_OUT` = 0.25 s after), which turns the
hand's own release velocity by about 0.85 x the rotation at the same speed (measured on
the pitch). The ball-side aim then trims the remainder in flight, capped at
`BALL_AIM_MAX_DEG` (default 5 with the steer, 15 without). `BALL_STEER=0` leaves the arm alone
and aims the ball only; `BALL_STEER_MAX_DEG` (default 30) caps the direction change asked
of the arm. The pitch's natural release is about 1047 px/s, 9 deg below horizontal, landing at
x about 725. Misses at the floor height: target 400 (arm rotated 35 deg) +7 px, 500 +4,
600 +5, 850 -1, 1000 (arm rotated -18 deg) -7; the ball trim needed 0.4-4 deg.

**Spawning a ball directly (`BALL_SPAWN`, with `BALL=1`).** `BALL_SPAWN=1` (or `BALL_SPAWN=x,y`,
physics px, y down) skips the hand: at startup a free soft-body snowball is spawned
(default: 360 px to the character's right, 40 px above its hip) and launched at
`BALL_SPAWN_TARGET=x,y`, or the character's hip when no target is given, at
`BALL_SPAWN_SPEED` (default 900 px/s). `BALL_SPAWN_VEL=vx,vy` sets the velocity
directly; `BALL_SPAWN_DELAY=s` waits that long after the character exists (default
0.5 s, so the walker has settled from its spawn pose before the aim is taken). The
free ball has no thrower: with `BALL_LAYER` unset it defaults to `Enemy`, and in
`run_throw_scene.sh` (which defaults `BALL_LAYER=player`) pass `BALL_LAYER=enemy` so
it collides with the `Player` character:
`tools/physics-qa/run_throw_scene.sh hit BALL_SPAWN=1 BALL_LAYER=enemy BALL_HIT_FORCE=3`.
It carries the same observers as the thrown ball: `BALL_HIT_FORCE` scales the struck
side on a **character** hit only (never ground/wall/snow), works without a thrower
(the struck side is still the character), and `BALL_BURST`/`SNOW` still apply.

**A lumpy ball (`BALL_LUMP=<amp>`).** A snowball is not a sphere. `BALL_LUMP` is the lump
height as a fraction of the radius (default `0` = the circle SVG, unchanged); the outline
is generated **once at spawn** from the shared noise primitive `walker_terrain::noise::Fbm`
— the same seeded fractal the FBM map uses, sampled on the unit circle so the loop closes
with no seam — and turned into a C1 quad loop by `walker_snow::fit::closed`. The collider is
then built directly (the burst's recipe) instead of through `ColliderRoot`, and because the
lobes make the shape asymmetric the hand/elbow uv come from the generated bounding box.

| key | default | meaning |
|---|---|---|
| `BALL_LUMP` | `0` (off) | lump amplitude, fraction of radius, clamped to 0.35 |
| `BALL_LOBES` | `3` | base bumps around the circumference (the 2nd octave adds finer ones) |
| `BALL_SEED` | `7` | the ball's noise seed, independent of `FBM_SEED` |

The snow budget follows the shape: `snow: deposited <area>` uses the generated polygon area
(465 px² at radius 12, amp 0.22) instead of `pi r²` (452). `tools/splash/rings.py` draws the
ball's live outline, which is the quickest way to see the lumps (`tmp/walker_qa/burst_strip.png`).

**Lumpy landings (`SNOW_ROUGH=<tilt>`).** A ball that bursts against a wall does not leave a
symmetric dome, and neither does a piece. `Snow::deposit_rough` tilts the fill two ways per
candidate cell — how far it *counts* in the nearest-first order (by up to `tilt` cell lengths)
and what share of its room the landing takes (down to half at `tilt = 1`) — salted by the
contact position so two splashes in one spot differ while a replay is identical. A plain
integer hash does the job, not FBM: a landing spans a handful of cells, and `walker_snow`
stays noise-free. **The placed area is untouched** — only which cells hold it — so the budget
still adds up to the ball. `cargo test -p walker_snow -- --ignored show_a_rough_mound
--nocapture` prints the resulting silhouettes — floor and wall, several salts each — as text.

| key | default | meaning |
|---|---|---|
| `SNOW_ROUGH` | `0.5` | per-cell tilt for every landing (ball hit, fracture piece, splash bit), clamped to 0..1; `0` is the smooth dome |

Foot compaction and the hand dig are unaffected — a foot presses what is there, it does not
throw anything.

### The four scene switches: `BALL`, `BALL_BURST`, `SNOW`, `GAME`

All four go through [`env_flag`](../../walker_qa/src/env.rs): **set and not `0`/empty** is
true, so `BALL=1` and `BALL=yes` both turn it on and `BALL=0` turns it off. Each switch
turns on a separate subsystem, and they compose:

| switch | read in | what it adds | needs |
|---|---|---|---|
| `BALL=1` | `ball.rs` | a ball (`BALL_RADIUS`, 12 px) held in the throwing hand (`BALL_HAND`), released at the clip's `release` event, its flight in `ball.csv` | a mocap clip that has a release |
| `BALL_BURST=1` | `burst.rs` | on the first hit >= 350 px/s the ball is replaced by fracture chunks plus splash bits (`BURST_*` knobs) | `BALL=1` — `burst::enabled()` is `BALL && BALL_BURST` |
| `SNOW=1` | `snow.rs` | the `walker_snow` layer over the map: drawn snow, support colliders, footprints, the hand dig, landed burst snow | a supported map (flat, fbm, slope_stairs) |
| `GAME=1` | `game.rs` | the playable scene: **E** picks up, **F** throws, the mouse aims, and the ball in hand is the snowball count | `BALL=1 SNOW=1`, and **no `SCRIPT`** |

What you get for each combination:

| flags | scene |
|---|---|
| none | plain walk/pick scene, no ball |
| `BALL=1` | the ball is thrown and bounces off |
| `BALL=1 BALL_BURST=1` | it bursts into pieces and paints the wall/floor (no snow layer) |
| `BALL=1 SNOW=1` | no pieces: the ball deposits its whole area at the first hard hit |
| `BALL=1 BALL_BURST=1 SNOW=1` | the snowball scene: pieces deposit on first static contact, bits where they stick, together carrying the ball's area |
| `+ GAME=1` | the same subsystems, but driven by the keyboard instead of a timeline (see "The playable snow scene") |

`SNOW` stands on its own — without any ball it is just the layer, the test mounds,
footprints and the dig. `BALL_BURST` without `BALL` does nothing at all. `BALL_LUMP`
modifies `BALL` only (see "A lumpy ball" below). `GAME` without `BALL`/`SNOW` logs an
error and stays inert.

### Reproducing the snowball against the wall

The ball, burst and wall flags compose the snowball scene: the pitch clip throws the
ball, a 40 px wall stands on the floor in its path, and the ball bursts and leaves snow
where it hits. After the pitch clip and `tmp/mocap/mocap_script.json` exist (steps 1-4
above):

```bash
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=tmp/mocap/mocap_script.json"
tools/physics-qa/run_walker_qa.sh snowball $COMMON \
  MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json \
  BALL=1 BALL_BURST=1 SNOW=1 \
  WALL_X=700 WALL_H=220 \
  BALL_TARGET=700,160
python3 tools/splash/rings.py --wall 700
```

The same scene in one command, with the defaults above baked in:

```bash
tools/physics-qa/run_throw_scene.sh                 # headless, lumpy ball
tools/physics-qa/run_throw_scene.sh shot --visible  # window + frames in tmp/walker_qa/shot_frames/
tools/physics-qa/run_throw_scene.sh round BALL_LUMP=0 SNOW=0
```

It appends your `KEY=VALUE` pairs after its defaults (so they win), then prints the burst
line, every snow deposit, and the ball's outline roundness measured from
`burst_rings.csv` (`1.000` is a perfect circle; `BALL_LUMP=0.22` lands near `0.82`).
`--rings` also renders `tmp/walker_qa/burst_strip.png`.

**Repeating the throw (`THROWS=n`).** `run_throw_scene.sh` writes its own command
track next to the clips (`tmp/mocap/throw_script.json`, the same repo-relative
`SCRIPT=` path the hand-written `tmp/mocap/mocap_script.json` uses) — stand
`THROW_STAND` (1.0 s), then `THROWS` × (clip `THROW_HOLD` 4.0 s, stand
`THROW_GAP` 1.5 s) — so it no longer needs the hand-written script; pass
`SCRIPT=<path>` to use that instead. Every `mocap` cell after the first
re-enters `LocoMode::Mocap`, and
[`ball.rs`](../../walker_qa/src/ball.rs) re-arms the thrower there: if the last
ball is spent (`Released`/`Burst`, `ball.character` set by the hand) the leftover
body is despawned, `Burst::reset_shot` clears the once-per-ball latches, and a
fresh ball spawns in the hand for the next clip. A held ball (the first throw) and
a `BALL_SPAWN` free ball are left alone; `GAME=1` owns its own re-arm.

```bash
tools/physics-qa/run_throw_scene.sh repeat THROWS=3           # three throws, fresh ball each
tools/physics-qa/run_throw_scene.sh repeat THROWS=4 THROW_GAP=2.0
tools/physics-qa/run_throw_scene.sh repeat THROWS=3 --rings RINGS_BURST=3   # 3rd burst strip
```

The throw log carries one `ball: re-armed for the next throw` per repeat, and
`ball.csv`, `burst_rings.csv` and the snow deposits keep every throw in one file
(`rings.py --burst N` picks the N-th burst, 1-based). `THROWS=1` reproduces the
single-throw scene (the old script, bit for bit). The harness only resets what a
ball owns — the **body** is not reset between throws, which is the point: a lunge
or a drift left by one throw shows up as a changed release/landing on the next.

Drop `SNOW=1` for the burst on its own: pieces fly, and the splash paints the wall and
floor from the particle effect's persistent buffer instead of becoming the layer.

- `WALL_X=700` puts the wall's left face 513 px downrange of the release (the hand
  is at x≈187); `WALL_H=220` makes it span y 92..312 (the floor is at 312), tall
  enough that the throw cannot clear it.
- `BALL_TARGET=700,160` steers the throw into the wall face 152 px above the floor:
  the arm is rotated ~17 deg through `MOCAP_THROW_ROT` and the ball trim stays under
  its 5 deg cap. Without a target the pitch's natural release (1047 px/s, 9 deg below
  horizontal) meets the same wall low, at y≈295, barely above the floor.
- The burst needs an impact >= 350 px/s (`MIN_SPLIT_SPEED` in `burst.rs`); this throw
  arrives at ~1000 px/s. Move the wall much further out and the ball lands short;
  closer or lower still bursts, since the hit only gets harder.
- With `SNOW=1` the burst *becomes* the layer: a fracture piece deposits on its
  first contact with a static surface and is removed, and a splash bit deposits where it
  sticks instead of painting. Together they carry the ball's area, split by
  `BURST_SNOW_SPLAT` (default 0.25 to the bits; the pieces are scaled by the rest). The
  wall lump is drawn on the face, so it is visible. `grep -E "snow: piece|snow: splash"`
  in the log shows the landings and the conserved total.

Outputs, at fixed paths (not tag-prefixed): `tmp/walker_qa/ball.csv` (the flight, same
format as above), `burst_rings.csv` and `burst_bits.csv` (the snow). The harness adds
`tmp/walker_qa/snowball.csv` and `snowball.log`. The `rings.py` line writes
`tmp/walker_qa/burst_strip.png` — the snapshots around the hit with the wall drawn in;
zoom with `--before S --after S --fps F --cols C`.

### The playable snow scene (`GAME=1`)

Everything above is a timeline: `SCRIPT` decides when the pitch happens and the ball is
there from boot. `GAME=1` is the same subsystems driven by the keyboard instead — and the
only scene here that runs **without** `SCRIPT`, because `intent_system` is inert while a
`ScriptResource` exists:

```bash
tools/physics-qa/run_game_scene.sh              # play it (window opens)
tools/physics-qa/run_game_scene.sh head WIN_HIDDEN=1 GAME_AUTO=1   # scripted presses, headless
tools/physics-qa/run_game_scene.sh solo GAME_MAX_BALLS=1 SNOW_LAYER=0
```

| key | action |
|---|---|
| `A` / `D`, `←` / `→` | walk |
| `W` / `↑` | jump |
| `Shift` | boost |
| **`E`** | **pick up** a snowball (the squash-and-pick clip) |
| **`F`** | **throw** at the mouse cursor (the pitch clip) |
| mouse | aim |

The ball in hand *is* the inventory: `snowballs > 0` keeps a ball attached to the hand,
`snowballs == 0` leaves the hand empty and **F does nothing at all**. During the pick-up
animation the ball is detached and despawned, so the reaching-down hand is visibly bare and
the ball reappears when the hand comes up. A pick only grants a ball if the dig actually
took snow (`SNOW_LAYER` too thin, or the hand missed the pile, and nothing happens).

Snow is conserved through the cycle: the scoop's removed area is stored on the ball, so the
burst budget and the landing report **that** number rather than the ball's own `πr²`. A
measured run: dig `removed 300 px²` → `burst: snow budget 300 px²`.

| key | default | meaning |
|---|---|---|
| `GAME_MAX_BALLS` | `3` | carry at most this many; `E` is inert at the cap |
| `GAME_AUTO` | off | scripted presses for a headless run: `1` = `3:pick,10:throw,17:pick,24:throw`, or your own `t:pick,t:throw` list |
| `GAME_AIM=fix` | mouse | ignore the cursor and throw at the fixed point ahead of the hand |
| `GAME_CLIP_PICK` | `tmp/mocap/pickup_02_06.anim2d.json` | the pick clip |
| `GAME_CLIP_THROW` | `tmp/mocap/pitch_124_01.anim2d.json` | the throw clip |
| `RECORD` | off | write the keyboard session as a script file (ignored when `SCRIPT` is set) |

**Record a session, replay it as a script.** `RECORD=path.json` samples the resolved
`Command` each fixed tick and writes it in the `SCRIPT` format — `stand`, `move`,
`boost`, `move { "jump": true }`, `jump`, `pick`, `throw` (the throw cell carries the
aim offset, so a replay throws where the cursor did). The recording is flushed every
~1 s and on exit. Replay it with the same scene env and `SCRIPT=path.json` instead of
the keys (the run exits when the script ends; `GAME_AUTO` must not be combined):

```bash
tools/physics-qa/run_game_scene.sh rec RECORD=tmp/walker_qa/game_play.json
tools/physics-qa/run_game_scene.sh replay SCRIPT=tmp/walker_qa/game_play.json WIN_HIDDEN=1
```

Two things worth knowing before you debug it:

- **A clip starts only from a quiet stance, on a one-tick command.** The state machine's
  transition is `(Standing, Command::Mocap rising edge) => Mocap`, and a *held* `Mocap`
  command parks the body in `Standing` forever without re-arming. So `game_step` writes
  `Command::Mocap` for one tick, only while `mode == Standing`, and the input path writes
  its own command again the next tick. The E/F keys become `Command::Pick` /
  `Command::Throw` — the same commands a script's `pick` / `throw` cells produce — so
  pressing `E` mid-walk stops the walk (an action is not composed with locomotion) and
  queues the action (up to `LAUNCH_WAIT` = 2 s), cancelling if the body never stands.
- **`SNOW_LAYER` needs headroom.** A 60 px blanket is already at the soft cap at the surface,
  so a fresh landing has nowhere to go and most of the ball silently vanishes; 40 px leaves
  room and lands ~95% of it. This is the "a deposit can exhaust the reachable cells" limit in
  [`walker_snow/KNOWN_LIMITS.md`](../../walker_snow/KNOWN_LIMITS.md), not a game bug.

There is no gamepad path in the repo at all (`bevy_gilrs` is not a bevy feature), so the keys
above are the control scheme; `game::game_step` reads `ButtonInput<KeyCode>` the same way
`keyboard_intent` does, which is where a pad would plug in.

### Feet penetrating the floor on a hard turn

Found while chasing a snow bug that turned out not to be one. A walker that changes
direction hard drives its feet through the floor. **No snow is involved** — `MAP=flat`,
`SNOW=0`, one terrain slab, one collider — and it reproduces at the rig's default
`swing_clearance` of 6, so it is not a tuning artifact either:

```bash
tools/physics-qa/run_turn_penetration.sh                      # one run, prints the numbers
tools/physics-qa/run_turn_penetration.sh sweep SWEEP="80 120 160"
tools/physics-qa/run_turn_penetration.sh unguarded JOINT_GUARD=0
tools/physics-qa/run_turn_penetration.sh strict FAIL_ABOVE=2.0  # exits non-zero
```

The track ([`plans/turn_penetration_script.json`](../../plans/turn_penetration_script.json))
stands, makes **six** direction changes at speed, and stands again. Six, not one, because a
single reversal only breaks at certain points in the gait cycle — a one-turn track is a coin
flip on the phase, which makes a bad regression scene.

Measured, `JOINT_GUARD=1`, bit-identical across runs:

| turn speed | penetration below y=312 | hip max y | grounded |
|---|---|---|---|
| 80 | 1.9 px | 225.1 | 1.00 |
| 120 | **5.4 px** | **282.8** | 0.86 |
| 160 | **6.3 px** | **286.2** | 0.76 |
| any, `JOINT_GUARD=0` | **56.3 px** | 261.1 | 0.94 |

The shallow penetration is **expected, not a defect**: the guard detects a crossing in tick N
and arms the contact for tick N+1 — the same one-frame contract as the engine's own
collider-vs-collider path — so the foot is inside the surface by whatever it travelled in
that frame. That is why it scales with turn speed: 1.9 px at 80 px/s and 6.3 px at 160 are
the same latency at different foot speeds. Without the guard the same track puts the foot
56 px through at every speed, which is exactly what the guard exists to prevent.

The defect the scene actually holds is the **hip collapse**: between 80 and 120 px/s of turn
speed the hip drops from a ~225 standing height to ~283 and `grounded` falls to 0.86 — the
stance leg stops loading through the turn. That is what *looks* like the feet going through
the floor, and it is not latency: nothing recovers it within the run.

The runner prints the guard's armed count when `GUARD_LOG=1` is set, so a suspiciously clean
number can be checked rather than trusted.

### The knee-stuck failure, and counting guard misses

`run_kneel_lottery.sh` draws N tickets of the snowball scene and reports, per ticket, the
deepest foot against the surface line, the longest run of ticks spent deeper than
`DEPTH_FAIL` (default 20 px) — that sustained run is what "stuck on the knee" means — the hip
maximum, and the tally of **guard misses**.

A guard miss is the state the failure comes from: a guarded foot whose motion ray crossed a
surface while the guard was enabled, and which armed nothing that frame. The engine exempts a
guarded joint from the soft-collision transmission *only while a plane is armed for it*, so an
unarmed frame is no ground response at all, and the depth the foot reaches in it is bounded by
nothing. `bevy_vello` logs the first three misses and every thirtieth (`joint guard miss #N:
<reason> at <depth> px`), so a chronic case is visible in any run's log, not only under
`GUARD_LOG=1`.

Known numbers (throw scene, seeds 1..6, `WIN_HIDDEN=1`):

| | deepest foot | hip max | guard misses | kneels |
| --- | --- | --- | --- | --- |
| unarmed frame falls back to soft collision | 0.6–1.6 px **above** y=312 | 232–234 | 2–3 | 0/6 |
| unarmed frame gets no ground response | +3.6 to +4.3 px | 238–249 | 30 | 0/6 |

Both arms are clean at 20 px, so this scene is **not** a reproduction of the knee-stuck failure —
what it shows is the mechanism one notch short of it: without the fallback the foot sits below the
surface and misses acquisition ten times as often, and the limbo state feeds itself (unarmed →
sinks → deeper than the pin band → the guard refuses by design → still unarmed). Every miss logged
here was `plane-reject` at 0.1–2.1 px; no `far-from-plane`, which is the deep signature.

Two caveats about the harness, so a green run is not over-read:

- The knee-stuck failure *did* reproduce earlier, in unfixed builds, at roughly 2 tickets in 6.
  What made it vary was that splash/burst particles advanced on the **render** clock, so which
  tick the whole-map support rebuild landed on differed run to run. `update_particle_instances`'
  companion `update_system` now runs in `FixedUpdate` on `Time<Fixed>`, which removes that
  variation — and with it, this particular repro. A pacing-dependent bug needs a *constructed*
  trigger (deposit under a loaded stance foot) rather than more tickets. That trigger is now
  buildable on purpose: every cell change arrives as a `GroundOp` and is applied by
  `snow::apply_ground_changes`, first in `FixedUpdate`, so a scene can queue a landing under a
  stance foot and know it will be applied — and rebuild the bands — at a fixed, enumerable
  moment of the tick instead of whenever a collision observer happened to fire.
- `PARTICLE_SEED` seeds the splash stream only; the burst's fracture and landing salt are already
  deterministic, so tickets 1..6 currently differ in nothing measurable. Vary `BURST_SNOW_SPLAT`,
  `BALL_TARGET` or `SNOW_LAYER` per ticket for real spread until the seed reaches the burst.

### Constructed rebuild under a loaded foot (`SNOW_TRIGGER`)

Because the lottery's variation was an accident of render-clock pacing (and is gone), acceptance
now uses a *constructed* trigger instead of drawn tickets. `SNOW_TRIGGER=<s>` makes the snow
scene queue, EVERY fixed tick from second `s` for 0.4 s, a `GroundOp::Deposit`
(`SNOW_TRIGGER_AREA`, default 150 px² per foot per tick) at each foot particle's own position.
The apply point runs after the queue, so the deposit is applied — and the ground colliders
rebuild — at one enumerable moment of a named tick, under a foot that is standing there. A
swung foot sits in air, finds no eligible cells, and nothing rebuilds; the log says which ticks
actually moved the support (`snow: trigger t=…: N deposit(s), … support moved (blocks rebuilt)`).

```bash
tools/physics-qa/run_walker_qa.sh trig WIN_HIDDEN=1 JOINT_GUARD=1 MAP=flat SNOW=1 \
  SNOW_LAYER=60 SCRIPT=plans/snow_walk_script.json SNOW_TRIGGER=6.5 RAYTRACE_DEBUG=1
```

The pass condition is the *combination*: rebuilds happened under the loaded foot (the `support
moved` lines) **and** the foot never went deep (`deep-run 0` against `DEPTH_FAIL=20`) **and** no
`far-from-plane` misses — the old deep signature.

Measured with `SNOW_TRIGGER=6.5` (the script's stand phase), on BOTH a `deposit` (150 and a
much larger 6000 px²/tick) and a `dig` (`SNOW_TRIGGER_MODE=dig`, 2000 px³/tick) arm, comparing
the current tree against `e98171c` (pre-(d)/(c): slabs + arc-length bands + raw-point anchors,
both trigger commits cherry-picked so the disturbance is identical):

| tree | disturbance | rebuild ticks under load | deepest foot | deep-run | far-from-plane | kneel |
| --- | --- | --- | --- | --- | --- | --- |
| pre-(d) — slabs+bands, raw anchors | deposit 150 | 37 | −2.4 px | 0 | 0 | no |
| pre-(d) | dig 2000 | 12 | −1.8 px | 0 | 0 | no |
| pre-(d) | deposit 6000 | 28 | −2.9 px | 0 | 0 | no |
| post-(d)+(c) — blocks, curve anchors | deposit 150 | 24 | +6.7 px | 0 | 0 | no |
| post-(d)+(c) | dig 2000 | 7 | −2.4 px | 0 | 0 | no |
| post-(d)+(c) | deposit 6000 | 33 | −3.0 px | 0 | 0 | no |

**Neither arm reproduces the deep state, before or after.** This is the expected result and
not a vacuous pass: commit (a) — the armed-only exemption — is already in BOTH trees, and (a) is
what bounds an unarmed frame (soft-collision fallback), so no disturbance that keeps (a) sinks a
foot 40 px. The kneel was always an (a)+(b)+(d) failure; with (a) and (b) fixed, (d)+(c) cannot be
shown by a kneel delta because the knee is already unreachable. Their value is proven structurally
instead: `blocks_in` keeps ids stable across deposit/dig/press (walker_snow tests),
`anchor_outside` follows a rebuilt block under the same id and returns `None` when the block is
gone (bevy_vello test), the QA ground is one family with no slab/band seam (the maps stop
`spawn_floor`/`spawn_terrain`), and the wider 4800 px grid drops the raytrace tile count **under**
the 40 k budget the ±1200 two-family map blew (zero `budget risk` warnings where `walkb`/`rp7`
logged 43 k). The constructed trigger is still the right regression net: it proves a real
rebuild-under-load window occurs (the `support moved` counts) and that the foot rides through it
cleanly (+6.7 px worst, deep-run 0) on the new tree.

Live proof the (c) anchor path itself runs (`GUARD_LOG=1`, `SNOW_TRIGGER=6.5
SNOW_TRIGGER_AREA=3000`, 28 rebuild ticks in the window): **52 `[anchor] curve
block=N seq=S` writes into blocks 26..31** — exactly the blocks under the walker's
feet (x ≈ 200..700 of the ±2400 grid) — **0 `[anchor] stale-fallback`, 0
far-from-plane**. Every stance arm went through the block id space, and every
re-resolution across a rebuild found its block: the rebuild re-points the registry
in the same apply tick, before the guard systems run.

### Continuous snowfall: the support rises under the walker (`snowrise_walk2`)

One command for the walking run, with a feet-rise analysis (defaults are the `snowrise_walk2`
settings below; `--stand` selects the standing variant; `MAP` is chosen from outside like
`run_jump_during_walk.sh` — a `MAP=fbm` arg or an exported `MAP=fbm` — and defaults to
`flat`):

```bash
tools/physics-qa/run_snowfall_during_walk.sh                 # walk (snowrise_walk2)
tools/physics-qa/run_snowfall_during_walk.sh snowstand --stand  # stand (snowrise_stand)
tools/physics-qa/run_snowfall_during_walk.sh fbmwalk MAP=fbm    # the fbm map
```

It exits non-zero when the feet rise less than `RISE_MIN` (default 20 px) or the body is
airborne more than `MAX_AIR` (default 0.30) of the window.

The constructed trigger above fires for 0.4 s. For a *sustained* rise — does the character
keep climbing while the support layer keeps growing under it? — stretch the window and spread
the deposit (`SNOW_TRIGGER_MODE=fall`):

| knob | meaning |
| --- | --- |
| `SNOW_TRIGGER=<s>` / `SNOW_TRIGGER_SECS=<n>` | window start, and its length (default 0.4 s) |
| `SNOW_TRIGGER_MODE=fall` | snowfall: `SNOW_TRIGGER_AREA` px² per tick in TOTAL, spread evenly over a strip around the lower foot (a deposit op every ~20 px). The default mode deposits at each foot instead; a moving foot leaves a mound behind and never climbs |
| `SNOW_FALL_BEHIND` / `SNOW_FALL_AHEAD` | strip extent behind / ahead of the walker, px (default 100 / 200). It must cover the ground the walker will cross: a spot only gets snow while it is inside the strip, so a narrow strip makes the climb level off (the walker outruns it) |
| `DEPOSIT_BUDGET` | px² the apply point admits per tick (default 200; `0` = unlimited). The rest waits in a backlog, oldest first. Keep it ≥ `SNOW_TRIGGER_AREA`, or the backlog never drains and deposits land behind the walker |

Walking (the `snowrise_walk2` run):

```bash
tools/physics-qa/run_walker_qa.sh snowrise_walk2 MAP=flat SNOW=1 SNOW_LAYER=60 SPAWN_Y=20 \
  SCRIPT=plans/walk240_script.json JOINT_GUARD=1 GUARD_LOG=1 \
  SNOW_TRIGGER=1 SNOW_TRIGGER_SECS=12 SNOW_TRIGGER_MODE=fall SNOW_TRIGGER_AREA=1200 \
  DEPOSIT_BUDGET=1200 SNOW_FALL_BEHIND=100 SNOW_FALL_AHEAD=1300
```

Standing (a cleaner rise: the walker stays inside the strip, default budget and strip):

```bash
tools/physics-qa/run_snowfall_during_walk.sh snowrise_stand --stand
```

Both this and the walking run need the track to parse: `plans/stop_script.json` used to
carry a `wait` cell the script schema has since dropped (`stand` is the cell now), and a
track that fails to parse is only a `WARN` — `walker_qa` falls back to keyboard intent and
the run never self-exits. `stop_script.json` was fixed, and `run_snowfall_during_walk.sh`
now exits 2 on that warning rather than analysing a keyboard run.

Read `tmp/walker_qa/<tag>.hips_feet.png` (second panel: hip and feet y, up is more negative) and
the log's `snow: support rose X px in one rebuild (new maximum)` lines — the instrument for how
far the support moves in one rebuild. Measured on `gstar` (one run each, flat map):

| run | feet | hip | grounded | guard | max rise / rebuild |
| --- | --- | --- | --- | --- | --- |
| walk, window t=1..13 | −306 → ≈ −225 by t≈12 | −213 → ≈ −130 | 0.99 | `ports=1 too-deep=0` | 7.5 px (grew from 0.5 over the run) |
| stand, window t=3..15 | −306 → −215 | −204 → −112 | 0.99 | — | not recorded |

Limits of this evidence: one run per setting, flat map only. The walking run goes erratic at
t≈14 (mode `airborne`, hip drops, noisy terrain-grid columns past x≈1850) — cause not
investigated. The 7.5 px single-rebuild rise is close to the 8 px `GUARD_PORT_REACH` and its
growth over the run is unexplained (suspect: the soft-snow settle at `SOFT_CAP_DEPTH`), so the
area budget does not yet bound the rise per column. The bottom (terrain-profile) panel is
rebuilt from discovery events at mixed times and is not a clean surface plot.

Two changes made this possible, both in `walker_qa/src/snow.rs`:

- **A rebuilt ground block keeps its entity.** `rebuild_view` used to despawn and respawn
  every block the batch touched; under a continuous deposit that happens every tick and a
  standing foot fell through the fresh collider (10 px²/tick: foot 305.5 → 360, `ports=20
  too-deep=18`). The collider is now replaced in place (foot rises to 286 over 8 s, `ports=0
  too-deep=0`). `GROUND_RESPAWN=1` restores the old path for A/B.
- **A deposit budget** (`DEPOSIT_BUDGET`, above) with a backlog, so the support expands at a
  bounded rate however much is requested.

Note: the "curve anchor / registry" description in the section above predates the guard
rewrite (`7801b54`): the anchor now lives one emission, is ported only if inside a collider,
and hit planes are resolved at trace time (see the module docs of `src/collision/joint_guard.rs`).

### Snow layer in the QA scene (`SNOW=1`)

The pure `walker_snow` prototype is drawn in the QA scene for the **flat, FBM and
slope-stairs** maps (any other map logs a warning and ignores the flag):

```bash
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=tmp/mocap/mocap_script.json"
tools/physics-qa/run_walker_qa.sh snow $COMMON \
  MOCAP_CLIP=tmp/mocap/pitch_124_01.anim2d.json BALL=1 SNOW=1
```

- The layer is built over the map surface (`WALL_X` is added when set) and drawn in one
  scene at `z = 105`, above the character root (`z = 100`) and the terrain (`z = 0`), so a
  body inside a mound is covered by the snow.
- Two test mounds at x = ±300 make it visible without throwing. A 4000 px² mound at the
  v10 spawn pose (x ≈ 190) is what the walker lands on: the feet rise from ~311.5 to ~308.5
  and the hip from ~209 to ~206 in the pitch run.
- Every support chunk deeper than 1.5 px becomes a closed static collider band (the
  compressed support top plus 40 px into the ground). The walker and the ball collide with
  it; soft snow above it is only visual.
- With `BALL=1`, the thrown ball deposits its area once at its first hard hit after the
  release; the log shows `snow: deposited <area> px² at (x, y), normal (nx, ny)` (physics
  coordinates, y-down). With `BALL_BURST=1` the whole-ball deposit is skipped (it would
  count the snow twice): the pieces and stuck splash bits carry the area instead and log
  `snow: piece deposited ...` / `snow: splash deposited ... in N bits`.
- Nothing writes snow where it is noticed. A hit, a sticking bit, a pressing foot and a
  digging hand each post a `GroundOp`; one system (`snow::apply_ground_changes`, first in
  `FixedUpdate`) applies the batch, settles it once, and rebuilds from what the field reported
  — the drawn shape whenever anything moved, the support colliders only when a landing or a dig
  moved the surface, so a foot compacting snow no longer respawns the bands under it. Still
  whole-map rather than per region: the batch reports the box it touched and nothing narrows to
  it yet. Still open: other maps, splash replacement, dirty chunk updates, dig/absorb, and
  deeper support tests. See [`walker_snow/KNOWN_LIMITS.md`](../../walker_snow/KNOWN_LIMITS.md).

To walk on snow, replace the test mounds with a uniform layer
(`SNOW_LAYER=<soft px>` fills every column above the terrain):

```bash
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=plans/snow_walk_script.json"
tools/physics-qa/run_walker_qa.sh snowwalk $COMMON MAP=flat SNOW=1 SNOW_LAYER=60
```

The soft cap settles 60 px of soft fill to ~6 px of compressed support under ~20 px of
visible snow. Over the 5 s walk (hip x 174 → 747) the last-second means are feet y ≈ 303
against ~311.5 on bare floor, hip y ≈ 200 against ~209, grounded 0.96: the walker crosses
the layer at the commanded speed and the visible snow covers its feet. Deeper 15/30 px
support layers are not tried yet.

The same layer runs on the slope-matched staircase (`MAP=slope_stairs`; the flight starts
at x = 460). Its track is longer so the walker crosses the up and down legs:

```bash
COMMON="WALK_HIP_HEIGHT=88 JOINT_GUARD=1 KINEMATIC=0 WALK_FORCE_KP=2000.0 SWING_TS=0.28 SCRIPT=plans/slope_walk_script.json"
tools/physics-qa/run_walker_qa.sh slopesnow $COMMON MAP=slope_stairs SNOW=1 SNOW_LAYER=60
```

The snow settles on the treads (support ≈6 px above each tread) and leaves the risers bare;
with snow the walk tracks the bare run within ~10 px, climbs the full flight and descends.

Outputs per run, under `tmp/walker_qa/`: `<tag>.hips_feet.png` (hip and feet),
`<tag>.upper_body.png` (waist, chest and hands in px; the mocap phase is shaded
orange), `<tag>.body.png` (whole-body snapshots with the
floor line, 18 frames over the run), `<tag>.mocap_body.png` (the same stick figures
at **12 snapshots per second over the mocap phase only**; this is the one to read
for the pitch), and `<tag>.csv`. For another window or rate use
`python3 tools/physics-qa/plot_body.py tmp/walker_qa/pitch.csv out.png --range T0 T1
--fps 20 --cols 6` (or `--mode mocap`, or `--frames N`); clip time 0 is at 1.25 s
after the 1 s stand and the 0.25 s ease-in. Compare it with
`python3 tools/mocap/strip.py` of the clip to see where the body departs from the
animation.

What to expect (flat map, knees guarded):

- **Squash-and-pick:** mocap runs 1.0–3.0 s; hip 209–242 px (y-down); no tick has
  both feet off the floor; the left hand gets within ~11 px of the floor and the
  right hand reaches it. After the clip the arms return to the idle pose and ring
  for about a second (stiff arm joints).
- **Pitch:** a stride (left foot lifts ~65 px and lands at ≈3.1 s), then the whip.
  The `release_r` event is on the CSV row at **t ≈ 3.36 s** (`event` column); on that
  row `PRLAvx/PRLAvy` is the release velocity: ≈ (890, 70) px/s, about **900 px/s**
  forward, with the hand ≈147 px above the hip. The physical hand keeps
  accelerating for about 0.1 s after the clip's marker and peaks near **1450 px/s**
  at ≈3.46 s (the arm tracks the clip's speed but ~0.1 s late). The log also prints
  a `walker event Release ...` line with the hand position, velocity and speed.
  Two small hops remain in the follow-through (both feet off the floor roughly
  3.4–3.7 s and 4.2–4.5 s) while the back leg kicks up.

Things to keep in mind for what is thrown: at 1200–1450 px/s and the 90 Hz physics
tick a thrown item moves 13–16 px per tick, so a thin barrier (under ~15 px) can be
tunnelled unless the item is swept (ray / shape cast) rather than stepped. The
skeleton-to-collider coupling is one-directional, so a thrown item is also
weightless: nothing pushes back on the arm.

Tunables (env, forwarded by `run_walker_qa.sh`): `MOCAP_SPEED` (playback speed),
`MOCAP_ARM_LEN` (hand reach, px), `MOCAP_READY_HEIGHT` / `MOCAP_MIN_HEIGHT` (crouch
limits), `MOCAP_BLEND_IN` / `MOCAP_BLEND_OUT`, `MOCAP_MAX_LIFT` (swing-foot lift cap),
`MOCAP_FOOT_RAMP` (foot-target ramp on a planted/swing switch), `IDLE_ARMS=0` (leave
un-commanded arms alone) and `MOCAP_HANDS=0` / `MOCAP_PIN=0` (A/B ablations).

### `STAND_SETTLE` — the stand-up window (0.30 s default)

After a walk or clip hands off, `StandingCtrl` eases the commanded feet into the
quiet rest over `STAND_SETTLE` seconds (`smoothstep01(t / settle)`, so it is purely a
time base — same target, faster or slower). It is also how long you must wait before a
**re-pressed mocap clip** starts from the same stance; a press inside it begins
part-way up, which shifts the release hand and therefore the throw.

Measured (`STAND_SETTLE` vs default; pitch twice, hip-relative |Δ| px; then a walk
stop, peak hip vertical speed):

| `STAND_SETTLE` | repeat | feet | stop peak \|P3vy\| |
| --- | --- | --- | --- |
| 0.10 | chest 1.48 | 2.20 | 71.6 px/s (pop) |
| **0.15** | **1.08** | **1.60** | **38.6** |
| 0.30 | 1.32 | 5.46 | 15.8 |

0.15 s is the floor: it halves the wait for a repeatable clip while staying under the
~40 px/s line the original window was tuned to. Try it:

```bash
tools/physics-qa/run_throw_scene.sh my_test WIN_HIDDEN=1 STAND_SETTLE=0.15
```

The per-particle repeat comparison is [`play_repeat.py`](play_repeat.py):
`python3 tools/physics-qa/play_repeat.py tmp/walker_qa/<run>.csv`.

## Telemetry columns

`walker_control/src/telemetry.rs` is the single owner of the header. It exports
44 scalars plus the measured particles the observer actually carries:

```
t, cmd_vx, v_filt, v_des, gait_l, gait_r, meas_theta,
tP3{x,y,vx,ax}, tP40{x,y,vx,vy,ax,ay}, tP41{...},
tPLLL{...}, tPRLL{...}, mode, grounded,
planL{x,y}, planR{x,y}, ang_mom, omega_com
P3{x,y,vx,vy}  P40{x,y}  P41{x,y}  PRLL{x,y,vx,vy}  PLLL{x,y,vx,vy}
```

Always-zero legacy columns were removed rather than exported as zeros: the
harness playhead/classifier block, the loop-3/DCM internals, `vphase`,
`ext_pin`, the rest basis, the upper-body particles (`P0`,`P1`,`P2`,`P10`,
`P13`,`PH`,`PLLA`,`PRLA`) and the knee velocities.
