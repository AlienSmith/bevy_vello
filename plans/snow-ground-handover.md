# Handover: ground colliders, guard anchors, and where this stalled

Status: **closed 2026-12-21** — (d) and (c) implemented and committed, and the constructed trigger
built; the A/B it was for says *both arms clean*, and §8.1's own reasoning explains why (a) makes
the kneel unreachable regardless of (d)/(c), so acceptance rests on structure + no-regression, not
on a kneel delta. Commits: `4158e68` (walker_snow ground blocks + tests), `41ab362` (collision::curve,
GroundRegistry, AnchorRef re-resolution + tests), `7c45d61` (QA wiring: blocks replace slabs/bands,
per-dirty rebuild, SNOW_BOUNDS → ±2400, ground visual, registry filled), `fe9bc35` + `407ecb5`
(SNOW_TRIGGER deposit/dig). Numbers: `tools/physics-qa/README.md`, "Constructed rebuild under a
loaded foot". Engine tree (`study_vello`/`upright-couple`) needed no change for (d)/(c) — (a) was
already committed there.

Originally: in progress · Area: `walker_snow` ground generation ↔ `bevy_vello` joint guard ↔ `walker_qa` snow wiring
Branches: `bevy_vello` on `fixed-stride-length-walk`, engine `study_vello` on `upright-couple` (path dependency, so both trees must be committed separately)

## 0. The literal stuck point

Steps (a) and (b) are committed and measured. Step (d) is **designed and unwritten**: the last
three turns each ended with a sentence announcing a tool call — "writing the generator", "let me
write `ground.rs` now" — instead of the call itself. No file was created. If this is resumed by
someone else, the design in §4 is complete enough to write directly; nothing needs re-deriving.

## 1. The defect this is all for

Intermittently, with the snow layer on, a foot goes ~40 px through the floor and the character
stands on its knee particle permanently. Three causes stack, and all three were confirmed in code:

1. **Limbo.** `soft_body_connection.rs:206` exempted a joint from the soft-collision transmission
   on the *static* rig flag `Particle::contact_guarded`, while arming is one-shot per frame. A frame
   the game left a guarded joint unarmed had no ground response at all. The engine documented this
   as intended ("unarmed guarded joints have no ground resolution … the game must keep arming
   them"), which made the joint hostage to an acquisition that never fails. It does fail.
2. **Two overlapping collider families.** Terrain slabs (top y=312, 40 px thick, 600 px chunks) and
   snow support bands (50 px arc-length chunks, skirting `BAND_BELOW=40` px deliberately *into* the
   ground — see the comment at `snow.rs:95`). A deposit despawned and respawned **all** bands.
3. **A stale outside anchor.** `GuardState.outside` is a raw world point (hit + normal·standoff).
   Just outside one band is comfortably inside the slab below it, so the outside ray reports the
   wrong face, acquisition is rejected at `joint_guard.rs:403` once the hit is deeper than
   `guard_pin_band() + CCD_MARGIN` ≈ 9 px — and (1) made that rejection unbounded.

Why it is permanent rather than self-healing: the collider path at depth resolves against the
**far** face. A guard-off standing run sank the foot from −3 px to **+48.6 px in 33 ticks and held
it there ±0.5 px for 250 ticks** (`tmp/walker_qa/goff_run.csv`); +48.6 ≈ the 40 px slab thickness,
i.e. resting on the underside. Nothing recovers a deep particle: the guard refuses past ~9 px by
design, and the contact pushes the wrong way. So the fix is prevention, not rescue.

## 2. Committed, with numbers

| commit | what |
| --- | --- |
| `e171f6bf` (engine) | exempt a guarded joint from collision **only while armed**; the armed set is already keyed by `JointContactConstraint.joint` |
| `8e46c17` | guard-miss accounting: `JointGuardState::misses`, `miss_reason`, `warn!` on the first three and every thirtieth |
| `444f82f` | particle effects integrate in `FixedUpdate` on `Time<Fixed>` from one seeded stream (`PARTICLE_SEED`), not the render clock |
| `4d4c626` | `run_kneel_lottery.sh` + what it measured |
| `349e408` | `walker_snow`: `GroundOp` (Deposit/Dig/Compact) + `Snow::apply_ops -> Applied { outcomes, dirty, support_moved }` |
| `7fd1cb5` | `walker_qa`: one apply point, first in `FixedUpdate`; both dirty flags and `last_ball` deleted |
| `6264f97` | docs for the above |

Measured:

- Turn penetration (`run_turn_penetration.sh SWEEP="80 120 160"`): **1.9 / 5.4 / 6.3 px → −0.1 / 0.2 /
  2.7 px**; hip max at 120 **282.8 → 254.4**. Baseline re-verified by stashing the engine change.
- Jump (`run_jump_during_walk.sh SCRIPT=plans/jump_during_walk_script.json`): one real flight + eight
  0.14–0.42 s blips, `grounded` 0.596 → **two clean full flights, `grounded` 0.756**. The released
  takeoff foot colliding during the extension window is what the second jump needed.
- Kneel lottery, throw scene, seeds 1..6: **0/6 with and without the gate**. With: deepest foot
  0.6–1.6 px *above* y=312, 2–3 misses/run. Without: +3.6 to +4.3 px below, 30 misses/run. Every
  miss was `plane-reject` at 0.1–2.1 px; **no `far-from-plane`**, the deep signature, in either arm.
- Step (b) A/B: throw scene deposits **464 px² in 24 log lines both ways**; `SNOW_LAYER=60` walk
  feet 309 / hip 204 / grounded 0.961 (documented 303 / 209 / 0.96); 1030 press batches, all
  reporting "held (no collider rebuild)". The budget prints 457 px² where it printed 458 — the
  burst measures the ball's live outline and a landing now moves the field one tick later.

## 3. Where the programme stands

Agreed order, and it is dependency order, not preference: **(a) → (b) → (d) → (c)**.

- **(a) done.** It was a bug, introduced 2026-12-07 (`ebb3926f` added the static-flag skip) against
  the jump release that expects the fallback (`9bbc55c`, 2026-12-08, whose comment says "behave as
  unguarded"). It turned out to improve the turn and jump scenes measurably, not merely guard them.
- **(b) done.** Nothing outside `snow::apply_ground_changes` writes a cell. Dirtiness is the return
  value `Applied`, consumed in the same system; `rebuild_view` is no longer a system. `compact_feet`
  can no longer match last tick's contact batch against a collider list rebuilt this tick.
- **(d) not started** — §4.
- **(c) blocked on (d)** — an anchor needs an id space to point into, and (d) creates it.

## 4. Step (d): design settled, code absent

Read `support.rs`, `fit.rs`, `terrain.rs` and the QA constants first; the design fell out of them:

- `terrain::surface_samples` (terrain.rs:137) emits **one open polyline, x strictly increasing**,
  `n+1` samples at `OUTLINE_STEP`. So a fixed **column** cut yields exactly one run per block.
- `fit::open` (fit.rs:12) returns **exactly `points.len() - 1` quads** — it never merges collinear
  points. So sample count fixed ⇒ quad count fixed ⇒ `(block, quad)` is a stable curve id.
- `support::chunks` cuts every `SUPPORT_CHUNK_LEN=50` px of **arc length** (support.rs:73). Snow adds
  arc length, so the cut positions move. That is the whole reason ids are unstable today.

To write:

1. `walker_snow/src/ground.rs`: `GroundBlock { index, min_x, max_x, points, quads, bounds, max_depth }`,
   `blocks_in(snow, rect, block_cols)`, `blocks(snow, block_cols)`, plus `Snow::ground_blocks`.
   Cut at `origin + i·block_cols·cell`, half-open but **sharing the boundary sample** with the next
   block so adjacent bands meet exactly (a 2 px gap between closed bands is bridgeable by contact
   but not by a ray).
2. Displace **only** `floor_like` samples by `march(p, n).compressed`; leave vertical faces at their
   terrain position — a riser is part of the ground shape, not something to be lifted sideways.
3. **No `usable()` filter.** Bare ground is still ground: a block with no snow is exactly the terrain
   surface, and the block always exists so the map has one collider family.
4. QA: spawn one closed band per block (surface + skirt below the block's lowest point), keep a
   `index → Entity` table, and respawn only blocks whose x-range overlaps `Applied::dirty` — the
   union the ops already report and nothing consumes yet.
5. QA: the snow maps stop calling `spawn_floor`.

**Block width.** `GROUND_BLOCK_COLS = 10` (100 px at 10 px cells) → 48 blocks over the floor vs
today's 48 bands + 8 slabs = 56 paths, and total path bbox roughly a third of today's. Owner's
instruction: "I don't really care about the size as long as its not too large" — so pick from the
tile budget and measure, don't ask.

### The one open decision in (d)

`SNOW_BOUNDS` is x ∈ [−1200, 1200] (snow.rs:77) but the floor is x ∈ [−2400, 2400]
(`FLOOR_HALF_LEN=2400`, eight 600 px slabs). If bands replace slabs and the grid stays at ±1200, the
walkable world **shrinks by half** — and the jump scene already reaches x≈1908, so it would run out
of ground mid-run. So the grid must widen to the floor extent, which doubles the cells (240×34 →
480×34) and with them the scan timings `KNOWN_LIMITS.md` records for the 2400 px map (bulk contour
124 µs, partial 18 µs, support 52 µs — so ~200 µs becoming ~400 µs per full pass). That cost is
irrelevant once passes are per-block, which is the point of making them per-block.

The raytrace budget is the constraint to check, not assume — it is already over today. Both the throw
scene (`rp7`: 55 paths / 43147 tiles; `gate_s1`: 56 / 43290) and the `SNOW_LAYER=60` game run (`walkb`:
59 / 43290) log `[raytrace] WARNING: raytrace tile budget risk: … (> 40000); wide colliders + many rays
can drop paths (chunk large colliders)`. Widening the grid with 100 px blocks must land **under** those
numbers, and `run_raytrace_check.sh` is the instrument. If it doesn't, narrow the blocks rather than
keeping slabs — a slab/band seam is exactly the geometry that broke the anchor.

## 5. Step (c): what is known already

- Store `anchor: Option<AnchorRef { block, seq, t, standoff, last }>` in `GuardState`
  (joint_guard.rs:231-245, which today holds only `prev` and `outside`).
- Write it from the (quad, t) `resolve_hit_plane` already computes (joint_guard.rs:536-564). Do **not**
  use the raytrace `cubic_index`: it is documented unreliable at joint_guard.rs:522-526 and the guard
  already ignores it, locating the segment by nearest point instead.
- Re-resolve every tick before emitting the outside ray: `(block, seq, t)` → point + outward normal,
  `outside = point + normal·standoff`.
- **No CPU evaluator returning (point, normal) from (curve, t) exists** in `vello_physics`; `get_t`
  (utility.rs:88) returns position only. Promote `quads_of` / `quad_nearest_t` / the eval+tangent from
  `joint_guard.rs` into a shared module and add the normal — that is the one piece to write rather
  than find.
- The registry (`block index → entity, path`) must live in `bevy_vello` with `walker_qa` filling it,
  so the engine does not depend on the game.
- Fallback when a block has no entity: use `last` for one frame, drop the anchor, re-acquire fresh.

## 6. The problem that blocks *acceptance*, not implementation

**The kneel does not reproduce, and I made it stop reproducing.** The earlier ~2-in-6 rate came from
splash/burst particles advancing on the render clock, so which tick the whole-map rebuild landed on
varied run to run. Pinning that clock (`444f82f`) removed the variation — and with it the repro.
`PARTICLE_SEED` only reaches the splash stream; the burst's fracture and `landing_salt` are already
deterministic, so lottery tickets 1..6 currently differ in nothing measurable.

Consequence: "kneel lottery 0/6" is **not evidence** for (d) or (c) — it passes before and after.
The replacement instrument is a *constructed* trigger, which step (b) makes possible on purpose: a
scene that queues a landing under a loaded stance foot and knows it will be applied — and rebuild the
bands — at a fixed, enumerable moment of the tick. Build that before (d)'s first commit, or (d) and
(c) will be judged on numbers that cannot move.

Two smaller ones:

- The auto game run walks to x≈2566 and **falls off the end of the floor at ~42 s** (same tick and
  depth before and after (b), so not a regression). Any headless acceptance run past ~40 s is
  measuring a character in freefall: shorten `RUN_SECS` for the game scene or bound the walk.
- `tools/physics-qa/README.md` documents the lottery and these caveats; the numbers in §2 are in it
  too, so a green run is not over-read.

## 7. Decisions already taken — do not re-litigate

- The limbo fix is its own commit, first. Done.
- **No deep-penetration repair.** Owner's position: with (a)+(b)+(d)+(c) right, and the guard always on
  except for the jump, deep penetration should not occur. The miss counter is the instrumentation that
  tests that claim; nothing rescues a particle past ~9 px.
- One collider set generated from cells (not two families with shared columns). Terrain cells are
  fixed and never modified — that is *why* a fixed curve count is exact rather than approximate.
- `GroundOp` and batch application live in `walker_snow`; queue order, not canonical order.
- Commit after each verified step; commit messages end with the Claude Code attribution line; never
  leave a stray game window (`WIN_HIDDEN=1` on every QA run).

## 8. Next actions, in order

1. `tools/physics-qa/`: constructed-trigger scene — deposit under a loaded stance foot at a fixed tick;
   confirm it produces the deep state on the **pre-(d)** tree. This is the only way the next two steps
   get measured rather than admired.
2. Write `walker_snow/src/ground.rs` per §4 with the tests named there: block set and per-block quad
   count unchanged across deposit / dig / press; surface == bare terrain where depth is 0; `blocks_in`
   returns a subset whose indices intersect the rect.
3. Wire the QA scene: block table, per-block rebuild from `Applied::dirty`, no `spawn_floor` on snow
   maps, widen `SNOW_BOUNDS` to the floor; then `run_raytrace_check.sh` and the tile estimate.
4. Step (c) on top of the id space.
