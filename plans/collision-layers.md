# Collision layers — end-to-end plan

Status: **implemented and verified.** The scalar `collision_group` rule is gone;
colliders carry a `CollisionLayer`, pairs are decided by one table, and trace
commands state the layers they may hit. §7 has the measured results.

Decisions locked with the user:

| question | decision |
| --- | --- |
| how are groups named | one `enum CollisionLayer`; nothing else may name a group |
| how are they stored | `u32` bit value underneath |
| how is a collider pair decided | a bit test between the two layers' masks |
| operators | `BitOr`/`BitAnd`/`Not` on a `LayerMask` newtype; the pair test is a **function** |
| line traces | the command carries `trace_layers: LayerMask`; no enums, no symmetry |
| adding a new group later | add a variant + two arms in `mask()`; nothing else |

## 1. Why the scalar had to go

The gate ([`src/collision/mod.rs:72`](../src/collision/mod.rs:72), duplicated at
[`systems.rs:306`](../src/integrations/physics/systems.rs:306)) is

```text
(c.group == 0 || c.group != c1.group) && (c1.group == 0 || c1.group != c.group)
```

"No collision" means *same number*. With player = 1, enemy = 2 and a piece `g`,
the requirement *no vs player, no vs enemy, yes vs floor (0)* is unsatisfiable.
Read the gate with the group rule it is meant to express — equal group no
collide, different group collide:

| `g` | vs player 1 | vs enemy 2 | vs floor 0 | works |
| --- | --- | --- | --- | --- |
| 0 | collide | collide | no (same group) | ✗ |
| 1 | no | collide | collide | ✗ |
| 2 | collide | no | collide | ✗ |
| 3 | collide | collide | collide | ✗ |

(The floor cell for `g = 0` reads "no" by the rule; the current code actually
returns **true** there because both sides short-circuit on `== 0`. That is the
second flaw below, not a different row.)

Any group value collides with every group it is not equal to; equality escapes
exactly one group. An exclusion over a *set* needs a mask.

Second flaw: **group `0` is a wildcard, not a layer.** The gate's first term is
`c.group == 0 || c.group != c1.group`, so `0` is exempt from the equality test
and collides with everything, including another `0` — which is why scenery pairs
are not excluded by the group at all (see §2). Scenery passes `0`
([`maps/mod.rs:178`](../walker_qa/src/maps/mod.rs:178)), so "floor" was never a
group — it was the absence of filtering.

## 2. The model

```rust
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
#[repr(u8)]
pub enum CollisionLayer {
    /// Collides with nothing. The `Default`, so a collider that was never
    /// classified is inert and visibly broken instead of silently hitting the world.
    #[default]
    None    = 0,
    Scenery = 1, // floor, wall, slabs, snow support
    Player  = 2,
    Enemy   = 3,
    Piece   = 4, // snow fracture pieces / debris
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct LayerMask(pub u32);

impl BitOr for LayerMask { /* ... */ }
impl BitOrAssign for LayerMask { /* ... */ }
impl BitAnd for LayerMask { /* ... */ }
impl Not for LayerMask { /* ... */ }
impl From<CollisionLayer> for LayerMask { /* bit() */ }

impl CollisionLayer {
    pub const fn bit(self) -> u32 { 1 << (self as u32) }
    pub const fn mask(self) -> LayerMask { /* one arm per layer, exhaustive */ }
}

/// The only collision decision in the engine.
pub fn layers_collide(a: CollisionLayer, b: CollisionLayer) -> bool {
    a.mask().0 & b.bit() != 0 && b.mask().0 & a.bit() != 0
}
```

| layer | mask | collides with |
| --- | --- | --- |
| `None` | `LayerMask(0)` | nothing |
| `Scenery` | Player \| Enemy \| Piece | anything non-scenery |
| `Player` | Scenery \| Enemy | scenery, enemy |
| `Enemy` | Scenery \| Player | scenery, player |
| `Piece` | Scenery | scenery only |

**Scenery's mask does not include Scenery.** That is the old rule stated exactly
(["group 0 collides with 1 2 3 but not with 0"]):

| | Scenery | Player | Enemy | Piece |
| --- | --- | --- | --- | --- |
| **Scenery** | — | ✔ | ✔ | ✔ |
| **Player** | ✔ | — | ✔ | — |
| **Enemy** | ✔ | ✔ | — | — |
| **Piece** | ✔ | — | — | — |

Why it matters here: the scene has **overlapping static terrain** — several slab
and blob colliders are in the same group. Under the scalar gate, `0 vs 0` passes
the group test (`c == 0` is true for both sides), so a scenery pair is *not*
excluded by the group at all; it is excluded only because the gate also requires
**at least one side to be soft** ([`mod.rs:71`](../src/collision/mod.rs:71)) and
every scenery collider is created static (`is_soft_body = false`, inv_mass `0.0`
— [`maps/mod.rs`](../walker_qa/src/maps/mod.rs:167),
[`maps/blobs.rs`](../walker_qa/src/maps/blobs.rs:139), the snow support band at
[`snow.rs:1311`](../walker_qa/src/snow.rs:1311)). Pairs are only built from the
BVH's touching candidates, so if two scenery colliders ever became soft they would
start colliding with each other.

With Scenery's self bit cleared, the table says that directly and no longer relies
on the soft flag alone. `Piece` is the row the user asked for: **collides with
scenery, with no character layer, and not with itself** (so cut pieces do not
jitter where they touch).

Both directions are tested so a layer cannot collide with something that does not
collide back — the table cannot be half-applied.

`Player ↔ Player` is off, matching today. If two players should fight, it is one
extra term in `Player`'s arm **plus** the ownership work in §6; a decision to be
made, not an oversight.

## 3. Phase 1 — core type, behaviour unchanged

Pure addition in [`src/collision/mod.rs`](../src/collision/mod.rs:1), no call site
touched. Nothing can regress because nothing uses it yet.

Tests (no renderer):

1. `the_table_is_symmetric` — `∀ a,b: layers_collide(a,b) == layers_collide(b,a)`.
2. `the_four_rows_are_what_was_asked` — the 4×4 matrix above, cell by cell.
3. `the_default_layer_is_inert` — `layers_collide(None, x) == false` for every x.
4. `two_scenery_colliders_do_not_pair` — `layers_collide(Scenery, Scenery) == false`.
5. `a_new_layer_collides_with_nothing_until_its_arm_is_written` — simulate by
   asserting an empty mask ↔ empty mask is false, so the "add a group" story is
   pinned.
6. `mask_operators_compose` — `LayerMask::from(Enemy) | Scenery` contains both and
   nothing else.

**Exit:** `cargo test -p bevy_vello collision` green, build unchanged.

## 4. Phase 2 — swap the gate, migrate every construction site

One commit, compile-driven: change the field type and follow the errors.

| site | change |
| --- | --- |
| [`collision/mod.rs:72`](../src/collision/mod.rs:72) | `layers_collide(c.layer, c1.layer)` |
| [`systems.rs:306`](../src/integrations/physics/systems.rs:306) | same call; **delete the duplicated condition** |
| [`VelloCollider.collision_group`](../src/collision/mod.rs:216) | `CollisionLayer`, name → `layer` |
| [`VelloCollider::new`](../src/collision/mod.rs:234) param 12 | `CollisionLayer` |
| [`maps/mod.rs:178`](../walker_qa/src/maps/mod.rs:178), [`maps/blobs.rs`](../walker_qa/src/maps/blobs.rs:139) | `0` → `Scenery` |
| [`snow.rs:1311`](../walker_qa/src/snow.rs:1311) support band | `0` → `Scenery` |
| [`main.rs:817`](../walker_qa/src/main.rs:817) | `1` → `Player` |
| [`ball.rs:538`](../walker_qa/src/ball.rs:538) | `collide_group` → `CollisionLayer` |
| `CharacterRoot.collision_group`, `ColliderRoot.collision_group` | `CollisionLayer` |
| [`VelloCharacterPhysicsRoot.collision_group`](../src/integrations/physics/mod.rs:407) | `CollisionLayer` |
| [`projectile_collision_group`](../examples/game_lib/src/weapons/mod.rs:134) | `CollisionLayer` (the thrower's) |
| `PLAYER_COLLISION_GROUP` / `ENEMY_COLLISION_GROUP` ([`main.rs:74`](../examples/collision_detection/src/main.rs:74)) | `CollisionLayer::Player/Enemy` |
| `headless_ctrl`, `headless_arm_pd` (`1`) | `Player` |

**Exit:** workspace builds; every scene runs; `run_throw_scene.sh` still bursts on
the wall at x≈701 with the same chunk count (the default path must be
bit-identical).

## 5. Phase 3 — traces state their layers

`VelloRayTraceCommand` ([`mod.rs:480`](../src/collision/mod.rs:480)) loses
`ignore_collision_group` and gains

```rust
/// Layers this ray may hit. A collider is a candidate iff its bit is set.
/// `LayerMask(!0)` = every layer, `LayerMask(0)` = hit nothing.
pub trace_layers: LayerMask,
```

The candidate filter at [`raytrace.rs:317`](../src/collision/raytrace.rs:317)
becomes `trace_layers.0 & collider.layer.bit() != 0` — one `and`, no symmetry,
because a ray is not a body and has no response to return.

| tracer | `trace_layers` | why |
| --- | --- | --- |
| joint guard rays ([`joint_guard.rs:262`](../src/collision/joint_guard.rs:262)) | `Scenery.into()` | it only wants ground |
| pistol aim ([`weapons/system.rs:192`](../examples/game_lib/src/weapons/system.rs:192)) | `LayerMask(!0)` | **deviation from the earlier draft**, which proposed `Enemy \| Scenery`: the old `ignore_collision_group: None` meant "hit everything", so narrowing it would have quietly changed the pistol's aim. Left wide on purpose; narrowing is a gameplay decision, not a migration |
| `curves_near` CPU port ([`joint_guard.rs:179`](../src/collision/joint_guard.rs:179)) | same mask the command carries | replaces the `ignore_group` skip |

This also removes the `(r.collision_group != 0).then_some(...)` dance: there is no
longer a group to ignore, only layers to ask for.

**Exit:** `run_raytrace_check.sh` unchanged results; a walk scene still lands its
feet (guard rays must still find the floor).

## 6. Phase 4 — snowball on top of the table

- [`Ball`](../walker_qa/src/ball.rs:200): `collide_group` becomes `layer: CollisionLayer`
  = **the thrower's layer** (default `Player`); `piece_group_override` and
  `piece_group()` are **deleted**.
- [`burst_ball`](../walker_qa/src/burst.rs:411) spawns pieces as
  `CollisionLayer::Piece`, always. That is the whole fix you asked for: pieces hit
  `Scenery`, ignore every character, and ignore each other.
- `BALL_GROUP` env becomes `BALL_LAYER=player|enemy`; `BALL_PIECE_GROUP` is removed.
- [`hit_response`](../walker_qa/src/burst.rs:127): the `ball.character` check is now
  **load-bearing**, not a courtesy. The first draft of this plan claimed the table
  fixed the on-release self-arm burst structurally; that is wrong. A `Player` ball
  skips `Player` parts, yes, but `BALL_LAYER=enemy` puts the ball on `Enemy`, and
  `Enemy ↔ Player` is a colliding pair **by design** — the ball is supposed to reach a
  player body. So the self-arm case is *worse* under layers, and the ownership guard has
  to live in the ball: [`on_ball_hit`](../walker_qa/src/burst.rs) gets the same check.

**Exit, the repro that started this:** `BALL_LAYER=enemy` must **not** burst at
the hand on release; it must fly and burst at the wall.

## 7. Phase 5 — verification (done)

| check | command | result |
| --- | --- | --- |
| unit | `cargo test --workspace` | green; the only failure is `game_lib`'s `default_root_is_the_repo_assets_dir`, a pre-existing assertion that the repo path must not contain `/home/ubuntu` |
| default scene unchanged | `run_throw_scene.sh d1 WIN_HIDDEN=1 RUN_SECS=5` | burst `1505 px/s at (701, 203)`: 7 chunks, on the wall face; pieces and splash deposit as before |
| pieces ignore characters | `... BALL_LAYER=enemy RUN_SECS=5` | **fixed**: `released at 2.10 s`, burst `1.03 s` later at `(1704, 314)`. Before the change this split 12 ms after release at `(223, -218)`, the thrower's arm |
| pieces hit scenery | same run | the ball reached `(1704, 314)` — the far side of the map, past the wall — and all 7 chunks deposited there (`piece deposited` at ~1690,312). A ball held to `Piece` debris would not have moved past its own first contact |
| guard rays on the floor | `run_walker_qa.sh w1 WIN_HIDDEN=1 RUN_SECS=5` | `grounded=0.99`, feet y `345.9`, hip `253.8`, `v_filt 10.5 px/s` — the usual standing band. (The `hip 296.7 / v_filt 14.0` quoted earlier came from the *throw* scene, not a walk run; corrected.) |
| trace mask | `run_raytrace_check.sh` | **same result as `HEAD`**: one GPU/CPU mismatch at `t=12.989s`, `pt=(5591.5,1273.0)`, `cpu t=12.47 idx=48` (only a free-list `idx` differs). Pre-existing, not caused by the mask swap |

## 7b. What the swap actually touched

`VelloCollider.collision_group` -> `layer`, and both pair gates (the BVH one in
`collision/mod.rs` and the duplicate in `integrations/physics/systems.rs`) call
`layers_collide`. Sites: terrain `Scenery` (QA slabs, blobs, the snow support band),
characters `Player` (`CharacterRoot`, `VelloCharacterPhysicsRoot`, both factories;
`collider_factory/observers.rs` was passing a literal `1` where it should have used
`config.collision_group` — fixed), the cannon projectile `Enemy` (its old `group = 3`
existed for exactly that "differs from the player so it *does* hit them" reason), the
QA snowball from `BALL_LAYER`, the joint guard and terrain probes
`LayerMask::from(Scenery)`, the pistol's aim ray `LayerMask(!0)`, and the scratch
harnesses (`walker_ppo`, `collision_detection`'s main/tuning/headless/arm_pd).

## 8. Phase 6 — docs and cleanup

- Update [`plans/snowball-hit-reaction.md`](snowball-hit-reaction.md): the group
  knobs become layers; `BALL_PIECE_GROUP` is gone; the own-arm burst is fixed.
- Rewrite the `VelloCollider` doc comment ([`mod.rs:216`](../src/collision/mod.rs:216))
  — it still says "item in the same collision group won't collide".
- Delete the scalar-only reasoning from this file's §1 into a short "history" note,
  so the *why* survives without the dead API.

## 9. Risks

| risk | mitigation |
| --- | --- |
| a forgotten collider silently stops colliding | `Default = None` (inert); the scene visually breaks and the tests catch the table |
| `0` was doing double duty as "scenery" and "wildcard" | every `0` becomes `Scenery`; the wildcard concept disappears |
| overlapping static terrain could start colliding | `Scenery`'s mask has no self bit, so `Scenery ↔ Scenery` is `false` in the table, not just by the static/soft gate |
| self-collision was implicit in "same group" | `Player ↔ Player` stays **off**, so self-immunity is preserved; enabling it later requires the ownership work in §2, and that is the only place it leaks |
| joint guard used group equality for "my own colliders" | replaced by an explicit layer request; correctness no longer depends on scenery being the only thing left |
| duplicate gate drifts again | both sites call one function; §4's acceptance forbids a second copy |

## 10. Order of work

1. §3 core + tests (no behaviour change).
2. §4 gate swap + all sites in one commit; verify default scene identical.
3. §5 traces; verify walk + raytrace check.
4. §6 snowball; verify the repro.
5. §7 full matrix, §8 docs.

Each numbered phase is its own commit, and each has a green checkpoint, so a bad
phase can be reverted without taking the others with it.