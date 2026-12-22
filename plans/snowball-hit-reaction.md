# The snowball: one throwable, a per-thrower layer, and a hit override

Status: **consolidated, and on the collision-layer system.** The separate
`walker_qa/src/projectile.rs` QA launcher has been deleted. There is now **one**
snowball — the game's [`Ball`](../walker_qa/src/ball.rs) — and the two things it needed
for throwing at a character live on that ball itself:

- a **collision layer** for the ball (its thrower's) and a fixed one for its fracture
  pieces, and
- a **[`CollisionOverride`](../src/collision/mod.rs:304)** written when the ball hits a
  character part, so a hit reads harder than pure physics.

That is the whole model. Nothing is coupled to other weapons; the only engine types
involved are `CollisionLayer` and `CollisionOverride`. The layer table itself is
[`plans/collision-layers.md`](collision-layers.md).

## One snowball, layers decided per body

The engine's gate is one predicate ([`src/collision/mod.rs`](../src/collision/mod.rs:137)),
`layers_collide(a, b)`: both sides' tables must admit the other. The layers come from a
fixed enum, so "who may hit whom" is a table lookup, not a number comparison:

| body | layer | who it collides with |
| --- | --- | --- |
| floor / wall / slabs | `Scenery` | `Player`, `Enemy`, `Piece` — **not** other scenery |
| the thrower's own parts | `Player` | `Scenery`, `Enemy` |
| any other character | `Enemy` | `Scenery`, `Player` |
| a snowball thrown by the player | **the thrower's** layer (`Player`) | `Scenery`, `Enemy` — never its own hand/body |
| the ball's fracture pieces | `Piece`, **always** | `Scenery` only — no character, no other piece |

The ball carries the **thrower's** layer, not the target's. That is the point: a
`Player` ball collides with `Enemy` and `Scenery` but not `Player`, so it skips the
person who threw it and can hit everyone else. An enemy throwing sets `BALL_LAYER=enemy`
and gets the mirror image. One projectile type; only the layer changes.

Pieces are the one case the old scalar *could not express*. `Piece → Scenery` only means
a chunk bounces off the floor and the wall, and never shoves the body the ball just hit,
the thrower, or another chunk. `burst_ball` therefore spawns them with the literal
`CollisionLayer::Piece`; there is no per-ball piece layer to get wrong.

### Knobs (on [`Ball`](../walker_qa/src/ball.rs))

```text
BALL_LAYER=player|enemy  # the thrower's layer for the snowball      (default player)
BALL_HIT_FORCE=<s>       # CollisionOverride velocity_scale on a character hit (default 1.0)
```

`BALL_LAYER=player` keeps today's behaviour: the walker in this scene is `Player`, and a
`Player` ball does not collide with `Player` parts, so it never fights the hand. A
thrower in the other role sets `BALL_LAYER=enemy`: the ball is then `Enemy`, which
*collides* with `Player`, so it can reach a player body.

Note the consequence for the thrower's own arm: unlike the scalar rule, "the ball is not
on my layer" is no longer self-immunity (`Enemy ↔ Player` is a colliding pair). The
ownership guards in [`burst::hit_response`](../walker_qa/src/burst.rs:127) and
[`burst::on_ball_hit`](../walker_qa/src/burst.rs) compare `Connectivity.character` to
`ball.character` for exactly that reason.

## The hit response: a plain `CollisionOverride`

[`burst::on_hit_character`](../walker_qa/src/burst.rs:115) is an observer installed on
every spawned snowball. On a collision:

1. if `BALL_HIT_FORCE == 1.0`, return (no batch write — pure physics);
2. if the other entity has no [`Connectivity`](../examples/game_lib/src/character_factory/mod.rs)
   it is ground/wall/snow — return, untouched;
3. otherwise write the struck side's slot:

```rust
CollisionOverride {
    explosion_impulse: None,          // no synthesised kick
    velocity_scale: Some(hit_force),  // scale the momentum the throw carries
    inv_mass_scale: Some(1.0),        // real mass on both sides
    minimum_separation_speed: None,
}
```

The batch entry is consumed by
[`make_collision_constraints`](../src/integrations/physics/systems.rs:163) on the next
tick, so the body's half of the constraint picks up the scale. Because it scales
existing momentum rather than injecting an absolute impulse, a slow graze stays a graze
and a fast throw lands heavier.

No mass changes, no explosion hack, and no dependency on any weapon component.

## Measured on the old QA launcher (kept for reference)

Before consolidation a standalone launcher (group `2`, spawned off the body) produced
the numbers below. They characterise the *physics* and still apply to the same mass and
speed; the launcher itself is gone.

Struck-part peak on a chest hit at 955 px/s, by inverse mass:

| inv_mass | mass | part | peak |
| --- | --- | --- | --- |
| 5.0 (engine default) | 0.20 | S1 chest | 2.32 px |
| 1.0 | 1.00 | RUA upper arm | 3.16 px |
| 0.5 | 2.00 | LUA upper arm | 4.11 px |

Whole-body: the chest moves ~2.3 px, but the light hand/arm (`LLA`, inv_mass 10)
swings ~4.4 px and the average part ~1.4 px — the hit ripples into the limbs.

`2–4` is the intended game-feel band (reads clearly without the body flying apart),
but it has **not** been measured against the current code. The 1.0/4.0 rows that used
to sit here came from the deleted launcher's *different* convention
(`inv_mass_scale = 1/s`, `velocity_scale = s`); today's code is velocity-only. Treat
the band as a hypothesis until re-measured on another character.

## The override is unexercised in this scene, by design

`on_hit_character` only fires for a part owned by a **different** character, and this
QA scene spawns one walker, so a headless run with `BALL_LAYER=enemy BALL_HIT_FORCE=3`
logs the override **zero** times — correct, not a bug: the only body the ball can reach
is its own thrower's.

There is no second character asset, and none is needed: `Player` and `Enemy` are the
**same rig**, spawned twice with a different `CharacterRoot.collision_group` (and the
ball matching its thrower's with `BALL_LAYER`). That is the whole point of the layer
living on the root rather than on the asset.

That is also the run that used to expose a real bug. Under the scalar rule a "different
group" ball *was* the thrower's-arm case: it hit the throwing arm on release and split
12 ms later, in empty air, at `(223, -218)` with the hand at ~1461 px/s. On layers the
scene is worse, not better — `Enemy ↔ Player` is a colliding pair by design — so the
ownership guard has to live in the ball, not in the layer table. `on_ball_hit` now
skips any part whose `Connectivity.character` is `ball.character`, and the same run
travels ~1 s and bursts on real geometry instead.

To see the override work end-to-end the scene needs a second *instance* of the same
rig with the other layer (parts carrying a different `Connectivity.character`). Until
then the rule is covered by unit tests
([`hit_response`](../walker_qa/src/burst.rs:127)): released + other character +
force ≠ 1 ⇒ `Some(force)`; held, own arm, no owner, force 1 ⇒ `None`.

## Burst on impact

`BALL_BURST=1` splits the ball into fracture pieces on its first hard hit after
release, using the ball's live deformed outline
([`VelloConstraintWorld::fine_info`](../src/integrations/physics/mod.rs)) and the exact
Voronoi cut in [`walker_fracture::plan`](../walker_fracture/src/lib.rs:365). Pieces are
spawned by [`burst_ball`](../walker_qa/src/burst.rs) on the literal
`CollisionLayer::Piece`, so a burst on a character cannot shove that character: chunks
only pair with `Scenery`. Each piece deposits its share of the ball's snow on its first
static contact ([`on_piece_hit`](../walker_qa/src/burst.rs:563)).

The burst trigger also refuses the thrower's own parts. Without that, a `Released` ball
whose contact is still the follow-through arm — hand speed at release is ~1400 px/s,
well over the 350 px/s split threshold — splits ~12 ms after it leaves the hand, in
empty air. The layer system cannot prevent this (`Player` ball vs `Enemy` layer *should*
collide), so the guard is ownership-based.

## Does the despawn-at-N kill the N+1 constraint? No.

Traced through the physics schedule ([`plugin.rs`](../src/integrations/physics/plugin.rs)):

- **N FixedUpdate** `run_gpu_collision` (step 9) clears the batch and appends the
  ball↔part entry with inv_mass/velocity/points/normals snapshotted.
- **N PostUpdate** the observer fires; a burst may despawn the ball (deferred).
- **N+1 FixedUpdate** `make_collision_constraints` (step 1, *before* step 9 clears the
  batch) reads the still-present N entry. Each side is created independently, gated on
  `query.get(entity)`; the body side is alive and soft, so its constraint is created.

The body impulse is not lost. The one-frame-late resolver is also the clean place to
scale the response — which is what `on_hit_character` does.

## Reproduce

```bash
# the snowball against a wall (existing scene; burst + snow)
tools/physics-qa/run_throw_scene.sh --visible

# an "enemy" ball: Enemy layer, so it may hit a Player body.
# It must still NOT burst on its own thrower's arm.
tools/physics-qa/run_throw_scene.sh self WIN_HIDDEN=1 BALL_LAYER=enemy BALL_HIT_FORCE=3
```

## Limits / open items

- The QA launcher's per-part hit telemetry (struck-part peak, whole-body mean/max) was
  removed with `projectile.rs`. If per-part reaction numbers are wanted again, the
  clean home is a small QA observer on the ball, not a second snowball.
- The swing `hit_force` default of `1.0` means no batch writes at all, so existing
  scenes are bit-identical to before.