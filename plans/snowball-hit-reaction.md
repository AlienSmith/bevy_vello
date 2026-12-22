# The snowball: one throwable, configurable groups, and a hit override

Status: **consolidated.** The separate `walker_qa/src/projectile.rs` QA launcher has
been deleted. There is now **one** snowball — the game's [`Ball`](../walker_qa/src/ball.rs)
— and the two things it needed for throwing at a character live on that ball itself:

- **configurable collision groups** for the ball and for its fracture pieces, and
- a **[`CollisionOverride`](../src/collision/mod.rs:118)** written when the ball hits a
  character part, so a hit reads harder than pure physics.

That is the whole model. Nothing is coupled to other weapons; the only engine types
involved are `collision_group` and `CollisionOverride`.

## One snowball, groups decided per body

The engine's gate is a single comparison
([`src/collision/mod.rs`](../src/collision/mod.rs:216)):

```text
c.collision_group == 0 || c.collision_group != c1.collision_group
```

Same **non-zero** group never collides. So "who may hit whom" is carried entirely by
each body's group number — there is no wall-vs-character branch anywhere:

| body | group | who it can hit |
| --- | --- | --- |
| the thrower's own parts | `1` | anything `≠ 1`, plus walls (`≠ 0` always) |
| a snowball thrown by it | **the thrower's** group (`1` here) | everyone **else**, plus walls — never its own hand or body |
| its fracture pieces | `BALL_PIECE_GROUP` (default = the ball's group) | whatever the ball could |

The ball carries the **thrower's** group, not the target's — the same rule the pistol
bullet uses (`projectile_collision_group: collision_group`, "consistent with the user",
[`weapons/mod.rs`](../examples/game_lib/src/weapons/mod.rs:134)). Same non-zero group ⇒
no collision, so a ball in the thrower's group skips the thrower and hits everyone else.
With a player at group `1` and an enemy at group `2`: the player's ball is group `1` ⇒
hits the enemy and the wall, not the player; the enemy's ball is group `2` ⇒ hits the
player and the wall, not the enemy. One projectile type; only the group number changes.

That is why the default `BALL_GROUP=1` already gives "player throws at enemy and wall":
in this scene the walker *is* group `1`.

### Knobs (on [`Ball`](../walker_qa/src/ball.rs:200))

```text
BALL_GROUP=<n>           # collision group of the thrown snowball   (default 1)
BALL_PIECE_GROUP=<n>     # collision group of its fracture pieces   (default = BALL_GROUP)
BALL_HIT_FORCE=<s>       # CollisionOverride velocity_scale on a character hit (default 1.0)
```

`BALL_GROUP=1` keeps today's behaviour exactly: the ball shares the thrower's group so
it does not fight the hand and cannot hit the thrower. A thrower in another group sets
`BALL_GROUP` to **its own** group (e.g. an enemy at group `2` sets `BALL_GROUP=2`): the
ball then skips that thrower and can reach a group-`1` player.

Pieces default to the ball's own group, so they are the same snow with the same
contacts — they never shove the body the ball just hit, and they never shove the
thrower. [`burst_ball`](../walker_qa/src/burst.rs:255) uses `ball.piece_group` instead
of a literal `1`.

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
workspace has one character (the walker). A headless run with `BALL_GROUP=2
BALL_HIT_FORCE=3` therefore logs the override **zero** times — and that is correct, not
a bug: the log shows why.

```text
ball: attached to PRLA + P13 (arm 56 px)
ball: released at clip t 2.10 s, hand speed 1461 px/s
burst: 1697 px/s at (223, -218): 5 chunks      # 12 ms after release, on the thrower's arm
```

With `BALL_GROUP=2` the group gate no longer excludes the thrower's group-1 body, so
the ball hits the throwing arm on release; my own-arm guard skips that contact. To see
the override work end-to-end this scene needs a second character, or a target whose
parts carry a different `Connectivity.character`. Until then the rule is covered by unit
tests ([`hit_response`](../walker_qa/src/burst.rs:114)): released + other character +
force ≠ 1 ⇒ `Some(force)`; held, own arm, no owner, force 1 ⇒ `None`.

## Burst on impact

`BALL_BURST=1` splits the ball into fracture pieces on its first hard hit after
release, using the ball's live deformed outline
([`VelloConstraintWorld::fine_info`](../src/integrations/physics/mod.rs:67)) and the
exact Voronoi cut in [`walker_fracture::plan`](../walker_fracture/src/lib.rs:365).
Pieces are spawned by [`burst_ball`](../walker_qa/src/burst.rs:255) in
`ball.piece_group` — by default the ball's own group, so a burst on a character does
not shove that character. Each piece deposits its share of the ball's snow on its first
static contact ([`on_piece_hit`](../walker_qa/src/burst.rs:482)).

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

# a snowball that can hit the thrower's own body: put it in another group
tools/physics-qa/run_throw_scene.sh self BALL_GROUP=2 BALL_HIT_FORCE=3

# pieces in the thrower's group, so they do not shove the target
tools/physics-qa/run_throw_scene.sh self BALL_GROUP=2 BALL_PIECE_GROUP=1
```

## Limits / open items

- The QA launcher's per-part hit telemetry (struck-part peak, whole-body mean/max) was
  removed with `projectile.rs`. If per-part reaction numbers are wanted again, the
  clean home is a small QA observer on the ball, not a second snowball.
- The swing `hit_force` default of `1.0` means no batch writes at all, so existing
  scenes are bit-identical to before.