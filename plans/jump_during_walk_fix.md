# Jump-during-walk: replace the pose-over-extension hack with the proven impulse authority

## Symptom (user-observed)
1. **First jump does not sync with the feet** — feet flail / penetrate while the hip soars.
2. **Second jump does not jump at all** — the hip is driven *down*, feet pinned at the floor.

## Root causes (both confirmed in code + tick data)

### A. Height is faked by over-extending the strut past leg reach
[`walk.rs`](walker_control/src/control/walk.rs:549) on *every* hop tick emits
`pose.hip.y = max(fiction.hip.y - jump_apex, stand_ref)`.

The leg strut is a rest-length servo `rest = |pose.hip - foot|`. Pushing `pose.hip`
ABOVE the real hip makes the chord exceed `reach = thigh+calf` (~110 px; standing
already uses ~104.5). The IK clamps and the solver yanks the feet — that is the
**foot flail / penetration** (measured `LLy 329 → 208` whip, 17 px penetration at
t≈4.0). [`hop.rs`](walker_control/src/control/hop.rs:373) documents this exact
anti-pattern as rejected.

### B. No real impulse when `jump_launch_impulse == 0`
[`walk.rs`](walker_control/src/control/walk.rs:526) fires `-jump_launch_impulse.max(0)`
unconditionally — with the validated `JUMP_IMPULSE=0` that is **0**. There is no
apex-derived branch (unlike [`hop.rs`](walker_control/src/control/hop.rs:391) /
[`jump.rs`](walker_control/src/jump.rs:406), both of which derive
`sqrt(2·g·apex)` when the knob is 0). So the "height" came only from hack A.

### Why the second hop is worse (A+B interaction)
`max(fiction.hip.y - jump_apex, stand_ref)` **clamps** to `stand_ref` whenever the
hip is already near standing. At t≈8.22 the hip (222.7) sits close to
`stand_ref ≈ 223.5`, so the clamp cancels the over-extension: no lift, no impulse
(impulse is 0), and the floor push drives the hip *down* (`P3vy +280`, feet
pinned). The hack is start-height dependent → unreliable.

## The fix (small, principled — reuse the proven jump model)

### 1. Remove the hip-reference displacement (kill hack A)
In [`walk.rs`](walker_control/src/control/walk.rs:549): `pose.hip = fiction.hip`
**always** (Push and Fly), exactly like [`hop.rs`](walker_control/src/control/hop.rs:424)
flight ("ride reality"). The feet-ride-the-hip flight pose already exists
(`fiction.hip.y + base`, `stance=false`), so with the reference on the measured
hip the chord stays ≤ reach ⇒ **no flail, no penetration, feet sync**. Delete the
`jump_apex` *hip-displacement* use and the `stand_ref` clamp hack.

### 2. Add the apex-derived impulse branch (kill hack B)
In [`walk.rs`](walker_control/src/control/walk.rs:526) mirror `hop.rs`:
```
let v0 = if cfg.jump_launch_impulse > 0.0 {
    cfg.jump_launch_impulse
} else if cfg.jump_launch_impulse == 0.0 {
    (2.0 * self.gravity * self.jump_apex.max(1.0)).sqrt()   // apex authority
} else { 0.0 };                                            // <0 = disabled
let jump_impulse = if release_impulse { -v0 } else { 0.0 };
```
Latch `gravity` into `WalkingCtrl` from `cfg.gravity` in
[`WalkingCtrl::new`](walker_control/src/control/walk.rs:166) (keep `jump_apex`).

### 3. Guarantee both hops fire
The impulse fires on Push→Fly ([`walk.rs`](walker_control/src/control/walk.rs:433)).
Verify the second hop reaches Push→Fly: with hack A gone the Push no longer
over-drives the feet, so it holds the floor line, spends `HOP_LAUNCH_TS` (0.12 s),
releases, and fires the impulse — independent of start hip height. Confirm in QA
that hop #2 rise ≈ hop #1 rise.

### 4. Update `walk.rs` hop tests to the impulse-authority model
- The test asserting `jump_impulse == 0.0` "pure leg extension by default"
  ([`walk.rs`](walker_control/src/control/walk.rs:722)) encodes the *old* assumption.
  With apex-derivation the default release fires a nonzero impulse — update it.
- Any "the strut lifts the body" test ([`walk.rs`](walker_control/src/control/walk.rs:661))
  becomes "the impulse lifts the body" (mirror [`hop.rs`](walker_control/src/control/hop.rs:785)).
- Add: `jump_launch_impulse == 0` ⇒ `|impulse| ≈ sqrt(2·g·jump_apex)`; `< 0` ⇒ 0.

## Data flow (after fix)
```mermaid
graph TD
    A[Hop intent edge] --> B[Wait centred double support]
    B --> C[Push: hold feet on floor line]
    C -->|liftoff or HOP_LAUNCH_TS| D[Release: fire impulse sqrt 2 g apex]
    D --> E[Fly: feet ride measured hip at squat depth]
    E -->|grounded| F[Land: resume gait, catch step]
    D -.->|P3 dv_y| G[Body rises - real height]
    E -.->|pose hip = measured hip| H[Chord stays under reach - feet sync]
```

## Acceptance criteria (QA on `run_jump_during_walk.sh`)
- **Two** hop cells found, each with rise ≥ ~25 px (not just the first).
- Feet sync: during hop cells the hip→foot chord stays ≤ reach; foot penetration
  ≤ ~5 px (was 17); both feet track the hip in flight.
- Walk continues: net forward advance ≥ previous (+587 px), ends `standing`.
- No backward-velocity blowup after landings.
- `cargo test -p walker_control --lib` green after test updates.
- QA defaults: `WALK_HIP_HEIGHT=88`, `JUMP_APEX=35`, `JUMP_IMPULSE=0` (apex now real).

## Files touched
- [`walker_control/src/control/walk.rs`](walker_control/src/control/walk.rs) — pose reference, impulse branch, `gravity` field, tests.
- [`tools/physics-qa/run_jump_during_walk.sh`](tools/physics-qa/run_jump_during_walk.sh) — defaults/comments only if needed.
