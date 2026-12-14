# QA penetration plot assumes a flat floor

Status: resolved — the flat-floor penetration panel, summary, and jump guard
were removed.

## Problem

`tools/physics-qa/plot_p3.py` draws the fourth panel ("foot depth below floor")
against a hard-coded flat floor height:

```python
FLOOR_Y = 312.0
dL = np.maximum(0.0, -(lft[:, 1] + FLOOR_Y))
dR = np.maximum(0.0, -(rft[:, 1] + FLOOR_Y))
```

That is only valid on the flat map. On terrain maps such as FBM, the surface
height varies by ~10+ px across the run, so a foot resting normally on lower
terrain is reported as several px "below the floor".

`tools/physics-qa/run_walker_qa.sh` has the same flat-floor assumption in its
trailing penetration summary (`FLOOR = 312.0`).

## Evidence (fbm_ik_check)

The terrain profile is already supplied to the plot via
`tmp/walker_qa/fbm_ik_check.terrain.csv`, but the depth panel ignores it.

- `t≈2.2–2.6 s`, left foot: foot `y≈316.5–319.5`, local terrain `y≈318.3–319.6`
  → real depth is `−0.1 to −2.0 px` (above the surface); the flat-floor panel
  shows ~4–8 px "penetration".
- `t≈3.8–4.0 s`, right foot: foot `y≈319.7`, local terrain `y≈320.2`
  → real depth is `−0.5 px` (above the surface); the flat-floor panel shows
  ~8 px.

Measured against the discovered terrain profile, the walk has no sustained
multi-frame penetration:

- Left foot: worst single-frame dip `+3.11 px` at `t=1.5889`; no consecutive
  frames above `0.5 px` (each dip is one frame, then the guard resolves it).
- Right foot: worst `+3.02 px` at `t=3.1`; the only multi-frame dip above
  `1 px` is two frames around `t=1.1667–1.1778` at about `+1.1 px`.

So the plot's large sustained "penetration" windows are an artifact of the flat
`FLOOR_Y = 312` baseline, not a CCD/guard failure.

## Resolution

The flat-floor assumption was removed instead of kept behind a label:

- `tools/physics-qa/plot_p3.py` no longer has a penetration panel; the time
  figure is x, y, and hip vx. When `--terrain` is passed, the spatial terrain
  panel shows the feet against the discovered surface directly.
- `tools/physics-qa/run_walker_qa.sh` no longer prints a flat-floor penetration
  summary (`FLOOR = 312.0`).
- `tools/physics-qa/run_jump_during_walk.sh` no longer prints the flat-floor
  penetration guard.

If a numeric penetration metric is needed later, it must sample the local
terrain surface at each foot's `x` from the terrain discovery CSV rather than
using a fixed floor `y`.
