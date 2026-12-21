#!/usr/bin/env python3
"""Upper-body wobble metrics for a walker_qa telemetry CSV.

    python3 tools/physics-qa/wobble_chain.py run.csv [--mode walking] [--t0 2.5 --t1 14]
    python3 tools/physics-qa/wobble_chain.py run.csv --mode mocap --clip tmp/mocap/pitch_124_01.anim2d.json

Angles are degrees from vertical, `+` leans toward +x (the walking direction).
Reported over the selected rows (default: mode `walking`, 2.5 s .. 14 s):

  waist tilt      hip P3 -> waist P2          (the upright couple's angle)
  chest tilt      hip P3 -> chest P1          (what you see as "the upper body")
  waist->chest    waist P2 -> chest P1        (the spine; the light, springy link)
  hand sway       left hand x relative to the chest, px
  hip accel       rms of the hip's d2/dt2, px/s^2 (the forcing that comes from the legs)
  corr(...)       cross-correlation of hip horizontal acceleration with each link, and the
                  lag at the peak (the chain hip -> waist -> chest -> hand)

With `--clip` (mocap runs): the waist tilt is compared with the clip's own `lean` track.
The playhead starts after the controller's ease-in (`mocap_blend_in`, 0.25 s by default), so
the best offset is reported next to it; the residual is the error with that offset removed.
Only trust this on a clip whose hold/ease-out you account for: after the clip ends the
controller holds, then eases back to standing, and the clip's last lean is no longer the
reference.
"""
import argparse
import csv
import json

import numpy as np


def ang(dx, dy):
    return np.degrees(np.arctan2(dx, -dy))


def xcorr(a, b, dt, maxlag=0.2):
    a = (a - a.mean()) / (a.std() or 1.0)
    b = (b - b.mean()) / (b.std() or 1.0)
    n, lags = len(a), int(maxlag / dt)
    best = (0.0, 0.0)
    for l in range(-lags, lags + 1):
        c = np.mean(a[max(0, l) : n + min(0, l)] * b[max(0, -l) : n - max(0, l)])
        if abs(c) > abs(best[0]):
            best = (c, l * dt)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--mode", default="walking")
    ap.add_argument("--t0", type=float, default=2.5)
    ap.add_argument("--t1", type=float, default=14.0)
    ap.add_argument("--clip", help="anim2d clip: compare the waist tilt with its lean track")
    a = ap.parse_args()

    rows = list(csv.DictReader(open(a.csv)))
    sel = [x for x in rows if x["mode"] == a.mode and (a.mode == "mocap" or a.t0 < float(x["t"]) < a.t1)]
    if len(sel) < 60:
        raise SystemExit(f"only {len(sel)} rows in mode {a.mode!r}")
    f = lambda k: np.array([float(x[k]) for x in sel])
    t = f("t")
    dt = float(np.median(np.diff(t)))
    waist = ang(f("P2x") - f("P3x"), f("P2y") - f("P3y"))
    chest = ang(f("P1x") - f("P3x"), f("P1y") - f("P3y"))
    seg = ang(f("P1x") - f("P2x"), f("P1y") - f("P2y"))
    hand = f("PLLAx") - f("P1x")
    ax = np.gradient(f("P3vx"), dt)
    ay = np.gradient(f("P3vy"), dt)
    smooth = lambda v: np.convolve(v, np.ones(5) / 5, mode="same")

    print(f"{a.csv}: {len(sel)} rows, mode {a.mode}, t {t[0]:.1f}..{t[-1]:.1f} s")
    for name, v, unit in (
        ("waist tilt", waist, "deg"),
        ("chest tilt", chest, "deg"),
        ("waist->chest", seg, "deg"),
        ("hand sway", hand, "px"),
    ):
        print(f"  {name:13s} rms {np.std(v):7.2f}  peak-to-peak {np.ptp(v):7.1f} {unit}")
    print(f"  hip accel     rms ax {np.std(smooth(ax)):6.0f}  ay {np.std(smooth(ay)):6.0f} px/s^2")
    for tn, tg in (("waist tilt", waist), ("chest bend", seg), ("hand", hand)):
        c, l = xcorr(smooth(ax), tg, dt)
        print(f"  corr(hip ax -> {tn:10s}) = {c:+.2f} at lag {l * 1000:+4.0f} ms")
    c, l = xcorr(waist, seg, dt)
    print(f"  corr(waist tilt -> chest bend) = {c:+.2f} at lag {l * 1000:+4.0f} ms")

    if a.clip:
        clip = json.load(open(a.clip))
        fps = clip["fps"]
        lean = np.degrees([fr["lean"] for fr in clip["frames"]])
        best = None
        for lag in np.arange(0.0, 0.8, 0.02):
            ref = np.interp((t - t[0] - lag) * fps, np.arange(len(lean)), lean) + waist[0]
            e = float(np.sqrt(np.mean((waist - ref) ** 2)))
            if best is None or e < best[0]:
                best = (e, lag, float(np.max(np.abs(waist - ref))))
        acc = np.gradient(np.gradient(waist, dt), dt)
        print(
            f"  vs clip lean: best offset {best[1] * 1000:.0f} ms, residual rms {best[0]:.2f} deg "
            f"(max {best[2]:.1f}); waist angular accel rms {np.sqrt(np.mean(acc ** 2)):.0f} deg/s^2"
        )


if __name__ == "__main__":
    main()
