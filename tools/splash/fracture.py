#!/usr/bin/env python3
"""Voronoi fracture of a shape bounded by QUADRATIC Bezier curves, with a preview.

    python3 tools/splash/fracture.py [out.png] [--seed N]

The engine's colliders are closed rings of quadratic Beziers (`path_to_ccw_quad_path`),
so the split must keep that form. A Voronoi cell is a convex polygon (the bisectors
between seeds are straight lines), and a piece is `cell ∩ shape`:

  * a quadratic meets a line n.x = c where n.B(t) - c = 0, a QUADRATIC in t, so the
    crossings are closed-form, no flattening;
  * the curve is split there with de Casteljau (exact) and the sub-curves inside the
    cell are the piece's own outline, still true quadratic Beziers;
  * the piece's other edges are the cell's straight edges clipped to the shape (a chord
    is a degenerate quad);
  * the kept arcs and chords stitch into one closed loop of quads.

A ball squashed by an impact is just a different set of control points; the same code
cuts it. Everything here is a heuristic for how it should LOOK (seed density, speeds),
not a material model. Coordinates are px, y DOWN (physics space).
"""

import math
import random
import sys
import time

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.path import Path

EPS = 1e-9

# ---------------------------------------------------------------- quadratic Beziers


def q_eval(q, t):
    p0, p1, p2 = q
    s = 1.0 - t
    return s * s * p0 + 2.0 * s * t * p1 + t * t * p2


def q_split(q, t):
    """de Casteljau: the quad on [0, t] and on [t, 1] (exact)."""
    p0, p1, p2 = q
    a = p0 + (p1 - p0) * t
    b = p1 + (p2 - p1) * t
    m = a + (b - a) * t
    return (p0, a, m), (m, b, p2)


def q_line_roots(q, n, c):
    """t in (0, 1) with n.B(t) = c: a quadratic in t."""
    p0, p1, p2 = q
    a = n @ (p0 - 2 * p1 + p2)
    b = 2 * (n @ (p1 - p0))
    d = (n @ p0) - c
    if abs(a) < EPS:
        return [-d / b] if abs(b) > EPS and 1e-7 < -d / b < 1 - 1e-7 else []
    disc = b * b - 4 * a * d
    if disc < 0:
        return []
    r = math.sqrt(disc)
    return sorted(t for t in ((-b - r) / (2 * a), (-b + r) / (2 * a)) if 1e-7 < t < 1 - 1e-7)


def clip_curves(curves, n, c):
    """Keep the sub-curves with n.x <= c: split at the crossings, keep by midpoint."""
    out = []
    for q in curves:
        pieces, rest, base = [], q, 0.0
        for t in q_line_roots(q, n, c):
            local = (t - base) / (1.0 - base)
            a, rest = q_split(rest, local)
            pieces.append(a)
            base = t
        pieces.append(rest)
        out += [p for p in pieces if n @ q_eval(p, 0.5) <= c + 1e-7]
    return out


# ---------------------------------------------------------------- shapes


def circle(r, n=8, squash=0.0, normal=(1.0, 0.0)):
    """A circle of n quads. `squash` > 0 flattens it along `normal` (and widens the
    rest), the way an impact deforms the ball: it is only a different control polygon."""
    nrm = np.array(normal, float)
    nrm /= np.linalg.norm(nrm)
    tan = np.array([-nrm[1], nrm[0]])

    def deform(p):
        return nrm * (p @ nrm) * (1 - squash) + tan * (p @ tan) * (1 + 0.6 * squash)

    d = 2 * math.pi / n
    curves = []
    for k in range(n):
        a = k * d
        p0 = np.array([math.cos(a), math.sin(a)]) * r
        p2 = np.array([math.cos(a + d), math.sin(a + d)]) * r
        p1 = np.array([math.cos(a + d / 2), math.sin(a + d / 2)]) * r / math.cos(d / 2)
        curves.append((deform(p0), deform(p1), deform(p2)))
    return curves


def flatten(curves, per=24):
    pts = []
    for q in curves:
        for i in range(per):
            pts.append(q_eval(q, i / per))
    return np.array(pts)


# ---------------------------------------------------------------- Voronoi cells


def cell_halfplanes(seeds, i):
    """n.x <= c for the points closer to seed i than to every other seed."""
    out = []
    for j, sj in enumerate(seeds):
        if j != i:
            n = sj - seeds[i]
            out.append((n, (sj @ sj - seeds[i] @ seeds[i]) / 2.0))
    return out


def clip_polygon(poly, n, c):
    out = []
    for k in range(len(poly)):
        a, b = poly[k], poly[(k + 1) % len(poly)]
        ia, ib = n @ a <= c, n @ b <= c
        if ia:
            out.append(a)
        if ia != ib:
            t = (c - n @ a) / (n @ (b - a))
            out.append(a + (b - a) * t)
    return out


def cell_polygon(seeds, i, big):
    poly = [np.array(p, float) for p in ((-big, -big), (big, -big), (big, big), (-big, big))]
    for n, c in cell_halfplanes(seeds, i):
        poly = clip_polygon(poly, n, c)
        if len(poly) < 3:
            return []
    return poly


def inside_shape(path, p):
    return path.contains_point(p)


def segment_pieces(a, b, curves, path):
    """The parts of segment a->b that lie inside the shape: cut at every crossing with
    the boundary quads (closed form), keep the sub-segments whose midpoint is inside."""
    d = b - a
    ln = np.linalg.norm(d)
    if ln < 1e-9:
        return []
    nrm = np.array([-d[1], d[0]]) / ln
    c = nrm @ a
    ts = [0.0, 1.0]
    for q in curves:
        for t in q_line_roots(q, nrm, c):
            s = ((q_eval(q, t) - a) @ d) / (ln * ln)
            if 1e-7 < s < 1 - 1e-7:
                ts.append(s)
    ts = sorted(set(round(t, 10) for t in ts))
    out = []
    for s0, s1 in zip(ts, ts[1:]):
        if s1 - s0 > 1e-7 and inside_shape(path, a + d * (s0 + s1) / 2):
            out.append((a + d * s0, a + d * s1))
    return out


def fracture(curves, seeds):
    """One closed loop of segments per seed: ('Q', p0, p1, p2) arcs of the original
    outline and ('L', a, b) chords. Cells that miss the shape are dropped."""
    path = Path(flatten(curves, 40))
    big = 4 * max(np.abs(flatten(curves, 4)).max(), 1.0)
    pieces = []
    for i in range(len(seeds)):
        poly = cell_polygon(seeds, i, big)
        if not poly:
            continue
        arcs = list(curves)
        for n, c in cell_halfplanes(seeds, i):
            arcs = clip_curves(arcs, n, c)
        chords = []
        for k in range(len(poly)):
            chords += segment_pieces(poly[k], poly[(k + 1) % len(poly)], curves, path)
        segs = [("Q",) + tuple(q) for q in arcs] + [("L", a, b) for a, b in chords]
        loop = stitch(segs)
        if loop:
            pieces.append((i, loop))
    return pieces


def stitch(segs, tol=1e-5):
    """Order the segments into one closed loop by matching end to start points."""
    if not segs:
        return []
    ends = lambda s: (s[1], s[-1])
    loop, rest = [segs[0]], segs[1:]
    while rest:
        tail = ends(loop[-1])[1]
        k = next((k for k, s in enumerate(rest) if np.linalg.norm(ends(s)[0] - tail) < tol), None)
        if k is None:  # a reversed chord (orientation slip): flip it
            k = next((k for k, s in enumerate(rest) if np.linalg.norm(ends(s)[1] - tail) < tol), None)
            if k is None:
                return []
            s = rest.pop(k)
            s = ("L", s[2], s[1]) if s[0] == "L" else ("Q", s[3], s[2], s[1])
        else:
            s = rest.pop(k)
        loop.append(s)
    return loop if np.linalg.norm(ends(loop[-1])[1] - ends(loop[0])[0]) < tol * 10 else []


# ---------------------------------------------------------------- how it should look


def seeds_for_impact(curves, r, contact, speed, rng, inset=0.72):
    """Seed points inside the (deformed) shape. Spacing is small near the contact and
    large far from it (dart throwing with a variable radius): small fast crumbs at the
    front and a bigger lump behind. The count grows with the impact speed. Seeds stay
    off the rim (`inset`) so no cell is a thin sliver, and one Lloyd step evens the cells
    out without erasing the size gradient."""
    n_target = int(np.clip(round(2 + 11 * (speed / 900.0) ** 2), 2, 16))
    contact = np.asarray(contact, float)
    ring = flatten(curves, 30)
    centre = ring.mean(axis=0)
    core = Path(centre + (ring - centre) * inset)
    seeds = []
    first = contact + (centre - contact) * 0.45  # one seed near the contact: the front is always cut
    seeds.append(first)
    tries = 0
    while len(seeds) < n_target and tries < 6000:
        tries += 1
        p = centre + np.array([rng.uniform(-r, r), rng.uniform(-r, r)])
        if not core.contains_point(p):
            continue
        d = np.linalg.norm(p - contact) / (2 * r)  # 0 at the contact, 1 at the far side
        rad = r * (0.30 + 0.9 * d ** 0.8) * (2.2 / math.sqrt(n_target))
        if all(np.linalg.norm(p - s) > rad for s in seeds):
            seeds.append(p)
    seeds = np.array(seeds)
    # One Lloyd step: move each seed to the centroid of the shape points nearest to it.
    full = Path(ring)
    pts = np.array([centre + np.array([rng.uniform(-r, r), rng.uniform(-r, r)]) for _ in range(900)])
    pts = pts[[full.contains_point(q) for q in pts]]
    near = np.argmin(((pts[:, None, :] - seeds[None, :, :]) ** 2).sum(-1), axis=1)
    for k in range(len(seeds)):
        m = pts[near == k]
        if len(m) >= 3:
            seeds[k] = 0.5 * seeds[k] + 0.5 * m.mean(axis=0)
    return seeds


def piece_velocity(centroid, contact, wall_n, v0, r):
    """A heuristic: the normal component of the ball's velocity is stopped near the
    contact and kept on the far side; the front also splashes outward along the wall."""
    contact = np.asarray(contact, float)
    d = np.linalg.norm(centroid - contact) / (2 * r)
    vn = (v0 @ wall_n) * wall_n
    vt = v0 - vn
    keep = min(1.0, d * 1.3)
    out = centroid - contact
    out_t = out - (out @ wall_n) * wall_n
    nrm = np.linalg.norm(out_t)
    splash = (out_t / nrm if nrm > 1e-6 else np.zeros(2)) * np.linalg.norm(vn) * 0.45 * math.exp(-2.2 * d)
    return vt + vn * keep * 0.35 + splash


def centroid_of(loop):
    pts = []
    for s in loop:
        for i in range(8):
            pts.append(q_eval(s[1:4], i / 8) if s[0] == "Q" else s[1] + (s[2] - s[1]) * i / 8)
    return np.mean(pts, axis=0)


# ---------------------------------------------------------------- drawing


def path_of(loop, shrink=1.0):
    c = centroid_of(loop)
    f = lambda p: c + (p - c) * shrink
    verts, codes = [f(loop[0][1])], [Path.MOVETO]
    for s in loop:
        if s[0] == "Q":
            verts += [f(s[2]), f(s[3])]
            codes += [Path.CURVE3, Path.CURVE3]
        else:
            verts += [f(s[2])]
            codes += [Path.LINETO]
    verts.append(verts[0])
    codes.append(Path.CLOSEPOLY)
    return Path(verts, codes)


def draw_case(ax, title, r, normal, squash, speed, v_dir, wall_n, rng, show_curves=True):
    # `wall_n` points from the ball centre TOWARD the surface it hits.
    wall_n = np.asarray(wall_n, float)
    contact = wall_n * r
    curves = circle(r, squash=squash, normal=tuple(wall_n))
    # Flattened against the surface: the squashed face sits ON it, not r*squash away.
    shift = wall_n * (r * squash)
    curves = [tuple(p + shift for p in q) for q in curves]
    seeds = seeds_for_impact(curves, r, contact, speed, rng)
    t0 = time.perf_counter()
    pieces = fracture(curves, seeds)
    dt = (time.perf_counter() - t0) * 1e3
    v0 = np.asarray(v_dir, float) / np.linalg.norm(v_dir) * speed
    cmap = plt.get_cmap("tab20")
    nq = nl = 0
    for k, (i, loop) in enumerate(pieces):
        nq += sum(s[0] == "Q" for s in loop)
        nl += sum(s[0] == "L" for s in loop)
        ax.add_patch(plt.matplotlib.patches.PathPatch(path_of(loop, 0.96), fc=cmap(k % 20), ec="k", lw=0.8, alpha=0.9))
        c = centroid_of(loop)
        v = piece_velocity(c, contact, -wall_n, v0, r)  # normal = away from the surface
        ax.annotate("", xy=c + v * 0.012, xytext=c, arrowprops=dict(arrowstyle="->", color="k", lw=0.9))
    ring = flatten(curves, 30)
    ax.plot(*np.vstack([ring, ring[:1]]).T, "--", color="gray", lw=0.7)
    ax.plot(*contact, "r*", ms=9)
    # the surface it hits: a line through the contact, perpendicular to the normal
    tan = np.array([-wall_n[1], wall_n[0]])
    ax.plot(*np.array([contact - tan * 2.2 * r, contact + tan * 2.2 * r]).T, color="#555", lw=2)
    dh = v0 / speed
    ax.annotate("", xy=-dh * 1.7 * r, xytext=-dh * 3.0 * r, arrowprops=dict(arrowstyle="->", color="r", lw=1.6))
    ax.set_title(f"{title}\n{speed:.0f} px/s, {len(pieces)} pieces, {nq} quads + {nl} chords, planner {dt:.1f} ms (python)", fontsize=8)
    ax.set_aspect("equal")
    ax.invert_yaxis()
    ax.set_xlim(-3.3 * r, 3.3 * r)
    ax.set_ylim(3.3 * r, -3.3 * r)
    ax.tick_params(labelsize=6)
    return len(pieces), dt


def main():
    out = "tmp/splash/fracture.png"
    seed = 3
    args = sys.argv[1:]
    while args:
        a = args.pop(0)
        if a == "--seed":
            seed = int(args.pop(0))
        else:
            out = a
    r = 12.0
    rng = random.Random(seed)
    cases = [
        ("wall, head-on, slow", (1, 0), 0.10, 300, (1, 0)),
        ("wall, head-on, medium", (1, 0), 0.18, 600, (1, 0)),
        ("wall, head-on, fast", (1, 0), 0.25, 1000, (1, 0)),
        ("wall, glancing", (1, 0), 0.12, 700, (1, 0.6)),
        ("floor, thrown down-forward", (0, 1), 0.2, 800, (0.7, 1)),
        ("floor, fast", (0, 1), 0.25, 1050, (0.35, 1)),
    ]
    fig, axes = plt.subplots(2, 3, figsize=(15, 9.6))
    for ax, (title, wn, squash, speed, vd) in zip(axes.flat, cases):
        draw_case(ax, title, r, wn, squash, speed, vd, wn, rng)
    fig.suptitle("Voronoi fracture of a quadratic-Bezier ball (squashed by the impact): pieces are exact quads + chords;"
                 " arrows = piece velocity heuristic; gray dashed = outline before the split", fontsize=9)
    fig.tight_layout()
    import os

    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    fig.savefig(out, dpi=90)
    print("wrote", out)


if __name__ == "__main__":
    main()
