"""Walls and top surfaces inside the recesses of a part: pockets, holes, the inside of a box. Read from the G-code:
an outer wall loop that lies in another loop of the same part on the same layer has the part all around it."""
from __future__ import annotations

import math

import numpy as np

DEEP = 1.0        # mm, a floor less deep than this is part of the face around it (engraved text)
_MOTION = ("G0 ", "G1 ", "G2 ", "G3 ")
_WALLS = ("outer wall", "inner wall", "overhang wall", "gap infill")
_TOPS = ("top surface", "ironing")


def ordinals(lines):
    """{line index: number of the motion line}: the same in every rewrite of the G-code, which only adds other lines."""
    return {i: n for n, i in enumerate(i for i, ln in enumerate(lines) if ln.startswith(_MOTION))}


def _parts(lines):
    """[(line, name)]: where the paths of each part start; without the labels the plate is one part."""
    out, name = [(0, "")], ""
    for i, ln in enumerate(lines):
        if ln.startswith("; printing object "):
            name = ln[18:].strip()
            out.append((i, name))
    return out


def _in_poly(p, q):
    """Which of the points p (n, 2) lie in the closed polygon q (m, 2)."""
    x, y = p[:, 0][:, None], p[:, 1][:, None]
    x0, y0 = q[:, 0], q[:, 1]
    x1, y1 = np.roll(x0, -1), np.roll(y0, -1)
    up = (y0 > y) != (y1 > y)
    with np.errstate(divide="ignore", invalid="ignore"):
        return (np.count_nonzero(up & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0), axis=1) & 1).astype(bool)


def _hit(p, loops):
    """For each point: in how many of the loops (polygon, box) it lies."""
    n = np.zeros(len(p), int)
    for q, b in loops:
        k = np.flatnonzero((p[:, 0] > b[0]) & (p[:, 0] < b[2]) & (p[:, 1] > b[1]) & (p[:, 1] < b[3]))
        for a in range(0, len(k), 4096):
            n[k[a:a + 4096]] += _in_poly(p[k[a:a + 4096]], q)
    return n


def _near(p, a, b, r):
    """Which of the points p lie within about r of the segments a-b (never misses one that does)."""
    cell = r / 3.0
    d = np.hypot(*(b - a).T)
    n = np.maximum(1, np.ceil(d / cell)).astype(int) + 1
    i = np.repeat(np.arange(len(a)), n)
    t = (np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n)) / (n[i] - 1)
    s = np.unique(np.floor((a[i] + (b - a)[i] * t[:, None]) / cell).astype(np.int64), axis=0)
    w = 1 << 24
    codes = np.unique(np.concatenate([(s[:, 0] + dx) * w + s[:, 1] + dy for dx in range(-4, 5) for dy in range(-4, 5)
                                      if dx * dx + dy * dy <= 20]))
    c = np.floor(p / cell).astype(np.int64)
    return np.isin(c[:, 0] * w + c[:, 1], codes)


def find(gcode: str, segs, loops: int = 2) -> frozenset:
    """The motion lines (ordinals) that print the inside of recesses. A line that backs the outside wall of the part,
    within `loops` walls of it, is not one of them, nor is anything on the first layer."""
    lines = gcode.splitlines()
    parts = _parts(lines)
    starts = np.array([i for i, _ in parts])
    ss = [s for s in segs if s.e > 0 and s.line >= 0 and s.length > 0]
    if not ss:
        return frozenset()
    who = np.searchsorted(starts, [s.line for s in ss], side="right") - 1
    by: dict = {}
    for s, w in zip(ss, who):
        f = s.feature.strip().lower()
        if f in _WALLS or f in _TOPS:
            by.setdefault(parts[w][1], {}).setdefault(s.layer, []).append((f, s))
    out: set = set()
    for layers in by.values():
        air, order = {}, sorted(layers)
        zs = {la: layers[la][0][1].z for la in order}
        for la in order:
            # closed chains of extrusions that carry an outer wall
            chains, cur = [], []
            for f, s in layers[la]:
                if cur and f in _WALLS and math.hypot(cur[-1].x - s.x0, cur[-1].y - s.y0) < 0.02:
                    cur.append(s)
                    outer = outer or f == "outer wall"
                    continue
                if cur and outer:
                    chains.append(cur)
                cur, outer = ([s], f == "outer wall") if f in _WALLS else ([], False)
            if cur and outer:
                chains.append(cur)
            polys = []
            for c in chains:
                q = np.array([(s.x0, s.y0) for s in c] + [(c[-1].x, c[-1].y)])
                gap, size = math.hypot(*(q[0] - q[-1])), np.ptp(q, axis=0).max()
                if len(q) > 3 and gap <= 1.0 and size > gap:
                    polys.append((q, (*q.min(0), *q.max(0))))
            first = np.array([q[len(q) // 2] for q, _ in polys]).reshape(-1, 2)
            depth = np.array([_hit(first[i:i + 1], polys[:i] + polys[i + 1:])[0] for i in range(len(polys))], int)
            air[la] = [p for p, d in zip(polys, depth) if d % 2]
            if la == order[0] or not air[la]:
                continue
            outside = [q for (q, _), d in zip(polys, depth) if d == 0]
            a, b = np.concatenate([q[:-1] for q in outside]), np.concatenate([q[1:] for q in outside])
            walls = [s for f, s in layers[la] if f in _WALLS]
            width = float(np.median([s.width for s in walls if s.width > 0] or [0.45]))
            mid = np.array([((s.x + s.x0) / 2, (s.y + s.y0) / 2) for s in walls])
            keep = _near(mid, a, b, (loops + 0.5) * width)
            keep |= _hit(mid, [p for p, d in zip(polys, depth) if d == 0]) == 0
            # a loop runs at one speed: it backs the outside as a whole or not at all
            joint = np.array([i == 0 or math.hypot(walls[i - 1].x - s.x0, walls[i - 1].y - s.y0) >= 0.02
                              for i, s in enumerate(walls)])
            path = np.cumsum(joint) - 1
            keep = (np.bincount(path, keep) > 0)[path]
            out.update(s.line for s, k in zip(walls, keep) if not k)
        for i, la in enumerate(order[1:], 1):
            tops = [s for f, s in layers[la] if f in _TOPS]
            up = next((q for q in order[i + 1:] if zs[q] >= zs[la] + DEEP - 1e-3), None)
            if not tops or up is None or not air[order[i + 1]] or not air[up]:
                continue
            mid = np.array([((s.x + s.x0) / 2, (s.y + s.y0) / 2) for s in tops])
            ok = (_hit(mid, air[order[i + 1]]) > 0) & (_hit(mid, air[up]) > 0)
            out.update(s.line for s, k in zip(tops, ok) if k)
    num = ordinals(lines)
    return frozenset(num[i] for i in out if i in num)
