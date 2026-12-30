"""A filament that only marks places. A copy of the part's filament whose notes say `even_speed: off` (or
`even_time: off`) is painted on the part or given to a modifier. The slicer makes such a place a body of its own with
a filament change on every layer. Right after slicing it is put back into the part: no change, no seam inside the
wall, and the outline of the place is kept as the mark."""
import math
import re
import sys
import types

import numpy as np

import inside_details as idt

NOTE = re.compile(r"even[ _]?(speed|time)\s*[:=]\s*off\b", re.I)


def _split(line):
    """Orca hands a list of strings over as one line: `;"even_speed: off\\neven_time: off"`."""
    out, cur, quoted, i = [], "", False, 0
    while i < len(line):
        c = line[i]
        if quoted and c == "\\" and i + 1 < len(line):
            i += 1
            cur += {"n": "\n", "r": "\r"}.get(line[i], line[i])
        elif c == '"':
            quoted = not quoted
        elif c == ";" and not quoted:
            out.append(cur)
            cur = ""
        else:
            cur += c
        i += 1
    return out + [cur]


def marked(cfg_value):
    """{filament number from 1: {"speed", "time"}} by the notes. cfg_value(key) -> value of the print's settings."""
    notes = cfg_value("filament_notes") or []
    if isinstance(notes, str):
        notes = _split(notes)
    out = {i + 1: {m.lower() for m in NOTE.findall(str(n))} for i, n in enumerate(notes)}
    return {i: w for i, w in out.items() if w}


def owner(config_value):
    """Filament number of a region."""
    for k in ("outer_wall_filament_id", "wall_filament"):
        try:
            v = config_value(k)
            if v is not None:
                return int(float(v[0] if isinstance(v, (list, tuple)) else v))
        except (TypeError, ValueError, IndexError):
            pass
    return None


CRACK = 1000                    # 1 um in the slicer's units: bodies cut along one line are closed over it


def _join(parts):
    """Union of ExPolygons with the slicer's own geometry (it only joins two at a time)."""
    out = []
    for p in parts:
        rest = []
        for q in out:
            u = q.union_ex(p)
            if len(u) == 1:
                p = u[0]
            else:
                rest.append(q)
        out = rest + [p]
    return out


def give_back(host, layers, marks):
    """The slices of the marking filaments joined to the part they lie on.
    Returns (marks, number of layers where there was no part to join them to); marks: [(print z, middle of the
    layer (x, y), [(rings, what is off)])], millimetres in the frame of the object."""
    seen, lost = [], 0
    mm = lambda poly: np.asarray(poly.as_array(), float) * 1e-6
    for la in layers:
        regions = [(owner(r.config_value), r) for r in la.regions()]
        mine = [(f, r) for f, r in regions if f in marks and not r.slices.empty()]
        if not mine:
            continue
        part = [r for f, r in regions if f not in marks]
        if not part:
            lost += 1
            continue
        body = [[e for s in r.slices.surfaces for e in s.expolygon.offset(CRACK)] for r in part]
        spots = [(e, marks[f]) for f, r in mine for s in r.slices.surfaces for e in s.expolygon.offset(CRACK)]
        add = [[] for _ in part]
        for e, _ in spots:                                # to the body it shares the longest border with
            near = e.offset(20 * CRACK)
            share = [sum(c.area() for a in near for b in bs for c in a.intersection_ex(b)) for bs in body]
            add[share.index(max(share))].append(e)
        for r, bs, es in zip(part, body, add):
            if es:
                r.slices.set([x for e in _join(bs + es) for x in e.offset(-CRACK)], host.SurfaceType.stInternal)
        kept = [([mm(e.contour), *(mm(h) for h in e.holes)], off) for e, off in spots]
        for _, r in mine:
            r.slices.clear()
        la.make_slices()
        box = np.concatenate([mm(e.contour) for e in la.lslices()])
        seen.append((float(la.print_z), tuple((box.min(0) + box.max(0)) / 2), kept))
    return seen, lost


def _inside(p, rings):
    """Which of the points p lie in an area given by its rings (contour and holes)."""
    out = np.zeros(len(p), bool)
    k = np.flatnonzero(((p >= rings[0].min(0)) & (p <= rings[0].max(0))).all(1))
    if not len(k):
        return out
    k = k[np.argsort(p[k, 1])]; x, y = p[k].T
    a, b = np.concatenate(rings), np.concatenate([np.roll(q, -1, axis=0) for q in rings])
    lo = np.searchsorted(y, np.minimum(a[:, 1], b[:, 1])); n = np.searchsorted(y, np.maximum(a[:, 1], b[:, 1])) - lo
    e = np.flatnonzero(n); lo, n, a, b = lo[e], n[e], a[e], b[e]      # an edge meets only the points at its height
    odd, part = np.zeros(len(k), np.int64), np.cumsum(n) // 4_000_000
    for c in np.unique(part):
        q = part == c; m, u, v = n[q], a[q], b[q]
        e = np.repeat(np.arange(len(m)), m); t = np.arange(m.sum()) - np.repeat(np.cumsum(m) - m, m) + np.repeat(lo[q], m)
        odd += np.bincount(t[x[t] < u[e, 0] + (y[t] - u[e, 1]) / (v[e, 1] - u[e, 1]) * (v[e, 0] - u[e, 0])], minlength=len(k))
    out[k] = odd & 1
    return out


STEP, SHORT = 0.5, 1.0          # mm: a line is looked at every STEP, a piece shorter than SHORT goes with its neighbour
_WORD = re.compile(r"([A-Z])(-?\d*\.?\d+)")


def _dots(la):
    """Points along the pieces la: (piece of each point, points, unit vectors along the piece, mm between the points)."""
    a = np.array([(s.x0, s.y0) for s in la], float); d = np.array([(s.x, s.y) for s in la], float) - a
    size = np.hypot(*d.T); n = np.maximum(1, np.ceil(size / STEP)).astype(int)
    i = np.repeat(np.arange(len(la)), n)
    t = (np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n) + 0.5) / n[i]
    return i, a[i] + d[i] * t[:, None], (d / np.maximum(size, 1e-9)[:, None])[i], (size / n)[i]


def _skin(p, way, look, outer, areas, width):
    """Points on outer walls whose surface the mark takes though not their middle: a mark thinner than half a line."""
    out, k = np.zeros(len(p), bool), np.flatnonzero(look)
    m = np.stack([-way[k, 1], way[k, 0]], 1) * 0.45 * width
    a, b = np.array([(s.x0, s.y0) for s in outer], float), np.array([(s.x, s.y) for s in outer], float)
    for m in (m, -m):
        for q in np.flatnonzero(np.any([_inside(p[k] + m, r) for r in areas], axis=0)):
            x, y = p[k[q]] + 2 * m[q]                     # the side with the air: an even number of outer walls around it
            up = (a[:, 1] > y) != (b[:, 1] > y)
            cross = a[up, 0] + (y - a[up, 1]) / (b[up, 1] - a[up, 1]) * (b[up, 0] - a[up, 0])
            out[k[q]] |= not np.count_nonzero(cross > x) & 1
    return out


def _through(p, way, q, qway, marked, r):
    """Square to the line through each point p, both ways and no further than r: the nearest outer wall there (points q).
    (one of them is marked, one of them is not). Past the end of a wall, round a corner, the nearest point of any wall."""
    good, bad = np.zeros(len(p), bool), np.zeros(len(p), bool)
    if not len(p) or not len(q):
        return good, bad
    w = 1 << 24
    c = np.floor(q / r).astype(np.int64); o = np.argsort(c[:, 0] * w + c[:, 1]); code = (c[:, 0] * w + c[:, 1])[o]
    f = np.floor(p / r).astype(np.int64); at, to = [], []
    for dx in (-1, 0, 1):
        lo = np.searchsorted(code, (f[:, 0] + dx) * w + f[:, 1] - 1)
        n = np.searchsorted(code, (f[:, 0] + dx) * w + f[:, 1] + 1, side="right") - lo
        at.append(np.repeat(np.arange(len(p)), n))
        to.append(o[np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n) + np.repeat(lo, n)])
    at, to = np.concatenate(at), np.concatenate(to)
    d, t = q[to] - p[at], way[at]
    off = d[:, 1] * t[:, 0] - d[:, 0] * t[:, 1]
    beside = (np.abs((d * t).sum(1)) <= 0.6 * STEP) & (np.abs((qway[to] * t).sum(1)) >= 0.64) & (np.abs(off) <= r)

    def first(k, key, far):
        k = k[np.lexsort((far[k], key[k]))]
        return k[np.r_[True, key[k][1:] != key[k][:-1]]] if len(k) else k
    for k in first(np.flatnonzero(beside), at * 2 + (off > 0), np.abs(off)), None:
        if k is None:                                     # nothing square to the line
            far = np.hypot(*d.T)
            k = first(np.flatnonzero(~(good | bad)[at] & (far <= r)), at, far)
        good[at[k[marked[to[k]]]]] = True
        bad[at[k[~marked[to[k]]]]] = True
    return good, bad


def _of(la, areas, loops):
    """What the mark takes of the pieces la of one layer: (piece of each point, taken or not, mm). A spot on an outer wall
    goes through the whole stack of walls behind it, square to the wall, however thin the mark is. An inner wall beside
    an outer wall that is not marked stays: its bumps show there."""
    kind = np.array([s.feature.strip().lower() for s in la])
    width = float(np.median([s.width for s in la if s.width > 0] or [0.45]))
    i, p, way, mm = _dots(la)
    hit = np.any([_inside(p, r) for r in areas], axis=0)
    o, k = (kind == "outer wall")[i], np.isin(kind, ("inner wall", "gap infill"))[i]
    if (o & ~hit).any():
        hit |= _skin(p, way, o & ~hit, [s for s, w in zip(la, kind) if w == "outer wall"], areas, width)
    if hit.any():
        good, bad = _through(p[k], way[k], p[o], way[o], hit[o], (loops + 0.5) * width)
        hit[k] = (hit[k] | good) & ~bad
    return i, hit, mm


def _runs(hit, mm):
    """[(mm, taken)] along one line, no run shorter than SHORT but for a line that is short itself."""
    at = np.flatnonzero(np.diff(hit.astype(int))) + 1
    out = [[float(q.sum()), bool(h[0])] for q, h in zip(np.split(mm, at), np.split(hit, at))]
    while len(out) > 1 and min(out)[0] < SHORT:
        k = out.index(min(out)); out[k][1] = not out[k][1]
        new = [out[0]]
        for r in out[1:]:
            if r[1] == new[-1][1]:
                new[-1][0] += r[0]
            else:
                new.append(r)
        out = new
    return out


def _cut(row, segs, runs, absolute):
    """The G-code line in pieces of the lengths in runs: the same path, the same plastic."""
    code, _, note = row.partition(";")
    v = {a: float(x) for a, x in _WORD.findall(code)}
    x0, y0, e, g = segs[0].x0, segs[0].y0, sum(s.e for s in segs), code[:3]
    x1, y1, e0 = v.get("X", x0), v.get("Y", y0), v["E"] - e if absolute else 0.0
    arc = g in ("G2 ", "G3 ")
    if arc:
        cx, cy = x0 + v.get("I", 0.0), y0 + v.get("J", 0.0); r = math.hypot(x0 - cx, y0 - cy)
        a0, turn = math.atan2(y0 - cy, x0 - cx), math.atan2(y1 - cy, x1 - cx)
        turn = -((a0 - turn) % (2 * math.pi) or 2 * math.pi) if g == "G2 " else (turn - a0) % (2 * math.pi) or 2 * math.pi
    whole, done, was, x, y, out = sum(q for q, _ in runs), 0.0, 0.0, x0, y0, []
    for n, (q, _) in enumerate(runs):
        done += q; t = done / whole
        if n == len(runs) - 1:
            u, w, t = x1, y1, 1.0
        elif arc:
            u, w = round(cx + r * math.cos(a0 + turn * t), 3), round(cy + r * math.sin(a0 + turn * t), 3)
        else:
            u, w = round(x0 + (x1 - x0) * t, 3), round(y0 + (y1 - y0) * t, 3)
        now = round(e * t, 5)
        out.append(f"{g}X{u:.3f} Y{w:.3f}" + (f" I{cx - x:.3f} J{cy - y:.3f}" if arc else "") + f" E{e0 + now if absolute else now - was:.5f}"
                   + (f" F{v['F']:g}" if n == 0 and "F" in v else "") + (f" ;{note}" if n == 0 and note else ""))
        x, y, was = u, w, now
    return out


def cut(gcode, segs, objects, what, loops=2):
    """(the G-code with the lines cut where a mark begins and ends, the motion lines of it, as inside_details.ordinals,
    that print the marked places). objects: {(number, name) of the labels: marks of give_back}; what: "speed" or "time".
    See _of for the walls behind a marked one."""
    rows = gcode.splitlines()
    parts, name = [(0, None)], None
    for i, ln in enumerate(rows):
        if ln.startswith("; printing object "):
            m = re.match(r"; printing object (.*) id:(\d+) copy (\d+)", ln)
            name = ((int(m.group(2)), m.group(1)), int(m.group(3))) if m else None
            parts.append((i, name))
    starts = np.array([i for i, _ in parts])
    by = {}
    ss = [s for s in segs if s.e > 0 and s.line >= 0 and s.length > 0 and s.feature.strip().lower() in idt._WALLS + idt._TOPS]
    for s, w in zip(ss, np.searchsorted(starts, [s.line for s in ss], side="right") - 1):
        if parts[w][1] and parts[w][1][0] in objects:
            by.setdefault(parts[w][1], {}).setdefault(round(s.z, 3), []).append(s)
    runs, of = {}, {}
    for (obj, _), layers in by.items():
        marks = [m for m in ((z, mid, [r for r, off in a if what in off]) for z, mid, a in objects[obj]) if m[2]]
        outer = {z: [s for s in la if s.feature.strip().lower() == "outer wall"] for z, la in layers.items()}
        got, shift = {}, []
        for z, mid, areas in marks:
            k = min(layers, key=lambda q: abs(q - z))
            if abs(k - z) > 0.02 or not outer[k]:
                continue
            got[k] = areas
            q = np.array([(s.x, s.y) for s in outer[k]] + [(s.x0, s.y0) for s in outer[k]])
            shift.append((q.min(0) + q.max(0)) / 2 - mid)
        if not shift:
            continue
        shift = np.median(shift, axis=0)                 # where this copy stands on the bed
        for z, areas in got.items():
            la = layers[z]
            i, hit, mm = _of(la, [[q + shift for q in r] for r in areas], loops)
            if not hit.any():
                continue
            line = np.array([s.line for s in la])[i]
            at = np.r_[0, np.flatnonzero(np.diff(line)) + 1, len(line)]      # the pieces of a line stand together
            some = np.add.reduceat(hit, at[:-1], dtype=int)
            for a, b, n in zip(at[:-1], at[1:], some):
                if n:
                    runs[int(line[a])] = [[0.0, True]] if n == b - a else _runs(hit[a:b], mm[a:b])
            for s in la:
                if s.line in runs:
                    of.setdefault(s.line, []).append(s)
    out, marked_lines, n, absolute = [], set(), 0, False
    for i, ln in enumerate(rows):
        if ln.startswith(("M82", "M83")):
            absolute = ln.startswith("M82")
        if not ln.startswith(idt._MOTION):
            out.append(ln)
            continue
        q, new = runs.get(i, [(0.0, False)]), [ln]
        if len(q) > 1:
            if re.search(r"Z-?[\d.]", ln.split(";")[0]):     # a scarf seam: its plastic is not even along the line
                q = [(0.0, all(h for _, h in q))]
            else:
                new = _cut(ln, of[i], q, absolute)
        marked_lines.update(n + k for k, (_, h) in enumerate(q) if h)
        n += len(new); out += new
    return "\n".join(out) + "\n" * gcode.endswith("\n"), frozenset(marked_lines)


def store():
    """The marks of the last slices, {(object number, name): (who gave them back, marks)}. One for all the plugins that
    carry this module: the first of them on the list gives the places back, the others find nothing to give."""
    return sys.modules.setdefault("_even_marks", types.ModuleType("_even_marks")).__dict__.setdefault("marks", {})


def on_slice(orca, ctx, who):
    """The step right after slicing: the marked places go back into the part. Returns a line for the log, or None."""
    marks = marked(ctx.print.config_value)
    n = next((k for k, o in enumerate(ctx.print.objects()) if o.id() == ctx.object.id()), 0)     # as in the G-code's labels
    key, kept = (n, str(ctx.object.model_object().name)), store()
    seen, lost = give_back(orca.host, list(ctx.object.layers()), marks) if marks else ([], 0)
    if seen:
        kept[key] = (who, seen)
        return f"object {n}: {len(seen)} layers marked with filament {', '.join(map(str, sorted(marks)))}" + (f", {lost} without a part" if lost else "")
    if not marks or kept.get(key, (who,))[0] == who:
        kept.pop(key, None)
    return None
