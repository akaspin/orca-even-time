"""A filament that only marks places. A copy of the part's filament whose notes say `even_speed: off` (or
`even_time: off`) is painted on the part or given to a modifier. The slicer makes such a place a body of its own with
a filament change on every layer. Right after slicing it is put back into the part: no change, no seam inside the
wall, and the outline of the place is kept as the mark."""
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
    n = np.zeros(len(p), int)
    for q in rings:
        n += idt._in_poly(p, q)
    return (n & 1).astype(bool)


def lines(gcode, segs, objects, what, loops=2):
    """The motion lines (ordinals, as inside_details.ordinals) that print the marked places. objects: {(number, name)
    of the labels: marks of give_back}; what: "speed" or "time". Inner walls that back an outer wall outside of the marks
    are not among them: what backs a visible wall shows on it."""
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
    out = set()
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
            mid = np.array([((s.x + s.x0) / 2, (s.y + s.y0) / 2) for s in la]) - shift
            hit = np.zeros(len(la), bool)
            for rings in areas:
                hit |= _inside(mid, rings)
            kind = [s.feature.strip().lower() for s in la]
            seen = [s for s, h, k in zip(la, hit, kind) if k == "outer wall" and not h]
            if seen:
                width = float(np.median([s.width for s in la if s.width > 0] or [0.45]))
                a = np.array([(s.x0, s.y0) for s in seen]) - shift
                b = np.array([(s.x, s.y) for s in seen]) - shift
                inner = np.array([k in ("inner wall", "gap infill") for k in kind])
                hit &= ~(inner & idt._near(mid, a, b, (loops + 0.5) * width))
            out.update(s.line for s, h in zip(la, hit) if h)
    num = idt.ordinals(rows)
    return frozenset(num[i] for i in out if i in num)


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
