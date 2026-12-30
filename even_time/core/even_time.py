#!/usr/bin/env python3
"""Layer time smoothed by a sacrificial tower.

  even_time.py <in.gcode> <out.gcode> [--set slope=3 ...]

The whole slice is measured first. Over its layer-time graph the lowest curve is drawn that never goes
below it and never changes faster than `slope` percent per mm of height: a long gradient, not one level; only
around a single slow layer the times are level for `level` mm. A tower
next to the part, of the shape and size the slicer's prime tower settings give, is printed at the start of every layer: fast where the layer is long enough,
slower where it is short of the curve; what the slowest tower cannot take is a pause above it.
Only walls that would show a line are smoothed: a lattice whose outline jumps every few layers is left alone, so is a
part whose layer time drifts slowly, and above the last wall that needs it there is no tower.
The part's own moves stay byte for byte as they are.

With the slicer's own prime tower in the print (several filaments) that one is used: its outline is
slowed where a layer is short of the curve (purging is not touched), and above the last filament
change, where the slicer stops the tower, its outline goes on up with more walls inside.
Where the whole outline breaks at one layer (a pyramid on a cube, a ledge all around), the curve starts anew:
the edge of the shape hides the step in layer time. Up to max_s the gradient is a share of the layer time; the longer a layer takes beyond it, the bigger a
step may be (`felt`): the wall under the nozzle is then nearly as cold as the chamber, and one very slow layer does not
stretch all its neighbours.
Change times (hotend change, load, unload) come from the printer profile through the time model.
"""
import argparse
import itertools
import math
import re
import sys
from pathlib import Path

STAMP = "; even_time"
MARK = ("; CHANGE_LAYER", "; Z_HEIGHT:", "; LAYER_HEIGHT:")
LAYER, FAN_MARK = "; CHANGE_LAYER", ";_SET_FAN_SPEED_CHANGING_LAYER"
WIDTH = WIDTH1 = 0.5                                 # line width of the tower, the slicer's own (nozzle x 1.25); first layer
TRAVEL, LIFT = 60000, 0.4
SPARE_MIN = 10.0                                     # mm/s, no slower on the walls nobody looks at
# key: (default, lowest, highest)
OPTIONS = {
    "slope": (3.0, 0.5, 50.0),             # %/mm, the layer time changes no faster than this
    "level": (0.0, 0.0, 1000.0),           # mm level above and below a single slow layer; a printed gradient was better
    "max_s": (60.0, 5.0, 600.0),           # s, beyond it a step in time counts less and less
    "speed_min": (5.0, 2.0, 500.0),        # mm/s on the tower where time is short; its looks do not matter
    "pause": (True, None, None),           # wait above the tower where the slowest tower is not enough
    "inside": (False, None, None),         # walls inside recesses (inside_details) are slowed before the tower is
    "gap": (6.0, 2.0, 100.0),              # own tower: mm to the part
}
_W = re.compile(r"([XYZEFS])(-?\d*\.?\d+)")


class Unsuited(Exception):
    pass


class Needless(Unsuited):
    """Nothing to do; any other Unsuited is for the user to put right."""


def check_last(cfg, name="Even Time"):
    """The tower fills the layer times it sees, so nothing may change the G-code after it. The slicer runs
    the plugins in the order of this list."""
    caps = [c.split(";")[0] for c in re.findall(r'"([^"]*)"', cfg.get("slicing_pipeline_plugin", ""))]
    if name in caps and caps[-1] != name:
        after = ", ".join(caps[len(caps) - caps[::-1].index(name):])
        raise Unsuited(f"{after} runs after {name}. {name} has to be the last one in the Slicing Pipeline Plugin "
                       "list (process, Others): remove it there and add it again")


def options(cfg=None):
    """Settings with the defaults filled in; a value that is no number or out of range is put right."""
    out = {}
    for k, (d, lo, hi) in OPTIONS.items():
        v = (cfg or {}).get(k, d)
        if lo is None:
            out[k] = v if isinstance(v, bool) else d
            continue
        try:
            v = float(v)
            v = min(hi, max(lo, v)) if math.isfinite(v) else d
        except (TypeError, ValueError):
            v = d
        out[k] = type(d)(v)
    return out


def _nums(v):
    return [float(x) for x in re.findall(r"-?\d+\.?\d*", str(v))]


def stop_line(lines):
    """Where the print ends: the end g-code of the last filament, or of the machine."""
    k = next((i for i in range(len(lines) - 1, -1, -1) if lines[i].startswith(LAYER)), 0)
    m = next((i for i in range(k, len(lines)) if lines[i].startswith("; MACHINE_END_GCODE_START")), len(lines))
    return next((i for i in range(m - 1, k, -1) if lines[i].startswith("; filament end gcode")), m)


def scan(lines, cfg):
    """Layers with what the machine state is where the tower goes in, and the box of all extrusion."""
    layers, box = [], [1e9, 1e9, -1e9, -1e9]
    x = y = z = 0.0
    feed = acc = None; feat = width = None; debt = 0.0; cur = None
    end = stop_line(lines); fil = 0; n_fil = max(1, len(_nums(cfg.get("filament_diameter", "1.75")))); swap = False; wall = None; purge = None
    for i, ln in enumerate(lines):
        m = re.match(r"(?:T|M1020 S)(\d+)", ln)
        if m and int(m[1]) < n_fil:
            if cur and int(m[1]) != fil:
                cur["changes"] += 1
            fil = int(m[1])
        if ln.startswith("; CP TOOLCHANGE"):
            swap = "START" in ln
            if swap:
                purge = i
            elif cur and purge is not None:
                cur["purges"].append((purge, i)); purge = None
        elif ln.startswith("; WIPE_TOWER_START") and not swap:
            wall = {"a": i, "x": x, "y": y, "feed": feed, "fil": fil}
        elif ln.startswith("; WIPE_TOWER_END") and wall and cur:
            cur["walls"].append(dict(wall, b=i)); wall = None
        if ln.startswith(LAYER):
            if layers:
                layers[-1]["tail"] = dict(feed=feed, acc=acc, feat=feat, width=width, debt=debt, z=z, fil=fil, xy=(x, y))
            cur = {"start": i, "at": None, "z": None, "h": None, "outer": 0.0, "walls": [], "changes": 0, "purges": [], "part": False, "mark": len(layers), "objs": {}}
            if not layers:
                debt = 0.0
            layers.append(cur)
        elif cur is None:
            continue
        elif ln.startswith("; Z_HEIGHT:"):
            cur["z"] = float(ln.split(":")[1])
        elif ln.startswith("; LAYER_HEIGHT:"):                 # comes again inside the layer: a thick bridge, a support
            cur["h"] = cur["h"] or float(ln.split(":")[1])
        elif ln.startswith("; start printing object"):
            cur["objs"].setdefault(ln, i)
        elif ln.startswith("; FEATURE:"):
            feat = ln
        elif ln.startswith("; LINE_WIDTH:"):
            width = ln
        elif i == end:
            cur = None
        elif ln.startswith(FAN_MARK) and cur["at"] is None:
            cur.update(at=i + 1, feed=feed, acc=acc, feat=feat, width=width, debt=debt, prev_z=z, fil=fil, xy=(x, y))
        elif ln.startswith("M204 S"):
            acc = ln.split(";")[0].strip()
        elif ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
            w = {k: float(v) for k, v in _W.findall(ln.split(";")[0])}
            nx, ny = w.get("X", x), w.get("Y", y)
            z = w.get("Z", z); feed = w.get("F", feed); e = w.get("E", 0.0)
            if e > 0 and debt <= 1e-6 and ("X" in w or "Y" in w):
                for px, py in ((x, y), (nx, ny)):
                    box = [min(box[0], px), min(box[1], py), max(box[2], px), max(box[3], py)]
                if feat and not re.search("Support|Skirt|Brim|Prime tower|Anchor", feat):
                    cur["part"] = True
                if feat and "uter wall" in feat:
                    cur["outer"] += math.hypot(nx - x, ny - y)
            debt = max(0.0, debt - e)
            x, y = nx, ny
    if layers:
        layers[-1]["end"] = end
    if not layers:
        raise Unsuited("no layer marks in the G-code")
    if any(la["at"] is None or la["z"] is None for la in layers):
        raise Unsuited("a layer change without the slicer's marks")
    zs = [la["z"] for la in layers]
    if any(b < a - 1e-6 for a, b in zip(zs, zs[1:])):
        raise Unsuited("several objects printed one after another: switch the print sequence to By layer")
    if str(cfg.get("use_relative_e_distances", "1")).strip() not in ("1", "true", "['1']"):
        raise Unsuited("absolute extrusion is not supported")
    layers = joined(layers); off = (_nums(cfg.get("z_offset", "0")) or [0.0])[0]
    for la in layers:
        la["at_z"] = la["z"] + off                         # the layer marks do not count the Z offset, the moves do
    closings(lines, layers)
    for la in layers:
        la["back"] = goes_on(lines, la["at"])
    return layers, box


def joined(layers):
    """Supports with their own layer height put layers without the part between its layers (0.06 mm, 1 s): each of them
    belongs to the layer of the part above it. As layers of their own they got a tower too, and what the walls see jumped.
    So do layers of different parts a hair apart (Precise Z height ends each part with layers of its own: 7.19 and 7.2)."""
    def join(a, rest, b):
        b.update({k: a[k] for k in ("start", "at", "feed", "acc", "feat", "width", "debt", "prev_z", "fil", "mark", "xy")},
                 changes=b["changes"] + sum(q["changes"] for q in rest), outer=b["outer"] + sum(q["outer"] for q in rest), objs={**b["objs"], **{k: i for q in rest for k, i in q["objs"].items()}})
    top = max((la["h"] or 0.0 for la in layers if la["part"]), default=0.0); out, wait = [], []
    for la in layers:
        if not la["part"] and not la["walls"] and not la["purges"]:
            wait.append(la); continue
        h = la["z"] - out[-1]["z"] if out else la["z"]
        if wait and out and out[-1]["part"] and la["part"] and not la["walls"] and h <= top * 1.05:
            join(wait[0], wait, la); wait = []
        elif not wait and len(out) > 1 and out[-1]["part"] and la["part"] and not la["walls"] and not out[-1]["walls"] and not la["purges"] and not out[-1]["purges"] \
                and h <= .3 * top and la["z"] - out[-2]["z"] <= top * 1.05 and la["objs"] and out[-1]["objs"] and not la["objs"].keys() & out[-1]["objs"].keys():
            a = out.pop(); join(a, [a], la)
        out += wait + [la]; wait = []
    out += wait
    for a, b in zip([{"z": 0.0}] + out, out):             # what the tower has to fill
        b["h"] = b["z"] - a["z"] if b["z"] - a["z"] > .01 else b["h"] or .2
    return out


PASSING = (";", "M73", "M106", "M107", "M204", "M205", "SET_VELOCITY_LIMIT", "G4", "M400")      # may stand inside a retraction


def closings(lines, layers):
    """Where each layer is over: la["over"] = (first line of the next layer's mark, one past the mark, one past the retraction,
    wipe and object label the slicer writes behind it) and the state there. A tower in front of the walls puts off all of them
    but those of a layer that begins with its outer wall (over a hole, the last one of a wall): the nozzle came back there after
    17 s instead of 38. Behind the walls it delays every layer alike."""
    for la, nx in zip(layers, layers[1:]):
        a = b = nx["start"]
        while b < nx["at"] and lines[b].startswith(MARK):
            b += 1
        k = c = b; debt, feed, wipe = la["tail"]["debt"], la["tail"]["feed"], False; x, y = la["tail"]["xy"]; now = (debt, feed, (x, y))      # now: at c
        while k < nx["at"]:
            ln = lines[k]
            if ln.startswith("; WIPE_START"):
                wipe = True
            elif ln.startswith("; WIPE_END"):
                wipe = False; c = k + 1; now = (debt, feed, (x, y))
            elif ln.startswith("; stop printing object") or ln.startswith("M625"):
                c = c if wipe else k + 1
            elif ln[:3] in ("G0 ", "G1 "):
                w = {q: float(v) for q, v in _W.findall(ln.split(";")[0])}
                if not wipe and ("X" in w or "Y" in w or "Z" in w or w.get("E", 0.0) > 0):
                    break
                debt = max(0.0, debt - w.get("E", 0.0)); feed = w.get("F", feed); x, y = w.get("X", x), w.get("Y", y)
                if not wipe:
                    c = k + 1; now = (debt, feed, (x, y))
            elif ln.strip() and not ln.startswith(PASSING):
                break
            k += 1
        la["over"] = (a, b, c); la["close"] = {**la["tail"], "feed": now[1], "debt": now[0], "xy": now[2], "back": goes_on(lines, c), "h": la["h"], "z": la["z"], "at_z": la["at_z"], "prev_z": la["tail"]["z"]}


_IJ = re.compile(r"([IJ])(-?\d*\.?\d+)")
SPOT = 2.0                                           # mm, the grid the free spots between the parts are looked for on


def taken(lines):
    """Cells of the plate something is printed on, in any layer."""
    out = set(); x = y = debt = 0.0
    for ln in itertools.islice(lines, next((i for i, q in enumerate(lines) if q.startswith(LAYER)), 0), stop_line(lines)):
        if ln[:3] not in ("G0 ", "G1 ", "G2 ", "G3 "):
            continue
        w = {k: float(v) for k, v in _W.findall(ln.split(";")[0])}; nx, ny, e = w.get("X", x), w.get("Y", y), w.get("E", 0.0)
        if e > 0 and debt <= 1e-6 and (nx != x or ny != y):
            r = 0.0
            if ln[:2] in ("G2", "G3"):                         # the whole circle of the arc, for simplicity up to its chord
                c = {k: float(v) for k, v in _IJ.findall(ln.split(";")[0])}
                r = min(math.hypot(c.get("I", 0.0), c.get("J", 0.0)), math.hypot(nx - x, ny - y))
            n = int(math.hypot(nx - x, ny - y) / SPOT) + 1; k = math.ceil(r / SPOT)
            for q in range(n + 1):
                a, b = int((x + (nx - x) * q / n) // SPOT), int((y + (ny - y) * q / n) // SPOT)
                if k:
                    out.update((a + i, b + j) for i in range(-k, k + 1) for j in range(-k, k + 1))
                else:
                    out.add((a, b))
        debt = max(0.0, debt - e); x, y = nx, ny
    return out


def between(cells, area, hx, hy, mid):
    """Centre of a free spot of the plate for the tower, the nearest to mid, or None. hx, hy: half its size with the gap."""
    x0, y0, x1, y1 = area; w, h = int(x1 // SPOT) + 2, int(y1 // SPOT) + 2
    pre = [[0] * (w + 1) for _ in range(h + 1)]               # cells taken in the rectangle from the corner
    for j in range(h):
        row = 0
        for i in range(w):
            row += (i, j) in cells; pre[j + 1][i + 1] = pre[j][i + 1] + row
    best = None
    for j in range(int((y1 - y0) // SPOT) + 1):
        for i in range(int((x1 - x0) // SPOT) + 1):
            cx, cy = x0 + i * SPOT, y0 + j * SPOT; d = math.hypot(cx - mid[0], cy - mid[1])
            if best and d >= best[0]:
                continue
            a, b = max(0, int((cx - hx) // SPOT)), max(0, int((cy - hy) // SPOT))
            c, e = min(w, int((cx + hx) // SPOT) + 1), min(h, int((cy + hy) // SPOT) + 1)
            if pre[e][c] - pre[b][c] - pre[e][a] + pre[b][a] == 0:
                best = d, cx, cy
    return best and (round(best[1], 3), round(best[2], 3))


def place(box, cfg, hx, hy, gap, lines=()):
    """Centre of the tower: beside the parts, else the nearest free spot between them; inside the area both of the plate
    and of every nozzle, off the zones the printer keeps for itself. Where the slicer would put its own prime tower does not
    count: with one filament it draws none, so nobody sees or moves that spot."""
    areas = []
    for a in [str(cfg.get("printable_area", ""))] + str(cfg.get("extruder_printable_area", "")).split("#"):
        n = _nums(a.replace("x", " "))
        if len(n) >= 6:
            areas.append((min(n[::2]), min(n[1::2]), max(n[::2]), max(n[1::2])))
    if not areas:
        raise Unsuited("the plate size is not in the G-code")
    x0, y0 = max(a[0] for a in areas) + 5, max(a[1] for a in areas) + 5
    x1, y1 = min(a[2] for a in areas) - 5, min(a[3] for a in areas) - 5
    kept = [(min(n[::2]), min(n[1::2]), max(n[::2]), max(n[1::2])) for a in str(cfg.get("bed_exclude_area", "")).split("#")
            if len(n := _nums(a.replace("x", " "))) >= 6]
    clear = lambda x, y: not any(a - hx < x < c + hx and b - hy < y < d + hy for a, b, c, d in kept)
    mx, my = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    for cx, cy in ((box[2] + gap + hx, my), (box[0] - gap - hx, my), (mx, box[3] + gap + hy), (mx, box[1] - gap - hy)):
        if x0 + hx <= cx <= x1 - hx and y0 + hy <= cy <= y1 - hy and clear(cx, cy):
            return round(cx, 3), round(cy, 3)
    if x1 - hx >= x0 + hx and y1 - hy >= y0 + hy:
        used = taken(lines) | {(i, j) for a, b, c, d in kept for i in range(int(a // SPOT), int(c // SPOT) + 1) for j in range(int(b // SPOT), int(d // SPOT) + 1)}
        c = between(used, (x0 + hx, y0 + hy, x1 - hx, y1 - hy), hx + gap, hy + gap, (mx, my)) if lines else None
        if c:
            return c
    raise Unsuited(f"no room for the tower: it needs a free spot of {2 * (hx + gap):.0f} x {2 * (hy + gap):.0f} mm between the parts. "
                   "Move them apart or to another plate, or switch Even Time off for this one")


def felt(t, max_s):
    """The layer time as the wall feels it. In a steady print the top of a wall is warmer than the chamber by about C / t (the
    heat of a layer over its time), and it is a step of that warmth that shows: up to max_s seconds count as they are,
    beyond it the same share stands for the same step of warmth. 60 -> 110 s was a visible line on a printed frame."""
    return t if t <= max_s else max_s * math.exp(1 - max_s / t)


def spent(e, max_s, most):
    """felt() turned around: seconds, no more than `most`, the slowest layer there is."""
    if e <= max_s:
        return e
    k = 1 - math.log(e / max_s)
    return min(most, max_s / k) if k > 1e-9 else most


TURNS = 60.0                                         # s, the most max_s may be where parts take turns


def scale(max_s, turns):
    """(felt, spent) for a stretch of layers. Where parts take turns one waits for one layer of its neighbour, then for two:
    above the limit no seconds put in make such times alike, they feed themselves, so all above it counts as the limit."""
    if turns:
        top = min(max_s, TURNS)
        return (lambda t: min(t, top)), (lambda e, most: e)
    return (lambda t: felt(t, max_s)), (lambda e, most: spent(e, max_s, most))


def curve(z, t, slope):
    """The lowest curve that is nowhere below t and changes by no more than `slope` percent of itself per mm of
    height: from every long layer it runs down both ways over as much height as that takes. It need not be level:
    only a change within a few millimetres is seen on a wall."""
    out = list(t)
    for way in (range(1, len(z)), range(len(z) - 2, -1, -1)):
        for i in way:
            k = i - way.step
            out[i] = max(out[i], out[k] * math.exp(-slope / 100 * abs(z[i] - z[k])))
    return out


ROUND = 4.0                                          # mm to each side over which the bends of the curve are rounded


def soft(z, t, slope):
    """curve() without its bends. Where two gradients meet, and on top of a long layer, `curve` turns at once, and a
    turn is seen before a slope is: the curve is averaged over ROUND mm to each side and lifted where that took it
    below t."""
    n = len(z)
    if n < 3:
        return curve(z, t, slope)
    near = []
    for i in range(n):
        a = b = i
        while a > 0 and z[i] - z[a - 1] < ROUND:
            a -= 1
        while b < n - 1 and z[b + 1] - z[i] < ROUND:
            b += 1
        r = min(ROUND, z[i] - z[0], z[-1] - z[i])            # as far up as down, or a slope would bend at the ends
        w = [(j, (1 + math.cos(math.pi * (z[j] - z[i]) / r)) * (z[min(j + 1, n - 1)] - z[max(j - 1, 0)])) for j in range(a, b + 1)
             if r > 0 and abs(z[j] - z[i]) < r] or [(i, 1.0)]
        k = sum(q for _, q in w); near.append([(j, q / k) for j, q in w])
    want = [math.log(max(q, 0.1)) for q in t]; up = want[:]
    for _ in range(12):
        c = [math.log(q) for q in curve(z, [math.exp(q) for q in up], slope)]
        out = [sum(c[j] * q for j, q in w) for w in near]
        low = [a - b for a, b in zip(want, out)]
        if max(low) < 0.002:
            break
        up = [a + max(0.0, b) for a, b in zip(up, low)]
    return [max(a, math.exp(b)) for a, b in zip(t, out)]


BRIEF = 1.0                                          # mm; slow layers over less than twice this are a groove, not the part's shape
DRIFT = 1.0                                          # %/mm; a part whose own time changes this fast gets no level stretch


def goals(z, t, slope, level):
    """What the layer times should be: nowhere faster than the gradient. A brief slow stretch (a bridge, a solid
    layer) on a wall that is even otherwise is one deep groove: the layers up to `level` mm around it are brought to
    its time, the gradient begins after them. Where the part itself gets quicker (a pyramid), the shorter the
    level stretch, down to none: the times keep changing anyway. The solid layers at its ends are no groove either."""
    n = len(z); near = lambda s, r, f: [f(s[j] for j in range(n) if abs(z[j] - z[i]) <= r + 1e-6) for i in range(n)]
    base = near(near(t, BRIEF, min), BRIEF, max); out = list(t)
    for i in range(n):
        if level > 0 and t[i] > base[i] * 1.03 + 0.3 and min(z[i] - z[0], z[-1] - z[i]) > 2 * BRIEF:
            at = [j for j in range(n) if abs(z[j] - z[i]) <= level]
            a, b = at[0], at[-1]
            drift = 100 * abs(math.log(max(base[b], .1) / max(base[a], .1))) / max(z[b] - z[a], 1.0)
            r = level * max(0.0, 1 - drift / DRIFT)
            for j in at:
                if abs(z[j] - z[i]) <= r:
                    out[j] = max(out[j], t[i])
    return soft(z, out, slope)


def _f(v, n=3):
    s = f"{v:.{n}f}".rstrip("0").rstrip(".")
    return s.replace("-0.", "-.") if s.startswith("-0.") else (s[1:] if s.startswith("0.") else s or "0")


def min_depth(height):
    """The slicer's least tower depth for a print height (WipeTower::get_limit_depth_by_height)."""
    t = ((5.0, 5.0), (100.0, 20.0), (250.0, 40.0), (350.0, 60.0))
    for (h0, d0), (h1, d1) in zip(t, t[1:]):
        if height < h1:
            return d0 + max(0.0, height - h0) / (h1 - h0) * (d1 - d0)
    return t[-1][1]


def own_shape(cfg, height):
    """What the slicer's prime tower settings make of a tower without purging. The slicer turns a tower of
    prime_tower_width x depth into a square of the same area when it has ribs (plan_tower_new)."""
    def num(k, d):
        return (_nums(cfg.get(k, d)) or [d])[0]

    kind = str(cfg.get("wipe_tower_wall_type", "rib")).strip().strip('"')
    w, d = max(10.0, num("prime_tower_width", 60.0)), min_depth(height)
    if kind == "rib":
        w = d = math.ceil(math.sqrt(w * d) / WIDTH1 - 1e-6) * WIDTH1
    brim = num("prime_tower_brim_width", -1.0)
    return {"kind": kind, "w": w, "d": d, "rib": min(num("wipe_tower_rib_width", 8.0), min(w, d) / 2) if kind == "rib" else 0.0,
            "extra": max(0.0, num("wipe_tower_extra_rib_length", 0.0)) / 2, "height": height,
            "fillet": kind == "rib" and str(cfg.get("wipe_tower_fillet_wall", "1")).strip() in ("1", "true"),
            "turn": math.radians(num("wipe_tower_rotation_angle", 0.0)),
            "brim": brim if brim >= 0 else min(8.0, height * .08)}


def contour(lines, la):
    """Outer walls of a layer: (points about 1 mm apart, a list per loop; segments the walls are made of). Overhang walls count
    as segments only: inner walls carry that name too."""
    pts, segs, x, y, feat, last = [], [], 0.0, 0.0, "", None
    for ln in lines[la["start"]:la["end_"]]:
        if ln.startswith("; FEATURE:"):
            feat = ln
        elif ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
            w = {k: float(v) for k, v in re.findall(r"([XYEIJ])(-?\d*\.?\d+)", ln.split(";")[0])}
            nx, ny = w.get("X", x), w.get("Y", y)
            if w.get("E", 0.0) > 0 and (nx, ny) != (x, y) and ("uter wall" in feat or "verhang wall" in feat):
                way = [(x, y), (nx, ny)]
                if "uter wall" in feat and (not pts or last != (x, y)):
                    pts.append([])
                last = (nx, ny)
                if ln[1] in "23":
                    cx, cy = x + w.get("I", 0.0), y + w.get("J", 0.0); r = math.hypot(x - cx, y - cy)
                    a, b = math.atan2(y - cy, x - cx), math.atan2(ny - cy, nx - cx)
                    turn = (a - b if ln[1] == "2" else b - a) % (2 * math.pi) or 2 * math.pi
                    k = max(1, math.ceil(r * turn / 0.5)); s = -turn / k if ln[1] == "2" else turn / k
                    way = [(cx + r * math.cos(a + s * i), cy + r * math.sin(a + s * i)) for i in range(k)] + [(nx, ny)]
                for p, q in zip(way, way[1:]):
                    segs.append((*p, *q))
                    if "uter wall" in feat:
                        k = max(1, round(math.dist(p, q)))
                        pts[-1] += [(p[0] + (q[0] - p[0]) * (i + .5) / k, p[1] + (q[1] - p[1]) * (i + .5) / k) for i in range(k)]
            x, y = nx, ny
    return pts, segs


def breaks(lines, layers, at, angle=25.0, share=0.95, samples=60):
    """Of the layers `at`, those above which the wall changes direction (by `angle` or more) along every
    loop of the outline: over three layers up and down (not noise of the path) and over one (this very layer). The first
    layer is left out: the slicer makes it smaller (elephant foot)."""
    for a, b in zip(layers, layers[1:]):
        a["end_"] = b["start"]
    layers[-1]["end_"] = layers[-1]["end"]
    kept = {}

    def get(i):
        if i not in kept:
            kept[i] = contour(lines, layers[i])
        return kept[i]

    def move(p, segs):
        """From p to the nearest point of the walls."""
        best, to = 1e18, (99.0, 0.0)
        for ax, ay, bx, by in segs:
            dx, dy = bx - ax, by - ay
            t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy or 1.0)))
            ux, uy = ax + dx * t - p[0], ay + dy * t - p[1]
            if ux * ux + uy * uy < best:
                best, to = ux * ux + uy * uy, (ux, uy)
        return to

    def turns(i, pts, span):
        lo, hi = max(1, i - span), min(len(layers) - 1, i + span)
        if not lo < i < hi:
            return False
        h0, h1 = layers[i]["z"] - layers[lo]["z"], layers[hi]["z"] - layers[i]["z"]; straight = 0
        for p in pts:
            a, b = move(p, get(lo)[1]), move(p, get(hi)[1])
            u, v = (-a[0], -a[1], h0), (*b, h1)
            straight += sum(q * w for q, w in zip(u, v)) > math.cos(math.radians(angle)) * math.hypot(*u) * math.hypot(*v)
            if straight > (1 - share) * len(pts):
                return False
        return True

    out = set()
    for i in at:
        loops_ = [q[::max(1, len(q) // samples)] for q in get(i)[0] if len(q) > 2]
        if loops_ and all(turns(i, q, 1) and turns(i, q, 3) for q in sorted(loops_, key=len)):
            out.add(i)
    return out


CELL = 0.4                                           # mm; a wall goes on where the next one is within 1-1.5 of these


def _cells(p):
    return {(round(x / CELL), round(y / CELL)) for x, y in p}


def _dense(segs):
    """Points no further than a cell apart along the lines."""
    out = []
    for (x0, y0), (x1, y1) in segs:
        k = max(1, math.ceil(math.dist((x0, y0), (x1, y1)) / CELL))
        out += [(x0 + (x1 - x0) * i / k, y0 + (y1 - y0) * i / k) for i in range(k + 1)]
    return out


def _wide(c):
    return {(x + i, y + j) for x, y in c for i in (-1, 0, 1) for j in (-1, 0, 1)}


def walls(lines, layers, texture=3.0, ahead=8):
    """How the outer walls run from layer to layer: (seen, whole). seen[i] = the layers since the nozzle last
    was on the walls of layer i, i included (parts of one plate with different layer heights take turns).
    whole[i] = a wall goes on from layer i to i+1 that would show a line: a surface, not a lattice whose
    outline jumps 3 times or more within `texture` mm above or below."""
    for a, b in zip(layers, layers[1:]):
        a["end_"] = b["start"]
    layers[-1]["end_"] = layers[-1]["end"]
    n = len(layers); loops_, solid = [], []
    for la in layers:
        pts, segs = contour(lines, la)
        loops_.append([c for c in (_cells(_dense(list(zip(q, q[1:])))) for q in pts if len(q) > 1) if len(c) > 1])
        solid.append(_cells(_dense([(q[:2], q[2:]) for q in segs])))
    wide = [_wide(c) for c in solid]; lw = [[_wide(c) for c in q] for q in loops_]
    up = [[None] * len(q) for q in loops_]; gone = [[1.0] * len(q) for q in loops_]; seen = [1] * n; first = [[True] * len(q) for q in loops_]
    for i in range(n):
        back = []
        for k, c in enumerate(loops_[i]):
            for j in range(i + 1, min(n, i + 1 + ahead)):
                here = c & wide[j]
                if here or lw[i][k] & solid[j]:
                    up[i][k] = j; gone[i][k] = 1 - len(here) / len(c); break
            j = next((j for j in range(i - 1, max(-1, i - 1 - ahead), -1) if c & wide[j] or lw[i][k] & solid[j]), None)
            if j is not None:
                back.append(i - j); first[i][k] = False
        seen[i] = min(back or [1])
    # the outline above may be the larger one: what of it has nothing below
    after = [[[] for _ in q] for q in loops_]; before = [[[] for _ in q] for q in loops_]
    for i in range(n):
        for k, j in enumerate(up[i]):
            if j is not None:
                for m, c in enumerate(loops_[j]):
                    if c & lw[i][k]:
                        after[i][k].append((j, m)); before[j][m].append((i, k))
    step = [[0.0] * len(q) for q in loops_]                       # share of the outline that jumps between it and the next
    for i in range(n):
        for k in range(len(loops_[i])):
            new = [1 - len(loops_[j][m] & wide[i]) / len(loops_[j][m]) for j, m in after[i][k]]
            step[i][k] = max([gone[i][k]] + new)

    def jumps(i, k, link, sign):
        """Layers with a jump of the outline (30 % of it or more) within `texture` mm of layer i, going one way."""
        now, cnt, z0 = {(i, k)}, 0, layers[i]["z"]
        while now and cnt < 3:
            nxt = {q for p in now for q in link[p[0]][p[1]]}
            nxt = {q for q in nxt if abs(layers[q[0]]["z"] - z0) <= texture}
            if nxt and max(step[a][b] for a, b in (now if sign > 0 else nxt)) >= .3:
                cnt += 1
            now = nxt
        return cnt

    whole = [False] * n
    for i in range(n):
        for k, j in enumerate(up[i]):
            if j is None or gone[i][k] > .97 or all(whole[i:j]) or jumps(i, k, before, -1) >= 3:
                continue
            if any(jumps(a, b, after, 1) < 3 for a, b in after[i][k]) or not after[i][k]:
                whole[i:j] = [True] * (j - i)
    return seen, whole


def steep(z, t, share=0.03, least=0.5):
    """Does the layer time change by more than `share` within a millimetre of height? A printed frame showed
    soft bands at 6 % a mm; a slow drift, as on a pyramid, shows nothing."""
    return any(abs(t[j] - t[i]) > max(least, share * max(t[i], t[j]))
               for i in range(len(z)) for j in range(i + 1, len(z)) if j == i + 1 or z[j] - z[i] <= 1.001)


def own_outline(sh, z, inset):
    """Outline of the own tower at height z, moved in by `inset` (out if negative), about (0, 0)."""
    a, b = sh["w"] / 2 - inset, sh["d"] / 2 - inset
    pts = [(-a, -b), (a, -b), (a, b), (-a, b)]
    k = sh["rib"] / 2 - inset
    if sh["rib"] and k > .5:
        # ribs along the diagonals; their extra length shrinks to nothing at the top, as the slicer's does
        n = math.hypot(sh["w"], sh["d"]); ux, uy = sh["w"] / n, sh["d"] / n
        tip = n / 2 + sh["extra"] * max(0.0, 1 - z / sh["height"]) - inset
        c1 = []
        for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            dx, dy = sx * ux, sy * uy; px, py = -dy, dx            # along the rib, to its left
            left, right = [], []
            for s_, side in ((1, left), (-1, right)):
                ox, oy = s_ * k * px, s_ * k * py
                # where the rib's edge line leaves the body: through x = +-a or y = +-b, the nearer one
                t = min((sx * a - ox) / dx, (sy * b - oy) / dy)
                side.append((ox + dx * t, oy + dy * t)); side.append((ox + dx * tip, oy + dy * tip))
            c1 += [right[0], right[1], left[1], left[0]] if tip > 0 else []
        pts = c1
    if sh["fillet"]:
        pts = rounded(pts, 2.0)
    c, s = math.cos(sh["turn"]), math.sin(sh["turn"])
    return [(x * c - y * s, x * s + y * c) for x, y in pts]


def rounded(pts, r, n=6):
    """Corners replaced by arcs that start r from them (WipeTower::rounding_polygon)."""
    out = []
    for i, b in enumerate(pts):
        a, c = pts[i - 1], pts[(i + 1) % len(pts)]
        la, lc = math.dist(a, b), math.dist(b, c)
        if la < 1e-6 or lc < 1e-6:
            continue
        ua, uc = ((b[0] - a[0]) / la, (b[1] - a[1]) / la), ((c[0] - b[0]) / lc, (c[1] - b[1]) / lc)
        turn = math.atan2(ua[0] * uc[1] - ua[1] * uc[0], ua[0] * uc[0] + ua[1] * uc[1])
        if abs(turn) < math.radians(30):
            out.append(b)
            continue
        q = min(r, la / 2.1, lc / 2.1); rad = q / math.tan(abs(turn) / 2); s = 1 if turn > 0 else -1
        x, y = b[0] - ua[0] * q, b[1] - ua[1] * q; cx, cy = x - ua[1] * rad * s, y + ua[0] * rad * s
        for k in range(n + 1):
            g = turn * k / n
            out.append((cx + (x - cx) * math.cos(g) - (y - cy) * math.sin(g), cy + (x - cx) * math.sin(g) + (y - cy) * math.cos(g)))
    return out


def lattice(c, box, turn, bridging, epm):
    """What the slicer puts inside its tower on a layer without a filament change (finish_layer_new): a box
    along the walls and lines across it, `Max bridge` apart. box: the box's lines in the tower's frame."""
    x0, y0, x1, y1 = box; a, b = x0 + 2 * WIDTH, x1 - 2 * WIDTH
    if x1 - x0 < 1 or y1 - y0 < 1:
        return []
    pts = [(x1, y1, 0), (x0, y1, 1), (x0, y0, 1), (x1, y0, 1), (x1, y1, 1)]
    if b - a > WIDTH:
        n = 1 + int((b - a) / max(1.0, bridging)); up = True
        for k in range(n + 1):
            x = a + (b - a) * k / n
            pts += [(x, y0 if up else y1, 0), (x, y1 if up else y0, 1)]; up = not up
    cs, sn = math.cos(turn), math.sin(turn); o = []; last = None
    for x, y, e in pts:
        q = (x * cs - y * sn, x * sn + y * cs)
        o.append(("G1", c[0] + q[0], c[1] + q[1], None, None, math.dist(q, last) * epm if e else 0.0)); last = q
    return o


def purge_box(lines, layers, top, c, turn):
    """The slicer's tower body in the tower's own frame about c: the reach of its purge lines."""
    cs, sn = math.cos(-turn), math.sin(-turn); b = [1e9, 1e9, -1e9, -1e9]
    for la in layers[1:top + 1]:
        for a, z in la["purges"]:
            x = y = None
            for ln in lines[a:z]:
                if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
                    w = {k: float(v) for k, v in _W.findall(ln.split(";")[0])}
                    nx, ny = w.get("X", x), w.get("Y", y)
                    if w.get("E", 0.0) > 0 and None not in (x, y, nx, ny) and (nx, ny) != (x, y):
                        for px, py in ((x, y), (nx, ny)):
                            px, py = px - c[0], py - c[1]; u, v = px * cs - py * sn, px * sn + py * cs
                            b = [min(b[0], u), min(b[1], v), max(b[2], u), max(b[3], v)]
                    x, y = nx, ny
    return b if b[2] > b[0] else None


def loops(c, outlines, epm, start=None):
    """Closed outlines one after another, joined by a short printed line: the path for block()."""
    o = []; last = start
    for pts in outlines:
        if last:
            k = min(range(len(pts)), key=lambda i: math.dist(pts[i], last)); pts = pts[k:] + pts[:k]
        for i, q in enumerate([*pts, pts[0]]):
            far = last is None or (i == 0 and math.dist(q, last) > 1.5)
            o.append(("G1", c[0] + q[0], c[1] + q[1], None, None, 0.0 if far else math.dist(q, last) * epm))
            last = q
    return o


def fill(c, sh, inset_, epm, last):
    """First layer: the body of the tower inside its walls, solid."""
    a, b = sh["w"] / 2 - inset_, sh["d"] / 2 - inset_; o = []
    if a < .5 or b < .5:
        return o
    n = max(1, round(2 * b / (WIDTH1 - .043))); cs, sn = math.cos(sh["turn"]), math.sin(sh["turn"])
    pts = [(x if k % 2 else -x, -b + 2 * b * k / n) for k in range(n + 1) for x in (a, -a)]
    pts = [(x * cs - y * sn, x * sn + y * cs) for x, y in pts]
    for i, q in enumerate(pts):
        o.append(("G1", c[0] + q[0], c[1] + q[1], None, None, math.dist(q, pts[i - 1]) * epm if i else 0.0))
    return o


def changes(lines):
    """Lines of the filament changes, each with its purge: (first, one past the last). Their time does not
    count: next to a layer with a change every other one would have to wait as long."""
    out, a, b = [], None, None                  # a: a change with the slicer's tower, b: one without
    for i, ln in enumerate(lines):
        if ln.startswith("; CP TOOLCHANGE START"):
            a = i
        elif ln.startswith("; CP TOOLCHANGE END") and a is not None:
            out.append((a, i + 1)); a = None
        elif a is None and re.match(r"M620 S\d", ln):
            b = i
        elif a is None and b is not None and ln.startswith("M621 S"):
            out.append((b, i + 1)); b = None
    return out


def carried(lines, layers, swaps, cum):
    """Layers whose last filament goes on in the next one: {filament: [(layer, seconds)]}. The slicer turns
    the order around on every layer to save a change (1 2, 2 1, 1 2), so the walls of that filament get the next
    layer after its own share of the layer only, whatever the layer time is."""
    out = {}
    for i, (a, b) in enumerate(zip(layers, layers[1:])):
        last = max((q for p, q in swaps if a["start"] <= p < b["start"]), default=None)
        end = min((p for p, _ in swaps if p >= b["start"]), default=len(lines))
        if last is not None and any("wall" in q for q in lines[b["at"]:end] if q.startswith("; FEATURE:")):
            k = max([last] + [w["b"] for w in a["walls"]])
            out.setdefault(b["fil"], []).append((i, max(0.0, cum[b["at"]] - cum[min(k, b["at"])])))
    return out


def held(lines, layers, swaps, cum, parts, slope, level, max_s):
    """Waits at the start of the layers that make every filament's own share of the layer time smooth."""
    out = [0.0] * len(layers)
    for own in carried(lines, layers, swaps, cum).values():
        for a, b, need in parts:
            q = [(i, felt(t, max_s)) for i, t in own if a <= i < b]; real = dict(own); most = max((t for _, t in own), default=0.0)
            if need and len(q) > 2:
                z = [layers[i]["z"] for i, _ in q]; t = [t for _, t in q]
                if steep(z, t, slope / 100):
                    for (i, t), c in zip(q, goals(z, t, slope, level)):
                        w = spent(c, max_s, most) - real[i] if c > t else 0.0
                        out[i + 1] = w if w >= HOLD else 0.0
    return out


HOLD = 0.3                                           # s; what the way to the tower and back takes


def _dist(x, y, w, kind):
    """Length of a move to (X, Y); arcs by centre offsets I, J."""
    nx, ny = w.get("X", x), w.get("Y", y); c = math.hypot(nx - x, ny - y)
    if kind not in ("G2", "G3") or not ("I" in w or "J" in w):
        return c
    i, j = w.get("I", 0.0), w.get("J", 0.0); r = math.hypot(i, j)
    a0, a1 = math.atan2(-j, -i), math.atan2(ny - y - j, nx - x - i)
    d = (a1 - a0) if kind == "G3" else (a0 - a1)
    return r * (d % (2 * math.pi) or 2 * math.pi)


def outline(lines, la):
    """The slicer's tower outline on this layer: [(command, X, Y, I, J, E)], its length, the box."""
    path, total = [], 0.0
    for w in la["walls"]:
        x, y = w["x"], w["y"]
        for ln in lines[w["a"]:w["b"]]:
            if ln[:3] not in ("G0 ", "G1 ", "G2 ", "G3 "):
                continue
            v = {k: float(q) for k, q in re.findall(r"([XYIJE])(-?\d*\.?\d+)", ln.split(";")[0])}
            if not ("X" in v or "Y" in v):
                continue
            e = max(0.0, v.get("E", 0.0)); d = _dist(x, y, v, ln[:2])
            x, y = v.get("X", x), v.get("Y", y)
            path.append((ln[:2] if e else "G1", x, y, v.get("I") if e else None, v.get("J") if e else None, e))
            total += d if e else 0.0
    return path, total


def bead(w, h):
    return (w - h) * h + math.pi * h * h / 4


def goes_on(lines, i):
    """Does the G-code from line i print on from where the nozzle is, without a move to the place first?"""
    for ln in lines[i:]:
        if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
            w = dict(_W.findall(ln.split(";")[0]))
            if "X" in w or "Y" in w:
                return float(w.get("E", 0)) > 0
    return False


def way_back(la):
    if not la.get("back"):
        return []
    return [f"G1 X{_f(la['xy'][0])} Y{_f(la['xy'][1])} F{TRAVEL}", f"G1 Z{_f(la['prev_z'])}"]


DWELL = 180                                          # s; the longest single wait in Bambu's own start G-code


def dwell(s):
    """A wait the way the printer's own G-code waits (it has no G4 anywhere)."""
    whole, ms = divmod(round(s * 1000), 1000)
    return [f"M400 S{min(DWELL, whole - k)}" for k in range(0, whole, DWELL)] + ([f"M400 P{ms}"] if ms else [])


def block(la, first, path, width, v, pause):
    """A tower layer put in at the start of a layer; it starts and ends retracted, as it found it. The wait comes
    before the tower: what oozed out meanwhile is missing at the start of the tower then, not of the part's next line."""
    z = la["at_z"]; up = max(z, la["prev_z"] if not first else z) + LIFT; debt = la["debt"]
    x0, y0 = path[0][1:3]
    o = ["; FEATURE: Prime tower", f"; LINE_WIDTH: {_f(width)}", "M204 S6000" if first else "M204 S10000",
         f"G1 Z{_f(up)} F{TRAVEL}", f"G1 X{_f(x0)} Y{_f(y0)} F{TRAVEL}", *(dwell(pause) if pause >= 0.05 else []), f"G1 Z{_f(z)}"]
    if debt > 1e-6:
        o.append(f"G1 E{_f(debt, 5)} F1800")
    o += ["M204 S500" if first else "M204 S4000", f"G1 F{v * 60:.0f}"]
    a = len(o); slow = f"{v * 60:.0f}"; hop = False
    for c, x, y, i, j, e in path[1:]:
        if not e:
            o.append(f"G1 X{_f(x)} Y{_f(y)} F{TRAVEL // 4}"); hop = True
            continue
        if hop:
            o.append(f"G1 F{slow}"); hop = False
        ij = (f" I{_f(i)}" if i is not None else "") + (f" J{_f(j)}" if j is not None else "")
        o.append(f"{c} X{_f(x)} Y{_f(y)}{ij} E{_f(e, 5)}")
    b = len(o)
    if debt > 1e-6:
        # wipe back along the last straight move
        x, y = path[-2][1:3]
        o += [f"G1 E-{_f(debt * .7, 5)} F1800", "; WIPE_START", "G1 F6000", f"G1 X{_f(x)} Y{_f(y)} E-{_f(debt * .3, 5)}", "; WIPE_END"]
    o.append(f"G1 Z{_f(up)} F{TRAVEL}")
    o += way_back(la)
    o += [q for q in (la["acc"], la["feat"], la["width"]) if q]
    if la["feed"]:
        o.append(f"G1 F{_f(la['feed'])}")
    return o, a, b


def printing_feed(lines, la):
    """Fastest feed the slicer prints this layer's tower outline with, mm/min."""
    top = 0.0
    for w in la["walls"]:
        cur = w["feed"] or 0.0
        for ln in lines[w["a"]:w["b"]]:
            if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
                q = dict(_W.findall(ln.split(";")[0])); cur = float(q.get("F", cur))
                if float(q.get("E", 0)) > 0 and ("X" in q or "Y" in q):
                    top = max(top, cur)
    return top


def waiting(la, c, pause):
    """A pause above the tower on a layer that has none of it, retracted as the layer is there."""
    up = max(la["at_z"], la["prev_z"]) + LIFT
    o = [f"G1 Z{_f(up)} F{TRAVEL}", f"G1 X{_f(c[0])} Y{_f(c[1])} F{TRAVEL}", *dwell(pause)] + way_back(la)
    return o + ([f"G1 F{_f(la['feed'])}"] if la["feed"] else [])


def slowed(lines, la, v, pause):
    """The slicer's own tower outline with its extruding moves at v; a pause half way around it, the rest
    of the outline brings the nozzle back to pressure."""
    out = []; last = len(la["walls"]) - 1; z = la["at_z"]
    rest = ["G1 E-.4 F1800", f"G1 Z{_f(z + LIFT)} F1200", *dwell(pause), f"G1 Z{_f(z)} F1200", "G1 E.4 F1800"] if pause >= 0.05 else []
    draws = lambda q: q.get("E", 0.0) > 0 and ("X" in q or "Y" in q)
    for k, w in enumerate(la["walls"]):
        cur, eff, o = w["feed"] or 0.0, w["feed"] or 0.0, []
        left = sum(ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 ") and draws({a: float(x) for a, x in _W.findall(ln.split(";")[0])})
                   for ln in lines[w["a"]:w["b"] + 1]) // 2 if k == last and rest else -1
        for ln in lines[w["a"]:w["b"] + 1]:
            if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
                q = {a: float(x) for a, x in _W.findall(ln.split(";")[0])}
                cur = q.get("F", cur); prints = draws(q)
                if prints and left >= 0:
                    if left == 0:
                        o += rest + [f"G1 F{_f(eff)}"]
                    left -= 1
                want = min(cur, v * 60) if prints else cur
                if abs(want - eff) > .5 or "F" in q:
                    ln = re.sub(r"\s*F-?\d*\.?\d+", "", ln.split(";")[0]).rstrip()
                    ln = f"G1 F{_f(want)}" if ln in ("G0", "G1") else f"{ln} F{_f(want)}"
                eff = want
            o.append(ln)
        if left >= 0:                                        # an outline that prints nothing
            o += rest
        if abs(eff - cur) > .5 or (k == last and pause >= 0.05):
            o.append(f"G1 F{_f(cur)}")
        out.append((w["a"], w["b"] + 1, o))
    return out


# ---- parts with different layer heights ------------------------------------------------------------------------------
def tracks(layers, cum, starts, swaps, base=1):
    """{part: [(layer, seconds from the start of that layer to the part)]}: parts with different layer heights take
    turns, and what a wall sees is the time since the nozzle was on the same part the last time."""
    out = {}
    for i, (la, a) in enumerate(zip(layers, starts)):
        for k, at in la["objs"].items() if i >= base else ():    # the layers below are slow for the bed's sake
            out.setdefault(k, []).append((i, cum[at] - cum[a] - sum(cum[min(q, at)] - cum[p] for p, q in swaps if a <= p < at)))
    return {k: q for k, q in out.items() if len(q) > 2}


def rounds(track, lt):
    """[(first layer, layer after the last, seconds)] between the visits to a part; the tower stands at the end of a layer."""
    pre = [0.0] + list(itertools.accumulate(lt))
    return [(i, j, pre[j] + b - pre[i] - a) for (i, a), (j, b) in zip(track, track[1:])]


def rungs(z, wanted=None, thin=.08, thick=.28):
    """The layers the own tower is printed on, {layer: its thickness there}: the parts' layers may lie 0.04 mm apart."""
    out, last = {0: z[0]}, z[0]
    for i in range(1, len(z) - 1):
        h = z[i] - last
        if h > thin - 1e-6 and (wanted is None or i in wanted or z[i + 1] - last > thick + 1e-6) or z[i + 1] - last > thick + 1e-6:
            out[i] = h; last = z[i]
    return out


def shares(z, tr, lt, on, slope, level, max_s, pause):
    """Seconds to add at the end of the layers (those in `on` first, the others only if a pause is allowed), so that the time between the visits to each part changes softly.
    A second put between two visits to one part lies between two visits to the others too: it goes where most of them
    lack it. All above max_s counts as max_s here, not as `felt`: one part waits for one layer of its neighbour, then for
    two, and no seconds put in make two such times alike."""
    add = [0.0] * len(lt); todo = set()                      # a part once begun is brought all the way, not to just below "steep"
    for _ in range(12):
        now = [a + b for a, b in zip(lt, add)]; need = []
        for k, q in tr.items():
            w = rounds(q, now); t = [min(c, max_s) for _, _, c in w]
            if k in todo or steep([z[b] for _, b, _ in w], t, slope / 100):
                todo.add(k)
                need += [[a, b, g - c] for (a, b, _), c, g in zip(w, t, goals([z[b] for _, b, _ in w], t, slope, level)) if g - c > .05]
        if not need:
            break
        need.sort(key=lambda q: (q[1], q[0])); lack = [[] for _ in lt]
        for q in need:
            for i in range(q[0], q[1]):
                lack[i].append(q)
        for q in need:
            spots = [i for i in range(q[0], q[1]) if i in on] or (range(q[0], min(q[1], len(z) - 1)) if pause else [])
            if q[2] > .05 and spots:
                i = max(spots, key=lambda i: (sum(min(max(p[2], 0.0), q[2]) for p in lack[i]), i)); d = q[2]; add[i] += d
                for p in lack[i]:
                    p[2] -= d
    return add


def lent(lines, starts, spare, need, floor=SPARE_MIN):
    """The lines with those in `spare` ({line: mm}) slowed on each layer until it is `need` seconds longer, or they run at
    `floor` mm/s: walls that nobody looks at take the time before a tower does."""
    cur, layer, rows, at = 0.0, -1, {}, set(starts)
    feed = {}
    for i, ln in enumerate(lines):
        if i in at:
            layer += 1
        if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
            cur = next((float(x) for a, x in _W.findall(ln.split(";")[0]) if a == "F"), cur)
            if i in spare and 0 <= layer < len(need) and need[layer] > .05 and cur > floor * 60:
                rows.setdefault(layer, []).append((spare[i], cur / 60)); feed[i] = layer
    cap = {}
    for la, q in rows.items():
        lo, hi = floor, max(v for _, v in q)
        longer = lambda c: sum(d / min(v, c) - d / v for d, v in q)
        for _ in range(40):
            c = (lo + hi) / 2
            lo, hi = (c, hi) if longer(c) > need[la] else (lo, c)
        cap[la] = floor if longer(floor) <= need[la] else hi
    out, cur, eff = [], 0.0, 0.0
    for i, ln in enumerate(lines):
        if ln[:3] in ("G0 ", "G1 ", "G2 ", "G3 "):
            q = {a: float(x) for a, x in _W.findall(ln.split(";")[0])}
            cur = q.get("F", cur); want = min(cur, cap[feed[i]] * 60) if i in feed else cur
            if want != cur if "F" in q else abs(want - eff) > .5:
                ln = re.sub(r"\s*F-?\d*\.?\d+", "", ln.split(";")[0]).rstrip() + f" F{_f(want)}"
            eff = want
        out.append(ln)
    return out


def unseen(text, cfg, es, marked, inside):
    """(the G-code with its lines cut at the edges of the marks, {line: mm} of the walls and tops nobody looks at: marked
    with a marking filament, or inside recesses)."""
    import gcode_kinematics as gk
    import inside_details as idt
    segs = gk.compute_kinematics(text, cfg)["segments"]; loops = int((_nums(cfg.get("wall_loops", 2)) or [2])[0]); num = set()
    if marked:
        import marker_filament as mf
        whole, (text, num) = text, mf.cut(text, segs, marked, "time", loops)
        if text != whole:
            segs = gk.compute_kinematics(text, cfg)["segments"]
    if inside:
        num = num | idt.find(text, segs, loops)
    of = idt.ordinals(text.splitlines()); out = {}
    for s in segs if num else ():
        if s.e > 0 and of.get(s.line) in num:
            out[s.line] = out.get(s.line, 0.0) + s.length
    return text, out


def biggest(text, t):
    """The biggest step in seconds between two layers, the first one and the last one left out."""
    at = [i for i, ln in enumerate(text.split("\n")) if ln.startswith(LAYER)]
    q = [sum(t[a:b]) for a, b in zip(at, at[1:])][1:]
    return max([abs(a - b) for a, b in zip(q, q[1:])] or [0.0])


def build(text, es, opt=None, progress=None, marked=None):
    """(new g-code, report dict). marked: places marked with a marking filament (marker_filament): they are slowed
    first where a layer is too short, the tower takes the rest."""
    text = text.replace("\r\n", "\n"); opt = options(opt); cfg = es.parse_config(text); check_last(cfg)
    whole = text
    text, spare = unseen(text, cfg, es, marked, opt["inside"]) if marked or opt["inside"] else (text, {})
    if not spare:
        return _build(whole, es, opt, progress)
    now = text
    for _ in range(4):
        got = {}
        try:
            _build(now, es, opt, progress, got.update)
        except Needless:
            break
        need = got.get("need")
        if not need or max(need) < .1:
            break
        lines = now.split("\n"); extra = lent(lines, got["starts"], spare, need)
        if extra == lines:
            break
        now = "\n".join(extra)
    if now == text:
        return _build(whole, es, opt, progress)
    a, b = es._times(text, cfg, {"segments": []})[0], es._times(now, cfg, {"segments": []})[0]
    jump = biggest(text, a), biggest(now, b); now = es._retime(text, now, a, b, True)
    took = f"unseen walls took {(sum(b) - sum(a)) / 60:.0f} min"
    try:
        new, res = _build(now, es, opt, progress)
    except Needless:
        new = now.replace("\n", f"\n{STAMP}: {took}, no tower needed\n", 1)
        res = {"time": (sum(a), sum(b)), "jump": jump, "text": f"{took}, no tower needed; biggest step between layers {jump[0]:.0f} -> {jump[1]:.0f} s; time {sum(a) / 60:.0f} -> {sum(b) / 60:.0f} min"}
        return new, res
    res["text"] = f"{took}; " + res["text"]; res["time"] = (sum(a), res["time"][1]); res["jump"] = (jump[0], res["jump"][1])
    return new, res


def _build(text, es, opt=None, progress=None, lacks=None):
    say = progress or (lambda p, text: None); say(0.02, "reading the layers")
    opt = options(opt); slope, level, max_s, v_min = (opt[k] for k in ("slope", "level", "max_s", "speed_min"))
    text = text.replace("\r\n", "\n"); lines = text.split("\n"); cfg = es.parse_config(text); check_last(cfg)
    if str(cfg.get("belt_printer", "0")).strip() in ("1", "true"):
        raise Unsuited("belt printers are not supported")
    if str(cfg.get("spiral_mode", "0")).strip() in ("1", "true"):
        raise Needless("a spiral vase is one line without an end, there is no place for one in it")
    layers, box = scan(lines, cfg)
    n = len(layers)

    def num(k, d, i=0):
        v = _nums(cfg.get(k, d)) or [d]
        return v[min(i, len(v) - 1)]

    def per_mm3(f):
        return num("filament_flow_ratio", 1.0, f) * num("print_flow_ratio", 1.0) / (math.pi * num("filament_diameter", 1.75, f) ** 2 / 4)

    def fastest(f, width):
        return min(v_max, .8 * num("filament_max_volumetric_speed", 15.0, f) / bead(width, .2))

    v_first, v_max = max(v_min, num("initial_layer_speed", 50.0)), max(v_min, num("wipe_tower_max_purge_speed", 90.0))
    v_first = min(v_first, v_max)
    say(0.08, "timing the layers"); memo = {}; t_old, exact = es._times(text, cfg, {"segments": []}, memo)
    if not exact:
        raise Unsuited("layer times are known for Marlin firmware only (G-code flavor of the printer), Bambu Lab printers included")
    top = max((i for i, la in enumerate(layers) if la["walls"]), default=-1)     # last layer of the slicer's tower
    if top >= 0 and str(cfg.get("wipe_tower_no_sparse_layers", "0")).strip() in ("1", "true"):
        raise Unsuited("the prime tower is lower than the part (No sparse layers): switch that setting off")
    cum = [0.0] + list(itertools.accumulate(t_old)); at = [la["start"] for la in layers] + [layers[-1]["end"]]
    swaps = changes(lines)

    def layer_times(cum, starts, ends, swaps):
        return [cum[b] - cum[a] - sum(cum[min(q, b)] - cum[p] for p, q in swaps if a <= p < b) for a, b in zip(starts, ends)]

    base = min(max(1, int(num("slow_down_layers", 0))), n)   # the first layer and those the slicer climbs to full speed on
    say(0.2, "comparing the walls"); seen, whole = walls(lines, layers)
    tr = tracks(layers, cum, at, swaps, base); gaps = [b - a > 1 for q in tr.values() for (a, _), (b, _) in zip(q, q[1:])]
    if top >= 0 or sum(gaps) <= .05 * len(gaps):             # else the parts take turns
        tr = {}
        if sum(k > 1 for k in seen) > .25 * n:
            raise Needless("the parts have different layer heights and the G-code does not say which part a line belongs to: switch Label objects on")
    since = lambda s: [sum(s[i - k + 1:i + 1]) for i, k in enumerate(seen)]      # time since the walls of layer i were printed last
    was = [scale(max_s, any(k > 1 for k in seen[max(0, i - 1):i + 2]))[0](q) for i, q in enumerate(since(layer_times(cum, at, at[1:], swaps)))]
    # a bend of the whole outline changes its length by more than a millimetre, a ledge the layer time too
    L = [la["outer"] for la in layers]; near = lambda i: min(max(i, 1), n - 1)
    edges = sorted(breaks(lines, layers, [i for i in range(1, n - 1) if abs(was[i] - was[i + 1]) > .05 * was[i]
                                          or abs(L[near(i + 3)] - 2 * L[i] + L[near(i - 3)]) > 1]))
    edges = [i for i in edges if i - 1 not in edges]         # a ledge is seen from the layer above it too
    cut = sorted(set(edges) | {i for i in range(1, n - 1) if not whole[i]} - set(range(base)))
    parts = [(a, b, steep([la["z"] for la in layers[a:b]], was[a:b], slope / 100)) for a, b in zip([base] + [i + 1 for i in cut], [i + 1 for i in cut] + [n])]
    zs, on = [la["z"] for la in layers], None
    if tr:
        edges, whole = [], [True] * n; lt = layer_times(cum, at, at[1:], swaps)
        add = shares(zs, tr, lt, rungs(zs), slope, level, min(max_s, TURNS), opt["pause"]); last = max((i for i in range(n) if add[i] > .05), default=0)
        parts = [(base, n, last > 0)]; on = rungs(zs[:last + 2], {i for i in range(n) if add[i] > .05})
        for i, h in on.items():
            layers[i]["h"] = layers[i]["close"]["h"] = h
    if not any(q for _, _, q in parts):
        raise Needless("no wall has a jump in layer time that would show, no tower needed")
    if lacks:                                                # only asked how many seconds each layer is short of
        need = [0.0] * n; t = layer_times(cum, at, at[1:], swaps)
        for a, b, q in parts if not tr else ():
            if q:
                most = max(t[a:b]); to, back = scale(max_s, False)
                need[a:b] = [max(0.0, back(g, most) - k) for g, k in zip(goals(zs[a:b], [to(k) for k in t[a:b]], slope, level), t[a:b])]
        return lacks({"need": need, "lt": t, "starts": at[:-1]})
    high = max(b for _, b, q in parts if q)                  # no tower above the last wall that needs it
    if tr:
        high = max(on) + 1
    hold = held(lines, layers, swaps, cum, parts, slope, level, max_s) if top >= 0 and opt["pause"] else [0.0] * n
    paths = [None] * n; widths = [WIDTH] * n; v = [v_max] * n; v_top = [v_max] * n
    if top < 0:
        sh = own_shape(cfg, layers[-1]["z"]); step = WIDTH1 - .043
        brim = round(sh["brim"] / step) if sh["brim"] > 0 else 0
        o = own_outline(sh, 0, -brim * step - WIDTH1 / 2); hx, hy = max(abs(q[0]) for q in o), max(abs(q[1]) for q in o)
        c = place(box, cfg, hx, hy, opt["gap"], lines)
        a, b = sh["w"] / 2 - 1.5 * WIDTH, sh["d"] / 2 - 1.5 * WIDTH; body = (-a, -b, a, b)
        for i, la in enumerate(layers):
            widths[i] = WIDTH if i else WIDTH1; epm = bead(widths[i], la["h"]) * per_mm3(la["fil"])
            if i:
                flare = max(0, min(brim, int(3.0 / step)) - i)       # the brim shrinks by a line a layer, as the slicer's
                paths[i] = loops(c, [own_outline(sh, la["z"], WIDTH / 2 + k * step) for k in range(-flare, 1)], epm)
                paths[i] += lattice(c, body, sh["turn"], num("wipe_tower_bridging", 10.0), epm)
            else:
                paths[i] = loops(c, [own_outline(sh, 0, WIDTH1 / 2 + k * step) for k in range(-brim, 1)], epm)
                paths[i] += fill(c, sh, WIDTH1 / 2 + step, epm, None)
            v_top[i] = fastest(la["fil"], WIDTH) if i else v_first
    else:
        ref, _ = outline(lines, layers[top]); f0 = layers[top]["walls"][-1]["fil"]; h0 = layers[top]["h"]
        xs, ys = [q[1] for q in ref], [q[2] for q in ref]
        c = (round((min(xs) + max(xs)) / 2, 3), round((min(ys) + max(ys)) / 2, 3))
        turn = math.radians(num("wipe_tower_rotation_angle", 0.0)); body = purge_box(lines, layers, top, c, turn)
        for i, la in enumerate(layers):
            if i <= top:
                v_top[i] = printing_feed(lines, la) / 60 or 90.0        # the slicer's own speed: slower only
                continue
            k = bead(WIDTH1, la["h"]) / bead(WIDTH1, h0) * per_mm3(la["fil"]) / per_mm3(f0)
            paths[i] = [(*q[:5], q[5] * k) for q in ref]
            if body:
                paths[i] += lattice(c, body, turn, num("wipe_tower_bridging", 10.0), bead(WIDTH, la["h"]) * per_mm3(la["fil"]))
            widths[i] = WIDTH1; v_top[i] = fastest(la["fil"], WIDTH1)
    v = v_top[:]; pause = [0.0] * n
    length = [0.0] * n
    for i, la in enumerate(layers):
        if i <= top:
            length[i] = outline(lines, la)[1]
        else:
            x, y = paths[i][0][1:3]
            for q in paths[i]:
                length[i] += _dist(x, y, {a: b for a, b in zip("XYIJ", q[1:5]) if b is not None}, q[0]) if q[5] else 0.0
                x, y = q[1:3]

    def assemble():
        out, spans, pos = [], [], 0
        for i, la in enumerate(layers):
            if i >= max(high, top + 1) or on and i not in on and pause[i] < .05:
                spans.append([]); continue
            if top < 0:
                if i < n - 1:
                    p, m, q = la["over"]; out += lines[pos:p] + lines[m:q]; pos = q
                    b, a1, b1 = block(la["close"], i == 0, paths[i], widths[i], v[i], pause[i]) if not on or i in on else (waiting(la["close"], c, pause[i]), 0, 0)
                    spans.append([(len(out) + a1, len(out) + b1)]); out += b + lines[p:m]
                else:
                    spans.append([])                       # nothing comes after the last layer
                continue
            if i > top:
                out += lines[pos:la["at"]]; pos = la["at"]
                b, p, q = block(la, i == 0, paths[i], widths[i], v[i], pause[i])
                spans.append([(len(out) + p, len(out) + q)]); out += b
                continue
            spans.append([])
            if hold[i] and la["walls"]:
                out += lines[pos:la["at"]] + waiting(la, c, hold[i]); pos = la["at"]
            if not la["walls"]:
                if pause[i] + hold[i] >= 0.05:
                    out += lines[pos:la["at"]]; pos = la["at"]; b = waiting(la, c, pause[i] + hold[i])
                    spans[-1].append((len(out), len(out) + len(b))); out += b
                continue
            same = v[i] >= v_top[i] - 1e-6 and pause[i] < 0.05
            for p, q, o in slowed(lines, la, v[i], pause[i]):
                out += lines[pos:p]; pos = q; o = lines[p:q] if same else o
                spans[-1].append((len(out), len(out) + len(o))); out += o
        out += lines[pos:]
        new = "\n".join(out); t = es._times(new, cfg, None, memo)[0]
        cum = [0.0] + list(itertools.accumulate(t))
        starts = [k for k, ln in enumerate(out) if ln.startswith(LAYER)]; starts = [starts[la["mark"]] for la in layers]
        stop = len(out) - (len(lines) - layers[-1]["end"])
        ends = starts[1:] + [stop]
        return new, t, layer_times(cum, starts, ends, changes(out)), [sum(cum[b] - cum[a] for a, b in s) for s in spans]

    say(0.35, "building the tower"); new, t, lt, tw = assemble(); least = lt[:]
    goal = lt[:]
    for _ in range(4 if any(k > 1 for k in seen) else 1):    # walls seen every other layer: seconds added to a layer are in the next one's time too
        before, now = goal[:], since(goal)
        for a, b, need in parts:
            if need:
                most = max(now[a:b]); to, back = scale(max_s, any(k > 1 for k in seen[a:b]))
                c1 = [back(q, most) for q in goals([la["z"] for la in layers[a:b]], [to(q) for q in now[a:b]], slope, level)]
                goal[a:b] = [p + max(0.0, q - r) for p, q, r in zip(goal[a:b], c1, now[a:b])]
        if max(abs(p - q) for p, q in zip(goal, before)) < .05:
            break
    if tr:
        goal = [a + b for a, b in zip(lt, shares(zs, tr, lt, on, slope, level, min(max_s, TURNS), opt["pause"]))]
    for step in range(6):
        say(0.45 + step * 0.09, "fitting the tower to the layer times")
        for i in range(1, n):
            if goal[i] - least[i] < .05 or i >= max(high, top + 1) or (top < 0 and i == n - 1):
                continue
            if on and i not in on:
                pause[i] = max(0.0, pause[i] + goal[i] - lt[i])
                continue
            if i <= top and not layers[i]["walls"]:
                pause[i] = max(0.0, pause[i] + goal[i] - lt[i]) if opt["pause"] else 0.0
                continue
            slowest = length[i] / v_min + .1
            want = tw[i] + goal[i] - lt[i] + (0.0 if i <= top else pause[i])     # the slicer's outline: its pause is inside tw
            v[i] = max(v_min, min(v_top[i], v[i] * max(tw[i] - (pause[i] if i <= top else 0.0), .1) / want)) if want > 0 else v_top[i]
            pause[i] = max(0.0, want - slowest) if opt["pause"] and v[i] <= v_min + 1e-6 else 0.0
        new, t, lt, tw = assemble()
        if max(abs(a - b) for a, b in zip(lt[1:n - 1], goal[1:])) < .1:
            break
    say(0.98, "writing the G-code"); new = es._retime(text, new, t_old, t, True)
    kind = f"own tower ({sh['kind']}, {sh['w']:g} x {sh['d']:.3g} mm)" if top < 0 else f"the slicer's tower to z {layers[top]['z']:g}" + (", continued above" if top < n - 1 else "")
    new = new.replace("\n", f"\n{STAMP}: slope {slope:g} %/mm, level {level:g} mm, max {max_s:g} s, {kind} at {c[0]:g},{c[1]:g}\n", 1)

    turn = [False] * n                                      # stretches where parts take turns
    for a, b, need in parts:
        turn[a:b] = [any(k > 1 for k in seen[a:b])] * (b - a)

    def jump(s):
        if tr:
            t = [[min(q, max_s, TURNS) for _, b, q in rounds(k, s) if b < high] for k in tr.values()]
            return max([abs(a - b) for q in t for a, b in zip(q, q[1:])] or [0.0])
        s = since(s); s = [min(q, max_s, TURNS) if any(turn[max(0, i - 1):i + 2]) else q for i, q in enumerate(s)]
        return max([abs(s[i] - s[i + 1]) for a, b, need in parts if need for i in range(a, min(b, n if top >= 0 else n - 1) - 1)] or [0.0])

    res = {"center": c, "goal": goal, "least": least, "layers": lt, "speed": v, "pause": pause, "top": top,
           "z": [la["z"] for la in layers], "length": length,
           "breaks": [layers[i]["z"] for i in edges], "smoothed": [(layers[a]["z"], layers[b - 1]["z"]) for a, b, q in parts if q],
           "held": hold, "high": layers[max(high, top + 1) - 1]["z"], "time": (sum(t_old), sum(t)), "jump": (jump(least), jump(lt)), "box": box}
    edge = f"not smoothed across the edges of the shape at z {', '.join(f'{q:g}' for q in res['breaks'])}; " if edges else ""
    if any(b - a > 1 and not q for a, b, q in parts) or not all(whole[1:n - 1]) or high < n:
        edge += f"smoothed only where a wall would show it: z {', '.join(f'{a:g}-{b:g}' for a, b in res['smoothed'])}; tower up to z {res['high']:g}; "
    if tr:
        edge = f"parts with different layer heights: the time of each of the {len(tr)} smoothed on its own, over {min(max_s, TURNS):g} s not counted; tower up to z {res['high']:g}; "
    if any(hold):
        edge += f"each filament's own time smoothed too: waits at the start of {sum(map(bool, hold))} layers, longest {max(hold):.0f} s; "
    res["text"] = (f"{kind}; biggest jump between layers {res['jump'][0]:.1f} -> {res['jump'][1]:.1f} s; {edge}"
                   f"tower {min(v[1:max(high, 2)]):.0f}-{max(v[1:max(high, 2)]):.0f} mm/s, pauses on {sum(p >= .05 for p in pause)} layers, longest {max(pause):.0f} s; "
                   f"time {sum(t_old) / 60:.0f} -> {sum(t) / 60:.0f} min")
    return new, res


def main():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts/lib"))
    import even_speed as es
    a = argparse.ArgumentParser()
    a.add_argument("src", type=Path); a.add_argument("out", type=Path); a.add_argument("--set", action="append", default=[], metavar="KEY=VALUE")
    a = a.parse_args()
    new, rep = build(a.src.read_text(errors="replace"), es, {k: (v == "true") if v in ("true", "false") else v for k, v in (q.split("=") for q in a.set)})
    a.out.write_text(new)
    print(rep["text"]); print("tower at", rep["center"], "part box", [round(b, 1) for b in rep["box"]])
    for i in range(0, len(rep["z"]), 6):
        print(f"  z {rep['z'][i]:5.2f}  with fast tower {rep['least'][i]:5.1f}  goal {rep['goal'][i]:5.1f}  got {rep['layers'][i]:5.1f}  tower {rep['speed'][i]:4.0f} mm/s  pause {rep['pause'][i]:.1f}")


if __name__ == "__main__":
    main()
