#!/usr/bin/env python3
"""Re-apply speed, acceleration and cooling settings to G-code that OrcaSlicer already sliced,
as if it had been sliced with them.

What a slice with other settings would change, and this module redoes line by line:
  - the feedrate of each extrusion path (`G1 F..` before it): the feature speed, capped by the
    filament's max volumetric speed as the slicer caps it;
  - the acceleration before each path (`M204 S..`);
  - the cooling slowdown: undone with the old settings, redone with the new ones, the way Orca's
    CoolingBuffer does it (src/libslic3r/GCode/CoolingBuffer.cpp @v2.5.3): a layer shorter than
    slow_down_layer_time gets its adjustable paths capped at one feedrate, fastest first, down to
    slow_down_min_speed; the outer wall stays when dont_slow_down_outer_wall;
  - the part fan per layer: max below slow_down_layer_time, min above fan_cooling_layer_time,
    linear in between (CoolingBuffer.cpp:807-821).

Orca times a cooling layer as length / feedrate of each move after the layer's first extrusion,
no acceleration (CoolingBuffer.cpp parse_layer_gcode); so does this module, to decide like Orca.
Geometry, extrusion amounts, travels, wipes and retractions stay as they are.

Standard library only (goes into the Orca plugin wheel next to even_speed.py).
"""
from __future__ import annotations

import math
import re

_F = re.compile(r"\bF(-?\d*\.?\d+)")
_S = re.compile(r"\bS(-?\d*\.?\d+)")
_AX = {a: re.compile(rf"\b{a}(-?\d*\.?\d+)") for a in "XYZEIJ"}
_MOTION = ("G0 ", "G1 ", "G2 ", "G3 ")

# feature comment (lower case) -> speed key; walls first
SPEED_KEY = {"outer wall": "outer_wall_speed", "inner wall": "inner_wall_speed",
             "overhang wall": "bridge_speed",           # a wall wholly over air (GCode.cpp _extrude, erOverhangPerimeter)
             "sparse infill": "sparse_infill_speed", "internal solid infill": "internal_solid_infill_speed",
             "top surface": "top_surface_speed", "bottom surface": "internal_solid_infill_speed",
             "gap infill": "gap_infill_speed", "bridge": "bridge_speed",
             "internal bridge": "internal_bridge_speed",
             "floating vertical shell": "inner_wall_speed", "support": "support_speed",
             "support interface": "support_interface_speed", "ironing": "ironing_speed"}
ACCEL_KEY = {"outer wall": "outer_wall_acceleration", "inner wall": "inner_wall_acceleration",
             "sparse infill": "sparse_infill_acceleration",
             "internal solid infill": "internal_solid_infill_acceleration",
             "top surface": "top_surface_acceleration", "bridge": "bridge_acceleration",
             "internal bridge": "bridge_acceleration"}
PART_FAN = re.compile(r"^M106(?: P1)? S(\d+)")
# cooling "hidden_first": the order in which a short layer's lines are slowed down
HIDDEN = {"sparse infill", "internal solid infill", "internal bridge", "gap infill", "support"}
INNER_WALLS = {"inner wall", "floating vertical shell"}
OUTER_WALLS = {"outer wall", "overhang wall"}


def tier(feature):
    """0: lines nobody sees, 1: surfaces and bridges, 2: inner walls, 3: the outer wall."""
    f = (feature or "").strip().lower()
    return 0 if f in HIDDEN else 3 if f in OUTER_WALLS else 2 if f in INNER_WALLS else 1


def _num(cfg, key, idx=0, default=None):
    v = cfg.get(key)
    if isinstance(v, list):
        v = v[idx] if idx < len(v) else (v[0] if v else None)
    if isinstance(v, str) and "," in v and not v.endswith("%"):
        v = v.split(",")[0]
    try:
        return float(str(v).rstrip("%"))
    except (TypeError, ValueError):
        return default


def _pct(cfg, key):
    v = cfg.get(key)
    if isinstance(v, list):
        v = v[0] if v else None
    return isinstance(v, str) and v.strip().endswith("%")


def first_layer_key(feature):
    """GCode.cpp _extrude on_first_layer: infill and surfaces have a speed of their own there."""
    return "initial_layer_infill_speed" if "infill" in feature or "surface" in feature or "bridge" in feature else "initial_layer_speed"


def ranks(lines):
    """{layer: how many layers above the bed it is}: 0 for the first layer of the print and, part by part
    (by object), of every part. From the Z_HEIGHT marks; without them layer 1 is the only first one."""
    z, la = {}, 0
    for ln in lines:
        if ln.startswith("; CHANGE_LAYER"):
            la += 1
        elif ln.startswith("; Z_HEIGHT:") and la and la not in z:
            z[la] = float(ln.split(":", 1)[1])
    out, k = {}, -1
    bed = min(z.values(), default=0.0) + 1e-3
    for i in range(1, la + 1):
        k = 0 if i == 1 or z.get(i, 1e9) <= bed else k + 1
        out[i] = k
    return out


def ramped(cfg, feature, v, rank):
    """The feature speed v on a layer `rank` layers above the bed: the first layer's own speed, then for
    slow_down_layers layers a straight line up to v (GCode.cpp _extrude)."""
    if rank is None or not feature:
        return v
    v1 = _num(cfg, first_layer_key(feature))
    n = _num(cfg, "slow_down_layers") or 0
    if not v1 or rank and (rank >= n or v1 >= v):
        return v
    return v1 + (v - v1) * rank / n if rank else v1


def zones(rows, normal, vmin=0.0, short=()):
    """Layers whose outer wall has a set speed of its own (a height range of the part): {layer: mm/s}.
    rows: {layer: (length by feedrate in mm/s, (x0, y0, x1, y1))}, normal: the wall speed of the process.
    Such a layer runs most of its outer wall at one whole speed, the same on three layers in a row or more; the
    cooling slowdown gives no whole and no equal speeds. A wall that leans out all around is slowed for the overhang
    to a whole and equal speed too, but its outline grows from layer to layer. short: layers the cooling slowdown
    may have changed the outer wall of: no evidence, own only between two layers of the same own speed."""
    own = {}
    for la, (by, box) in rows.items():
        v, n = max(by.items(), key=lambda q: q[1])
        if la not in short and n >= .6 * sum(by.values()) and abs(v - round(v)) < 1e-3 and abs(v - normal) > .02 * normal and v > vmin + 1:
            own[la] = (round(v), box)
    out = {}
    for la, (v, box) in own.items():
        run = [i for i in range(la - 2, la + 3) if own.get(i, (0,))[0] == v]
        if not any(set(range(i, i + 3)) <= set(run) for i in (la - 2, la - 1, la)):
            continue
        prev = rows.get(la - 1)
        if prev and max(prev[1][0] - box[0], prev[1][1] - box[1], box[2] - prev[1][2], box[3] - prev[1][3]) > .04 and v < normal:
            continue
        out[la] = float(v)
    sure = sorted(out)
    for a, b in zip(sure, sure[1:]):
        if b - a > 1 and out[a] == out[b] and all(i in short for i in range(a + 1, b)):
            out.update({i: out[a] for i in range(a + 1, b)})
    return out


def wall_cooled(cfg, layer_times, tool, band=1.03):
    """Layers whose outer wall the cooling slowdown may have slowed: shorter than band x slow_down_layer_time."""
    if not _cooling_on(cfg, tool) or _num(cfg, "dont_slow_down_outer_wall", tool):
        return set()
    return {la for la, t in layer_times.items() if t <= band * _num(cfg, "slow_down_layer_time", tool)}


def speed_of(cfg, feature, xs=None, tool=0, rank=None):
    """mm/s the slicer sets for a path of `feature` (None: unknown feature): the feature speed,
    a percentage of the inner wall speed where it is one (internal bridge), on the layers next to the bed
    as `ramped` has it, capped by the filament's max volumetric speed for a line of xs mm3/mm."""
    key = SPEED_KEY.get(feature)
    if rank == 0 and (key or feature == "brim") and _num(cfg, first_layer_key(feature)):
        key = first_layer_key(feature)
    if not key:
        return None
    if feature == "overhang wall" and rank != 0 and "overhang_totally_speed" in cfg:        # Bambu Studio
        key = "overhang_totally_speed"
    v = _num(cfg, key)
    if v is None:
        return None
    if _pct(cfg, key):
        base = _num(cfg, "bridge_speed" if feature == "internal bridge" else "inner_wall_speed") or 0.0
        v = base * v / 100.0
    if feature == "overhang wall" and not v:
        v = _num(cfg, "outer_wall_speed")
    v = ramped(cfg, feature, v, rank)
    mv = _num(cfg, "filament_max_volumetric_speed", tool)
    if xs and mv:
        v = min(v, mv / xs)
    return v


_OVERLAPS = (90, 75, 50, 25, 13, 0)        # GCode.cpp overhang_overlap_levels


def _overhang_sections(cfg, ref, tool=0):
    """Orca's dynamic overhang speed (GCode.cpp _extrude, ExtrusionProcessor::estimate_extrusion_quality):
    (overhang distance in line widths, mm/s) from the wall speed `ref`; an overhang speed of 0
    means the wall speed. None when overhang speeds are off."""
    if not _num(cfg, "enable_overhang_speed", tool, 1):
        return None

    def level(key):
        v = _num(cfg, key, tool) or 0.0
        if _pct(cfg, key):
            v = ref * v / 100.0
        return ref if v < 0.5 else v

    ov = [level(f"overhang_{i}_4_speed") for i in range(1, 5)]
    last = ov[3] if _num(cfg, "slowdown_for_curled_perimeters", tool) else (_num(cfg, "bridge_speed", tool) or ref)
    secs = sorted(zip((1.0 - o / 100.0 for o in _OVERLAPS), [ref] + ov + [last]), key=lambda x: (x[0], -x[1]))
    return secs


def overhang_speed(v_old, ref_old, ref_new, old, new, tool=0):
    """The speed Orca gives a wall piece slowed for an overhang when the wall speed goes from ref_old
    to ref_new: the overhang degree is read back from its old speed on the old curve, the new speed
    taken at that degree on the new curve, rounded to 1 mm/s, never above ref_new. None: not such a
    piece (the curve does not pass through v_old)."""
    so, sn = _overhang_sections(old, ref_old, tool), _overhang_sections(new, ref_new, tool)
    if not so or not sn:
        return None
    for (d0, v0), (d1, v1) in zip(so, so[1:]):
        if v0 > v1 and v1 - 0.5 <= v_old <= v0 + 0.5 and d1 > d0:
            d = d0 + (d1 - d0) * min(1.0, max(0.0, (v0 - v_old) / (v0 - v1)))
            break
    else:
        return None
    if d <= sn[0][0]:
        v = ref_new
    elif d >= sn[-1][0]:
        v = sn[-1][1]
    else:
        i = 0
        while d > sn[i + 1][0]:
            i += 1
        t = (d - sn[i][0]) / (sn[i + 1][0] - sn[i][0])
        v = (1 - t) * sn[i][1] + t * sn[i + 1][1]
    return min(float(round(v)), ref_new)


def _new_feed(f, feature, xs, tool, old, new, rank=None, own=None):
    """The feedrate a line set (before the cooling slowdown) to f under `old` gets under `new`:
    a line at its feature's speed goes to the new one; a wall piece slowed for an overhang
    follows the overhang curve (Orca rounds its speed to whole mm/s, the cooling cap is not);
    other slower pieces keep theirs, never above the new speed. A wall over air (bridge speed)
    is only held to the speed of the walls. rank: layers above the bed (ramped). own: the speed a height
    range of the part sets for its walls: it stays, never above the new one."""
    so, sn = speed_of(old, feature, xs, tool, rank), speed_of(new, feature, xs, tool, rank)
    if own and so and sn and feature in ("outer wall", "inner wall") and (feature == "outer wall" or abs(f - 60.0 * own) <= 0.6):
        so, sn = own, min(own, sn)
    if feature == "overhang wall":
        # its speed is the bridge speed, whatever the walls run at: never faster than they do
        wall = speed_of(new, "outer wall", xs, tool, rank)
        return min(f, 60.0 * wall) if wall else f
    if not so or not sn or abs(so - sn) < 1e-6:
        return f
    if abs(f - 60.0 * so) <= max(1.0, 0.01 * f):
        return 60.0 * sn
    if rank != 0 and feature in ("outer wall", "inner wall") and f < 60.0 * so and abs(f / 60.0 - round(f / 60.0)) < 1e-6:
        v = overhang_speed(f / 60.0, so, sn, old, new, tool)
        if v is not None:
            return 60.0 * v
    return min(f, 60.0 * sn)


def accel_of(cfg, feature, first_layer=False):
    """mm/s2 the slicer sets before a path of `feature` (None: travel)."""
    default = _num(cfg, "default_acceleration") or 0.0
    if first_layer:
        return _num(cfg, "initial_layer_acceleration") or default
    if feature is None:
        return _num(cfg, "travel_acceleration") or default
    key = ACCEL_KEY.get(feature)
    v = _num(cfg, key) if key else None
    if v is None or v == 0:
        return default
    if _pct(cfg, key):         # a bridge's share is that of the outer wall acceleration, the others' of the default one
        base = (_num(cfg, "outer_wall_acceleration") or default) if key == "bridge_acceleration" else default
        return base * v / 100.0
    return v


def fan_of(cfg, layer_time, tool=0):
    """Part fan % for a layer of this time (CoolingBuffer.cpp:807-821)."""
    lo, hi = _num(cfg, "fan_min_speed", tool) or 0.0, _num(cfg, "fan_max_speed", tool) or 0.0
    sdl = _num(cfg, "slow_down_layer_time", tool) or 0.0
    fct = _num(cfg, "fan_cooling_layer_time", tool) or 0.0
    fan = lo if _num(cfg, "reduce_fan_stop_start_freq", tool) else 0.0
    if layer_time < sdl:
        fan = hi
    elif layer_time < fct:
        t = (layer_time - sdl) / (fct - sdl)
        fan = int(math.floor(t * lo + (1.0 - t) * hi) + 0.5)
    return fan


def _pwm(pct):
    return int(255.5 * pct / 100.0)


class _Unit:
    """One feedrate: the line that sets it and the moves that run at it."""
    __slots__ = ("line", "f", "feature", "extrude", "wipe", "inline", "length", "e", "layer", "tool",
                 "f_new", "xs", "bare", "box", "moves", "left")

    def __init__(self, line, f, feature, wipe, inline, layer, tool):
        self.line, self.f, self.feature, self.wipe, self.inline = line, f, feature, wipe, inline
        self.layer, self.tool, self.bare, self.box = layer, tool, False, None
        self.extrude, self.length, self.e, self.f_new, self.xs = False, 0.0, 0.0, f, None
        self.moves, self.left = [], False

    def time(self, f=None):
        f = f if f is not None else self.f_new
        return self.length / (f / 60.0) if f > 0 else 0.0


def _arc_len(x0, y0, x1, y1, i, j, cw):
    cx, cy = x0 + i, y0 + j
    r = math.hypot(i, j)
    a0, a1 = math.atan2(y0 - cy, x0 - cx), math.atan2(y1 - cy, x1 - cx)
    d = a0 - a1 if cw else a1 - a0
    while d <= 0:
        d += 2 * math.pi
    return r * d


def parse(lines, area):
    """Feedrate units and the layer of each line. Layer n starts at its `; CHANGE_LAYER`
    (0 = before the first one); the machine end G-code belongs to no layer (-1): Orca's cooling
    buffer never sees it. Returns units, {layer: index of its first extruding unit}."""
    units, cur = [], None
    feature, wipe, layer, tool = None, False, 0, 0
    x = y = z = 0.0
    first = {}
    for i, ln in enumerate(lines):
        if ln.startswith(";"):
            if ln.startswith("; CHANGE_LAYER"):
                layer += 1
            elif ln.startswith("; MACHINE_END_GCODE_START"):
                layer = -1
            elif ln.startswith("; FEATURE:"):
                feature = ln.split(":", 1)[1].strip().lower()
            elif ln.startswith("; WIPE_START"):
                wipe = True
            elif ln.startswith("; WIPE_END"):
                wipe = False
            continue
        if ln.startswith("T") and ln[1:2].isdigit():
            try:
                tool = int(ln[1:].split()[0]) if int(ln[1:].split()[0]) < 100 else tool
            except ValueError:
                pass
            continue
        if not ln.startswith(_MOTION):
            continue
        code = ln.split(";", 1)[0]
        mf = _F.search(code)
        has_xyz = any(_AX[a].search(code) for a in "XYZ")
        has_e = _AX["E"].search(code)
        if mf:
            only_f = not has_xyz and not has_e
            cur = _Unit(i, float(mf.group(1)), feature, wipe, not only_f, layer, tool)
            units.append(cur)
            if only_f:
                continue
        if cur is None:
            continue
        nx = float(_AX["X"].search(code).group(1)) if _AX["X"].search(code) else x
        ny = float(_AX["Y"].search(code).group(1)) if _AX["Y"].search(code) else y
        nz = float(_AX["Z"].search(code).group(1)) if _AX["Z"].search(code) else z
        e = float(has_e.group(1)) if has_e else 0.0
        if ln.startswith(("G2 ", "G3 ")) and _AX["I"].search(code):
            ii = float(_AX["I"].search(code).group(1))
            jj = float(_AX["J"].search(code).group(1)) if _AX["J"].search(code) else 0.0
            d = _arc_len(x, y, nx, ny, ii, jj, ln.startswith("G2 "))
            d = math.hypot(d, nz - z)
        else:
            d = math.sqrt((nx - x) ** 2 + (ny - y) ** 2 + (nz - z) ** 2)
        if d == 0.0:
            d = abs(e)                    # retraction: Orca times it by the E distance
        if e > 0 and d > 0 and has_xyz and not wipe and cur.layer != layer:
            cur = _Unit(i, cur.f, feature, False, False, layer, tool)      # a vase goes on to the next layer without an F
            cur.bare = True
            units.append(cur)
        cur.length += d
        if e > 0 and d > 0 and has_xyz and not cur.wipe and not cur.inline:
            cur.extrude = True
            b = cur.box or (x, y, x, y)
            cur.box = (min(b[0], x, nx), min(b[1], y, ny), max(b[2], x, nx), max(b[3], y, ny))
            cur.e += e
            cur.moves.append(i)
            if layer not in first:
                first[layer] = len(units) - 1
        x, y, z = nx, ny, nz
    for u in units:
        if u.extrude and u.length > 0:
            u.xs = u.e * area / u.length
    return units, first


def _layer_time(units, f=lambda u: u.f_new):
    return sum(u.length / (f(u) / 60.0) for u in units if f(u) > 0)


def _adjustable(u, cfg):
    return u.extrude and not (u.feature == "outer wall" and _num(cfg, "dont_slow_down_outer_wall", u.tool))


def _cap(units, group, vmin, target):
    """Cap the units of group at one feedrate (never below vmin; slower ones keep theirs) so the
    layer takes target s. Returns True when that is enough."""
    group = [u for u in group if u.f_new > vmin]
    if not group:
        return _layer_time(units) >= target
    ids = {id(u) for u in group}
    fixed = _layer_time([u for u in units if id(u) not in ids])

    def total(cap):
        return fixed + sum(u.time(min(u.f_new, cap)) for u in group)

    if total(vmin) <= target:             # even all at the minimum is not enough
        cap, enough = vmin, total(vmin) >= target
    else:
        lo, hi = vmin, max(u.f_new for u in group)
        for _ in range(60):
            mid = (lo + hi) / 2
            if total(mid) > target:
                lo = mid
            else:
                hi = mid
        cap, enough = lo, True
    for u in group:
        if u.f_new > cap:
            u.f_new = math.floor(cap + 0.5)
    return enough


def slow_down(units, cfg, target, mode="orca", only=None):
    """Stretch a short layer to `target` s. "orca": Orca's non-proportional slowdown
    (CoolingBuffer.cpp extruder_range_slow_down_non_proportional): the adjustable units capped at
    one feedrate, never below slow_down_min_speed. "hidden_first": the same cap, tier by tier -
    infill first, then surfaces and bridges, then the inner walls, the outer wall last - so the
    walls are slowed only when the rest cannot take up the time. only: the units that may be
    slowed (one filament's), the others keep theirs but count in the layer time. Sets f_new."""
    adj = [u for u in units if _adjustable(u, cfg) and (only is None or only(u))]
    if not adj:
        return
    vmin = 60.0 * (_num(cfg, "slow_down_min_speed", adj[0].tool) or 0.0)
    if mode != "hidden_first":
        _cap(units, adj, vmin, target)
        return
    for k in range(4):
        group = [u for u in adj if tier(u.feature) == k]
        if group and _cap(units, group, vmin, target):
            return


def _cooling_on(cfg, tool):
    return bool(_num(cfg, "slow_down_for_layer_cooling", tool, 1)) and (_num(cfg, "slow_down_layer_time", tool) or 0) > 0


def apply(gcode: str, old: dict, new: dict, cooling: str = "orca", tool: int | None = None, leave=frozenset()) -> tuple[str, dict]:
    """G-code sliced with config `old` (parse_config of its own config block), redone with the
    values of `new` (same keys, only the changed ones needed: old merged with them). cooling: how
    short layers are stretched, see slow_down. tool: only the paths of filament T<tool> change
    (a plate of several filaments, each with its own values); the layer time still counts every
    path. leave: motion lines (their numbers among the G0-G3 lines) that nobody sees: they are never slowed and
    keep their acceleration; only the cooling slowdown still counts them in. Returns (gcode, report)."""
    new = {**old, **new}
    nl = "\r\n" if "\r\n" in gcode[:4096] else "\n"
    lines = gcode.splitlines()
    d = _num(old, "filament_diameter") or 1.75
    units, first = parse(lines, math.pi * d * d / 4.0)
    if leave:
        num = {i: n for n, i in enumerate(i for i, ln in enumerate(lines) if ln.startswith(_MOTION))}
        for u in units:
            u.left = bool(u.moves) and all(num[i] in leave for i in u.moves)
    by_layer: dict[int, list] = {}
    for u in units:
        by_layer.setdefault(u.layer, []).append(u)
    rank = ranks(lines)
    walls = {}
    for u in units:
        if u.extrude and u.feature == "outer wall" and rank.get(u.layer, 0) > 0 and u.box:
            by, b = walls.setdefault((u.tool, u.layer), ({}, list(u.box)))
            by[u.f / 60.0] = by.get(u.f / 60.0, 0.0) + u.length
            b[0], b[1], b[2], b[3] = min(b[0], u.box[0]), min(b[1], u.box[1]), max(b[2], u.box[2]), max(b[3], u.box[3])
    own, secs = {}, {la: _layer_time(us[us.index(units[first[la]]):], lambda u: u.f)
                     for la, us in by_layer.items() if la > 0 and la in first}
    n_ramp = _num(old, "slow_down_layers") or 0
    for t in {t for t, _ in walls}:
        xs = [u.xs for u in units if u.extrude and u.feature == "outer wall" and u.tool == t and u.xs]
        normal = speed_of(old, "outer wall", sorted(xs)[len(xs) // 2] if xs else None, t)
        if normal:
            rows = {la: q for (k, la), q in walls.items() if k == t and rank[la] >= n_ramp}
            own.update({(t, la): v for la, v in zones(rows, normal, _num(old, "slow_down_min_speed", t) or 0.0, wall_cooled(old, secs, t)).items()})
    mine = (lambda u: True) if tool is None else (lambda u: u.tool == tool)
    rep = {"layers": {}, "restored": 0, "slowed_before": 0, "slowed_after": 0}
    lives, stretched = {}, []

    # 1. undo the old slowdown: the slowed units share the layer's highest adjustable feedrate
    for la, us in sorted(by_layer.items()):
        if la < 1 or la not in first:     # start and end G-code
            continue
        if not rank[la]:                  # a first layer: its own speeds, only ever lowered; no cooling redone
            prev = None
            for u in us[us.index(units[first[la]]):]:
                src = prev if u.wipe else u if u.extrude else None
                if src is None or not mine(src):
                    continue
                prev = src
                if _num(old, first_layer_key(src.feature)) and speed_of(old, src.feature, None, src.tool, 0):
                    u.f_new = min(u.f, _new_feed(u.f, src.feature, src.xs, src.tool, old, new, 0))
            continue
        live = us[us.index(units[first[la]]):]  # Orca times the layer from its first extrusion
        if not any(u.extrude and mine(u) for u in live):
            continue
        lives[la] = live
        lt = units[first[la]].tool if tool is None else tool
        t_old = secs[la]
        adj = [u for u in live if _adjustable(u, old) and mine(u)]
        slowed = False
        if adj and _cooling_on(old, lt):
            sdl = _num(old, "slow_down_layer_time", lt)
            vmin = 60.0 * (_num(old, "slow_down_min_speed", lt) or 0.0)
            cap = max(u.f for u in adj)
            capped = [u for u in adj if abs(u.f - cap) <= 1.0]
            wants = [(u, speed_of(old, u.feature, u.xs, u.tool, rank[la])) for u in capped]
            wants = [(u, min(w, own[u.tool, la]) if w and u.feature in ("outer wall", "inner wall") and (u.tool, la) in own else w)
                     for u, w in wants]
            at_min = abs(cap - vmin) <= 1.0
            if (t_old <= sdl * 1.03 and any(w and 60.0 * w > cap * 1.02 for _, w in wants)) or \
               (at_min and t_old < sdl * 1.03):
                slowed = True
                if not at_min:
                    stretched.append(sdl * 1.001 / t_old)
                for u, w in wants:
                    if w and 60.0 * w > u.f:
                        u.f_new = 60.0 * w
                        rep["restored"] += 1
        rep["slowed_before"] += slowed
        rep["layers"][la] = {"t_old": t_old, "slowed_before": slowed, "tool": lt}
    # Orca's layer time against ours: the layers it stretched end at slow_down_layer_time x 1.001
    stretched.sort()
    k = min(1.1, max(0.9, stretched[len(stretched) // 2])) if stretched else 1.0
    rep["time_scale"] = round(k, 4)

    for la, live in lives.items():
        lt = rep["layers"][la]["tool"]
        # 2. the new speeds: a path at its feature's old speed goes to the new one; a slower
        # piece (overhang, small perimeter) keeps its own, no faster than the new feature speed
        # a wipe runs at the speed the end of its path was set to before the cooling slowdown
        # (Orca writes it with the writer's speed, CoolingBuffer never slows _WIPE lines): it
        # gets the new speed of that path, read the same way
        prev = None
        for u in live:
            if u.wipe and prev is not None:
                if mine(prev) and not prev.left:
                    u.f_new = _new_feed(u.f, prev.feature, prev.xs, prev.tool, old, new, rank[la], own.get((prev.tool, la)))
                continue
            if not u.extrude:
                continue
            prev = u
            if mine(u):
                f = _new_feed(u.f_new, u.feature, u.xs, u.tool, old, new, rank[la], own.get((u.tool, la)))
                u.f_new = max(f, u.f_new) if u.left else f
        # 3. the new slowdown, at Orca's measure of the layer time
        if _cooling_on(new, lt):
            sdl_n = _num(new, "slow_down_layer_time", lt)
            if _layer_time(live) * k < sdl_n * 1.001:
                slow_down(live, new, sdl_n * 1.001 / k, cooling, None if tool is None else mine)
                rep["slowed_after"] += 1
        r = rep["layers"][la]
        r["t_old"], r["t_new"] = round(r["t_old"] * k, 2), round(_layer_time(live) * k, 2)

    # write feedrates
    changed = 0
    for n, u in enumerate(units):
        if abs(u.f_new - (units[n - 1].f_new if u.bare else u.f)) > 0.5:
            ln = lines[u.line]
            code, sep, comment = ln.partition(";")
            code = f"{code.rstrip()} F0" if u.bare else code
            fv = f"{u.f_new:.0f}" if abs(u.f_new - round(u.f_new)) < 1e-6 else f"{u.f_new:.3f}".rstrip("0").rstrip(".")
            lines[u.line] = _F.sub("F" + fv, code, count=1) + sep + comment
            changed += 1

    # accelerations and fan, walking the file once
    ext_at = {u.line: (u.feature, u.layer, u.tool) for u in units if u.extrude}
    nxt_ext, nxt = [None] * len(lines), None
    m204_first = [False] * len(lines)     # an M204 followed by another before any extrusion: travel
    seen_m204 = False
    for i in range(len(lines) - 1, -1, -1):
        if i in ext_at:
            nxt, seen_m204 = ext_at[i], False
        nxt_ext[i] = nxt
        if lines[i].startswith("M204 S"):
            m204_first[i] = seen_m204
            seen_m204 = True
    accel_changed = fan_changed = 0
    fan_old, st, la_seen = {}, None, set()  # the layer's fan as sliced: in effect at its first path
    for i, ln in enumerate(lines):
        m = PART_FAN.match(ln)
        if m:
            st = int(m.group(1))
        elif ln.startswith("; FEATURE:") and nxt_ext[i] and nxt_ext[i][1] not in la_seen:
            la_seen.add(nxt_ext[i][1])
            if nxt_ext[i][1] in rep["layers"] and st is not None:
                fan_old[nxt_ext[i][1]] = st
    # a layer whose time and fan settings stay keeps the slicer's own value; Orca times a layer a
    # little differently from here (up to ~0.4 s), so a recomputed value only where something changed
    fan_new = {la: _pwm(fan_of(new, r["t_new"], r["tool"])) for la, r in rep["layers"].items()
               if abs(r["t_new"] - r["t_old"]) > 0.01 * r["t_old"]
               or _pwm(fan_of(new, r["t_new"], r["tool"])) != _pwm(fan_of(old, r["t_old"], r["tool"]))}
    fan_from = max(int(_num(old, "close_fan_the_first_x_layers") or 0) + 1, int(_num(old, "full_fan_speed_layer") or 0))
    out, st_old, st_new, started = [], None, None, set()
    left = {u.line: u.left for u in units if u.extrude} if leave else {}
    acc = [None, None, None]              # the acceleration in effect: as sliced, with the new values, written last
    for i, ln in enumerate(lines):
        if i in left:                     # the slicer writes an acceleration only where it changes
            want = acc[0] if left[i] else acc[1]
            if want and want != acc[2]:
                out.append(want)
                acc[2] = want
        as_sliced = ln
        if ln.startswith("M204 S") and nxt_ext[i] and (tool is None or nxt_ext[i][2] == tool):
            feat, la, _ = nxt_ext[i]
            v = float(_S.search(ln).group(1))
            pairs = [((_num(old, "travel_acceleration") or 0.0), (_num(new, "travel_acceleration") or 0.0))] \
                if m204_first[i] else \
                [(accel_of(old, feat, not rank.get(la, 1)), accel_of(new, feat, not rank.get(la, 1))),
                 (_num(old, "default_acceleration") or 0.0, _num(new, "default_acceleration") or 0.0)]
            for o, n_ in pairs:
                if o and abs(v - o) < 0.5:
                    if abs(n_ - o) >= 0.5:
                        ln = _S.sub(f"S{n_:g}", ln, count=1)
                        accel_changed += 1
                    break
        if leave and ln.startswith("M204 S"):
            acc = [as_sliced, ln, ln]
        m = PART_FAN.match(ln)
        if m:
            v = int(m.group(1))
            st_old = v
            la = nxt_ext[i][1] if nxt_ext[i] else None
            if la in fan_old and la in fan_new and la >= fan_from and v == fan_old[la] and fan_new[la] != v:
                ln = ln.replace(f"S{v}", f"S{fan_new[la]}", 1)
                v = fan_new[la]
                fan_changed += 1
            st_new = v
        if ln.startswith("; FEATURE:") and nxt_ext[i]:
            la = nxt_ext[i][1]
            if la in fan_new and la in fan_old and la >= fan_from and la not in started:
                started.add(la)
                if st_old == fan_old[la] and st_new != fan_new[la]:
                    out.append(f"M106 S{fan_new[la]}")
                    st_new = fan_new[la]
                    fan_changed += 1
        out.append(ln)
    rep.update(lines_changed=changed, accel_changed=accel_changed, fan_changed=fan_changed)
    return nl.join(out) + (nl if gcode.endswith(("\n", "\r")) else ""), rep
