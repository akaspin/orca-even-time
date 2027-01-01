#!/usr/bin/env python3
"""Even Speed: analysis and equalization of the wall and top surface speed in sliced G-code.

Walls band for two reasons (docs/rules.md): the motion planner cannot reach the set feedrate
on short segments (a saw in Actual Speed), and the cooling slowdown changes the speed with
height. What fixes it is bringing the set speed down to the reachable one, not accelerations
or switches.

  analyze(gcode)      - Actual Speed of the walls per type, nozzle and height band: spread,
                        layers slowed by cooling, fan.
  recommend(a, cfg)   - preset changes by the rules of docs/rules.md: wall speed, flow headroom,
                        cooling slowdown and outer wall acceleration for any material; the
                        ABS/ASA ranges (cooling time, fan, accelerations) for ABS and ASA only.
  equalize(gcode)     - one feedrate per wall type and nozzle, the reachable one; only ever
                        lowered, the original feedrate is restored after the wall.
  settle(gcode)       - the recommendations applied to the G-code itself, as a slice with them
                        would come out (gcode_settings.apply), repeated until the pick holds.

The print time (time limit, report, M73, header) is Orca's own estimate, gcode_time.

Standard library only (goes into the Orca plugin wheel next to gcode_kinematics.py).
"""
from __future__ import annotations

import dataclasses
import itertools
import math
import operator
import re
import statistics

import numpy as np

try:
    from . import gcode_kinematics as gk          # scripts/lib as a package
    from . import gcode_settings as gs
    from . import gcode_time as gt
    from . import inside_details as idt
    from . import np_plan
except ImportError:                               # plugin wheel: core/ on sys.path
    import gcode_kinematics as gk
    import gcode_settings as gs
    import gcode_time as gt
    import inside_details as idt
    import np_plan

CLASSES = {"outer wall": "outer", "inner wall": "inner"}
BAND_MM = 10.0
CV_GOAL = 12.0             # <12% = even (docs/rules.md, "How to read the numbers")
CV_SOFT = 25.0             # >25% = banding likely
SLOWED = 0.95              # layer feedrate < 95% of the usual one = slowed by cooling
COOL_BAND = 1.35           # a layer the cooling slowdown stretched: its time within 1.35 x slow_down_layer_time
                           # (the planner's layer time runs up to ~25% longer than the slicer's own)
FLOW_HEADROOM = 0.85       # wall flow peak above 85% of the filament's max = little margin (docs/rules.md)
ACCEL_STEP = 500.0
ACCEL_MIN = 1000.0
DQDT_MAX = 300.0           # mm3/s2: outer wall flow change (acceleration x line section), ABS/ASA (docs/rules.md)
RAMP_MAX = 20.0            # % of the outer wall length spent speeding up or slowing down
COOL_SHARE = 0.25          # the cooling slowdown sets the wall speed only when its layers hold this share of the wall
LAYER_MARGIN = 1.3         # layer time kept this far above slow_down_layer_time (the slicer's estimate runs short)
LAYER_SHARE = 1.0          # %: layers shorter than that do not steer the pick while they hold no more of the outer wall
LAYER_HOLD = 0.3           # a layer starts to hold the walls at the floor and holds them in full this share above it
SPEED_MIN = 20.0
FEATURE_SPEED = {"sparse infill": "sparse_infill_speed", "internal solid infill": "internal_solid_infill_speed",
                 "top surface": "top_surface_speed", "bottom surface": "internal_solid_infill_speed",
                 "gap infill": "gap_infill_speed", "bridge": "bridge_speed",
                 "floating vertical shell": "inner_wall_speed"}
JOINT_TOP = 300.0          # the highest wall speed the joint pick tries
TOP_LINE = 10.0            # mm: only top surface lines this long set the pick; a narrow rim shows no stripe and would
                           # pull the speed down to 20 mm/s (SpoolShield: +7 min of 120)
FIRST_MIN = 30.0           # mm/s: the first layer is not made slower than this for evenness
TOP_SAMPLE = 20000         # top surface pieces the pick re-plans at most (every n-th line of a larger surface)
GROUPS = ("speed", "accel", "cooling")


@dataclasses.dataclass
class Tune:
    """What the pick aims at and what it may change. The defaults are the measured rules of
    docs/rules.md; the plugin's settings page sets them."""
    cv_goal: float = CV_GOAL           # % speed spread of the outer wall counted as even
    speed_min: float = SPEED_MIN       # mm/s, the wall speed never goes below
    speed_max: float = JOINT_TOP       # mm/s, ... nor above
    min_layer_time: float = 0.0        # s, slow_down_layer_time; 0 = auto: 5 s for ABS/ASA, the preset's for others
    dq_max: float = DQDT_MAX           # mm3/s2, ABS/ASA outer wall flow change
    max_time_increase: float = math.inf  # share of the print time the change may add; inf = no limit
    apply: tuple = GROUPS              # which settings to change: wall speed, accelerations, cooling
    cooling: str = "orca"              # cooling slowdown: "orca" (as the slicer) or "hidden_first"
    top: bool = True                   # the top surfaces too: speed and acceleration, as far as `apply` allows
    first: bool = True                 # the first layer too: its own speeds lowered, never its acceleration
    skip_inside: bool = False          # walls and top surfaces inside recesses stay as sliced (inside_details)

    @classmethod
    def from_config(cls, c: dict) -> "Tune":
        d = cls()
        def f(k, default, lo=None):
            try:
                v = float(c.get(k, default))
            except (TypeError, ValueError):
                return default
            return default if (lo is not None and v < lo) or v != v else v
        apply = tuple(g for g in GROUPS if c.get(f"apply_{g}", True) is not False)
        smin = f("speed_min", d.speed_min, 5.0)
        smax = max(smin, f("speed_max", d.speed_max, 5.0))
        return cls(cv_goal=f("cv_goal", d.cv_goal, 1.0), speed_min=smin, speed_max=smax,
                   min_layer_time=f("min_layer_time", d.min_layer_time, 0.0),
                   dq_max=f("max_flow_change", d.dq_max, 1.0),
                   max_time_increase=(math.inf if c.get("max_time_increase") in (None, "", "auto")
                                      else f("max_time_increase", math.inf, 0.0) / 100.0),
                   apply=apply, cooling="hidden_first" if c.get("cooling") == "hidden_first" else "orca",
                   top=c.get("apply_top", True) is not False, first=c.get("apply_first", True) is not False,
                   skip_inside=c.get("skip_inside") is True)


def _group_of(key: str) -> str:
    if "acceleration" in key:
        return "accel"
    return "cooling" if key in ("slow_down_layer_time", "fan_max_speed", "fan_min_speed") else "speed"


_NUM = re.compile(r"^-?\d*\.?\d+(?:e-?\d+)?%?$", re.I)
_F = re.compile(r"\bF(-?\d*\.?\d+)")
_CFG_LINE = re.compile(r"^; (\w+) = (.*)$")
_MOTION = ("G0 ", "G1 ", "G2 ", "G3 ")
SRC_WALLS = "docs/rules.md#one-wall-speed: only bringing the set speed down to the reachable one evens the walls"
SRC_COOL = "docs/rules.md#cooling: slow_down_layer_time 5 s (slows tiny layers only), fan_max = fan_min for ABS"
SRC_ACCEL = "docs/rules.md#abs-accelerations: default 3000-4000, outer wall 2000-2500, inner wall not 0"
SRC_FLOW = "docs/rules.md#flow-headroom: keep the wall flow peak under 85% of the filament's max volumetric speed"
SRC_COOL_WALLS = "docs/rules.md#cooling-walls: walls no faster than the cooling slowdown takes them, so it stops changing them"
SRC_OVERHANG = "docs/rules.md#overhang-speeds: the slicer uses the overhang speed instead of the wall speed even when it is faster"
OVERHANG_KEYS = ("overhang_1_4_speed", "overhang_2_4_speed", "overhang_3_4_speed",
                 "overhang_4_4_speed", "overhang_totally_speed")
SRC_JOINT = "docs/rules.md#speed-and-acceleration-together: the fastest wall speed and outer wall acceleration that keep the wall even, the flow change and the layer time in bounds"
SRC_TOP = "docs/rules.md#top-surfaces: the lines next to a hole are shorter and never reach the set speed: a stripe as wide as the hole"
SRC_FIRST = "docs/rules.md#first-layer: its own speeds, lowered until the speed along its lines is even; the acceleration stays"
SRC_ACCEL_SLICE = "docs/rules.md#acceleration-from-the-slice: no more outer wall acceleration than the wall speed needs"


# ---------------------------------------------------------------- config
def parse_config(gcode: str) -> dict:
    """The `; key = value` block of the G-code (Orca and Studio write it at the end).
    Comma-separated numeric lists -> list[str], the rest -> str."""
    cfg: dict = {}
    start = gcode.rfind("CONFIG_BLOCK_START")
    body = gcode[start:] if start >= 0 else gcode
    for line in body.splitlines():
        m = _CFG_LINE.match(line)
        if not m:
            continue
        k, v = m.group(1), m.group(2).strip()
        parts = [p.strip() for p in v.split(",")]
        cfg[k] = parts if len(parts) > 1 and all(_NUM.match(p) for p in parts) else v
    return cfg


def filament_slots(gcode: str) -> list[int]:
    """Filament slots (1-based) the plate prints with: the header line `; filament: 2[,3]`."""
    m = re.search(r"^; filament: ([\d,\s]+)$", gcode[:20000], re.M)
    return [int(x) for x in re.findall(r"\d+", m.group(1))] if m else []


def _num(cfg: dict, key: str, idx: int = 0, default=None):
    v = cfg.get(key)
    if isinstance(v, list):
        v = v[idx] if idx < len(v) else (v[0] if v else None)
    if isinstance(v, str) and ";" in v:
        v = v.split(";")[idx] if idx < len(v.split(";")) else v.split(";")[0]
    try:
        return float(str(v).rstrip("%"))
    except (TypeError, ValueError):
        return default


def _str(cfg: dict, key: str, idx: int = 0) -> str:
    v = cfg.get(key, "")
    if isinstance(v, list):
        return v[idx] if idx < len(v) else (v[0] if v else "")
    parts = str(v).split(";")
    return parts[idx] if idx < len(parts) else parts[0]


def _ext(cfg: dict, t: int) -> int:
    """The nozzle (0-based extruder) filament T<t> prints with: `filament_map` (1-based) of
    multi-nozzle printers (H2D); 0 for single-nozzle ones."""
    m = _items(cfg, "filament_map")
    try:
        return max(0, int(m[t]) - 1) if t < len(m) else 0
    except ValueError:
        return 0


def _nozzle_key(key: str) -> bool:
    """Process speeds, accelerations and jerks: one value per nozzle in the G-code of Orca 2.5
    and Studio 2.x (GCode.cpp NOZZLE_CONFIG); fan and filament keys are per filament."""
    return (key.endswith(("_speed", "_acceleration", "_jerk"))
            and not key.startswith(("filament_", "fan_", "slow_down_", "machine_"))
            and "fan_speed" not in key)


def for_nozzle(cfg: dict, ext: int) -> dict:
    """The config with the per-nozzle process values of nozzle `ext` only."""
    n = len(_items(cfg, "extruder_type")) or 1
    out = dict(cfg)
    if n < 2:
        return out
    for k, v in cfg.items():
        if isinstance(v, list) and len(v) == n and _nozzle_key(k):
            out[k] = [v[min(ext, n - 1)]]
    return out


def nozzle_variant(cfg: dict, ext: int) -> str:
    """"Direct Drive Standard" etc.: the preset variant of the nozzle `ext`, as Orca names it
    in print_extruder_variant (extruder_type + nozzle_volume_type)."""
    et, nv = _items(cfg, "extruder_type"), _items(cfg, "nozzle_volume_type")
    pick = lambda xs: xs[ext] if ext < len(xs) else (xs[0] if xs else "")
    return f"{pick(et)} {pick(nv)}".strip()


def _items(cfg: dict, key: str) -> list[str]:
    """A list-valued config key: numeric lists are parsed already, text ones ("Direct Drive,Direct Drive",
    '"a";"b"') are split here."""
    v = cfg.get(key)
    if isinstance(v, list):
        return [str(x).strip('"') for x in v]
    if not v:
        return []
    return [x.strip().strip('"') for x in str(v).split(";" if ";" in str(v) else ",")]


def preset_list(v) -> list[str]:
    """A preset value as a list of strings: "200,500" / '"Direct Drive Standard";"..."' / list."""
    if isinstance(v, (list, tuple)):
        return [str(x).strip().strip('"') for x in v]
    if v in (None, ""):
        return []
    sep = ";" if ";" in str(v) else ","
    return [x.strip().strip('"') for x in str(v).split(sep)]


def preset_value(current, new: str, variants=None, want=None) -> str:
    """The new number shaped like the preset's current value, written only at the entries of the
    part's nozzle: Orca 2.5 presets keep one value per nozzle variant ("200,500,500,..." for
    Standard / High Flow / ...), the other variants keep theirs. variants: the preset's entry
    names (process: (print_extruder_id, print_extruder_variant) pairs; filament:
    filament_extruder_variant), want: the ones of the part's nozzle. Without them: every entry."""
    vals = preset_list(current) or [new]
    variants = list(variants or [])
    if want and len(variants) == len(vals):
        hit = [i for i, v in enumerate(variants) if v in want]
        if hit:
            return ",".join(new if i in hit else x for i, x in enumerate(vals))
    return ",".join([new] * len(vals))


# ---------------------------------------------------------------- metrics
def _cv(vals) -> float:
    vals = list(vals)
    if len(vals) < 2:
        return 0.0
    m = statistics.fmean(vals)
    return statistics.pstdev(vals) / m * 100.0 if m > 0 else 0.0


def _wcv(pairs) -> float:
    """Spread by length: (value, length) pairs; the same wall cut into more pieces gives the same number."""
    pairs = [(v, w) for v, w in pairs if w > 0]
    tot = sum(w for _, w in pairs)
    if not tot:
        return 0.0
    m = sum(v * w for v, w in pairs) / tot
    return math.sqrt(sum(w * (v - m) ** 2 for v, w in pairs) / tot) / m * 100 if m else 0.0


def _wquant(pairs, q: float) -> float:
    """Quantile q of length-weighted values: pairs = [(value, weight)]."""
    pairs = sorted(pairs)
    total = sum(w for _, w in pairs)
    if total <= 0:
        return 0.0
    acc = 0.0
    for v, w in pairs:
        acc += w
        if acc >= q * total:
            return v
    return pairs[-1][0]


def _klass(feature: str):
    return CLASSES.get(feature.strip().lower())


def _beds(segs) -> set:
    """The first layers: the first one with walls (a purge line before the part can sit on an earlier layer
    index) and, with the parts printed one after another, the first one of every part."""
    walls = [s for s in segs if s.e > 0 and _klass(s.feature)]
    first = min(walls, key=lambda s: s.layer, default=None)
    return {s.layer for s in walls if s.layer == first.layer or s.z <= first.z + 1e-3} if first else set()


def _own_paced(segs, cfg, layer_times) -> tuple[set, set]:
    """Layers that say nothing about the speed of the process: (layers, {(tool, layer)}). The first layers,
    the slow_down_layers after them, where the speed climbs, and layers a height range of the part sets a
    slower wall speed for. The change leaves all of them at their own speed or lowers it."""
    beds = _beds(segs)
    n = int(_num(cfg, "slow_down_layers") or 0)
    ramp = {b + i for b in beds for i in range(max(1, n))}
    rows: dict = {}
    sect: dict = {}
    for s in segs:
        if s.e > 0 and s.layer not in ramp and _klass(s.feature) == "outer":
            by, b = rows.setdefault(s.tool, {}).setdefault(s.layer, ({}, [s.x, s.y, s.x, s.y]))
            by[s.v_target] = by.get(s.v_target, 0.0) + s.length
            b[0], b[1], b[2], b[3] = min(b[0], s.x), min(b[1], s.y), max(b[2], s.x), max(b[3], s.y)
            sect.setdefault(s.tool, []).append(s)
    own = set()
    for t, r in rows.items():
        c = for_nozzle(cfg, _ext(cfg, t))
        normal = gs.speed_of(c, "outer wall", (_mm3_per_mm(sect[t]) or 0) / (_num(c, "filament_flow_ratio", t, 1.0) or 1.0) or None, t)
        if normal:
            z = gs.zones(r, normal, _num(c, "slow_down_min_speed", t) or 0.0, gs.wall_cooled(c, layer_times, t, COOL_BAND))
            own |= {(t, la) for la, v in z.items() if v < normal}
    return ramp, own


def _groups(segs, skip=None):
    """Wall segments per (class, tool) without the layers of skip (_own_paced), by default without the
    first layers: they are slow on purpose. A part with no other layer keeps all but the first layers."""
    beds = _beds(segs)
    layers, own = skip or (beds, set())
    g: dict = {}
    for s in segs:
        if s.e > 0 and s.layer not in layers and (s.tool, s.layer) not in own:
            k = _klass(s.feature)
            if k:
                g.setdefault((k, s.tool), []).append(s)
    return g if g or not skip else _groups(segs)


def _layer_ref(segs) -> dict:
    """Usual feedrate of the wall on each layer: 90th percentile of F by length. The cooling
    slowdown lowers the whole layer, so it moves this; the overhang slowdown lowers only the
    overhanging pieces, so it does not."""
    by: dict = {}
    for s in segs:
        by.setdefault(s.layer, []).append((s.v_target, s.length))
    return {k: _wquant(v, 0.9) for k, v in by.items()}


def _steady(segs, pace=None):
    """The wall without the pieces the slicer slows on purpose (overhangs, bridges): F well
    below the usual feedrate of their layer (pace, default _layer_ref). Those are not banding and
    no cap should chase them."""
    ref = pace if pace is not None else _layer_ref(segs)
    return [s for s in segs if s.v_target >= SLOWED * ref.get(s.layer, 0.0)]


def _pace(segs, unslowed, layer_times, sdl):
    """The feedrate each layer's wall pieces are compared with. A layer slow because the cooling
    slowdown stretched it (its time sits near slow_down_layer_time): its own usual feedrate. A layer
    slow for another reason (overhang pieces at overhang_N_4_speed; in Bambu Studio also the speed
    transitions around them, smooth_speed_discontinuity_area, which Orca 2.5 lacks; measured: the
    same F with the cooling slowdown off): the wall speed, so those pieces count as slowed on
    purpose. sdl 0: no cooling slowdown."""
    ref = _layer_ref(segs)
    if not unslowed:
        return ref
    return {la: r if (r >= SLOWED * unslowed or (sdl and layer_times.get(la, 0.0) <= COOL_BAND * sdl))
            else unslowed for la, r in ref.items()}


def _mm3_per_mm(segs) -> float:
    """Median cross-section of the line, mm^3 per mm (flow / speed, from the G-code's E). A scarf seam grows and
    fades over many short thin pieces: with them in the median the walls looked half as thick and got 7000 mm/s2 in
    place of 4000, so there the section is that of the thickest tenth of the length."""
    v = [(s.flow / s.v_peak, s.length) for s in segs if s.v_peak > 0 and s.flow > 0]
    if not v:
        return 0.0
    if sum(s.length for s in segs if s.e > 0 and abs(s.z - s.z0) > 1e-6) > .01 * sum(n for _, n in v):
        return _wquant(v, .9)
    return statistics.median(q for q, _ in v)


def _group_stats(segs, cfg_speed, max_vol=None, flow_ratio=1.0, edited=False, layer_times=None, sdl=None):
    """layer_times / sdl: tell the cooling slowdown from layers slow for other reasons (_pace).
    Without them every slow layer counts as cooled. The layer pace goes back under "_pace"."""
    all_len = sum(s.length for s in segs)
    full = segs
    meds = sorted(_layer_ref(segs).values())
    xs = _mm3_per_mm(_steady(segs))
    # a slowed layer: its median feedrate is well below the speed the slicer would give the wall
    # without cooling: the config speed, cut by the filament's max volumetric speed (the slicer
    # divides by the line's section without the flow ratio, E carries it). After our own edit F is
    # below the config everywhere: then the usual feedrate of the wall (90th percentile of layers).
    ref = None
    if cfg_speed and not edited:
        ref = cfg_speed
        if max_vol and xs:
            ref = min(ref, max_vol / (xs / (flow_ratio or 1.0)))
    if ref is None:
        ref = meds[min(len(meds) - 1, int(0.9 * len(meds)))]
    pace = _pace(full, ref, layer_times, sdl) if layer_times is not None else _layer_ref(full)
    segs = _steady(full, pace)
    if not segs:                      # every piece below the wall speed: nothing to compare with
        pace = _layer_ref(full)
        segs = _steady(full, pace)
    vp = [s.v_peak for s in segs]
    slowed_meds = [m for m in pace.values() if m < SLOWED * ref]
    slowed = len(slowed_meds)
    slowed_len = sum(s.length for s in full if pace.get(s.layer, ref) < SLOWED * ref)
    length = sum(s.length for s in segs)
    reach = sum(s.length for s in segs if s.v_peak >= 0.95 * s.v_target) / length if length else 0.0
    return {
        "n": len(segs),
        "length_mm": round(length, 1),
        "config_speed": cfg_speed,
        "target_median": round(statistics.median(s.v_target for s in segs), 1),
        "actual_median": round(statistics.median(vp), 1),
        "actual_wmedian": round(_wquant([(s.v_peak, s.length) for s in segs], 0.5), 1),
        "cv": round(_cv(vp), 1),
        "reach": round(reach * 100, 1),
        "layers": len(pace),
        "slowed_on_purpose_pct": round((1 - length / all_len) * 100, 1) if all_len else 0.0,
        "layers_slowed": slowed,
        "slowed_to": round(min(slowed_meds), 1) if slowed_meds else None,
        "slowed_share": round(slowed_len / all_len, 3) if all_len else 0.0,
        "unslowed_speed": round(ref, 1),
        "mm3_per_mm": round(xs, 4),
        "flow_p95": round(_wquant([(s.flow, s.length) for s in segs], 0.95), 2),
        "max_vol": max_vol,
        "verdict": _verdict(_cv(vp)),
        "_pace": pace,
    }


def _verdict(cv: float) -> str:
    return "banding likely" if cv > CV_SOFT else ("soft" if cv > CV_GOAL else "even")


def _bands(segs):
    out: dict = {}
    for s in segs:
        out.setdefault(int(s.z // BAND_MM), []).append(s)
    rows = []
    for b in sorted(out):
        ss = out[b]
        rows.append({"z": f"{b * BAND_MM:g}–{(b + 1) * BAND_MM:g}",
                     "actual_median": round(statistics.median(s.v_peak for s in ss), 1),
                     "fan_median": round(statistics.median(s.fan for s in ss), 1),
                     "n": len(ss)})
    return rows


def _quiet(_text):
    pass


def analyze(gcode: str, cfg: dict | None = None, kin: dict | None = None,
            max_time_increase: float = 0.10, preset_rules: bool = True,
            dq_max: float = DQDT_MAX, tune: Tune | None = None, tool: int | None = None,
            note=_quiet, leave=frozenset()) -> dict:
    """preset_rules=False: the G-code as it is (equalize); the ABS cooling time is not assumed
    to be lowered to 5 s, so the cooling slowdown limits the wall speed for ABS too.
    tune: goals and limits (Tune); without it the defaults with max_time_increase and dq_max.
    tool: only the walls of filament T<tool> (a plate of several filaments); the times stay the plate's.
    note(text): called with what is being tried right now (a wall speed, an acceleration).
    leave: motion lines (inside_details.find) that say nothing about the walls to be evened."""
    tune = tune or Tune(max_time_increase=max_time_increase, dq_max=dq_max)
    max_time_increase, dq_max = tune.max_time_increase, tune.dq_max
    cfg = cfg if cfg is not None else parse_config(gcode)
    kin = kin if kin is not None else gk.compute_kinematics(gcode, cfg)
    segs = kin["segments"]
    if leave:
        num = idt.ordinals(gcode.splitlines())
        segs = [s for s in segs if num.get(s.line) not in leave]
        kin = {**kin, "even": segs}
    skip = _own_paced(segs, cfg, kin["layer_times"])
    groups = _groups(segs, skip)
    if tool is not None:
        groups = {kt: ss for kt, ss in groups.items() if kt[1] == tool}
    edited = "; even_speed:" in gcode[:20000]
    slots = filament_slots(gcode) or [t + 1 for t in sorted({t for _, t in groups})]
    if tool is not None:
        slots = [tool + 1]
    out = {"total_time_s": kin["summary"]["total_time_s"], "groups": {}, "bands": {},
           "filaments": {sl: _str(cfg, "filament_type", sl - 1).strip('"').upper() for sl in slots}}
    paces: dict = {}
    for (k, t), ss in sorted(groups.items()):
        key = f"{k}/T{t}"
        sdl = (_num(cfg, "slow_down_layer_time", t) or 0.0) if (_num(cfg, "slow_down_for_layer_cooling", t, 1) or 0) else 0.0
        out["groups"][key] = _group_stats(ss, _num(cfg, f"{k}_wall_speed", _ext(cfg, t)),
                                          _num(cfg, "filament_max_volumetric_speed", t),
                                          _num(cfg, "filament_flow_ratio", t, 1.0), edited,
                                          kin["layer_times"], sdl)
        paces[key] = out["groups"][key].pop("_pace")
        if k == "outer":
            out["bands"][key] = _bands(ss)
            st = _steady(ss, paces[key])
            cap, cv, dt = _pick_cap(st, out["total_time_s"] * max_time_increase,
                                    statistics.median(s.v_target for s in st), tune.cv_goal)
            out["groups"][key].update(cap=cap, cap_cv=round(cv, 1), cap_dt_s=round(dt, 1))
    exts = sorted({_ext(cfg, t) for k, t in groups if k == "outer"} or {_ext(cfg, t) for _, t in groups} or {0})
    out["nozzles"] = [{"extruder": e + 1, "variant": nozzle_variant(cfg, e)} for e in exts]
    cfg = for_nozzle(cfg, exts[0])
    tgt = target_layer_time(cfg, out["filaments"], tune)
    out["sdl_target"] = tgt
    # one speed for both walls: the lowest of what the reachable speed, the flow headroom and
    # the cooling slowdown allow; its cost estimated with the planner
    gs = out["groups"]
    limits = {}
    caps = [g["cap"] for k, g in gs.items() if k.startswith("outer/") and g.get("cap")]
    if caps:
        limits["reach"] = min(caps)
    for k, g in gs.items():
        if g["max_vol"] and g["mm3_per_mm"] and g["flow_p95"] > FLOW_HEADROOM * g["max_vol"]:
            v = FLOW_HEADROOM * g["max_vol"] / g["mm3_per_mm"]
            limits["flow"] = min(limits.get("flow", v), v)
        # a lower slow_down_layer_time (recommend: 5 s for ABS/ASA): the slowdown will stop at these layers
        # a few slowed layers (marker dots, a thin tip) band only there: holding the whole wall
        # down to them costs hours (30 mm cube in PLA: 16 -> 43 min)
        if k.startswith("outer/") and g["slowed_to"] and g["slowed_share"] >= COOL_SHARE and not edited and not (
                preset_rules and tgt is not None and (_num(cfg, "slow_down_layer_time") or 0) > tgt):
            limits["cooling"] = min(limits.get("cooling", g["slowed_to"]), g["slowed_to"])
    if tune.speed_max < JOINT_TOP and any((_num(cfg, f"{w}_wall_speed") or 0) > tune.speed_max
                                          for w in ("outer", "inner")):
        limits["max"] = tune.speed_max
    if limits:
        lo = min(limits.values())
        step = 10.0 if lo >= 100 else (5.0 if lo >= 40 else 1.0)
        v = max(10.0 if tune.speed_min <= SPEED_MIN else tune.speed_min, math.floor(lo / step) * step)
        out["walls_speed"] = {"speed": v, "limits": {k: round(x, 1) for k, x in limits.items()},
                              "dt_s": round(sum(
            _capped_time(s, v) - s.seg_time for ss in groups.values() for s in ss
            if s.v_peak > v or s.v_enter > v or s.v_exit > v), 1)}
    if preset_rules and not edited and _abs_like(out["filaments"]) and "cooling" in tune.apply:
        js = _joint(groups, gs, paces, kin, cfg, limits, dq_max, tune, tgt, note)
        if js:
            out["walls_speed"] = js
    outer = [ss for (k, _), ss in groups.items() if k == "outer"]
    if outer:
        v = out.get("walls_speed", {}).get("speed") or max(s.v_target for ss in outer for s in ss)
        out["accel"] = _accel_for([s for (k, t), ss in groups.items() if k == "outer"
                                    for s in _steady(ss, paces[f"{k}/T{t}"])], v, cfg,
                                   out["total_time_s"] * 0.02, note)
    if preset_rules and not edited and tune.top and "speed" in tune.apply:
        top = _top_for(segs, cfg, tune, _abs_like(out["filaments"]), tool, note, skip)
        if top:
            out["top"] = top
    if preset_rules and not edited and tune.first and "speed" in tune.apply:
        out["first"] = _first_for(segs, cfg, tune, tool, note)
    lt = sorted(kin["layer_times"].values())
    out["layer_time"] = {"min": round(lt[0], 1) if lt else 0, "median": round(lt[len(lt) // 2], 1) if lt else 0}
    return out


def target_layer_time(cfg: dict, filaments: dict, tune: Tune):
    """slow_down_layer_time the pick aims at: the setting's own, else 5 s for ABS/ASA (only
    lowered), else None (left as the preset has it); None also when cooling is not changed."""
    if "cooling" not in tune.apply:
        return None
    if tune.min_layer_time > 0:
        return tune.min_layer_time
    sl = _num(cfg, "slow_down_layer_time", (min(filaments) - 1) if filaments else 0)
    if _abs_like(filaments) and sl is not None:
        return min(sl, 5.0)
    return None


def _joint(groups, gs, paces, kin, cfg, limits, dq_max, tune=None, tgt=None, note=_quiet):
    """walls_speed for ABS/ASA: speed and outer wall acceleration picked together (_joint_for),
    on the walls without the cooling slowdown (recommend lowers slow_down_layer_time to 5 s)."""
    outer, inner, factor = [], [], {}
    for (k, t), ss in groups.items():
        g = gs[f"{k}/T{t}"]
        segs, f = _unslow(ss, g["unslowed_speed"], paces[f"{k}/T{t}"])
        (outer if k == "outer" else inner).extend(segs)
        for la, x in f.items():
            factor[la] = max(factor.get(la, 1.0), x)
    if not outer:
        return None
    outer.sort(key=lambda s: s.line)
    inner.sort(key=lambda s: s.line)
    # a layer the cooling slowdown stretched while the walls kept their speed (the outer wall
    # exempt, dont_slow_down_outer_wall / no_slow_down_for_cooling_on_outwalls, or no inner
    # wall on it): its other lines run below their configured speed and its time sits near
    # slow_down_layer_time. Without this its stretched time counts as the layer's own and the
    # layer floor below holds the walls down for nothing (marker dots on top of the 30 mm cube).
    sdl = (_num(cfg, "slow_down_layer_time") or 0.0) if (_num(cfg, "slow_down_for_layer_cooling", 0, 1) or 0) else 0.0
    if sdl:
        for s in kin["segments"]:
            key = FEATURE_SPEED.get(s.feature.strip().lower())
            if (s.layer in factor or not key or s.e <= 0 or s.v_peak <= 0 or s.flow <= 0
                    or kin["layer_times"].get(s.layer, 1e9) > COOL_BAND * sdl):
                continue
            v_un = _num(cfg, key) or 0.0
            mv = _num(cfg, "filament_max_volumetric_speed", s.tool)
            if mv:
                v_un = min(v_un, mv / (s.flow / s.v_peak))
            if v_un and s.v_target < SLOWED * v_un:
                factor[s.layer] = 1.0
    # the rest of a slowed layer speeds up too: its lines back at their configured speed
    # (cut by the filament's max volumetric speed), re-planned
    lts = dict(kin["layer_times"])
    wall = {}
    for s in outer + inner:
        wall[s.layer] = wall.get(s.layer, 0.0) + s.seg_time
    rest = []
    for s in kin["segments"]:
        key = FEATURE_SPEED.get(s.feature.strip().lower())
        if s.layer in factor and key and s.e > 0 and s.v_peak > 0 and s.flow > 0:
            v_un = _num(cfg, key) or s.v_target
            mv = _num(cfg, "filament_max_volumetric_speed", s.tool)
            if mv:
                v_un = min(v_un, mv / (s.flow / s.v_peak))
            rest.append((s, _seg(s, v_target=max(s.v_target, v_un))))
    if rest:
        new = [n for _, n in rest]
        for r in _runs(new):
            gk.plan(r, cfg)
        for old, n in rest:
            lts[old.layer] += n.seg_time - old.seg_time
    tune = tune or Tune(dq_max=dq_max)
    tops: dict = {}
    if tune.top and "speed" in tune.apply:
        now = {id(old): n for old, n in rest}
        for x in kin.get("even") or kin["segments"]:
            if x.layer in wall and x.e > 0 and x.feature.strip().lower() == "top surface":
                tops[x.layer] = tops.get(x.layer, 0.0) + now.get(id(x), x).seg_time
    # as fast as the flow headroom allows, the wall speed may go above the current one
    v_top = min([tune.speed_max] + [FLOW_HEADROOM * g["max_vol"] / g["mm3_per_mm"]
                                    for g in gs.values() if g["max_vol"] and g["mm3_per_mm"]])
    floor = LAYER_MARGIN * (tgt if tgt else min(5.0, _num(cfg, "slow_down_layer_time") or 5.0))
    acc = None
    if "accel" not in tune.apply:     # the acceleration stays as it is: pick the speed at it
        acc = _num(cfg, "outer_wall_acceleration") or _num(cfg, "default_acceleration") or None
    j = _joint_for(outer, inner, lts, cfg, v_top, dq_max, floor, tune.cv_goal, tune.speed_min, acc, note, tops)
    if not j:
        return None
    base = sum(s.seg_time for s in outer + inner)
    rest = sum(lts.get(la, 0.0) for la in wall) - sum(wall.values())
    rest0 = sum(kin["layer_times"].get(la, 0.0) for la in wall) - sum(wall.values())
    j["dt_s"] = round(j.pop("wall_s") - base + rest - rest0, 1)
    j["limits"] = {"joint": j["speed"]}
    j["v_top"] = round(v_top, 1)
    j["layer_floor_s"] = floor
    return j


# ---------------------------------------------------------------- recommend
def _fmt_list(cfg: dict, key: str, value) -> str:
    """The value shaped like the config key: a numeric list keeps its length."""
    v = cfg.get(key)
    sv = f"{value:g}" if isinstance(value, (int, float)) else str(value)
    if isinstance(v, list):
        return ",".join([sv] * len(v))
    return sv


def _abs_like(filaments: dict) -> bool:
    types = set(filaments.values())
    return bool(types) and types <= {"ABS", "ASA"}


def recommend(a: dict, cfg: dict, tune: Tune | None = None) -> list[dict]:
    """Preset changes. process keys: speeds and accelerations; filament keys: cooling.
    Wall speed and outer wall acceleration for any material, from the slice itself; the ABS/ASA
    ranges (cooling time, fan, accelerations) only for ABS and ASA."""
    tune = tune or Tune()
    abs_like = _abs_like(a["filaments"])
    recs: list[dict] = []
    cfg = for_nozzle(cfg, (a.get("nozzles") or [{"extruder": 1}])[0]["extruder"] - 1)

    def add(key, scope, old, new, why, src):
        if old is None or abs(float(old) - float(new)) < 1e-6:
            return
        recs.append({"key": key, "scope": scope, "old": f"{old:g}", "new": f"{new:g}",
                     "value": _fmt_list(cfg, key, new), "why": why, "source": src})

    outer = [g for k, g in a["groups"].items() if k.startswith("outer/")]
    ws = a.get("walls_speed")
    if outer and ws:
        v = ws["speed"]
        lim = {k: x for k, x in ws["limits"].items() if x < v + 10}   # the ones that set v
        g = max(outer, key=lambda g: g["cv"])
        why, src = [], []
        if "reach" in lim:
            why.append(f"outer wall: set {g['target_median']:g} mm/s, speed spread {g['cv']:g}%; "
                       f"at {g['cap']:g} mm/s ~{g['cap_cv']:g}%")
            src.append(SRC_WALLS)
        if "flow" in lim:
            fk, f = max(((k, x) for k, x in a["groups"].items() if x["max_vol"]),
                        key=lambda kx: kx[1]["flow_p95"] / kx[1]["max_vol"])
            why.append(f"{fk.split('/')[0]} wall flow peaks at {f['flow_p95']:g} mm3/s, "
                       f"{f['flow_p95'] / f['max_vol'] * 100:.0f}% of the filament's max {f['max_vol']:g}")
            src.append(SRC_FLOW)
        if "cooling" in lim:
            why.append(f"the cooling slowdown takes the outer wall to {g['slowed_to']:g} mm/s on "
                       f"{g['layers_slowed']} layers (unslowed {g['unslowed_speed']:g})")
            src.append(SRC_COOL_WALLS)
        if "joint" in lim:
            why.append(f"with the outer wall acceleration {ws['accel']:g} mm/s2 (flow change "
                       f"{ws['dqdt']:g} of {ws['dq_max']:g} mm3/s2) the fastest speed that keeps the outer wall "
                       f"even: spread {ws['cv']:g}% (goal {ws['cv_goal']:g}%), {ws['ramp']:g}% of it speeding up "
                       f"or slowing down, no layer under {ws['layer_floor_s']:g} s")
            src.append(SRC_JOINT)
        why = "; ".join(why) + f"; one speed for both walls; time of the walls and the cooling slowdown {ws['dt_s'] / 60:+.1f} min"
        for key in ("outer_wall_speed", "inner_wall_speed"):
            old = _num(cfg, key)
            if old is not None and (old > v or "joint" in lim):
                add(key, "process", old, v, why, " | ".join(src))
        if (_num(cfg, "enable_overhang_speed") or 0) > 0:
            for key in OVERHANG_KEYS:
                if _str(cfg, key).endswith("%"):         # of the wall speed, so it comes down with it
                    continue
                old = _num(cfg, key)
                if old and old > v:
                    add(key, "process", old, v,
                        f"overhanging wall pieces run at {old:g} mm/s, faster than the walls at {v:g}: "
                        f"the slicer puts the overhang speed in place of the wall speed, it does not cap it",
                        SRC_OVERHANG)
    tgt = a.get("sdl_target")
    if outer and tgt is not None:
        slowed = sum(g["layers_slowed"] for g in a["groups"].values())
        sl = _num(cfg, "slow_down_layer_time", min(a["filaments"]) - 1)
        if tune.min_layer_time > 0 and sl is not None and abs(sl - tgt) > 1e-6:
            add("slow_down_layer_time", "filament", sl, tgt,
                f"the minimum layer time set in Even Speed: {tgt:g} s", SRC_COOL)
        elif slowed and sl is not None and sl > tgt:
            add("slow_down_layer_time", "filament", sl, tgt,
                f"{slowed} wall layers are slowed down for cooling: the speed changes with height", SRC_COOL)
    if outer and abs_like:
        f0 = min(a["filaments"]) - 1
        fmin, fmax = _num(cfg, "fan_min_speed", f0), _num(cfg, "fan_max_speed", f0)
        fans = [r["fan_median"] for b in a["bands"].values() for r in b]
        if fmin is not None and fmax is not None and fmax > fmin and fans and max(fans) - min(fans) > 10:
            add("fan_max_speed", "filament", fmax, fmin,
                f"the wall fan changes with height, {min(fans):g}-{max(fans):g}%: keep it steady for ABS", SRC_COOL)

    if abs_like:
        da = _num(cfg, "default_acceleration")
        if da is not None and da > 4000:
            add("default_acceleration", "process", da, 4000, "above the ABS range 3000-4000", SRC_ACCEL)
        oa = _num(cfg, "outer_wall_acceleration")
        if ws and ws.get("accel"):
            if oa is not None:
                add("outer_wall_acceleration", "process", oa, ws["accel"],
                    f"picked with the wall speed {ws['speed']:g} mm/s: the highest acceleration at which the "
                    f"outer wall flow changes no faster than {ws['dq_max']:g} mm3/s2 "
                    f"(section {ws['mm3_per_mm']:g} mm3/mm); higher = shorter speed-ups, more even wall", SRC_JOINT)
        elif oa is not None and oa > 2500:
            add("outer_wall_acceleration", "process", oa, 2500, "above the range 2000-2500", SRC_ACCEL)
        elif oa is not None and 0 < oa < 2000:
            add("outer_wall_acceleration", "process", oa, 2000, "below 2000 it only costs time, no quality gain", SRC_ACCEL)
        ia = _num(cfg, "inner_wall_acceleration")
        if ia == 0 and da:
            add("inner_wall_acceleration", "process", ia, min(da, 4000), "0 = same as the default acceleration", SRC_ACCEL)
    else:
        acc = a.get("accel") or {}
        oa = _num(cfg, "outer_wall_acceleration")
        if acc.get("suggest") and oa and acc["suggest"] < oa:
            add("outer_wall_acceleration", "process", oa, acc["suggest"],
                f"at {acc['speed']:g} mm/s the outer wall is as even at {acc['suggest']:g} mm/s2 "
                f"(speed spread {acc['cv_at']:g}% vs {acc['cv']:g}%), time +{acc['dt_s'] / 60:.1f} min; "
                f"lower acceleration = smaller flow jumps in the nozzle", SRC_ACCEL_SLICE)
    top = a.get("top")
    if top:
        why = (f"top surfaces: at {top['set']:g} mm/s the lines next to holes and edges never get there, speed "
               f"spread {top['cv_set']:g}%; at {top['speed']:g} mm/s and {top['accel']:g} mm/s2 ~{top['cv']:g}%")
        add("top_surface_speed", "process", _num(cfg, "top_surface_speed"), top["speed"], why, SRC_TOP)
        add("top_surface_acceleration", "process", _num(cfg, "top_surface_acceleration"), top["accel"], why, SRC_TOP)
    for key, f in (a.get("first") or {}).items():
        what = "surface: at" if "infill" in key else "walls: at"
        add(key, "process", _num(cfg, key), f["speed"],
            f"first layer {what} {f['set']:g} mm/s and its {f['accel']:g} mm/s2 the speed spread along the lines is "
            f"{f['cv_set']:g}%; at {f['speed']:g} mm/s ~{f['cv']:g}%", SRC_FIRST)
    return [r for r in recs if _group_of(r["key"]) in tune.apply]


def _runs(segs):
    """Continuous pieces of a wall: consecutive segments on one layer, each starting where the last ended."""
    runs, run = [], []
    for s in segs:
        if run and (s.layer != run[-1].layer or abs(s.x0 - run[-1].x) > 1e-3 or abs(s.y0 - run[-1].y) > 1e-3):
            runs.append(run)
            run = []
        run.append(s)
    if run:
        runs.append(run)
    return runs


_SEG_FIELDS = gk.Seg.__slots__
_SEG_GET = operator.attrgetter(*_SEG_FIELDS)
_I_V, _I_A = _SEG_FIELDS.index("v_target"), _SEG_FIELDS.index("accel")


def _seg(s, v_target=None, accel=None):
    """A copy of segment s with a new v_target / accel (dataclasses.replace is 5x slower and is
    called millions of times while the wall speed is picked)."""
    t = list(_SEG_GET(s))
    if v_target is not None:
        t[_I_V] = v_target
    if accel is not None:
        t[_I_A] = accel
    return gk.Seg(*t)


def _unslow(segs, unslowed, pace=None):
    """The wall free to run at any wall speed: its usual pieces get no set feedrate of their own
    (the wall speed being tried caps them); the pieces the slicer slows on purpose keep theirs,
    back up by the cooling factor on a layer the cooling slowed. Returns (segs, {layer: factor}),
    factor = unslowed / the layer's usual feedrate on the slowed layers."""
    ref = pace if pace is not None else _layer_ref(segs)
    k = {la: unslowed / r for la, r in ref.items() if r and r < SLOWED * unslowed}
    out = []
    for s in segs:
        if s.v_target >= SLOWED * ref[s.layer]:
            out.append(_seg(s, v_target=1e9))
        elif s.layer in k:
            out.append(_seg(s, v_target=s.v_target * k[s.layer]))
        else:
            out.append(s)
    return out, k


def _joint_for(outer, inner, layer_times, cfg, v_top, dq_max, layer_floor, cv_goal=CV_GOAL,
               v_min=SPEED_MIN, accel=None, note=_quiet, tops=None):
    """Wall speed and outer wall acceleration together (ABS/ASA). Acceleration: the highest one
    at which the outer wall flow changes no faster than dq_max (acceleration x line section),
    steps of 500. Speed: the highest one, steps of 5, at which, at that acceleration, the outer
    wall stays even (speed spread within CV_GOAL or 1 point above what the geometry gives at the
    lowest speed), spends at most RAMP_MAX % of its length speeding up and slowing down, and no
    layer gets shorter than layer_floor seconds that was not already shorter at the lowest speed, but
    for a few (LAYER_SHARE): the cooling slowdown takes care of those. A layer that only just makes the
    floor at the lowest speed holds the walls only in part (LAYER_HOLD): all or nothing there made
    45, 20 or 75 mm/s of the same walls with 0.7, 1 or 5 s added to every layer.
    tops: {layer: seconds of its top surfaces}, left out of that "already shorter": else a slower top
    surface makes a tiny layer count, and it alone holds the walls of the whole part down (45 -> 35).
    outer / inner: wall segments without the cooling slowdown (_unslow). The planner is re-run on
    the wall runs alone: an estimate, checked against real slices (docs/rules.md)."""
    xs = _mm3_per_mm(outer)
    if not xs:
        return None
    a_top = min(_num(cfg, "machine_max_acceleration_extruding") or 10000.0, 10000.0)
    a = max(ACCEL_MIN, min(a_top, math.floor(dq_max / xs / ACCEL_STEP) * ACCEL_STEP))
    if accel:
        a = accel
    Ro, Ri = (np_plan.Runs(_runs(x)) if x else None for x in (outer, inner))
    for R in (Ro, Ri):
        if R:
            R.first = int(R.layer.min())
    a_in = _num(cfg, "inner_wall_acceleration") or _num(cfg, "default_acceleration") or a
    wall_base: dict = {}
    for s in outer + inner:
        wall_base[s.layer] = wall_base.get(s.layer, 0.0) + s.seg_time
    memo: dict = {}
    jerk = gk.jerk_of(cfg)

    def sim(v):
        if v in memo:
            return memo[v]
        note(f"walls {v:g} mm/s")
        lt = {la: 0.0 for la in wall_base}
        cvv, ramp, length = 0.0, 0.0, 0.0
        for R, acc, is_outer in ((Ro, a, True), (Ri, a_in, False)):
            if not R:
                continue
            en, ex, pk, tm = R.plan(v, acc, jerk)
            for la, x in enumerate(np.bincount(R.layer - R.first, tm).tolist()):
                if la + R.first in lt:
                    lt[la + R.first] += x
            if is_outer:
                ramp = float(np.minimum(R.length, (2 * pk ** 2 - en ** 2 - ex ** 2) / (2 * acc)).sum())
                length = float(R.length.sum())
                keep = (np.minimum(R.v_target, v) >= SLOWED * v) & (R.length > 0)       # _wcv of _steady
                w, q = R.length[keep], pk[keep]
                mean = float((q * w).sum() / w.sum()) if w.size else 0.0
                cvv = math.sqrt(float((w * (q - mean) ** 2).sum() / w.sum())) / mean * 100 if mean else 0.0
        m = {"cv": cvv, "ramp": ramp / length * 100 if length else 0.0, "wall_s": sum(lt.values()), "lt": lt}
        memo[v] = m
        return m

    lo = sim(v_min)
    cv_goal = max(cv_goal, lo["cv"] + 1.0)
    rest = {la: layer_times.get(la, 0.0) - t for la, t in wall_base.items()}
    need = {}                             # {layer: the time it must keep}
    for la, t in lo["lt"].items():
        hold = min(1.0, (rest[la] - (tops or {}).get(la, 0.0) + t - layer_floor) / (LAYER_HOLD * layer_floor))
        if hold > 0:
            free = min(layer_floor, rest[la] + sim(v_top)["lt"][la])
            need[la] = free + hold * (layer_floor - free)

    # one layer at the tip of a post (0.02 % of the wall) held a plate of 20 parts at 25 mm/s: 11 h -> 18.5 h
    wall_len: dict = {}
    for s in outer:
        wall_len[s.layer] = wall_len.get(s.layer, 0.0) + s.length
    few = LAYER_SHARE / 100 * sum(wall_len.values())

    def ok(v):
        m = sim(v)
        return (m["cv"] <= cv_goal and m["ramp"] <= RAMP_MAX
                and sum(wall_len.get(la, 0.0) for la, t in m["lt"].items()
                        if rest[la] + t < need.get(la, 0.0) - 1e-9) <= few)

    cands = [v_min + 5 * k for k in range(int((v_top - v_min) // 5) + 1)]
    i, j, best = 0, len(cands) - 1, v_min
    while i <= j:                         # faster = less even, more ramping, shorter layers
        mid = (i + j) // 2
        if ok(cands[mid]):
            best, i = cands[mid], mid + 1
        else:
            j = mid - 1
    m = sim(best)
    return {"speed": best, "accel": a, "cv": round(m["cv"], 1), "cv_goal": round(cv_goal, 1),
            "ramp": round(m["ramp"], 1), "dqdt": round(a * xs), "dq_max": dq_max,
            "mm3_per_mm": round(xs, 4), "wall_s": m["wall_s"]}


def _accel_for(segs, v, cfg, budget_s, note=_quiet):
    """The lowest outer wall acceleration (steps of 500 from 1000) at which the wall, capped at v,
    is as even as at the current one (spread within +1 point) and the time grows within budget_s.
    "As even": the spread stays within +2 points of the current one. Suggested
    only when it saves at least two steps. The planner is re-run on the wall runs alone (their
    joins to other lines are not planned): an estimate."""
    cur = statistics.median(s.accel for s in segs)
    R = np_plan.Runs(_runs(segs))
    jerk = gk.jerk_of(cfg)

    def sim(acc):
        note(f"outer wall acceleration {acc:g}")
        _, _, pk, tm = R.plan(v, acc, jerk)
        return float(pk.std() / pk.mean() * 100) if pk.size > 1 else 0.0, float(tm.sum())

    cv0, t0 = sim(cur)
    out = {"current": cur, "speed": v, "cv": round(cv0, 1), "suggest": None}
    cands = [ACCEL_MIN + k * ACCEL_STEP for k in range(int((cur - ACCEL_MIN) // ACCEL_STEP) + 1)]
    cands = [c for c in cands if c <= cur - ACCEL_STEP]
    lo, hi, best = 0, len(cands) - 1, None
    while lo <= hi:                       # evenness grows with acceleration: lowest one that holds
        mid = (lo + hi) // 2
        cv, t = sim(cands[mid])
        if cv <= cv0 + 2.0 and t - t0 <= budget_s:
            best, hi = (cands[mid], cv, t - t0), mid - 1
        else:
            lo = mid + 1
    if best and best[0] <= cur - 2 * ACCEL_STEP:
        out.update(suggest=best[0], cv_at=round(best[1], 1), dt_s=round(best[2], 1))
    return out


def _run_moments(segs):
    """(length, integral of v, integral of v^2, length spent speeding up or slowing down) along planned
    segments: the speed at every point of the line, not the peak of the piece. A 60 mm line peaks at
    the set speed and still runs a third of its length below it."""
    n = i1 = i2 = ramp = 0.0
    for s in segs:
        a, vp = s.accel, s.v_peak
        d = 0.0
        for v in (s.v_enter, s.v_exit):
            d += (vp ** 2 - v ** 2) / (2 * a)
            i1 += (vp ** 3 - v ** 3) / (3 * a)
            i2 += (vp ** 4 - v ** 4) / (4 * a)
        flat = max(0.0, s.length - d)
        i1 += vp * flat
        i2 += vp * vp * flat
        n += s.length
        ramp += min(d, s.length)
    return n, i1, i2, ramp


def _top_accel(xs, cfg, tune):
    """ABS/ASA: the acceleration of the flow change limit for the top surfaces; None: stays as set."""
    if "accel" not in tune.apply or _num(cfg, "top_surface_acceleration") is None:
        return None
    a_top = min(_num(cfg, "machine_max_acceleration_extruding") or 10000.0, 10000.0)
    return max(ACCEL_MIN, min(a_top, math.floor(tune.dq_max / xs / ACCEL_STEP) * ACCEL_STEP))


def _flat_for(ss, v_set, acc, floor, line, cfg, tune, t, note, what):
    """The highest speed (steps of 5, never above the set one, nor below floor) at which the speed
    along their lines is even: spread by length within cv_goal (or 1 point above what the geometry
    gives at the lowest speed), at most RAMP_MAX % of the length speeding up or slowing down. The
    lines next to a hole are shorter, so at a speed the lines hardly reach they run slower than
    their neighbours: a stripe across the part as wide as the hole. acc: the acceleration of the lines,
    None: as sliced. None: no line of `line` mm."""
    xs = _mm3_per_mm(ss)
    if not xs:
        return None
    cur = _wquant([(s.accel, s.length) for s in ss], 0.5)
    acc = acc or cur
    mv = _num(cfg, "filament_max_volumetric_speed", t)
    v_cap = min(v_set, mv / (xs / (_num(cfg, "filament_flow_ratio", t, 1.0) or 1.0))) if mv else v_set
    runs = [r for r in _runs(ss) if any(s.length >= line for s in r)]
    if not runs:
        return None
    n = sum(map(len, runs))
    if n > TOP_SAMPLE:
        runs = runs[::n // TOP_SAMPLE + 1]
    jerk = gk.jerk_of(cfg)
    memo: dict = {}

    def sim(v, a=acc):
        if (v, a) not in memo:
            note(f"{what} {v:g} mm/s")
            tot = [0.0] * 4
            for r in runs:
                c = [_seg(s, v_target=v, accel=a) for s in r]
                gk.plan(c, cfg, jerk)
                tot = [x + y for x, y in zip(tot, _run_moments(x for x in c if x.length >= line))]
            n, i1, i2, ramp = tot
            m = i1 / n
            memo[v, a] = (math.sqrt(max(0.0, i2 / n - m * m)) / m * 100 if m else 0.0, ramp / n * 100)
        return memo[v, a]

    goal = max(tune.cv_goal, sim(min(floor, v_cap))[0] + 1.0)

    def ok(v):
        cv, ramp = sim(v)
        return cv <= goal and ramp <= RAMP_MAX

    best = v_set
    if not ok(v_cap):
        cands = [floor + 5 * k for k in range(int(max(0.0, v_cap - floor) // 5) + 1)]
        i, j, best = 0, len(cands) - 1, min(floor, v_set)
        while i <= j:
            mid = (i + j) // 2
            if ok(cands[mid]):
                best, i = cands[mid], mid + 1
            else:
                j = mid - 1
    cv, ramp = sim(min(best, v_cap))
    return {"set": v_set, "speed": best, "accel": acc, "cv_set": round(sim(v_cap, cur)[0], 1), "cv": round(cv, 1),
            "ramp": round(ramp, 1), "mm3_per_mm": round(xs, 4), "length_mm": round(sum(s.length for s in ss), 1)}


def _top_for(segs, cfg, tune, abs_like, tool=None, note=_quiet, skip=None):
    """The top surfaces (_flat_for), without the layers that have speeds of their own. ABS/ASA: at the
    acceleration of the flow change limit (dq_max), as the outer wall; others: at the current one.
    None: no top surface with lines of TOP_LINE mm."""
    layers, own = skip or (_beds(segs), set())
    ss = [s for s in segs if s.e > 0 and s.layer not in layers and s.feature.strip().lower() == "top surface"
          and s.accel > 0 and (tool is None or s.tool == tool) and (s.tool, s.layer) not in own]
    v_set = _num(cfg, "top_surface_speed")
    xs = _mm3_per_mm(ss) if ss and v_set else None
    if not xs:
        return None
    return _flat_for(ss, v_set, _top_accel(xs, cfg, tune) if abs_like else None, SPEED_MIN, TOP_LINE, cfg, tune,
                     ss[0].tool if tool is None else tool, note, "top surfaces")


def _first_for(segs, cfg, tune, tool=None, note=_quiet):
    """The first layers: {key: pick} for the speed of their surfaces (initial_layer_infill_speed, lines of
    TOP_LINE mm) and of their walls (initial_layer_speed), only ever lower and at the slow acceleration they
    have for the bed's sake: at 500 mm/s2 a line needs 11 mm to reach 105 mm/s."""
    beds, out = _beds(segs), {}
    for key, line, what, mine in (("initial_layer_infill_speed", TOP_LINE, "first layer surface", ("bottom surface",)),
                                  ("initial_layer_speed", 0.0, "first layer walls", tuple(CLASSES))):
        ss = [s for s in segs if s.e > 0 and s.layer in beds and s.feature.strip().lower() in mine
              and s.accel > 0 and (tool is None or s.tool == tool)]
        v_set = _num(cfg, key)
        if not ss or not v_set or v_set <= FIRST_MIN:
            continue
        r = _flat_for(ss, v_set, None, FIRST_MIN, line, cfg, tune, ss[0].tool if tool is None else tool, note, what)
        if r:
            out[key] = r
    return out


# ---------------------------------------------------------------- equalize
def _capped_time(s, v):
    vi, vo, vp = min(s.v_enter, v), min(s.v_exit, v), min(s.v_peak, v)
    return gk._seg_time(vi, vp, vo, s.accel, s.length)


def _pick_cap(segs, budget_s, upper=None, goal=CV_GOAL):
    """The highest V at which the spread of min(v_peak, V) <= CV_GOAL within the time budget;
    if unreachable, the lowest V within the budget. None: no edit needed or none affordable.
    upper: the set feedrate of the wall; a cap at or above it changes nothing."""
    base_cv = _cv(s.v_peak for s in segs)
    if base_cv <= goal:
        return None, base_cv, 0.0
    top = max(s.v_peak for s in segs)
    if upper:
        top = min(top, upper - 1.0)
    best = None
    for v in range(int(top // 5) * 5, 14, -5):
        dt = sum(_capped_time(s, v) - s.seg_time for s in segs if s.v_peak > v or s.v_enter > v or s.v_exit > v)
        if dt > budget_s:
            break
        cv = _cv(min(s.v_peak, v) for s in segs)
        best = (v, cv, dt)
        if cv <= goal:
            break
    if best is None or base_cv - best[1] < 2.0:
        return None, base_cv, 0.0
    return best


def _set_f(line: str, f: float) -> str:
    code, sep, comment = line.partition(";")
    fs = f"F{int(round(f))}"
    if _F.search(code):
        code = _F.sub(fs, code, count=1)
    else:
        code = code.rstrip() + " " + fs
    return code + sep + comment


def equalize(gcode: str, cfg: dict | None = None, kin: dict | None = None,
             walls=("outer",), max_time_increase: float = 0.10, verify: bool = True) -> tuple[str, dict]:
    """verify=False: no second kinematics pass; spread and time are estimates."""
    cfg = cfg if cfg is not None else parse_config(gcode)
    kin = kin if kin is not None else gk.compute_kinematics(gcode, cfg)
    total = kin["summary"]["total_time_s"]
    budget = total * max_time_increase
    caps: dict[int, float] = {}
    report = {"groups": {}, "time_before_s": total}
    groups = _groups(kin["segments"])
    # one speed for the walls, the one the preset rules give (reachable, flow headroom, no faster
    # than the slowest layer the cooling slowdown made): it evens the walls along and up the part
    ws = analyze(gcode, cfg, kin, max_time_increase, preset_rules=False).get("walls_speed")
    common = None
    if ws:
        common = ws["speed"]
        dt_common = sum(_capped_time(s, common) - s.seg_time for (k, _), ss in groups.items()
                        if k in walls for s in ss
                        if s.v_peak > common or s.v_enter > common or s.v_exit > common)
        if dt_common > budget:
            common = None
        report["walls_speed"] = ws["speed"]
    for (k, t), ss in sorted(groups.items(), key=lambda kv: kv[0][0] != "outer"):
        if k not in walls:
            continue
        st = _steady(ss)
        if common is not None:
            v = common if any(s.v_target > common for s in ss) else None
            dt = sum(_capped_time(s, common) - s.seg_time for s in ss
                     if s.v_peak > common or s.v_enter > common or s.v_exit > common) if v else 0.0
            cv_est = _cv(min(s.v_peak, common) for s in st)
        else:
            v, cv_est, dt = _pick_cap(st, budget, statistics.median(s.v_target for s in st))
        report["groups"][f"{k}/T{t}"] = {"cap": v, "cv_before": round(_cv(s.v_peak for s in st), 1),
                                         "cv_estimate": round(cv_est, 1)}
        if v is None:
            continue
        budget -= dt
        report["groups"][f"{k}/T{t}"]["dt_estimate_s"] = round(dt, 1)
        for s in ss:
            if s.v_target > v:
                caps[s.line] = min(caps.get(s.line, 1e9), v * 60.0)

    nl = "\r\n" if "\r\n" in gcode[:4096] else "\n"
    lines = gcode.splitlines()
    orig_f = None
    emitted = None
    changed = 0
    for i, ln in enumerate(lines):
        if not ln.startswith(_MOTION):
            continue
        m = _F.search(ln.partition(";")[0])
        if m:
            orig_f = float(m.group(1))
        if orig_f is None:
            continue
        want = min(orig_f, caps[i]) if i in caps else orig_f
        current = emitted if emitted is not None else orig_f
        if (m and float(m.group(1)) != want) or (not m and want != current):
            lines[i] = _set_f(ln, want)
            changed += 1
        emitted = want
    out = nl.join(lines) + (nl if gcode.endswith(("\n", "\r")) else "")
    report["lines_changed"] = changed
    if changed and not verify:
        report["time_after_s"] = total + sum(g.get("dt_estimate_s", 0) for g in report["groups"].values())
        for g in report["groups"].values():
            if g.get("cap"):
                g["cv_after"] = g["cv_estimate"]
        out = _stamp(out, report, nl)
    elif changed:
        kin2 = gk.compute_kinematics(out, cfg)
        report["time_after_s"] = kin2["summary"]["total_time_s"]
        for (k, t), ss in _groups(kin2["segments"]).items():
            g = report["groups"].get(f"{k}/T{t}")
            if g is not None:
                g["cv_after"] = round(_cv(s.v_peak for s in _steady(ss)), 1)
        out = _stamp(out, report, nl)
    else:
        report["time_after_s"] = total
    return out, report


# ---------------------------------------------------------------- settle
def _with_values(cfg: dict, vals: dict, ext: int, tool: int | None = None) -> dict:
    """cfg with vals set: per-nozzle lists get the value at the part's nozzle only, other lists
    (per filament) everywhere - or at filament `tool` only, scalars replaced."""
    out = dict(cfg)
    n = len(_items(cfg, "extruder_type")) or 1
    for k, v in vals.items():
        cur = cfg.get(k)
        if isinstance(cur, list):
            if n > 1 and len(cur) == n and _nozzle_key(k):
                cur = list(cur)
                cur[min(ext, n - 1)] = str(v)
                out[k] = cur
            elif tool is not None and tool < len(cur):
                cur = list(cur)
                cur[tool] = str(v)
                out[k] = cur
            else:
                out[k] = [str(v)] * len(cur)
        else:
            out[k] = str(v)
    return out


def _rewrite_config(gcode: str, cfg: dict, keys) -> str:
    """The config block of the G-code with the values of cfg for keys."""
    def val(k):
        v = cfg[k]
        return ",".join(v) if isinstance(v, list) else str(v)
    want = {k: val(k) for k in keys if k in cfg}
    if not want:
        return gcode
    i = gcode.find("; CONFIG_BLOCK_START")
    if i < 0:
        return gcode
    j = gcode.find("; CONFIG_BLOCK_END", i)
    block = gcode[i:j]
    for k, v in want.items():
        block = re.sub(rf"^; {re.escape(k)} = .*$", lambda m: f"; {k} = {v}", block, count=1, flags=re.M)
    return gcode[:i] + block + gcode[j:]


_M73 = re.compile(r"^M73 P(\d+) R(\d+)")
_HDR = re.compile(r"^; model printing time: (.*?); total estimated time: (.*)$", re.M)


def _hms(s: float) -> str:
    s = int(round(s))
    d, s = divmod(s, 86400)
    h, s = divmod(s, 3600)
    m, s = divmod(s, 60)
    return (f"{d}d " if d else "") + (f"{h}h " if h or d else "") + f"{m}m {s}s"


def _secs(t: str) -> float:
    return sum(float(n) * {"d": 86400, "h": 3600, "m": 60, "s": 1}[u] for n, u in re.findall(r"(\d+)([dhms])", t))


def _times(gcode: str, cfg: dict, kin: dict, memo=None) -> tuple[list[float], bool]:
    """Seconds per line as Orca estimates them; (.., False) - by the wall model, for a firmware
    gcode_time does not know."""
    t = gt.line_times(gcode, cfg, memo) if hasattr(gt, "MEMO") else gt.line_times(gcode, cfg)
    if t is not None:
        return t, True
    t = [0.0] * (gcode.count("\n") + 2)
    for s in kin["segments"]:
        if 0 <= s.line < len(t):
            t[s.line] += s.seg_time
    return t, False


def _retime(old: str, new: str, t_old: list, t_new: list, exact: bool) -> str:
    """Progress (M73 P R) and the header's print time after the change. t_old, t_new: seconds per
    line (_times). exact: written from t_new, with the header's own small difference from the model
    kept; else the old values shifted by what the change adds or saves from that point on."""
    co, cn = list(itertools.accumulate(t_old)), list(itertools.accumulate(t_new))
    to, tn = co[-1], cn[-1]
    dt = tn - to
    hdr = _HDR.search(old)
    # anchors of Curl Anchors are not in the header's time: Orca estimated it before the plugins
    if exact and hdr and "\n; FEATURE: Anchor" in old:
        dt = tn - _secs(hdr.group(2))
    total = _secs(hdr.group(2)) + dt if hdr else tn
    lo, ln_ = old.splitlines(), new.splitlines()
    io = [i for i, l in enumerate(lo) if _M73.match(l)]
    inew = [i for i, l in enumerate(ln_) if _M73.match(l)]
    if len(io) == len(inew) and io:
        r0 = None
        for a, b in zip(io, inew):
            m = _M73.match(lo[a])
            if m.group(1) == "100":
                continue
            if exact:
                share = cn[b] / tn if tn else 0.0
                p, r = int(100.0 * share), int((total * (1.0 - share) + 0.5) / 60.0)
            else:
                r = max(0.0, int(m.group(2)) + ((tn - cn[b]) - (to - co[a])) / 60.0)
                r0 = r if r0 is None else r0
                p = int(round(100.0 * (1.0 - r / r0))) if r0 else int(m.group(1))
                r = int(round(r))
            ln_[b] = _M73.sub(f"M73 P{max(0, min(100, p))} R{r}", ln_[b], count=1)
    out = "\n".join(ln_) + ("\n" if new.endswith("\n") else "")
    return _HDR.sub(lambda m: f"; model printing time: {_hms(_secs(m.group(1)) + dt)}; "
                              f"total estimated time: {_hms(_secs(m.group(2)) + dt)}", out, count=1)


class Progress:
    """progress(share 0..1, stage text) with a share that only grows; the callback may raise to
    cancel (the plugin raises when Orca cancels the slice)."""

    def __init__(self, fn=None):
        self.fn, self.p = fn, 0.0

    def __call__(self, p: float, text: str):
        self.p = max(self.p, min(1.0, p))
        if self.fn:
            self.fn(self.p, text)

    def toward(self, top: float, text: str, k: float = 0.5):
        """A step of unknown count: a share k of the way left to `top`."""
        self(self.p + (top - self.p) * k, text)


def wall_tools(kin: dict) -> list[int]:
    """The filaments (T index) that print walls."""
    return sorted({t for (k, t) in _groups(kin["segments"])})


def _settle_tool(gcode, cfg, kin, tune, pr, tool, rounds, t_ref, top, leave=frozenset()):
    """One filament's pick (tool=None: the whole plate as one), on `gcode` as it is now. t_ref: the
    print time the time limit counts from. Returns None (nothing to change) or the step."""
    cooling = tune.cooling if "cooling" in tune.apply else "orca"
    stage = ["first pick"]

    def note(text):
        pr.toward(top, f"{stage[0]}: {text}", 0.08)

    a = analyze(gcode, cfg, kin, tune=tune, tool=tool, note=note, leave=leave)
    ext = (a.get("nozzles") or [{"extruder": 1}])[0]["extruder"] - 1
    base = for_nozzle(cfg, ext)
    vals: dict = {}
    rows: dict = {}
    seen = set()
    step_rep = {"rounds": []}
    out, kin_out, cur, rep = gcode, kin, cfg, None

    def rewrite(v, to=top):
        w = _num(v, "outer_wall_speed") or _num(v, "inner_wall_speed")
        stage[0] = "check on the new G-code"
        pr.toward(to, "rewriting the G-code" + (f" with walls {w:g} mm/s" if w else ""), 0.15)
        o, r = gs.apply(gcode, base, v, cooling, tool, leave)
        return o, r, _with_values(cfg, v, ext, tool)

    def run(v):
        o, r, c = rewrite(v)
        return o, r, c, gk.compute_kinematics(o, c)

    def seconds(o, c, k=None):
        t = gt.line_times(o, c)
        return sum(t) if t is not None else (k or gk.compute_kinematics(o, c))["summary"]["total_time_s"]

    for _ in range(rounds):
        recs = recommend(a, cur, tune)
        step = {r["key"]: r["new"] for r in recs if str(vals.get(r["key"])) != str(r["new"])}
        sig = tuple(sorted({**vals, **step}.items()))
        if not step or sig in seen:
            break
        seen.add(sig)
        for r in recs:            # the button shows old = the sliced preset's value
            rows[r["key"]] = dict(r, old=rows[r["key"]]["old"]) if r["key"] in rows else r
        vals.update(step)
        step_rep["rounds"].append(step)
        out, rep, cur, kin_out = run(vals)
        a = analyze(out, cur, kin_out, tune=tune, tool=tool, note=note, leave=leave)
    if not vals:
        return None
    # the time limit, on the result: faster walls until it fits; then the accelerations as sliced
    # (faster walls again); nothing fits - the G-code stays as sliced
    limit = t_ref * (1.0 + tune.max_time_increase)
    v0 = _num(vals, "outer_wall_speed") or _num(vals, "inner_wall_speed")

    def faster(v_in):
        r = rewrite(v_in, top + 0.05)
        if seconds(r[0], r[2]) <= limit:
            return None, v_in, r
        keys = [k for k in ("outer_wall_speed", "inner_wall_speed") if k in v_in]
        if not keys or "speed" not in tune.apply:
            return None
        w0 = _num(v_in, keys[0])
        cands = [w0 + 5 * k for k in range(1, int((tune.speed_max - w0) // 5) + 1)]
        lo, hi, fit = 0, len(cands) - 1, None
        while lo <= hi:
            mid = (lo + hi) // 2
            v = dict(v_in, **{k: f"{cands[mid]:g}" for k in keys})
            r = rewrite(v, top + 0.05)
            if seconds(r[0], r[2]) <= limit:
                fit, hi = (cands[mid], v, r), mid - 1
            else:
                lo = mid + 1
        return fit

    t_out = seconds(out, cur, kin_out) if limit < math.inf else 0.0
    if t_out > limit and any(k.startswith("initial_layer_") for k in vals):      # the first layer goes first
        rest = {k: v for k, v in vals.items() if not k.startswith("initial_layer_")}
        if not rest:
            return {"time_limit": {"applied": False, "over_s": round(t_out - t_ref, 1)}}
        vals = rest
        out, rep, cur, kin_out = run(vals)
        a = analyze(out, cur, kin_out, tune=tune, tool=tool, note=note, leave=leave)
        t_out = seconds(out, cur, kin_out)
    if t_out > limit and "top_surface_speed" in vals:
        # the walls come first: faster top surfaces until it fits, else they stay as sliced
        v_top, keep = _num(vals, "top_surface_speed"), {k: v for k, v in vals.items() if not k.startswith("top_surface_")}
        o0, r0, c0 = rewrite(keep, top + 0.05) if keep else (gcode, {}, cfg)
        fit = None
        if seconds(o0, c0) <= limit:
            cands = [v_top + 5 * k for k in range(1, int((_num(base, "top_surface_speed") - v_top) // 5) + 1)]
            lo, hi = 0, len(cands) - 1
            while lo <= hi:
                mid = (lo + hi) // 2
                v = dict(vals, top_surface_speed=f"{cands[mid]:g}")
                r = rewrite(v, top + 0.05)
                if seconds(r[0], r[2]) <= limit:
                    fit, hi = (v, r), mid - 1
                else:
                    lo = mid + 1
        if not fit and not keep:
            return {"time_limit": {"applied": False, "over_s": round(t_out - t_ref, 1)}}
        vals, (out, rep, cur) = fit or (keep, (o0, r0, c0))
        if fit:
            why = f"; raised from {v_top:g} to keep the extra print time within {tune.max_time_increase * 100:g}%"
            rows["top_surface_speed"] = dict(rows["top_surface_speed"], why=rows["top_surface_speed"]["why"] + why)
        kin_out = gk.compute_kinematics(out, cur)
        a = analyze(out, cur, kin_out, tune=tune, tool=tool, note=note, leave=leave)
        t_out = seconds(out, cur, kin_out)
    if t_out > limit:
        over_s = t_out - t_ref
        fit = faster(vals)
        dropped = []
        if not fit:
            no_acc = {k: v for k, v in vals.items() if _group_of(k) != "accel"}
            if no_acc != vals:
                fit = faster(no_acc)
                dropped = [k for k in vals if k not in no_acc]
        if not fit:
            return {"time_limit": {"applied": False, "over_s": round(over_s, 1)}}
        speed, vals, (out, rep, cur) = fit
        kin_out = gk.compute_kinematics(out, cur)
        for k in dropped:
            rows.pop(k, None)
        a = analyze(out, cur, kin_out, tune=tune, tool=tool, note=note, leave=leave)
        step_rep["time_limit"] = {"applied": True, "speed": speed, "from": v0, "dropped": dropped}
        why = f"to keep the extra print time within {tune.max_time_increase * 100:g}%"
        for k in ("outer_wall_speed", "inner_wall_speed"):
            if speed is not None and k in vals and k in rows:
                rows[k] = dict(rows[k], why=rows[k]["why"] + f"; raised from {v0:g} {why}")
    step_rep.update(out=out, kin=kin_out, cfg=cur, values=vals, ext=ext,
                    recs=[dict(rows[k], new=v, value=_fmt_list(base, k, float(v))) for k, v in vals.items() if k in rows],
                    groups={k: {"cv": g["cv"]} for k, g in a["groups"].items()},
                    apply={k: v for k, v in rep.items() if k != "layers"}, lines_changed=rep["lines_changed"])
    return step_rep


def settle(gcode: str, cfg: dict | None = None, kin: dict | None = None, max_time_increase: float = math.inf,
           dq_max: float = DQDT_MAX, rounds: int = 4, tune: Tune | None = None,
           progress=None, tunes: dict | None = None, marked: dict | None = None) -> tuple[str, dict]:
    """The recommendations applied to the G-code, as a slice with them would come out: wall
    speed, accelerations, cooling time and fan (gcode_settings.apply redoes Orca's cooling
    slowdown and fan). The pick is re-made on the result until it holds, the way two slices with
    the recommendations settle (55 -> 65 -> 65 on the cube), in one go. Then the time limit is
    checked on the result itself: over it, the wall speed goes up in steps of 5 until it fits.
    A plate of several filaments: each filament's walls get their own pick, by its own rules and
    its own Tune (tunes: {T index: Tune}, the others use tune), one after the other.
    marked: places the user marked with a marking filament (marker_filament), never slowed for looks.
    progress(share, text): see Progress. report["recs"]: the applied changes as recommend() rows
    against the original preset. Returns (gcode, report)."""
    tune = tune or Tune(max_time_increase=max_time_increase, dq_max=dq_max)
    pr = progress if isinstance(progress, Progress) else Progress(progress)
    pr(0.0, "reading the G-code")
    cfg = cfg if cfg is not None else parse_config(gcode)
    if kin is None:
        pr(0.02, "timing the moves")
        kin = gk.compute_kinematics(gcode, cfg)
    painted = frozenset()
    if marked:
        import marker_filament as mf
        whole, (gcode, painted) = gcode, mf.cut(gcode, kin["segments"], marked, "speed", int(_num(cfg, "wall_loops") or 2))
        if gcode != whole:                                # lines are cut where a mark begins and ends
            kin = gk.compute_kinematics(gcode, cfg)
    pr(0.15, "measuring the walls")
    times, exact = _times(gcode, cfg, kin)
    t0 = sum(times)
    report = {"rounds": [], "time_before_s": t0, "values": {}, "recs": []}
    tools = wall_tools(kin)
    multi = len(tools) > 1
    steps = {}
    inside = frozenset()
    if marked:
        report["marked_lines"] = len(painted)
    if any(q.skip_inside for q in ((tunes or {}).values() if tunes else ())) or tune.skip_inside:
        pr(0.2, "looking for recesses")
        inside = idt.find(gcode, kin["segments"], int(_num(cfg, "wall_loops") or 2))
        report["inside_lines"] = len(inside)
    out, kin_out, cur = gcode, kin, cfg
    for i, t in enumerate(tools if multi else [None]):
        tn = (tunes or {}).get(t if multi else (tools[0] if tools else 0), tune)
        lo, hi = 0.25 + 0.65 * i / max(1, len(tools)), 0.25 + 0.65 * (i + 1) / max(1, len(tools))
        pr(lo, "picking the wall speed" + (f" for filament {t + 1}" if multi else ""))
        st = _settle_tool(out, cur, kin_out, tn, Progress(lambda p, txt, t=t: pr(lo + (hi - lo) * p, (f"filament {t + 1}, " if multi else "") + txt)),
                          t, rounds, t0, 0.8, painted | (inside if tn.skip_inside else frozenset()))
        pr(hi, "picked")
        if st is None:
            continue
        if "out" not in st:          # over the time limit: this filament stays as sliced
            steps[t] = st
            continue
        steps[t] = st
        out, kin_out, cur = st["out"], st["kin"], st["cfg"]
    done = {t: st for t, st in steps.items() if "out" in st}
    if not done:
        report.update(time_after_s=t0, lines_changed=0)
        over = [st["time_limit"] for st in steps.values()]
        if over:
            report.update(values={}, recs=[], time_limit=over[0])
            pr(1.0, "over the time limit, nothing changed")
        else:
            pr(1.0, "nothing to change")
        return gcode, report
    if not multi:
        st = done[None]
        vals = st["values"]
        report.update(rounds=st["rounds"], recs=st["recs"], values=vals, groups=st["groups"],
                      apply=st["apply"], lines_changed=st["lines_changed"])
        if "time_limit" in st:
            report["time_limit"] = st["time_limit"]
        keys = list(vals)
    else:
        vals = {f"{k}@T{t + 1}": v for t, st in done.items() for k, v in st["values"].items()}
        report.update(rounds=[r for st in done.values() for r in st["rounds"]],
                      recs=[dict(r, filament=t + 1) for t, st in done.items() for r in st["recs"]],
                      values=vals, groups={k: g for st in done.values() for k, g in st["groups"].items()},
                      lines_changed=sum(st["lines_changed"] for st in done.values()),
                      filaments={t + 1: {k: st[k] for k in ("values", "rounds", "time_limit") if k in st}
                                 for t, st in steps.items()})
        keys = sorted({k for st in done.values() for k in st["values"]})
    times_out, _ = _times(out, cur, kin_out)
    report["time_after_s"] = sum(times_out)
    pr(0.92, "writing the G-code")
    nl = "\r\n" if "\r\n" in gcode[:4096] else "\n"
    out = _retime(gcode.replace("\r\n", "\n"), out.replace("\r\n", "\n"), times, times_out, exact)
    out = _rewrite_config(out, cur, keys)
    parts = ", ".join(f"{k}={v}" for k, v in vals.items())
    dt = (report["time_after_s"] - report["time_before_s"]) / 60
    # not "; even_speed:" (capped walls, analyze reads them as edited): a settled G-code reads
    # like a slice with these values, its config block says so
    line = f"; even_speed_settled: {parts}; time {dt:+.1f} min"
    if out.startswith("; HEADER_BLOCK_START"):
        i = out.find("\n") + 1
        out = out[:i] + line + "\n" + out[i:]
    else:
        out = line + "\n" + out
    pr(1.0, "done")
    return (out.replace("\n", nl) if nl != "\n" else out), report


def settle_summary(report: dict) -> str:
    tl = report.get("time_limit") or {}
    if tl.get("applied") is False:
        return (f"nothing applied: the settings would add {tl['over_s'] / 60:.1f} min, over the time limit; "
                f"raise Max extra print time to apply them")
    if not report.get("values"):
        return "nothing to change"
    v = report["values"]
    dt = (report["time_after_s"] - report["time_before_s"]) / 60
    spread = ", ".join(f"{k} {g['cv']:g}%" for k, g in report.get("groups", {}).items())
    tl = report.get("time_limit") or {}
    note = ""
    if tl.get("dropped"):
        note = f"; accelerations left as sliced to keep within the time limit"
    return (f"applied {', '.join(f'{k} {x}' for k, x in v.items())} in {len(report['rounds'])} round(s); "
            f"wall speed spread {spread}; time {dt:+.1f} min{note}")


def _stamp(gcode: str, report: dict, nl: str) -> str:
    parts = [f"{k} cap {g['cap']:g} mm/s CV {g['cv_before']:g}->{g.get('cv_after', g['cv_before']):g}%"
             for k, g in report["groups"].items() if g.get("cap")]
    dt = report["time_after_s"] - report["time_before_s"]
    line = f"; even_speed: {'; '.join(parts)}; time +{dt / 60:.1f} min; lines {report['lines_changed']}"
    if gcode.startswith("; HEADER_BLOCK_START"):
        i = gcode.find(nl) + len(nl)
        return gcode[:i] + line + nl + gcode[i:]
    return line + nl + gcode


def summary(report: dict) -> str:
    parts = []
    for k, g in report["groups"].items():
        if g.get("cap"):
            parts.append(f"{k}: cap {g['cap']:g} mm/s, speed spread {g['cv_before']:g}% -> {g.get('cv_after', '?')}%")
        else:
            parts.append(f"{k}: unchanged (speed spread {g['cv_before']:g}%)")
    dt = (report["time_after_s"] - report["time_before_s"]) / 60
    return "; ".join(parts) + f"; time +{dt:.1f} min; {report['lines_changed']} lines changed"
