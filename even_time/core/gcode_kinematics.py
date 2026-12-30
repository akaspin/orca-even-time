#!/usr/bin/env python3
"""Per-segment motion-planner metrics for a sliced g-code — Actual Speed / Actual
Flow / Layer Time. These are the quantities Orca's GCodeViewer shows in its
"Actual Speed", "Actual Flow", "Layer Time (Log)" colour modes, which Bambu
Studio's viewer does not expose. We recompute them from the toolpath so our
analyzer/heatmap has them regardless of which slicer produced the g-code.

Distinction that matters:
  - The F in the g-code is the *target cruise* feedrate — already the output of
    the slicer's speed cascade (overhang → volumetric cap → cooling slowdown;
    see filaments/h2d-quality-notes.md:124-128). It is what the toolhead is
    *told* to reach.
  - The ACTUAL speed a real printer achieves is capped further by kinematics:
    on a short segment the head cannot accelerate to F before it must decelerate
    for the next corner. Corner entry speed is limited by jerk (classic Marlin
    model). This module models that trapezoidal/junction planning to get the
    speed actually reached mid-segment — matching Orca's "Actual Speed" view.

Model (matches Marlin/Bambu classic planner, not the newest S-curve):
  * Each move has a target cruise speed v_target = F/60 (mm/s), capped by
    per-axis machine_max_speed.
  * Acceleration a = current M204 S<accel> from the g-code (the slicer emits it
    per feature); fall back to machine_max_acceleration_extruding.
  * Junction speed between two moves: limited so the instantaneous per-axis
    velocity change at the corner does not exceed machine_max_jerk_{x,y,z,e}.
    Straight-through (collinear) → junction = min(v_target) of the two moves.
    Full reversal → junction ≈ 0.
  * Forward+backward planner pass computes achievable entry/exit speeds under
    the accel limit and segment length, then the peak (cruise) speed reached on
    each segment (trapezoid; degenerates to a triangle on short segments).
  * actual_speed reported per segment = that peak cruise speed.

Arc moves (G2/G3) are sampled into short line segments (reuses the sampling idea
from projects/brim-efc-study/measure_gap.py). Travel moves (no extrusion) are
tracked for position/time but excluded from flow and from the extruding metrics.
"""
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field

try:
    from . import np_plan                         # scripts/lib as a package
except ImportError:
    import np_plan

NUM = r"(-?\d*\.?\d+)"   # digit-after-dot: matches .5, -.4, 1.03, 0 (Bambu emits E.58284 w/o leading zero)
_AX = {ax: re.compile(rf"\b{ax}{NUM}") for ax in ("X", "Y", "Z", "E", "F", "I", "J")}
# all axis words of a motion line in one pass; the first occurrence wins, as in _get
_WORDS_RE = re.compile(rf"\b([XYZEFIJ]){NUM}")
_M204_S = re.compile(r"^M204\s+S([0-9.]+)")
_M204_P = re.compile(r"^M204\s.*\bP([0-9.]+)")
_FEATURE_RE = re.compile(r"^; FEATURE:\s*(.+?)\s*$")
_LAYER_RE = re.compile(r"^; (?:CHANGE_LAYER|LAYER_CHANGE)")
_LINE_W_RE = re.compile(r"^; line_width = ([0-9.]+)", re.MULTILINE)
_WIDTH_RE = re.compile(r"^; WIDTH:\s*([0-9.]+)")            # per-line extrusion width
_M106_RE = re.compile(r"^M106(?:\s+P\d+)?\s+S([0-9.]+)")    # part-cooling fan (P0/no P)
_M107_RE = re.compile(r"^M107")                             # fan off
_TEMP_RE = re.compile(r"^M10[49]\s.*\bS([0-9.]+)")          # M104/M109 nozzle target
# Tool change. Bambu also emits synthetic T255/T1000 (AMS bookkeeping, no nozzle
# behind them) — only real extruder indices 0..15 count.
_TOOL_RE = re.compile(r"^T(\d+)(?:\s+H-?\d+)?\s*(?:;.*)?$")      # Bambu H2D: "T2 H-1"


@dataclass(slots=True)
class Seg:
    x: float               # END point (x1); start is x0/y0/z0 below
    y: float
    z: float
    layer: int
    feature: str
    length: float          # planar+z distance (mm)
    e: float               # extrusion (mm of filament) on this move; 0 = travel
    v_target: float        # target cruise speed (mm/s)
    accel: float           # accel context (mm/s^2)
    dir: tuple             # unit direction (dx,dy,dz)
    # START point of the move (x1,y1,z1 are the END, stored as x,y,z above):
    x0: float = 0.0
    y0: float = 0.0
    z0: float = 0.0
    # display metrics captured at parse time (for the viewer colour modes):
    fan: float = 0.0       # part-cooling fan % (0..100) in effect on this move
    temp: float = 0.0      # nozzle target °C in effect on this move
    width: float = 0.0     # extrusion width mm (from ; WIDTH: or line_width default)
    retracted: bool = False  # filament is retracted during this move (travel safe from stringing)
    tool: int = 0          # active extruder (T0/T1 on a dual-nozzle H2D)
    line: int = -1         # 0-based index of the source g-code line (arcs: all pieces share it)
    # filled by planner:
    v_enter: float = 0.0
    v_exit: float = 0.0
    v_peak: float = 0.0    # actual speed reached (mm/s)
    seg_time: float = 0.0  # seconds
    flow: float = 0.0      # mm^3/s (extruding only)
    anomaly: float = 0.0   # flow / median-flow-of-this-feature (>1 = over-supply)


def _get(line: str, ax: str):
    m = _AX[ax].search(line)
    return float(m.group(1)) if m else None


def _sample_arc(x0, y0, x1, y1, i, j, cw, step_deg=4.0):
    cx, cy = x0 + i, y0 + j
    r = math.hypot(i, j)
    a0 = math.atan2(y0 - cy, x0 - cx)
    a1 = math.atan2(y1 - cy, x1 - cx)
    if cw:
        while a1 > a0:
            a1 -= 2 * math.pi
    else:
        while a1 < a0:
            a1 += 2 * math.pi
    n = max(2, int(math.degrees(abs(a1 - a0)) / step_deg))
    pts = []
    for k in range(1, n + 1):
        a = a0 + (a1 - a0) * k / n
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def _cfg_arr0(cfg: dict, key: str, default: float) -> float:
    v = cfg.get(key)
    if isinstance(v, list):
        v = v[0] if v else None
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def _junction_speed(d0, d1, v0, v1, jerk) -> float:
    """Max speed carried through the corner between unit dirs d0->d1 without any
    per-axis instantaneous velocity change exceeding jerk. Classic Marlin jerk:
    scale the entry speed so that |v*d1[axis] - v*d0[axis]| <= jerk[axis]."""
    v = min(v0, v1)
    if v <= 0:
        return 0.0
    for ax in range(3):
        dv = abs(d1[ax] - d0[ax]) * v
        jax = jerk[ax]
        if dv > jax and dv > 1e-9:
            v = min(v, v * jax / dv)
    return max(0.0, v)


def _peak_speed(v_enter, v_exit, accel, length) -> float:
    """Peak (cruise) speed reached on a segment of given length that starts at
    v_enter and must end at v_exit, under symmetric accel. Trapezoid if the
    cruise phase fits; triangle (accelerate then decelerate) otherwise."""
    if length <= 0 or accel <= 0:
        return max(v_enter, v_exit)
    # v_peak^2 from: accel up from v_enter over d1, down to v_exit over d2, d1+d2=length
    # d1 = (vp^2 - ve^2)/2a, d2 = (vp^2 - vx^2)/2a  =>  vp^2 = a*length + (ve^2+vx^2)/2
    vp_sq = accel * length + (v_enter ** 2 + v_exit ** 2) / 2.0
    return math.sqrt(max(vp_sq, max(v_enter, v_exit) ** 2))


def parse_segments(gcode: str, cfg: dict, default_width: float = 0.42) -> list[Seg]:
    """Parse g-code into extruding+travel segments with target speeds & accel.
    Also tracks the fan %, nozzle temp, and extrusion width in effect per move
    (for the viewer's colour modes). default_width seeds width until the first
    ; WIDTH: comment (Bambu emits one per extrusion block)."""
    segs: list[Seg] = []
    x = y = z = 0.0
    feature = ""
    layer = 0
    f_cur = 0.0                       # last commanded feedrate (mm/min)
    relative_e = True                 # Bambu/Orca default M83; flipped by M82
    e_prev = 0.0                      # last absolute E (only used in M82 mode)
    retracted_state = False          # head retracted (E<0 seen, no prime since)
    fan_cur = 0.0                     # part-cooling fan % (0..100), M106/M107
    temp_cur = 0.0                    # nozzle target °C, M104/M109
    width_cur = default_width         # extrusion width mm, ; WIDTH:
    tool_cur = 0                      # active extruder, T0/T1
    max_extrude_accel = _cfg_arr0(cfg, "machine_max_acceleration_extruding", 10000.0)
    accel_cur = max_extrude_accel
    vmax_x = _cfg_arr0(cfg, "machine_max_speed_x", 500.0)
    vmax_y = _cfg_arr0(cfg, "machine_max_speed_y", 500.0)
    vmax_xy = min(vmax_x, vmax_y)

    for li, line in enumerate(gcode.splitlines()):
        c = line[:1]
        if c == ";":
            if _LAYER_RE.match(line):
                layer += 1
                continue
            m = _FEATURE_RE.match(line)
            if m:
                feature = m.group(1)
                continue
            mw = _WIDTH_RE.match(line)
            if mw:
                width_cur = float(mw.group(1))
            continue
        if c != "G":
            m = _FEATURE_RE.match(line)
            if m:
                feature = m.group(1)
                continue
            mw = _WIDTH_RE.match(line)
            if mw:
                width_cur = float(mw.group(1))
                continue
            ms = _M204_S.match(line)
            if ms:
                accel_cur = float(ms.group(1))
                continue
            mfan = _M106_RE.match(line)
            if mfan:
                fan_cur = float(mfan.group(1)) / 255.0 * 100.0   # 0..255 → %
                continue
            if _M107_RE.match(line):
                fan_cur = 0.0
                continue
            mt = _TEMP_RE.match(line)
            if mt:
                temp_cur = float(mt.group(1))
                continue
            mtool = _TOOL_RE.match(line)
            if mtool:
                t = int(mtool.group(1))
                if t < 16:
                    tool_cur = t
                continue
            if line.startswith("M83"):
                relative_e = True
                continue
            if line.startswith("M82"):
                relative_e = False
                e_prev = 0.0
                continue
        if not line.startswith(("G0 ", "G1 ", "G2 ", "G3 ")):
            continue

        w = {k: float(v) for k, v in reversed(_WORDS_RE.findall(line))}
        nf = w.get("F")
        if nf is not None:
            f_cur = nf
        nx = w.get("X"); ny = w.get("Y"); nz = w.get("Z")
        ne = w.get("E")
        tx = nx if nx is not None else x
        ty = ny if ny is not None else y
        tz = nz if nz is not None else z
        # extrusion this move (mm of filament). relative-E (M83): E is the delta;
        # absolute-E (M82): delta = E - previous E. Negative = retract → travel.
        if ne is None:
            e_raw = 0.0
        elif relative_e:
            e_raw = ne
        else:
            e_raw = ne - e_prev
            e_prev = ne
        e_amt = e_raw if e_raw > 0 else 0.0
        # track retract state (for stringing): E<0 without XY = retract → head retracted;
        # any positive extrusion primes it back. A travel while retracted won't string.
        has_xy = (nx is not None) or (ny is not None)
        if e_raw < -1e-4 and not has_xy:
            retracted_state = True
        elif e_amt > 0:
            retracted_state = False
        v_target = min(f_cur / 60.0, vmax_xy) if f_cur > 0 else vmax_xy

        if line.startswith(("G2 ", "G3 ")):
            i = w.get("I") or 0.0
            j = w.get("J") or 0.0
            pts = _sample_arc(x, y, tx, ty, i, j, line.startswith("G2 "))
            px, py = x, y
            e_each = e_amt / max(len(pts), 1)
            for (qx, qy) in pts:
                seg = _mk_seg(px, py, tz, qx, qy, tz, layer, feature,
                              e_each, v_target, accel_cur,
                              fan_cur, temp_cur, width_cur, retracted_state, tool_cur)
                if seg:
                    seg.line = li
                    segs.append(seg)
                px, py = qx, qy
        else:
            seg = _mk_seg(x, y, z, tx, ty, tz, layer, feature,
                          e_amt, v_target, accel_cur,
                          fan_cur, temp_cur, width_cur, retracted_state, tool_cur)
            if seg:
                seg.line = li
                segs.append(seg)
        x, y, z = tx, ty, tz
    return segs


def _mk_seg(x0, y0, z0, x1, y1, z1, layer, feature, e, v_target, accel,
            fan=0.0, temp=0.0, width=0.0, retracted=False, tool=0):
    dx, dy, dz = x1 - x0, y1 - y0, z1 - z0
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length < 1e-6:
        return None
    d = (dx / length, dy / length, dz / length)
    return Seg(x=x1, y=y1, z=z1, layer=layer, feature=feature, length=length,
               e=e, v_target=v_target, accel=accel, dir=d,
               x0=x0, y0=y0, z0=z0,
               fan=fan, temp=temp, width=width, retracted=retracted, tool=tool)


def jerk_of(cfg: dict) -> tuple:
    return (_cfg_arr0(cfg, "machine_max_jerk_x", 9.0),
            _cfg_arr0(cfg, "machine_max_jerk_y", 9.0),
            _cfg_arr0(cfg, "machine_max_jerk_z", 3.0))


def plan(segs: list[Seg], cfg: dict, jerk: tuple | None = None) -> None:
    """Forward+backward trapezoidal planner. Fills v_enter/v_exit/v_peak/seg_time.
    jerk: jerk_of(cfg), for callers planning many short runs with one config."""
    if jerk is None:
        jerk = jerk_of(cfg)
    n = len(segs)
    if n == 0:
        return
    if n > 500:                                      # below that the arrays cost more than they save
        return np_plan.plan_all(segs, jerk)
    # junction speeds between consecutive segments (n-1 junctions), plus 0 at ends
    junc = [0.0] * (n + 1)
    for k in range(1, n):
        junc[k] = _junction_speed(segs[k - 1].dir, segs[k].dir,
                                   segs[k - 1].v_target, segs[k].v_target, jerk)
    # backward pass: cap entry so we can brake to next junction over this length
    for k in range(n - 1, -1, -1):
        s = segs[k]
        v_out = junc[k + 1]
        # max entry that still allows braking to v_out: v_in^2 = v_out^2 + 2 a L
        v_in_max = math.sqrt(v_out ** 2 + 2 * s.accel * s.length)
        junc[k] = min(junc[k], v_in_max, s.v_target)
    # forward pass: cap exit by what we can accelerate to from entry
    for k in range(n):
        s = segs[k]
        v_in = junc[k]
        v_out_accel = math.sqrt(v_in ** 2 + 2 * s.accel * s.length)
        v_out = min(junc[k + 1], v_out_accel, s.v_target)
        junc[k + 1] = v_out
        s.v_enter, s.v_exit = v_in, v_out
        s.v_peak = min(s.v_target, _peak_speed(v_in, v_out, s.accel, s.length))
        # time: accel from v_in to v_peak, (cruise), decel to v_out
        s.seg_time = _seg_time(v_in, s.v_peak, v_out, s.accel, s.length)


def _seg_time(v_in, v_peak, v_out, accel, length) -> float:
    if length <= 0:
        return 0.0
    if accel <= 0 or v_peak <= 0:
        v = max(v_peak, 1e-6)
        return length / v
    t_acc = (v_peak - v_in) / accel
    t_dec = (v_peak - v_out) / accel
    d_acc = (v_peak ** 2 - v_in ** 2) / (2 * accel)
    d_dec = (v_peak ** 2 - v_out ** 2) / (2 * accel)
    d_cruise = max(0.0, length - d_acc - d_dec)
    t_cruise = d_cruise / v_peak if v_peak > 0 else 0.0
    return max(0.0, t_acc + t_cruise + t_dec)


def compute_kinematics(gcode: str, cfg: dict, line_width: float | None = None,
                       layer_height: float | None = None, progress=None) -> dict:
    """Full pipeline: parse → plan → per-segment actual speed/flow + per-layer time.

    Returns {segments: [...], layers: {idx: {...}}, summary: {...}}.
    line_width / layer_height: for flow (mm^3/s). If None, read from cfg/gcode.
    progress: optional callable(pct 0..100) — coarse phase ticks (this is a linear
    segment pass, not a layer loop, so honest ticks are coarse, not smooth).
    """
    if line_width is None:
        lw = _LINE_W_RE.search(gcode)
        line_width = float(lw.group(1)) if lw else _cfg_arr0(cfg, "line_width", 0.42)
    if layer_height is None:
        layer_height = _cfg_arr0(cfg, "layer_height", 0.2)

    segs = parse_segments(gcode, cfg, default_width=line_width)
    if progress:
        progress(20)
    plan(segs, cfg)
    if progress:
        progress(50)

    # flow per extruding segment (mm^3/s) = actual_speed * cross-section. The cross-section
    # comes from the g-code itself: e (mm of filament) per move length gives the area with no
    # guess about the width. A width*height rectangle overstates it by ~10-12% (the slicer's
    # section is w*h - (1-pi/4)*h^2) and gave false "peak above the volumetric cap".
    # Fallback: the old formula when there is no move or extrusion.
    fil_area = math.pi * (_cfg_arr0(cfg, "filament_diameter", 1.75) / 2.0) ** 2
    for s in segs:
        if s.e <= 0:
            s.flow = 0.0
        elif s.length > 1e-6:
            s.flow = s.e * fil_area / s.length * s.v_peak
        else:
            s.flow = s.v_peak * (s.width if s.width > 0 else line_width) * layer_height

    # anomaly = per-segment flow relative to the MEDIAN flow of the same feature
    # ON THE SAME LAYER. This is the map that surfaced the ABS bulge cause: an
    # over-supplied outer-wall run next to a clean one AT THE SAME HEIGHT (GREEN
    # 2.57 vs BLUE 1.84 mm³/s → ratio ~1.4). Keying by (feature, layer) — not the
    # whole feature — is deliberate: a feature's flow legitimately varies layer to
    # layer (cooling slowdown on small layers), and folding that into the ratio
    # would flag every fast layer as an "anomaly". We want the WITHIN-LAYER
    # contrast, which is the physical bulge signal. Material-agnostic (a ratio).
    _flow_by_fl: dict[tuple, list[float]] = {}
    for s in segs:
        if s.e > 0 and s.flow > 0:
            _flow_by_fl.setdefault((s.feature, s.layer), []).append(s.flow)
    _median_by_fl = {}
    for key, fl in _flow_by_fl.items():
        sf = sorted(fl)
        _median_by_fl[key] = sf[len(sf) // 2]
    for s in segs:
        med = _median_by_fl.get((s.feature, s.layer), 0.0)
        s.anomaly = (s.flow / med) if (med > 0 and s.e > 0 and s.flow > 0) else 0.0
    if progress:
        progress(80)

    # per-layer aggregates. z/fan/temp added for the thermal layer (thermal_layer.py):
    # inter-layer cooling needs per-layer Z (part height), fan% and nozzle temp.
    layers: dict[int, dict] = {}
    for s in segs:
        L = layers.setdefault(s.layer, {"time": 0.0, "moves": 0,
                                        "speeds": [], "flows": [],
                                        "z": 0.0, "fans": [], "temps": []})
        L["time"] += s.seg_time
        L["moves"] += 1
        if s.z > L["z"]:
            L["z"] = s.z
        if s.e > 0:
            L["speeds"].append(s.v_peak)
            L["flows"].append(s.flow)
            L["fans"].append(s.fan)
            if s.temp > 0:
                L["temps"].append(s.temp)

    layer_times = {k: v["time"] for k, v in layers.items() if k >= 1}
    extr = [s for s in segs if s.e > 0]
    speeds = [s.v_peak for s in extr]
    flows = [s.flow for s in extr]
    fans = [s.fan for s in extr]
    temps = [s.temp for s in extr if s.temp > 0]
    n_anom = sum(1 for s in extr if s.anomaly > 1.4)  # matches viewer ANOMALY_RATIO

    def pct(a, q):
        return float(sorted(a)[min(len(a) - 1, max(0, int(q / 100 * len(a))))]) if a else 0.0

    summary = {
        "n_segments": len(segs),
        "n_extruding": len(extr),
        "total_time_s": round(sum(s.seg_time for s in segs), 1),
        "actual_speed_max": round(max(speeds), 2) if speeds else 0.0,
        "actual_speed_median": round(pct(speeds, 50), 2),
        "flow_max": round(max(flows), 3) if flows else 0.0,
        "flow_median": round(pct(flows, 50), 3),
        "layer_time_min": round(min(layer_times.values()), 2) if layer_times else 0.0,
        "layer_time_max": round(max(layer_times.values()), 2) if layer_times else 0.0,
        "fan_min": round(min(fans), 1) if fans else 0.0,
        "fan_max": round(max(fans), 1) if fans else 0.0,
        "temp_min": round(min(temps), 1) if temps else 0.0,
        "temp_max": round(max(temps), 1) if temps else 0.0,
        "anomaly_max": round(max((s.anomaly for s in extr), default=0.0), 2),
        "n_anomalies": n_anom,
        "line_width": line_width,
        "layer_height": layer_height,
    }
    if progress:
        progress(100)
    return {"segments": segs, "layers": layers,
            "layer_times": layer_times, "summary": summary}
