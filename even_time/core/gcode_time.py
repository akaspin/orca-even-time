"""Print time of a G-code as OrcaSlicer estimates it: its motion planner (GCodeProcessor.cpp of
2.5.4) for Marlin and Marlin 2, in plain Python.

gcode_kinematics is the lighter model that measures how even the walls are: it has no extruder
jerk, no Z and E limits, no retractions, dwells or filament changes, and its error grows with the
wall speed, so the time a change adds is taken from here.

    line_times(gcode, cfg) -> [seconds per line of gcode.splitlines()], None for other firmwares

The moves between two stops are planned in one go (Orca: 256 at a time, 64 ahead), a Bambu arc
is one move with its tangents (Orca: chords that do not slow down).
Standard library only (goes into the Orca plugin wheel).
"""
from __future__ import annotations

import math
import re

import numpy as np

try:
    from . import np_plan                         # scripts/lib as a package
except ImportError:
    import np_plan

_WORD = re.compile(r"([A-Z])(-?\d*\.?\d+)")
_ARC_DEVIATION = 0.0125        # mm, chords of an arc on a printer without smooth arcs
_HEATED_CHAMBER_S, _LEVELING_S = 720.0, 260.0


def _list(cfg, key):
    v = cfg.get(key)
    if v is None:
        return []
    return list(v) if isinstance(v, (list, tuple)) else [p.strip() for p in str(v).split(",")]


def _num(cfg, key, default=0.0):
    try:
        return float(_list(cfg, key)[0])
    except (IndexError, ValueError):
        return default


class _Planner:
    def __init__(self, cfg, n_lines):
        self.extra = []
        self.last = []
        self.n = 0
        self.speed = [_num(cfg, f"machine_max_speed_{a}") or math.inf for a in "xyze"]
        self.accel = [_num(cfg, f"machine_max_acceleration_{a}") or math.inf for a in "xyze"]
        self.jerk = [_num(cfg, f"machine_max_jerk_{a}", j) for a, j in (("x", 9.0), ("y", 9.0), ("z", 3.0), ("e", 2.5))]
        marlin2 = cfg.get("gcode_flavor") == "marlin2"
        self.jd = _num(cfg, "machine_max_junction_deviation") if marlin2 else 0.0
        self.max_acc = _num(cfg, "machine_max_acceleration_extruding")
        self.max_retract = _num(cfg, "machine_max_acceleration_retracting")
        self.max_travel = _num(cfg, "machine_max_acceleration_travel") if marlin2 else 0.0
        self.acc, self.retract_acc = self.max_acc or 1500.0, self.max_retract or 1500.0
        self.travel_acc = self.max_travel or 1250.0
        self.flow = 1.0
        self.min_feed = _num(cfg, "machine_min_extruding_rate")
        self.min_travel = _num(cfg, "machine_min_travel_rate")
        self.blocks: list = []       # [line, length, accel, cruise, entry, max entry, nominal, safe]
        self.prev = None             # exit direction, cruise, E speed, safe speed, unit XYZE of the last move

    def move(self, li, dx, dy, dz, de, feed, travel, length=0.0, d_in=None, d_out=None, radius=0.0, inner=False):
        """One move; feed in mm/s. An arc: its length, tangents and radius; inner: a chord that
        does not slow down after the one before it."""
        dist = length or math.sqrt(dx * dx + dy * dy + dz * dz)
        e_only = dist == 0.0
        if e_only:
            dist = abs(de)
            if dist == 0.0:
                return
            din = dout = (0.0, 0.0, 0.0)
        else:
            din = d_in or (dx / dist, dy / dist, dz / dist)
            dout = d_out or din
        v = max(feed, self.min_feed if de else self.min_travel)
        prev, acc_now = self.prev, self.acc
        px = py = pz = 0.0
        if prev:
            px, py, pz = prev[0]
        ix, iy, iz = din
        if radius:
            v = min(v, math.sqrt(acc_now * radius))
        elif (px or py) and (ix or iy):          # a slight turn between chords is read as a curve
            n1, n2 = math.hypot(px, py), math.hypot(ix, iy)
            nd = math.hypot(ix / n2 - px / n1, iy / n2 - py / n1)
            if 0.00001 < nd < 0.5:               # nd / 2 = sin(turn / 2)
                v = min(v, math.sqrt(acc_now * math.hypot(dx, dy) / nd))
        # axis limits
        sx, sy, sz, se = self.speed
        ax, ay, az = abs(ix), abs(iy), abs(iz)
        ke = abs(de) / dist
        kf = ke * self.flow
        for k, m in ((ax, sx), (ay, sy), (az, sz), (kf, se)):
            if v * k > m:
                v = m / k
        a = self.travel_acc if travel else self.retract_acc if e_only else acc_now
        for k, m in ((ax, self.accel[0]), (ay, self.accel[1]), (az, self.accel[2]), (ke, self.accel[3])):
            if a * k > m:
                a = m / k
        if v <= 0.0 or a <= 0.0:
            return
        ve = v * de / dist * self.flow
        jx, jy, jz, je = self.jerk
        blocks = self.blocks
        has_prev = self.n > 0 and prev is not None and prev[1] > 0.0001
        unit = None
        if self.jd > 0.0:
            n = math.sqrt(dx * dx + dy * dy + dz * dz + de * de)
            unit = (dx / n, dy / n, dz / n, de / n)
            safe = 0.0
            vmax = self._deviation(prev, unit, a, v, dist) if has_prev else 0.0
        else:
            safe = v
            if v * ax > jx: safe = min(safe, jx)
            if v * ay > jy: safe = min(safe, jy)
            if v * az > jz: safe = min(safe, jz)
            if abs(ve) > je: safe = min(safe, je)
            vmax = safe
            if has_prev and inner:
                vmax = min(prev[1], v)
            elif has_prev:
                pv, pe = prev[1], prev[2]
                vmax = v if pv > v else pv
                k = v / pv if pv > v else 1.0    # both sides at the lower speed
                pv, pe = pv * k, pe * k
                x, y, z = abs(v * ix - pv * px), abs(v * iy - pv * py), abs(v * iz - pv * pz)
                f = 1.0                          # the factor compounds over the axes, as in Orca
                if x > jx:
                    f *= jx / x
                    x *= f; y *= f; z *= f
                if y > jy:
                    f *= jy / y
                    x *= f; y *= f; z *= f
                if z > jz:
                    f *= jz / z
                a0, a1 = pe * f, ve * f
                if a0 > a1:
                    j = a0 - a1 if (a1 > 0.0 or a0 < 0.0) else max(a0, -a1)
                else:
                    j = a1 - a0 if (a1 < 0.0 or a0 > 0.0) else max(-a0, a1)
                if j > je:
                    f *= je / j
                vmax *= f
                if prev[3] > vmax * 0.99 and safe > vmax * 0.99:
                    vmax = safe
        allowed = math.sqrt(safe * safe + 2.0 * a * dist)
        blocks.append((li, dist, a, v, vmax, v <= allowed, safe))
        self.n += 1
        self.prev = (dout, v, ve, safe, unit)

    def _deviation(self, prev, unit, a, v, dist):
        """Junction speed of Marlin 2 with M205 J."""
        pu = prev[4]
        cos_t = -sum(p * u for p, u in zip(pu, unit))
        if cos_t > 0.999999:
            return 0.0
        cos_t = max(cos_t, -0.999999)
        sin_d2 = math.sqrt(0.5 * (1.0 - cos_t))
        jv = [u - p for p, u in zip(pu, unit)]
        n = math.sqrt(sum(x * x for x in jv))
        for x, m in zip(jv, self.accel):
            if x and n:
                a = min(a, abs(m * n / x))
        v2 = a * self.jd * sin_d2 / (1.0 - sin_d2)
        if dist < 1.0 and cos_t < -0.7071067812:
            t, x = -cos_t, 0.0                   # the firmware's own fit of asin
            for c in (84.31466202, -242.7199627, 262.8130562, -131.1123477, 29.66153956, -1.451838349, 0.032843707):
                x = x * t + c
            v2 = min(v2, dist * a / (0.5 * math.pi - x))
        return math.sqrt(min(v2, v * v, prev[1] ** 2))

    def stop(self, li, extra=0.0):
        """The planner runs dry (a dwell, G92, a filament change): the next move starts from a stop."""
        if extra:
            self.extra.append((li, extra))
        if self.n >= 2:
            self.last.append(len(self.blocks) - 1)
            self.n = 0

    def tool_change(self, li, extra):
        self.blocks.append((li, 0.0, 1.0, 0.0, 0.0, True, 0.0))
        self.n += 1
        self.stop(li, extra)


MEMO = True                                      # line_times takes `memo` (another plugin may have brought an older copy)


def _arc(p, li, cmd, w, x, y, z, nx, ny, nz, de, feed, bbl, marlin2):
    cx, cy = x + w.get("I", 0.0), y + w.get("J", 0.0)
    rx, ry = x - cx, y - cy
    r = math.hypot(rx, ry)
    ang = 2.0 * math.pi
    if abs(nx - x) >= 1e-4 or abs(ny - y) >= 1e-4:
        ex, ey = nx - cx, ny - cy
        ang = math.atan2(rx * ey - ry * ex, rx * ex + ry * ey) % (2.0 * math.pi)
        if cmd == "G2":
            ang -= 2.0 * math.pi
    dz = nz - z
    length = math.hypot(ang * r, dz)
    if length < 0.001 or r <= 0.0:
        return
    travel = de <= 0.0
    if marlin2:
        n = max(1, int(abs(ang) * r / min(2.0, max(0.1, min(math.sqrt(0.16 * r), feed / 50.0))) + 0.8))
    elif r - _ARC_DEVIATION < 1e-4:
        n = 2
    else:
        n = max(1, math.ceil(abs(ang) / (2.0 * math.acos(1.0 - _ARC_DEVIATION / r))))
    if bbl:
        length = math.hypot(2.0 * n * r * math.sin(abs(ang) / (2 * n)), dz)      # Orca times the chords
        s = -1.0 if cmd == "G2" else 1.0
        a1 = math.atan2(ry, rx) + ang
        p.move(li, nx - x, ny - y, dz, de, feed, travel, length, (-s * ry / r, s * rx / r, 0.0),
               (-s * math.sin(a1), s * math.cos(a1), 0.0), r)
        return
    a0, qx, qy = math.atan2(ry, rx), x, y
    for k in range(1, n + 1):
        a = a0 + ang * k / n
        tx, ty = (nx, ny) if k == n else (cx + r * math.cos(a), cy + r * math.sin(a))
        p.move(li, tx - qx, ty - qy, dz / n, de / n, feed, travel)
        qx, qy = tx, ty


def line_times(gcode: str, cfg: dict, memo=None) -> list[float] | None:
    """Seconds per line, None for a firmware this does not know. memo: a dict kept between calls on versions of one file:
    only the pieces (from one `; FEATURE:` to the next) that changed, or are entered otherwise, are read again."""
    flavor = str(cfg.get("gcode_flavor", "marlin"))
    if flavor not in ("marlin", "marlin2"):
        return None
    memo = {} if memo is None else memo
    p = _Planner(cfg, 0)
    model = f"{cfg.get('printer_model', '')} {cfg.get('printer_settings_id', '')}"
    bbl = "Bambu" in model or "BBL" in model
    n_ext = max(1, len(_list(cfg, "nozzle_diameter")))
    n_fil = max(1, len(_list(cfg, "filament_diameter")))
    fmap = [int(v) - 1 for v in _list(cfg, "filament_map") if str(v).isdigit()]
    t_load, t_unload = _num(cfg, "machine_load_filament_time"), _num(cfg, "machine_unload_filament_time")
    t_tool = _num(cfg, "machine_tool_change_time")
    loaded: dict = {}                            # extruder -> filament
    ext = None
    pos = [0.0] * 4
    org = [0.0] * 4
    feed = 0.0
    rel = rel_e = wiping = ended = leveled = level_on = False

    parts, n_all = [], 0
    for k, piece in enumerate(gcode.split("\n; FEATURE:")):
        state = (tuple(pos), tuple(org), feed, rel, rel_e, wiping, ended, leveled, level_on, ext, tuple(loaded.items()),
                 tuple(p.speed), tuple(p.accel), tuple(p.jerk), p.jd, p.acc, p.retract_acc, p.travel_acc, p.flow,
                 p.min_feed, p.min_travel, p.prev, min(p.n, 2))
        got = memo.get((state, piece))
        if got is None:
            lines = (piece if k == 0 else "; FEATURE:" + piece).splitlines()
            p.blocks, p.last, p.extra = [], [], []
            for li, ln in enumerate(lines):
                c = ln[:1]
                if c == ";":
                    if ln.startswith("; WIPE_START") or ln.startswith(";WIPE_START"):
                        wiping = True
                    elif ln.startswith("; WIPE_END") or ln.startswith(";WIPE_END"):
                        wiping = False
                    elif ln.startswith("; MACHINE_END_GCODE_START"):
                        ended = True
                    elif ln.startswith(("; COLOR_CHANGE", "; PAUSE_PRINTING", ";COLOR_CHANGE", ";PAUSE_PRINT")):
                        p.stop(li)
                    if not ln.startswith(";VG1 "):       # a move of the printer's own macro, timed only
                        continue
                    ln, c = ln[2:], "G"
                elif c in " \t":
                    ln = ln.lstrip()
                    c = ln[:1]
                if c == "G":
                    code = ln.split(";", 1)[0]
                    cmd, _, args = code.partition(" ")
                    cmd = cmd.rstrip()
                    if cmd in ("G1", "G0", "G2", "G3"):
                        w = dict(reversed(_WORD.findall(args)))
                        to = pos[:]
                        for k, ax in enumerate("XYZE"):
                            if ax in w:
                                v = float(w[ax])
                                to[k] = pos[k] + v if rel or (k == 3 and rel_e) else org[k] + v
                        if "F" in w:
                            feed = float(w["F"]) / 60.0
                        dx, dy, dz, de = to[0] - pos[0], to[1] - pos[1], to[2] - pos[2], to[3] - pos[3]
                        if cmd in ("G2", "G3"):
                            _arc(p, li, cmd, {k: float(v) for k, v in w.items()}, *pos[:3], *to[:3], de, feed, bbl, p.jd > 0.0)
                        elif dx or dy or dz or de:
                            moves = dx or dy or dz
                            p.move(li, dx, dy, dz, de, feed,
                                   not wiping and bool(moves) and (de <= 0.0 or not (dx or dy)))
                        pos = to
                    elif cmd == "G4" or cmd == "G29":
                        if cmd == "G4":
                            w = dict(_WORD.findall(args))
                            p.stop(li, float(w["S"]) if "S" in w else float(w.get("P", 0.0)) / 1000.0)
                        elif not leveled and (not bbl or level_on):
                            p.stop(li, _LEVELING_S)
                            leveled = True
                    elif cmd == "G28":
                        named = [a for a in "XYZ" if a in args.upper()]
                        to = [org[k] if k < 3 and (not named or "XYZ"[k] in named) else pos[k] for k in range(4)]
                        p.move(li, to[0] - pos[0], to[1] - pos[1], to[2] - pos[2], 0.0, feed, True)
                        pos = to
                    elif cmd == "G90":
                        rel = False
                    elif cmd == "G91":
                        rel = True
                    elif cmd == "G92":
                        w = dict(_WORD.findall(args))
                        for k, ax in enumerate("XYZ"):
                            if ax in w:
                                org[k] = pos[k] - float(w[ax])
                        if "E" in w:
                            pos[3] = float(w["E"])
                        else:
                            p.stop(li)
                            if not w:
                                org = pos[:]
                elif c == "M":
                    code = ln.split(";", 1)[0]
                    cmd, _, args = code.partition(" ")
                    cmd = cmd.rstrip()
                    if cmd == "M83":
                        rel_e = True
                    elif cmd == "M82":
                        rel_e = False
                    elif cmd == "M1":
                        p.stop(li)
                    elif cmd in ("M204", "M205", "M201", "M203", "M221", "M400", "M191", "M622", "M1020"):
                        w = {k: float(v) for k, v in _WORD.findall(args)}
                        if cmd == "M204":
                            def lim(v, top):
                                return min(v, top) if top else v
                            if "S" in w:
                                p.acc, p.travel_acc = lim(w["S"], p.max_acc), lim(w["S"], p.max_travel)
                                if "T" in w:
                                    p.retract_acc = lim(w["T"], p.max_retract)
                            else:
                                if "P" in w: p.acc = lim(w["P"], p.max_acc)
                                if "R" in w: p.retract_acc = lim(w["R"], p.max_retract)
                                if "T" in w: p.travel_acc = lim(w["T"], p.max_travel)
                        elif cmd == "M205":
                            if "X" in w: p.jerk[0] = p.jerk[1] = w["X"]
                            for k, ax in ((1, "Y"), (2, "Z"), (3, "E")):
                                if ax in w: p.jerk[k] = w[ax]
                            if "S" in w: p.min_feed = w["S"]
                            if "T" in w: p.min_travel = w["T"]
                            if "J" in w and flavor == "marlin2": p.jd = w["J"]
                        elif cmd in ("M201", "M203"):
                            for k, ax in enumerate("XYZE"):
                                if ax in w:
                                    (p.accel if cmd == "M201" else p.speed)[k] = w[ax]
                        elif cmd == "M221":
                            if "S" in w and "T" not in w:
                                p.flow = w["S"] * 0.01
                        elif cmd == "M400":
                            if ("S" in w or "P" in w) and not ended:
                                p.stop(li, w["S"] if "S" in w else w["P"] / 1000.0)
                        elif cmd == "M191":
                            if w.get("S", 0.0) > 40.0:
                                p.stop(li, _HEATED_CHAMBER_S)
                        elif cmd == "M622":
                            level_on = level_on or w.get("J") == 1.0
                    elif cmd == "M623":
                        level_on = False
                    if cmd != "M1020":
                        continue
                    c = "T"
                    ln = f"T{int(w['S'])}" if "S" in w else ""
                if c == "T":
                    m = re.match(r"T(\d+)", ln)
                    f = int(m.group(1)) if m else -1
                    if not 0 <= f < n_fil or (ext is not None and loaded.get(ext) == f):
                        continue
                    e = min(max(fmap[f], 0), n_ext - 1) if f < len(fmap) else 0
                    extra = t_tool if ext is not None and e != ext else 0.0
                    if loaded.get(e) != f:
                        extra += t_load + (t_unload if e in loaded else 0.0)
                    loaded[e], ext = f, e
                    p.tool_change(li, extra)
            bl = np.array(p.blocks, float).reshape(-1, 7)
            got = memo[state, piece] = (len(lines), bl, p.last, p.extra,
                                        (pos, org, feed, rel, rel_e, wiping, ended, leveled, level_on, ext, dict(loaded)),
                                        (p.speed[:], p.accel[:], p.jerk[:], p.jd, p.acc, p.retract_acc, p.travel_acc, p.flow,
                                         p.min_feed, p.min_travel, p.prev, min(p.n, 2)))
        else:
            pos, org, feed, rel, rel_e, wiping, ended, leveled, level_on, ext, loaded = got[4]
            pos, org, loaded = pos[:], org[:], dict(loaded)
            p.speed, p.accel, p.jerk, p.jd, p.acc, p.retract_acc, p.travel_acc, p.flow, p.min_feed, p.min_travel, p.prev, p.n = got[5]
            p.speed, p.accel, p.jerk = p.speed[:], p.accel[:], p.jerk[:]
        parts.append((n_all, got)); n_all += got[0]
    bl = np.concatenate([g[1] for _, g in parts])
    if not len(bl):
        return [0.0] * n_all
    li = np.concatenate([g[1][:, 0].astype(np.int64) + o for o, g in parts])
    last, at = np.zeros(len(bl), bool), 0
    for _, g in parts:
        for i in g[2]:
            last[at + i] = True
        at += len(g[1])
    last[-1] = True
    return np_plan.orca_times(n_all, li, bl[:, 1], bl[:, 2], bl[:, 3], bl[:, 4], bl[:, 5] > 0, bl[:, 6], last,
                              [(o + i, x) for o, g in parts for i, x in g[3]])
