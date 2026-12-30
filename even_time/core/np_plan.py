"""The planners of gcode_kinematics and gcode_time on whole arrays: the same arithmetic, the same numbers, tens of times faster.

A pass E[i] = min(M[i], sqrt(E[i+1]^2 + w[i])) looks like a loop only: each round redoes the entries that can still
drop, and braking or speeding up reaches over a few short segments."""
import numpy as np


def relax_back(M, w, link):
    """E[i] = min(M[i], sqrt(E[i+1]^2 + w[i])) where link[i]."""
    E = M.copy(); act = np.flatnonzero(link)
    while act.size:
        n = np.sqrt(E[act + 1] ** 2 + w[act]); low = n < E[act]; act = act[low]; E[act] = n[low]
        act = act[act > 0] - 1; act = act[link[act]]
    return E


def relax_fwd(M, w, link):
    """E[i+1] = min(M[i+1], sqrt(E[i]^2 + w[i])) where link[i]."""
    E = M.copy(); act = np.flatnonzero(link)
    while act.size:
        n = np.sqrt(E[act] ** 2 + w[act]); low = n < E[act + 1]; act = act[low]; E[act + 1] = n[low]
        act = act + 1; act = act[act < len(link)]; act = act[link[act]]
    return E


def junction(d0, d1, v0, v1, jerk):
    """gcode_kinematics._junction_speed."""
    v = np.minimum(v0, v1)
    for ax in range(3):
        dv = np.abs(d1[:, ax] - d0[:, ax]) * v; m = (dv > jerk[ax]) & (dv > 1e-9)
        v[m] = np.minimum(v[m], v[m] * jerk[ax] / dv[m])
    return np.maximum(0.0, v)


class Runs:
    """Many separate runs of segments planned at once, each from a stop to a stop, as gcode_kinematics.plan does one."""

    def __init__(self, runs):
        segs = [s for r in runs for s in r]; self.n = n = len(segs)
        self.dir = np.array([s.dir for s in segs], float).reshape(n, 3); self.length = np.array([s.length for s in segs], float)
        self.v_target = np.array([s.v_target for s in segs], float); self.layer = np.array([s.layer for s in segs], int)
        self.last = np.zeros(n, bool); self.last[np.cumsum([len(r) for r in runs if r]) - 1] = True

    def plan(self, v, acc, jerk):
        """(entry, exit, peak speed, seconds) with the speed limited to v; acc: one value or one for each segment."""
        n, L = self.n, self.length; vt = np.minimum(self.v_target, v); w = 2 * acc * L; inner = ~self.last[:-1]
        j = np.zeros(n + 1); j[1:n][inner] = junction(self.dir[:-1][inner], self.dir[1:][inner], vt[:-1][inner], vt[1:][inner], jerk)
        link = np.zeros(n, bool); link[:-1] = inner
        ent = relax_back(np.minimum(j[:n], vt), w, link); ent = np.where(self.last, np.minimum(ent, np.sqrt(w)), ent)
        ent = relax_back(ent, w, link)                           # back over the entries the last segment of a run lowered
        ent = relax_fwd(ent, w, link)
        out = np.append(ent[1:], 0.0); out[self.last] = 0.0; out = np.minimum(np.minimum(out, np.sqrt(ent ** 2 + w)), vt)
        with np.errstate(divide="ignore", invalid="ignore"):
            pk = np.minimum(vt, np.sqrt(np.maximum(acc * L + (ent ** 2 + out ** 2) / 2.0, np.maximum(ent, out) ** 2)))
            cruise = np.maximum(0.0, L - (pk ** 2 - ent ** 2) / (2 * acc) - (pk ** 2 - out ** 2) / (2 * acc))
            return ent, out, pk, np.maximum(0.0, (pk - ent) / acc + cruise / pk + (pk - out) / acc)

    def __bool__(self):
        return self.n > 0


def plan_all(segs, jerk):
    """gcode_kinematics.plan on one long run: fills the segments."""
    r = Runs([segs]); a, L = np.array([s.accel for s in segs], float), r.length
    with np.errstate(divide="ignore", invalid="ignore"):
        ent, out, pk, _ = r.plan(np.inf, a, jerk)
        cruise = np.maximum(0.0, L - (pk ** 2 - ent ** 2) / (2 * a) - (pk ** 2 - out ** 2) / (2 * a))      # gcode_kinematics._seg_time
        t = np.maximum(0.0, (pk - ent) / a + np.where(pk > 0, cruise / pk, 0.0) + (pk - out) / a)
        t = np.where((a <= 0) | (pk <= 0), L / np.maximum(pk, 1e-6), t); t = np.where(L <= 0, 0.0, t)
    for s, s.v_enter, s.v_exit, s.v_peak, s.seg_time in zip(segs, ent.tolist(), out.tolist(), pk.tolist(), t.tolist()):
        pass


def orca_times(n_lines, li, dist, a, v, vmax, nominal, safe, last, extra):
    """Seconds per line of the file from the blocks of gcode_time: li - the line of a block, vmax - its entry speed at most,
    nominal - it reaches its speed whatever comes before it, last - a stop follows it, extra - (line, seconds) of the stops."""
    w = 2.0 * a * dist; link = ~last & ~nominal; cap = np.where(last, np.minimum(vmax, np.sqrt(safe * safe + w)), vmax)
    e = relax_fwd(relax_back(cap, w, link), w, link); v1 = np.where(last, safe, np.append(e[1:], 0.0))
    with np.errstate(divide="ignore", invalid="ignore"):
        d0 = np.maximum(0.0, (v * v - e * e) / (2.0 * a)); d1 = np.maximum(0.0, (v * v - v1 * v1) / (2.0 * a)); no_cruise = d0 + d1 > dist
        c0 = np.minimum(np.maximum((w - e * e + v1 * v1) / (4.0 * a), 0.0), dist)
        d0 = np.where(no_cruise, c0, d0); d1 = np.where(no_cruise, dist - c0, d1)
        top = np.where(no_cruise, np.sqrt(e * e + 2.0 * a * d0), v); end = np.sqrt(np.maximum(0.0, top * top - 2.0 * a * d1))
        t = np.where(no_cruise, (top - e) / a + (top - end) / a,
                     (np.sqrt(e * e + 2.0 * a * d0) - e) / a + (dist - d0 - d1) / top + (top - end) / a)
    ok = dist > 0.0; out = np.bincount(li[ok], t[ok], n_lines)
    for i, x in extra:
        out[i] += x
    return out.tolist()
