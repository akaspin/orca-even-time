"""Even Time (even_time/core/even_time.py): one layer much slower or faster than its neighbours must not
stay visible in the layer times. Wanted after BridgeFramePyramid: layers at z 4 and 19 were left at
37 s among 30 s ones (over the limit; the last layer of a wall) and showed as lines."""
import itertools
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "even_time/core"))
import even_time as lt  # noqa: E402

H, N = 0.2, 100
Z = [round(H * (i + 1), 3) for i in range(N)]
SLOPE, LEVEL, MAX_S = lt.OPTIONS["slope"][0], lt.OPTIONS["level"][0], lt.OPTIONS["max_s"][0]


def goal(t):
    """The layer times the tower is built for, as in build()."""
    return [max(a, lt.spent(b, MAX_S, max(t))) for a, b in zip(t, lt.goals(Z, [lt.felt(q, MAX_S) for q in t], SLOPE, LEVEL))]


def steepest(t):
    return max(abs(a - b) for a, b in zip(t, t[1:]))


@pytest.mark.parametrize("at", [0, 1, 19, 50, 94, 98, 99])       # start, middle, last layer of a wall, very top
@pytest.mark.parametrize("peak", [30.5, 37.8, 59.0])
def test_one_slow_layer_is_spread(at, peak):
    t = [15.0] * N; t[at] = peak
    g = goal(t)
    assert all(a >= b for a, b in zip(g, t))
    assert steepest(g) <= SLOPE / 100 * H * peak + 1e-9, (at, peak, steepest(g))


@pytest.mark.parametrize("at", [0, 50, 99])
def test_one_fast_layer_is_filled(at):
    t = [25.0] * N; t[at] = 3.0
    assert steepest(goal(t)) <= SLOPE / 100 * H * 25 + 1e-9


def test_slow_layers_side_by_side_and_apart():
    t = [15.0] * N
    for i, q in ((19, 36.6), (20, 22.0), (60, 45.0), (94, 37.8)):
        t[i] = q
    assert steepest(goal(t)) <= SLOPE / 100 * H * 45 + 1e-9


@pytest.mark.parametrize("base, peak", [(15.0, 160.0), (61.0, 110.0), (380.0, 960.0)])
def test_slow_layers_beyond_the_limit_are_spread_too(base, peak):
    """A disc with layers of 380 s and one of 960 s got no tower: everything over 60 s counted as equal."""
    t = [base] * N; t[50] = peak; g = goal(t); f = [lt.felt(q, MAX_S) for q in g]
    assert lt.steep(Z, [lt.felt(q, MAX_S) for q in t], SLOPE / 100)
    assert all(a >= b - 1e-9 for a, b in zip(g, t)) and max(g) == pytest.approx(peak)
    assert max(abs(math.log(a / b)) for a, b in zip(f, f[1:])) <= SLOPE / 100 * H + 1e-3


def test_a_small_step_between_very_slow_layers_does_not_show():
    f = lambda t: [lt.felt(q, MAX_S) for q in t]
    assert not lt.steep(Z, f([380.0] * 50 + [420.0] * 50), SLOPE / 100) and lt.steep(Z, f([50.0] * 50 + [55.0] * 50), SLOPE / 100)


def test_time_as_felt_and_back():
    ts = [1.0, 30.0, 59.9, 60.0, 60.1, 110.0, 400.0, 5000.0]; f = [lt.felt(q, 60.0) for q in ts]
    assert f[:4] == ts[:4] and f == sorted(f) and [lt.spent(q, 60.0, 5000.0) for q in f] == pytest.approx(ts)
    assert lt.spent(1000.0, 60.0, 5000.0) == 5000.0 and lt.spent(f[-1], 60.0, 300.0) == 300.0


@pytest.mark.parametrize("s, want", [(0.4, ["M400 P400"]), (12.0, ["M400 S12"]), (481.25, ["M400 S180", "M400 S180", "M400 S121", "M400 P250"])])
def test_a_wait_in_the_printers_own_command(s, want):
    assert lt.dwell(s) == want


def test_the_wait_comes_before_the_tower_not_before_the_part():
    """After 8 minutes above the tower the nozzle has oozed empty: the tower has to fill it, not the wall."""
    la = dict(at_z=1.0, prev_z=1.0, debt=.8, xy=(5, 5), back=True, acc=None, feat=None, width=None, feed=None)
    path = [("G1", 0, 0, None, None, 0), ("G1", 10, 0, None, None, .5), ("G1", 10, 10, None, None, .5)]
    o, a, b = lt.block(la, False, path, .5, 5.0, 200.0); wait = [i for i, q in enumerate(o) if q.startswith("M400")]
    assert [o[i] for i in wait] == ["M400 S180", "M400 S20"] and wait[-1] < a < b and not any("E" in q for q in o[:wait[0]] if q.startswith("G1"))


def test_the_wait_on_the_slicers_tower_is_followed_by_its_outline():
    lines = ["G1 X0 Y0 F9000"] + [f"G1 X{i} Y0 E.1 F3000" for i in range(1, 9)] + ["; WIPE_TOWER_END"]
    la = dict(walls=[dict(a=0, b=9, feed=9000.0)], at_z=1.0)
    (_, _, o), = lt.slowed(lines, la, 5.0, 30.0); i = o.index("M400 S30")
    draws = [k for k, q in enumerate(o) if " E.1" in q]
    assert len(draws) == 8 and draws[3] < i < draws[4] and o[-1] == "G1 F3000" and all("F300" in o[k] or "F" not in o[k] for k in draws)
    e = [float(q.split("E")[1].split()[0]) for q in o if q.startswith("G1 E")]
    assert e == [-.4, .4] and o[o.index("G1 E.4 F1800") + 1] == "G1 F300"


@pytest.mark.parametrize("before, after", [(40.0, 6.0), (6.0, 40.0), (55.0, 3.0)])
@pytest.mark.parametrize("at", [5, 50, 96])
def test_a_part_that_ends_or_begins_beside_another(before, after, at):
    """One of the parts on the plate is done (or a wide flange starts): the layer time falls or jumps
    at once and stays there."""
    g = goal([before] * at + [after] * (N - at))
    assert steepest(g) <= SLOPE / 100 * H * max(before, after) + 1e-9


def stack(*parts):
    """G-code lines and layers of square outlines: a part = the side of the square at height z (None = nothing)."""
    lines, layers = [], []
    for z in Z:
        start = len(lines); lines += ["; CHANGE_LAYER", "; FEATURE: Outer wall"]
        for k, side in enumerate(parts):
            a = side(z)
            if a:
                x0, y0, x1, y1 = (100 * k - a[0] / 2, -a[1] / 2, 100 * k + a[0] / 2, a[1] / 2)
                lines.append(f"G1 X{x0:.3f} Y{y0:.3f}")
                lines += [f"G1 X{x:.3f} Y{y:.3f} E1" for x, y in ((x1, y0), (x1, y1), (x0, y1), (x0, y0))]
        layers.append({"start": start, "z": z})
    layers[-1]["end"] = len(lines)
    return lines, layers


CUBE = lambda z: (30, 30)
PYRAMID_ON_CUBE = lambda z: (30, 30) if z <= 10 else (30 - 2 * (z - 10), 30 - 2 * (z - 10))


@pytest.mark.parametrize("parts, want", [
    ([PYRAMID_ON_CUBE], {10.0}),
    ([lambda z: (30, 30) if z <= 10 else (12, 12)], {10.0}),
    ([lambda z: (30, 30) if z <= 10 else (12, 30)], set()),                  # two of the four sides go straight on
    ([CUBE], set()),
    ([lambda z: (40 - z, 40 - z)], set()),
    ([PYRAMID_ON_CUBE, CUBE], set()),                                        # the cube beside shows the line
    ([PYRAMID_ON_CUBE, lambda z: (4, 4)], set()),                            # however small it is
    ([PYRAMID_ON_CUBE, lambda z: (20, 20) if z <= 10 else None], {10.0}),    # the other part ends right there
])
def test_break_of_the_whole_outline(parts, want):
    lines, layers = stack(*parts)
    got = sorted(lt.breaks(lines, layers, range(1, N - 1)))
    assert {layers[i]["z"] for i in got if i - 1 not in got} == want


@pytest.mark.parametrize("text, status", [("; no layers here\n", "failure"), (lt.STAMP + ": done\n", "skipped")])
def test_plugin_answers_orca(tmp_path, text, status):
    """The entry file itself: it stops the slicing with the reason, it does not fall over."""
    root = Path(__file__).resolve().parents[1]
    if not (root / "scripts/lib/orca_plugin_host.py").exists():
        pytest.skip("the stand-in for Orca is not part of this repository")
    import orca_plugin_host as host
    plugin = host.load_plugin("even_time")["Even Time"]
    f = tmp_path / "a.gcode"; f.write_text(text)
    ctx = type("Ctx", (), {"step": host._orca().slicing.Step.psGCodePostProcess, "gcode_path": str(f), "cancelled": lambda self: False})()
    r = plugin().execute(ctx)
    assert status in str(r.__dict__).lower() and "Traceback" not in str(r.__dict__), r.__dict__


CFG_WALLS = [
    # name, outline(s) by height, layer times -> the ranges of z where a wall would show a line
    ("cube", [CUBE], (0.2, 19.8)),
    ("cone", [lambda z: (40 - z, 40 - z)], (0.2, 19.8)),
    ("dome", [lambda z: (2 * (30 * 30 - z * z) ** .5,) * 2], (0.2, 19.8)),
]


@pytest.mark.parametrize("name, parts, span", CFG_WALLS)
def test_a_surface_is_seen(name, parts, span):
    lines, layers = stack(*parts)
    seen, whole = lt.walls(lines, layers)
    z = [la["z"] for la, w in zip(layers, whole) if w]
    assert (min(z), max(z)) == span and len(z) == N - 1 and set(seen) == {1}, name


def test_a_lattice_is_not_a_surface():
    """Every four layers the outline jumps: spool_dessicant.3mf, the tower added 140 min to 190."""
    lines, layers = stack(lambda z: (30, 30) if int(z / 0.8 - 1e-6) % 2 else (24, 36))
    assert not any(lt.walls(lines, layers)[1])


def test_ledges_cut_a_surface_in_parts():
    lines, layers = stack(lambda z: (30, 30) if z < 8 or z > 12 else (24, 24))
    whole = lt.walls(lines, layers)[1]
    assert [layers[i]["z"] for i in range(N - 1) if not whole[i]] == [7.8, 12.0]


def test_a_wall_beside_a_lattice_is_seen():
    lines, layers = stack(lambda z: (30, 30) if int(z / 0.8 - 1e-6) % 2 else (24, 36), lambda z: (20, 20) if z < 10 else None)
    whole = lt.walls(lines, layers)[1]
    assert all(whole[:48]) and not any(whole[52:])


def test_parts_with_other_layer_heights_take_turns():
    lines, layers = stack(lambda z: (30, 30) if round(z / H) % 2 else None, lambda z: (20, 20) if round(z / H) % 2 == 0 else None)
    seen, whole = lt.walls(lines, layers)
    assert set(seen[2:]) == {2} and all(whole[:N - 2])


@pytest.mark.parametrize("t, want", [
    ([20.0] * N, False),
    ([20.0 + 0.4 * (i % 2) for i in range(N)], False),                  # noise
    ([30.0 - 0.1 * i for i in range(N)], False),                       # a slow drift, 2 % a mm
    ([15.0] * 50 + [20.0] * 50, True),                                 # the printed frame
    ([20.0] * 50 + [20.0 - 0.3 * i for i in range(50)], True),         # 7 % a mm: the bands of the printed frame
])
def test_when_there_is_something_to_smooth(t, want):
    assert lt.steep(Z, t) is want


def two_colours(share, n=80, h=0.2, order=lambda i: (0, 1) if i % 2 == 0 else (1, 0)):
    """Layers printed by two filaments, 10 lines each and 10 for a change; share(filament, layer) seconds."""
    layers, swaps, sec, lines, fil = [], [], [], [], 0
    for i in range(n):
        layers.append(dict(start=len(sec), at=len(sec), z=round((i + 1) * h, 3), h=h, walls=[], fil=fil))
        for f in order(i):
            if f != fil:
                swaps.append((len(sec), len(sec) + 10)); sec += [3.0] * 10; lines += [""] * 10; fil = f
            sec += [share(f, i) / 10] * 10; lines += ["; FEATURE: Outer wall"] + [""] * 9
    return lines, layers, swaps, [0.0] + list(itertools.accumulate(sec))


def test_a_filament_kept_for_the_next_layer_gets_its_own_time_smoothed():
    """The black part gets quicker by 5 s at one height: its walls on every other layer see just that."""
    lines, layers, swaps, cum = two_colours(lambda f, i: (12.0 if i < 40 else 7.0) if f else 6.0)
    own = lt.carried(lines, layers, swaps, cum)
    assert [i % 2 for i, _ in own[1]] == [0] * 40 and [i % 2 for i, _ in own[0]] == [1] * 39
    assert own[1][0][1] == pytest.approx(12) and own[1][-1][1] == pytest.approx(7)         # the change is not in it
    hold = lt.held(lines, layers, swaps, cum, [(1, 80, True)], 10.0, 1.0, 60.0)
    got = [t + hold[i + 1] for i, t in own[1]]
    assert max(abs(a - b) for a, b in zip(got[1:], got[2:])) < 1 and not any(hold[i + 1] for i, _ in own[0])
    assert all(a >= b for a, b in zip(got, [t for _, t in own[1]])) and got[-1] == pytest.approx(7)


@pytest.mark.parametrize("share, order, parts", [
    (lambda f, i: 12.0 if f else 6.0, None, [(1, 80, True)]),                                 # even as it is
    (lambda f, i: 12.0 if i < 40 else 7.0, lambda i: (0, 1), [(1, 80, True)]),               # one order on all layers
    (lambda f, i: 12.0 if i < 40 else 7.0, None, [(1, 80, False)]),                           # no wall would show it
])
def test_no_waits_for_a_filament_without_need(share, order, parts):
    q = two_colours(share, **({"order": order} if order else {}))
    assert not any(lt.held(*q, parts, 3.0, 12.0, 60.0))


def test_around_single_slow_layers_the_times_are_level():
    """The frame with holes: a bridge layer takes 38 s, the wall around it 20."""
    LEVEL = 12.0
    t = [20.0] * N; t[60] = 38.0; t[90] = 30.0
    g = lt.goals(Z, t, SLOPE, LEVEL)
    assert all(g[i] == pytest.approx(38) for i in range(N) if abs(Z[i] - Z[60]) <= LEVEL)
    assert min(goal(t)) < 30                                                            # by default the gradient begins at once
    t = [20.0] * 500; t[250] = 38.0
    z = [round(H * (i + 1), 3) for i in range(500)]; g = lt.goals(z, t, SLOPE, LEVEL)
    assert g[0] == g[-1] == 20.0 and steepest(g) <= SLOPE / 100 * H * 38 + 1e-9          # a tall part is not slowed to the ends


def test_a_part_that_gets_quicker_gets_a_gradient_not_a_level():
    """A pyramid beside the frame."""
    t = [30 * math.exp(-.02 * z) for z in Z]; t[20] = t[80] = 38.0
    g = lt.goals(Z, t, SLOPE, 12.0)
    assert g == lt.soft(Z, t, SLOPE) and min(g[21:80]) < 35
    slow = [20.0 + i * .01 for i in range(N)]
    assert lt.goals(Z, slow, SLOPE, 12.0) == pytest.approx(slow)


def test_solid_layers_at_the_ends_are_no_groove():
    t = [20.0] * N; t[0:3] = t[-3:] = [40.0] * 3
    g = lt.goals(Z, t, SLOPE, 12.0)
    assert g == lt.soft(Z, t, SLOPE) and min(g) < 32


def test_where_a_neighbour_ends_the_gradient_is_long():
    g = goal([40.0] * 50 + [20.0] * 50)
    assert g[49] == 40 and g[50] < 40 and g[74] == pytest.approx(40 * math.exp(-SLOPE / 100 * 5), rel=.03)


def test_the_curve_has_no_bends():
    """V-shaped valleys and tops are rounded: the slope itself changes gradually, and no layer falls below its own time."""
    t = [20.0] * 200; t[60] = 34.0; t[150] = 40.0; z = [round(H * (i + 1), 3) for i in range(200)]
    turn = lambda g: max(abs(math.log(g[i + 1] * g[i - 1] / g[i] ** 2)) / H ** 2 for i in range(2, 198))
    sharp, g = lt.curve(z, t, SLOPE), lt.soft(z, t, SLOPE)
    assert turn(g) < turn(sharp) / 6 and steepest(g) <= SLOPE / 100 * H * 42
    assert all(a >= b for a, b in zip(g, t)) and sum(g) < sum(sharp) * 1.05


def closing_gcode(*behind):
    """Two layers; `behind` is what the slicer writes behind the mark of the second one."""
    lines = ["; CHANGE_LAYER", "; Z_HEIGHT: 0.2", "; LAYER_HEIGHT: 0.2", ";_SET_FAN_SPEED_CHANGING_LAYER", "G1 E.4 F1800", "; FEATURE: Outer wall",
             "G1 X20 Y0 E1 F3000", "; CHANGE_LAYER", "; Z_HEIGHT: 0.4", "; LAYER_HEIGHT: 0.2", *behind, "M73 L2", ";_SET_FAN_SPEED_CHANGING_LAYER",
             "G1 Z0.4 F60000", "G1 X0 Y0 E1", "; filament end gcode"]
    layers, _ = lt.scan(lines, {"use_relative_e_distances": "1"})
    return lines, layers[0]


def test_the_tower_goes_behind_the_walls_after_the_retraction():
    """In front of them it put off all walls but those a layer begins with: printed, 17 s between two layers instead of 38."""
    wipe = ["G1 E-.3 F1800", "; WIPE_START", "G1 F6000", "G1 X18 Y0 E-.1", "; WIPE_END", "; stop printing object, unique label id: 8", "M625"]
    lines, la = closing_gcode(*wipe)
    a, b, c = la["over"]
    assert lines[a] == "; CHANGE_LAYER" and lines[b:c] == wipe and la["close"]["debt"] == pytest.approx(.4)
    assert la["close"]["feat"] == "; FEATURE: Outer wall" and la["close"]["feed"] == 6000 and la["close"]["z"] == .2


def test_a_progress_line_inside_the_retraction():
    """Orca puts M73 anywhere, inside a wipe too: the tower went there, and the part was printed 0.1 mm short of filament after."""
    wipe = ["G1 E-.3 F1800", "; WIPE_START", "G1 F6000", "G1 X18 Y0 E-.1", "M73 P61 R31", "; WIPE_END", "M625"]
    lines, la = closing_gcode(*wipe)
    assert lines[la["over"][1]:la["over"][2]] == wipe and la["close"]["debt"] == pytest.approx(.4)
    lines, la = closing_gcode("G1 E-.3 F1800", "; WIPE_START", "G1 X18 Y0 E-.05", "M620 S1A", "G1 X17 Y0 E-.05", "; WIPE_END")
    assert lines[la["over"][1]:la["over"][2]] == ["G1 E-.3 F1800"] and la["close"]["debt"] == pytest.approx(.3)      # what stays in front


def test_back_to_where_the_print_goes_on():
    """The next layer may begin right where this one ended: without a way back the line started at the tower."""
    lines, la = closing_gcode("G1 E-.4 F1800")
    assert la["close"]["xy"] == (20, 0) and la["close"]["back"]
    o = lt.block(la["close"], False, [("G1", 90, 0, None, None, 0), ("G1", 99, 0, None, None, 2)], .5, 20, 0)[0]
    i = max(k for k, q in enumerate(o) if q.startswith("G1 X"))
    assert o[i].startswith("G1 X20 Y0 F") and o[i + 1] == f"G1 Z{la['close']['prev_z']:g}"
    lines, la = closing_gcode("G1 E-.4 F1800", "G1 X3 Y3 F60000")
    assert not la["close"]["back"]


def test_a_vase_is_left_alone():
    with pytest.raises(lt.Needless, match="vase"):
        lt.build("", type("Es", (), {"parse_config": staticmethod(lambda text: {"spiral_mode": "1"})}))


def test_a_layer_that_ends_without_a_retraction():
    lines, la = closing_gcode()
    assert la["over"][1] == la["over"][2] and la["close"]["debt"] == 0
    lines, la = closing_gcode("G1 X5 Y5 F60000")                        # a move to the next layer's start is not ours to pass
    assert la["over"][1] == la["over"][2]


def support_layers(n=12, h=0.2, own=(4, 7)):
    """Layers of a part; behind some of them a layer of support alone, 0.06 mm up."""
    out = []
    def layer(z, h, feat, x):
        return ["; CHANGE_LAYER", f"; Z_HEIGHT: {z:g}", f"; LAYER_HEIGHT: {h:g}", ";_SET_FAN_SPEED_CHANGING_LAYER", f"G1 Z{z:g} F60000", f"; FEATURE: {feat}", f"G1 X{x} Y0 E1 F3000"]
    for i in range(1, n + 1):
        out += layer(i * h, h - .06 if i - 1 in own else h, "Outer wall", 20 * (i % 2))
        if i in own:
            out += layer(i * h + .06, .06, "Support", 30)
    return out + ["; filament end gcode"]


def test_support_layers_between_those_of_the_part_belong_to_the_next_one():
    lines = support_layers(); layers, _ = lt.scan(lines, {"use_relative_e_distances": "1"})
    assert len(layers) == 12 and [round(la["h"], 3) for la in layers] == [.2] * 12
    assert layers[4]["z"] == 1.0 and lines[layers[4]["start"] + 1] == "; Z_HEIGHT: 0.86" and layers[4]["mark"] == 4 and layers[5]["mark"] == 6
    assert lines[layers[3]["over"][0] + 1] == "; Z_HEIGHT: 0.86"                  # the tower goes in front of the support's layer


def test_a_raft_keeps_its_layers():
    lines = [q.replace("Outer wall", "Support") if i < 21 else q for i, q in enumerate(support_layers(own=()))]
    assert len(lt.scan(lines, {"use_relative_e_distances": "1"})[0]) == 12


def test_layers_of_two_parts_a_hair_apart_are_one():
    """Precise Z height: 7.19 of one part, 7.2 of the other. A tower layer each made the jump larger, 15 -> 21 s."""
    keys = ("start", "at", "feed", "acc", "feat", "width", "debt", "prev_z", "fil", "mark", "xy")

    def la(z, h, *objs):
        return {**{k: z for k in keys}, "z": z, "h": h, "part": True, "walls": [], "purges": [], "changes": 0, "outer": 1.0, "objs": dict.fromkeys(objs, z)}
    got = lt.joined([la(.2, .2, "a", "b"), la(.4, .2, "a", "b"), la(.59, .19, "a"), la(.6, .2, "b"), la(.77, .18, "a"), la(.8, .2, "b")])
    assert [q["z"] for q in got] == [.2, .4, .6, .8] and got[2]["start"] == .59 and set(got[2]["objs"]) == {"a", "b"} and got[2]["outer"] == 2
    assert [round(q["h"], 3) for q in got] == [.2, .2, .2, .2]
    same = lt.joined([la(.2, .2, "a"), la(.4, .2, "a"), la(.45, .05, "a"), la(.65, .2, "a")])          # one part, a thin layer of its own
    assert len(same) == 4


def test_parts_that_take_turns_get_each_its_own_even_time():
    """Layers of 0.2 and 0.12 mm on one plate: between two layers of the second part passed 5 s and 44 s by turns."""
    z = sorted({round(.2 * i, 2) for i in range(1, 61)} | {round(.12 * i, 2) for i in range(1, 101)})
    big = [i for i, q in enumerate(z) if abs(q / .2 - round(q / .2)) < 1e-6]; small = [i for i, q in enumerate(z) if abs(q / .12 - round(q / .12)) < 1e-6]
    lt = [40.0 * (i in big) + 5.0 * (i in small) for i in range(len(z))]; tr = {"big": [(i, 0.0) for i in big[1:]], "small": [(i, 40.0 * (i in big)) for i in small[1:]]}

    def jump(t, k):
        w = [min(60.0, c) for *_, c in lt_.rounds(tr[k], t)]; return max(abs(a - b) for a, b in zip(w, w[1:]))
    lt_ = globals()["lt"]
    assert jump(lt, "small") > 35
    on = lt_.rungs(z); add = lt_.shares(z, tr, lt, on, 3.0, 0.0, 60.0, True); now = [a + b for a, b in zip(lt, add)]
    assert min(add) >= 0 and jump(now, "small") < 1 and jump(now, "big") < 1
    assert min(on.values()) >= .08 - 1e-6 and max(on.values()) <= .28 + 1e-6 and sum(on.values()) == pytest.approx(z[max(on)])


def test_layers_slowed_for_the_bed_are_no_yardstick():
    """slow_down_layers: the slicer climbs to full speed over them; the parts' times count from the layer after."""
    layers = [{"objs": {"a": i}} for i in range(8)]; cum = [float(i) for i in range(9)]
    assert [i for i, _ in lt.tracks(layers, cum, range(8), [])["a"]] == list(range(1, 8))
    assert [i for i, _ in lt.tracks(layers, cum, range(8), [], 4)["a"]] == [4, 5, 6, 7]


@pytest.mark.parametrize("free, want", [((150, 200), (150, 200)), (None, None)])
def test_the_tower_finds_a_spot_between_the_parts(free, want):
    """A plate full of parts: their common box fills it, a hole between them does not show in it."""
    cfg = {"printable_area": "0x0,350x0,350x320,0x320"}; lines = ["; CHANGE_LAYER"]
    for y in range(10, 312, 4):
        for x in range(10, 340, 10):
            if not free or abs(x + 5 - free[0]) > 25 or abs(y - free[1]) > 25:
                lines += [f"G1 X{x} Y{y}", f"G1 X{x + 8} Y{y} E.3"]
    place = lambda: lt.place([10, 10, 338, 310], cfg, 10, 10, 6, lines)
    if want:
        c = place(); assert math.dist(c, want) < 20
        assert not [q for q in lt.taken(lines) if abs(q[0] * lt.SPOT + 1 - c[0]) < 14 and abs(q[1] * lt.SPOT + 1 - c[1]) < 14]
    else:
        with pytest.raises(lt.Unsuited, match="32 x 32 mm"):
            place()


def test_the_tower_stays_off_the_printers_own_zones():
    """The cutter corner of an X1C: beside the part first, and between the parts too."""
    cfg = {"printable_area": "0x0,256x0,256x256,0x256", "bed_exclude_area": "0x0,18x0,18x28,0x28"}; box = [37, 5, 250, 30]
    assert lt.place(box, {**cfg, "bed_exclude_area": ""}, 12, 12, 3, ["; CHANGE_LAYER"])[0] < 37
    assert lt.place(box, cfg, 12, 12, 3, ["; CHANGE_LAYER"]) == (143.5, 45)
    lines = ["; CHANGE_LAYER"] + [q for y in range(2, 256, 4) for x in range(2, 250, 10) if x > 20 or y > 24 for q in (f"G1 X{x} Y{y}", f"G1 X{x + 8} Y{y} E.3")]
    assert lt.place([2, 2, 250, 254], {**cfg, "bed_exclude_area": ""}, 6, 6, 2, lines)
    with pytest.raises(lt.Unsuited):
        lt.place([2, 2, 250, 254], cfg, 6, 6, 2, lines)


def test_where_parts_take_turns_the_time_is_no_goal_above_a_minute():
    """A slicer's tower and parts with layers a hair apart (Precise Z height): above the limit the added seconds fed
    themselves, 59 -> 60 s and twice the print time; a stronger smoothing must not bring that back."""
    to, back = lt.scale(600, True)
    assert to(300) == 60 and back(45, 300) == 45 and lt.scale(30, True)[0](45) == 30
    to, back = lt.scale(600, False)
    assert to(300) == 300 and back(300, 900) == 300


def test_an_arc_takes_the_plate_it_bulges_over():
    got = lt.taken(["; CHANGE_LAYER", "G1 X100 Y100", "G2 X120 Y100 I10 J0 E1"])
    assert (int(110 // lt.SPOT), int(109 // lt.SPOT)) in got and (int(150 // lt.SPOT), 50) not in got


def test_a_part_once_begun_is_brought_all_the_way():
    """Two visits of 60 s with one of 40 between: it came up to 58.3, just below what counts as steep, and stayed there."""
    z = [.2 * (i + 1) for i in range(40)]; t = [60.0] * 40; t[20] = 40.0
    tr = {"a": [(i, 0.0) for i in range(40)]}; on = {i: .2 for i in range(40)}
    add = lt.shares(z, tr, t, on, 3.0, 0.0, 60.0, True); now = [a + b for a, b in zip(t, add)]
    assert min(now[:39]) > 59.3


def test_seconds_for_parts_that_take_turns_do_not_feed_themselves():
    """One layer 90 s longer than the others: 0.1.4 before its release made 2 minutes between visits into 5 hours."""
    z = sorted({round(.2 * k, 3) for k in range(1, 101)} | {round(.12 * k, 3) for k in range(1, 167)}); n = len(z)
    big, small = {round(.2 * k, 3) for k in range(1, 101)}, {round(.12 * k, 3) for k in range(1, 167)}
    t = [18.0 * (q in big) + 14.0 * (q in small) for q in z]; t[n // 2] += 90
    tr = {"a": [(i, 0.0) for i, q in enumerate(z) if q in big and i], "b": [(i, 1.0) for i, q in enumerate(z) if q in small and i]}
    add = lt.shares(z, tr, t, lt.rungs(z), 3.0, 0.0, 60.0, True); now = [a + b for a, b in zip(t, add)]
    for q in tr.values():
        w = [min(60.0, c) for *_, c in lt.rounds(q, now)]; assert max(abs(a - b) for a, b in zip(w, w[1:])) < 2
        assert max(c for *_, c in lt.rounds(q, now)) < 2 * max(c for *_, c in lt.rounds(q, t))
