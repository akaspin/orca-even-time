import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "even_time/core"))
import marker_filament as mf  # noqa: E402

BOTH = {"speed", "time"}


@pytest.mark.parametrize("notes, want", [
    (r';"even_speed: off\neven_time: off"', {2: BOTH}),              # as Orca 2.5.5 hands them over
    ('even_speed: off;;"a;b \\"q\\" Even Time = off"', {1: {"speed"}, 3: {"time"}}),
    ("", {}), ('"";""', {}), (None, {}), ("even_speed: offset", {}), ("even_speed: on", {}),
    (["", "even_speed: off\neven_time: off"], {2: BOTH})])
def test_notes(notes, want):
    assert mf.marked(lambda k: notes) == want


class Seg:
    def __init__(self, line, x0, y0, x, y, feature, z=0.4):
        self.line, self.x0, self.y0, self.x, self.y, self.feature, self.z = line, x0, y0, x, y, feature, z
        self.e, self.length, self.width, self.layer = 1.0, abs(x - x0) + abs(y - y0), 0.4, 1


def box(x0, y0, x1, y1):
    c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)]
    return list(zip(c, c[1:]))


def plate(copies=((100, 100),)):
    """A 40 x 40 box with a 20 x 20 pocket: outer loop, the inner wall that backs it, pocket loop."""
    rows, segs = [], []
    for n, (cx, cy) in enumerate(copies):
        rows.append(f"; printing object Box id:0 copy {n}")
        for half, feature in ((20, "Outer wall"), (19.6, "Inner wall"), (10, "Outer wall"), (10.4, "Inner wall")):
            for a, b in box(cx - half, cy - half, cx + half, cy + half):
                segs.append(Seg(len(rows), *a, *b, feature)); rows.append("G1 X1 Y1 E1")
    return "\n".join(rows), segs


def lines(g, segs, *a):
    """The marked lines where no line has to be cut."""
    new, got = mf.cut(g, segs, *a)
    assert new == g
    return got


def marks(half, off=BOTH, name="Box"):
    ring = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return {(0, name): [(0.4, (0.0, 0.0), [([mf.np.array(ring, float)], off)])]}


@pytest.mark.parametrize("copies", [((100, 100),), ((100, 100), (150, 90))])
def test_marked_lines_of_every_copy(copies):
    g, segs = plate(copies)
    assert lines(g, segs, marks(12), "speed") == {16 * c + i for c in range(len(copies)) for i in range(8, 16)}


def test_a_wall_that_backs_a_visible_one_is_not_marked():
    g, segs = plate(); got = lines(g, segs, marks(19.8), "speed")
    assert got == set(range(8, 16))                      # the mark covers the inner wall at 19.6 too
    assert lines(g, segs, marks(25), "speed") == set(range(16))      # all of it marked: nothing is visible


def test_only_what_the_note_says_and_only_that_part():
    g, segs = plate()
    assert not lines(g, segs, marks(12, {"time"}), "speed")
    assert not lines(g, segs, marks(12, name="Other"), "speed")


def side(depth, y0=-20.0, y1=20.0, half=20.2):
    """A mark on the right side of the box (its outer line at 20, the surface at 20.2), so deep."""
    ring = [(half - depth, y0 - 0.2), (half, y0 - 0.2), (half, y1 + 0.2), (half - depth, y1 + 0.2)]
    return {(0, "Box"): [(0.4, (0.0, 0.0), [([mf.np.array(ring, float)], BOTH)])]}


@pytest.mark.parametrize("depth", [0.1, 0.3, 0.5, 0.9])
def test_a_marked_outer_wall_takes_the_walls_behind_it(depth):
    """However thin the mark is; the walls round the corner and those of the pocket stay."""
    g, segs = plate()
    assert lines(g, segs, side(depth), "speed") == {1, 5}


@pytest.mark.parametrize("absolute", [False, True])
@pytest.mark.parametrize("depth", [0.1, 0.9])
def test_a_spot_goes_through_the_walls_behind_it_and_no_further(depth, absolute):
    """10 mm in the middle of the right side: the outer wall and the one behind it are cut there, square to the wall."""
    import gcode_kinematics as gk
    rows, e = ["M82" if absolute else "M83", ";LAYER_CHANGE", ";Z:0.4", "; printing object Box id:0 copy 0", "G1 Z.4 F600"], 0.0
    for half, feature in ((20, "Outer wall"), (19.6, "Inner wall"), (10, "Outer wall")):
        pts = [(100 + a, 100 + b) for (a, b), _ in box(-half, -half, half, half)] + [(100 - half, 100 - half)]
        rows += [f"; FEATURE: {feature}", "; LINE_WIDTH: 0.4", f"G1 X{pts[0][0]} Y{pts[0][1]} F6000"]
        for n, (x, y) in enumerate(pts[1:]):
            e = e * absolute + 2 * half / 20
            rows.append(f"G1 X{x} Y{y} E{e:.5f}" + " F3000 ; go" * (n == 0))
    g = "\n".join(rows) + "\n"
    was = gk.compute_kinematics(g, {})["segments"]
    new, got = mf.cut(g, was, side(depth, -5, 5), "speed")
    now = gk.compute_kinematics(new, {})["segments"]
    num = mf.idt.ordinals(new.splitlines())
    spot = [s for s in now if num[s.line] in got]
    assert len(now) == len(was) + 4 and sorted(round(s.x - 100, 1) for s in spot) == [19.6, 20]
    for s in spot:
        assert abs(s.y0 - 94.8) < 0.6 and abs(s.y - 105.2) < 0.6
    assert sum(s.e for s in now) == pytest.approx(sum(s.e for s in was), abs=1e-4)
    assert {(s.x, s.y) for s in was} <= {(s.x, s.y) for s in now}
    assert mf.cut(new, now, side(depth, -5, 5), "speed") == (new, got)       # the next plugin finds it cut already


def test_a_thin_rib_marked_on_one_side_keeps_the_wall_the_other_side_shows():
    """Outer, inner, outer wall 0.4 mm apart: the inner one backs both."""
    rows, segs = ["; printing object Box id:0 copy 0"], []
    for half, f in ((20, "Outer wall"), (19.6, "Inner wall"), (19.2, "Outer wall")):
        for a, b in box(100 - half, 100 - half, 100 + half, 100 + half):
            segs.append(Seg(len(rows), *a, *b, f)); rows.append("G1 X1 Y1 E1")
    assert lines("\n".join(rows), segs, side(0.5), "speed") == {1}
    assert len(mf.cut("\n".join(rows), segs, side(1.1), "speed")[1]) >= 3        # all three marked: nothing is seen there


@pytest.mark.parametrize("way, y", [("G2", 120), ("G3", 80)])
def test_an_arc_is_cut_too(way, y):
    """The right half of a round outer wall in one G-code line, a spot in its middle."""
    import gcode_kinematics as gk
    g = f"""M83\n;LAYER_CHANGE\n;Z:0.4\n; printing object Box id:0 copy 0\nG1 Z.4 F600\n; FEATURE: Outer wall\n; LINE_WIDTH: 0.4
G1 X100 Y{y} F6000\n{way} X100 Y{200 - y} I0 J{100 - y} E10 F3000\n{way} X100 Y{y} I0 J{y - 100} E10\n"""
    was = gk.compute_kinematics(g, {})["segments"]
    new, got = mf.cut(g, was, side(20.2, -10, 10), "speed")
    rows = [r for r in new.splitlines() if r.startswith(way)]
    now = [s for s in gk.compute_kinematics(new, {})["segments"] if s.e > 0]
    assert len(rows) == 4 and len(got) == 1
    assert sum(s.e for s in now) == pytest.approx(20) and sum(s.length for s in now) == pytest.approx(40 * math.pi, rel=1e-3)
    assert all(abs(math.hypot(s.x - 100, s.y - 100) - 20) < 0.002 for s in now)
    num = mf.idt.ordinals(new.splitlines())
    ys = [s.y - 100 for s in now if num[s.line] in got]
    assert 9.7 < max(ys + [-v for v in ys]) < 10.7
    assert mf.cut(g, was, side(40.4), "speed")[0] == g


def test_inside_is_the_plain_even_odd_rule():
    np = mf.np; g = np.random.default_rng(3)
    a = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    rings = [np.stack([np.cos(a), np.sin(a)], 1) * (r + r / 4 * np.sin(7 * a))[:, None] for r in (10, 4)]
    p = g.uniform(-13, 13, (5000, 2))
    assert (mf._inside(p, rings) == (sum(mf.idt._in_poly(p, q).astype(int) for q in rings) % 2 == 1)).all()
