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


def marks(half, off=BOTH, name="Box"):
    ring = [(-half, -half), (half, -half), (half, half), (-half, half)]
    return {(0, name): [(0.4, (0.0, 0.0), [([mf.np.array(ring, float)], off)])]}


@pytest.mark.parametrize("copies", [((100, 100),), ((100, 100), (150, 90))])
def test_marked_lines_of_every_copy(copies):
    g, segs = plate(copies)
    assert mf.lines(g, segs, marks(12), "speed") == {16 * c + i for c in range(len(copies)) for i in range(8, 16)}


def test_a_wall_that_backs_a_visible_one_is_not_marked():
    g, segs = plate(); got = mf.lines(g, segs, marks(19.8), "speed")
    assert got == set(range(8, 16))                      # the mark covers the inner wall at 19.6 too
    assert mf.lines(g, segs, marks(25), "speed") == set(range(16))      # all of it marked: nothing is visible


def test_only_what_the_note_says_and_only_that_part():
    g, segs = plate()
    assert not mf.lines(g, segs, marks(12, {"time"}), "speed")
    assert not mf.lines(g, segs, marks(12, name="Other"), "speed")
