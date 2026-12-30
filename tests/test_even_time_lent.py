"""Walls nobody looks at take the layer time before a tower does (even_time.lent)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "even_time/core"))
import even_time as et  # noqa: E402

G = ["; CHANGE_LAYER", "G1 X100 E1 F6000", "G1 X0 E1", "G1 X50 F12000", "G1 X100 E1 F6000", "G1 X0 E1",
     "; CHANGE_LAYER", "G1 X100 E1", "G1 X0 E1"]


def speeds(lines):
    f, out = 0, []
    for ln in lines:
        if ln.startswith("G1"):
            f = next((float(w[1:]) for w in ln.split() if w[0] == "F"), f); out.append(f / 60)
    return out


@pytest.mark.parametrize("need, want", [(1.0, 50), (0.0, 100), (3.0, 25), (1000.0, et.SPARE_MIN)])
def test_only_spare_lines_and_only_as_much_as_needed(need, want):
    out = et.lent(G, [0, 6], {2: 100.0}, [need, 0.0])
    assert speeds(out) == pytest.approx([100, want, 200, 100, 100, 100, 100], abs=.1)


def test_neighbours_with_their_own_speed_stay_under_the_same_cap():
    out = et.lent(G, [0, 6], {1: 100.0, 2: 100.0, 4: 100.0}, [3.0, 0.0])
    assert speeds(out) == pytest.approx([50, 50, 200, 50, 100, 100, 100], abs=.1)
