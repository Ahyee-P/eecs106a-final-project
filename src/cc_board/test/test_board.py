"""Runtime loader on the committed board_geometry.yaml (no ezdxf needed)."""

import numpy as np
import pytest


def test_basic_lookup(board):
    assert board.num_holes == 121
    assert board.center_hole_id == 60
    assert board.hole_xy(60) == pytest.approx([0.0, 0.0])
    assert board.hole_point(0, z=0.01)[2] == pytest.approx(0.01)
    with pytest.raises(ValueError):
        board.hole_xy(121)
    with pytest.raises(ValueError):
        board.hole_xy(-1)


def test_neighbours(board):
    counts = [len(board.neighbours(i)) for i in range(board.num_holes)]
    assert counts.count(6) == 73 and counts.count(2) == 6
    for i in range(board.num_holes):
        for n in board.neighbours(i):
            assert i in board.neighbours(n)
            assert np.linalg.norm(board.hole_xy(i) - board.hole_xy(n)) == \
                pytest.approx(board.pitch, abs=1e-6)


def test_triangles(board):
    assert set(board.triangles) == {f'tri_{a:03d}' for a in (30, 90, 150, 210, 270, 330)}
    assert board.opposite['tri_090'] == 'tri_270'
    assert board.triangle_of_hole(0) == 'tri_090'
    assert board.triangle_of_hole(60) is None


def test_nearest_hole(board):
    x, y = board.hole_xy(42)
    i, d = board.nearest_hole(x + 0.003, y - 0.002)
    assert i == 42 and d == pytest.approx(np.hypot(0.003, 0.002))


def test_jaw_yaw(board):
    allowed = board.grasp['jaw_axis_angles_deg']
    assert board.jaw_yaw_for_hole(5, preferred_yaw_deg=allowed[1] + 10) == allowed[1]
    # mod 180: 180 + a is the same jaw orientation as a
    assert board.jaw_yaw_for_hole(5, preferred_yaw_deg=allowed[0] + 180) == allowed[0]
