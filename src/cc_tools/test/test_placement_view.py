"""placement_view: ring geometry, hole colours, verdict text and the cached live check.
Pure logic, no ROS."""

import math
import os

import numpy as np
import pytest
import yaml

from cc_tools import placement_view as pv
from cc_tools import reach
from cc_tools import transforms as tf

CONFIG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'cc_bringup',
                          'config')


def _yaml(name):
    with open(os.path.join(CONFIG_DIR, name)) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def T_session1():
    p = _yaml('board_placement.yaml')
    return tf.T_from_xyz_quat(p['translation_m'], p['quaternion_xyzw'])


@pytest.fixture(scope='module')
def cfg():
    c = dict(reach.DEFAULTS)
    c.update(_yaml('placement.yaml')['placement_check'])
    return c


def _slid_toward(T, d):
    T2 = T.copy()
    c = T[:2, 3]
    T2[:2, 3] = c * (1 - d / np.linalg.norm(c))
    return T2


def _twisted(T, deg):
    a = math.radians(deg)
    Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
    T2 = T.copy()
    T2[:3, :3] = Rz @ T[:3, :3]
    return T2


def test_ring_triangles_cover_annulus():
    tris = pv.ring_triangles(0.25, 0.87, n=128)
    assert tris.shape == (256, 3, 2)
    r = np.hypot(tris[..., 0], tris[..., 1])
    assert r.min() == pytest.approx(0.25) and r.max() == pytest.approx(0.87)
    # total area of the triangles ~ area of the annulus (polygon slightly under)
    x, y = tris[..., 0], tris[..., 1]
    area = 0.5 * np.abs((x[:, 1] - x[:, 0]) * (y[:, 2] - y[:, 0])
                        - (x[:, 2] - x[:, 0]) * (y[:, 1] - y[:, 0])).sum()
    assert area == pytest.approx(math.pi * (0.87 ** 2 - 0.25 ** 2), rel=1e-3)


def test_pose_moved():
    T = np.eye(4)
    assert pv.pose_moved(None, T)
    T2 = T.copy()
    T2[0, 3] = 0.001
    assert not pv.pose_moved(T, T2)
    T2[0, 3] = 0.003
    assert pv.pose_moved(T, T2)
    assert not pv.pose_moved(T, _twisted(T, 0.3))
    assert pv.pose_moved(T, _twisted(T, 1.0))


def test_hole_colours():
    cols = pv.hole_colours(5, [1], [{'hole': 3, 'height': 'grasp_tip'}])
    assert cols == [pv.GREEN, pv.RED, pv.GREEN, pv.ORANGE, pv.GREEN]


def test_session1_passes_and_text(board, T_session1, cfg):
    res, rerun = pv.LiveChecker(board, cfg, 0.16).check(T_session1)
    assert rerun and res['ok']
    txt = pv.verdict_text(res)
    assert txt.startswith('PASS: Board placement OK')


@pytest.mark.parametrize('make, phrase', [
    (lambda T: _slid_toward(T, 0.12), 'too close'),
    (lambda T: _twisted(T, 20.0), 'Rotate it 20 deg clockwise'),
])
def test_bad_placements_match_check_placement(board, T_session1, cfg, make, phrase):
    T = make(T_session1)
    res, _ = pv.LiveChecker(board, cfg, 0.16).check(T)
    ref = reach.check(board, T, cfg, 0.16)
    assert not res['ok'] and res['message'] == ref['message']   # same words as check_placement
    assert phrase in res['message']
    txt = pv.verdict_text(res)
    assert txt.startswith('MOVE THE BOARD:') and 'press Enter' not in txt
    cols = pv.hole_colours(board.num_holes, res['holes_outside'], res['ik_failures'])
    assert cols.count(pv.RED) == len(res['holes_outside']) > 0


def test_ik_is_cached_until_the_board_moves(board, T_session1, cfg):
    live = pv.LiveChecker(board, cfg, 0.16)
    _, rerun = live.check(T_session1)
    assert rerun
    T = T_session1.copy()
    T[0, 3] += 0.001                       # 1 mm: below the re-run threshold
    _, rerun = live.check(T)
    assert not rerun
    _, rerun = live.check(_slid_toward(T_session1, 0.12))
    assert rerun


def test_cached_ik_failure_still_fails(board, T_session1, cfg):
    live = pv.LiveChecker(board, cfg, 0.16)
    live.check(T_session1)
    live.ik_failures = [{'hole': 7, 'height': 'grasp_tip', 'pos_err_m': 0.01}]  # pretend
    res, rerun = live.check(T_session1)
    assert not rerun and not res['ok'] and 'No arm solution' in res['message']
