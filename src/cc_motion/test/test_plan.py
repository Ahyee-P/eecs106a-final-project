"""MoveBall planning (no ROS): feasibility, straightness of the precision lines, timing."""

import math

import numpy as np
import pytest

from cc_motion.plan import PRECISION, PlanError, trapezoid_times
from cc_tools import metrics, ur_kin
from cc_tools import transforms as tf


def hermite(traj, n_per=20):
    """Sample the cubic Hermite spline the joint trajectory controller follows."""
    pts = [(0.0, traj.q0, np.zeros(6))] + list(traj.points)
    ts, qs = [], []
    for (t0, q0, v0), (t1, q1, v1) in zip(pts, pts[1:]):
        h = t1 - t0
        for s in np.linspace(0, 1, n_per, endpoint=False):
            h00, h10 = 2 * s**3 - 3 * s**2 + 1, s**3 - 2 * s**2 + s
            h01, h11 = -2 * s**3 + 3 * s**2, s**3 - s**2
            qs.append(h00 * q0 + h10 * h * v0 + h01 * q1 + h11 * h * v1)
            ts.append(t0 + s * h)
    ts.append(pts[-1][0])
    qs.append(pts[-1][1])
    return np.array(ts), np.array(qs)


def test_trapezoid_profile():
    s = np.linspace(0, 0.05, 21)
    t, v = trapezoid_times(s, 0.025, 0.1)
    assert t[0] == 0 and np.all(np.diff(t) > 0)
    assert v[0] == 0 and v[-1] == 0 and v.max() <= 0.025 + 1e-12
    # triangular when too short to reach the cruise speed
    t2, v2 = trapezoid_times(np.linspace(0, 0.001, 5), 0.05, 0.1)
    assert v2.max() < 0.05


@pytest.fixture(scope='module')
def plan(planner, T_board, scan_pose):
    q0, T0 = scan_pose
    return planner.plan_move(60, 64, T_board, q0, T0, q_return=q0)


def test_plan_has_every_segment(plan):
    for k in ('TRANSIT_TO_PICK', *PRECISION, 'TRANSIT_TO_PLACE', 'RETURN'):
        assert plan.segments[k].points, k
    assert sum(s.duration for s in plan.segments.values()) < 60


def test_segments_are_continuous(plan):
    order = ['TRANSIT_TO_PICK', 'DESCEND_TO_GRASP', 'LIFT_OUT', 'TRANSIT_TO_PLACE',
             'DESCEND_TO_RELEASE', 'RETREAT', 'RETURN']
    S = plan.segments
    for a, b in zip(order, order[1:]):
        np.testing.assert_allclose(S[a].q_end, S[b].q0, atol=1e-6, err_msg=f'{a} -> {b}')
        np.testing.assert_allclose(S[a].points[-1][2], 0.0, atol=1e-12)   # ends at rest


@pytest.mark.parametrize('seg,hole,z_goal', [('DESCEND_TO_GRASP', 60, 'grasp'),
                                             ('LIFT_OUT', 60, 'handoff'),
                                             ('DESCEND_TO_RELEASE', 64, 'release'),
                                             ('RETREAT', 64, 'handoff')])
def test_precision_lines_stay_on_the_hole_axis(plan, planner, board, T_board, seg, hole, z_goal):
    """The interpolated (not just waypoint) TCP path stays well inside r_corridor."""
    ts, qs = hermite(plan.segments[seg])
    m = metrics.segment_metrics(ts, qs, T_board, board.hole_xy(hole), planner.tip,
                                planner.r_corridor, planner.z[z_goal], plan.C)
    assert m['max_lateral_deviation_m'] < 0.0003, m['max_lateral_deviation_m']
    assert m['corridor_violations'] == 0
    assert m['final_position_error_m'] < 1e-4
    assert m['min_tip_height_m'] >= planner.z['min'] - 1e-6


def test_tool_points_down_with_lattice_jaw(plan, planner, T_board):
    q = plan.q['grasp']
    T = plan.C @ ur_kin.fk(q)
    R = T_board[:3, :3].T @ T[:3, :3]
    assert R[2, 2] < -0.9999                         # tool z along -board z
    jaw = math.degrees(math.atan2(R[1, 0], R[0, 0])) + planner.jaw_off
    assert abs(((jaw % 60) + 30) % 60 - 30) < 0.01  # on a lattice direction


@pytest.mark.parametrize('a,b', [(0, 120), (120, 0), (10, 110), (98, 22), (22, 98), (56, 64),
                                 (60, 61), (46, 74)])
def test_far_pairs_plan(planner, T_board, scan_pose, a, b):
    q0, T0 = scan_pose
    p = planner.plan_move(a, b, T_board, q0, T0, q_return=q0)
    for k, s in p.segments.items():
        qs = np.array([s.q0] + [x[1] for x in s.points])
        assert np.all(np.sign(qs[:, 2]) == np.sign(q0[2])), k        # same elbow branch
        assert np.all(np.sign(qs[:, 4]) == np.sign(q0[4])), k        # same wrist branch
        assert math.degrees(np.ptp(qs[:, 5])) < 180, k               # no wrist_3 spin
        if k in PRECISION:                                            # tiny joint motion
            assert math.degrees(np.abs(np.diff(qs, axis=0)).max()) < 5, k


def test_plan_follows_a_moved_board(planner, T_board, scan_pose):
    q0, T0 = scan_pose
    moved = T_board.copy()
    moved[:3, :3] = tf.rot_z(math.radians(8)) @ moved[:3, :3]
    moved[:3, 3] += [0.04, -0.03, 0.0]
    p = planner.plan_move(0, 120, moved, q0, T0, q_return=q0)
    T = p.C @ ur_kin.fk(p.q['grasp'], planner.tip)
    hole = moved @ np.append(planner.board.hole_point(0, planner.z['grasp']), 1.0)
    assert np.linalg.norm(T[:3, 3] - hole[:3]) < 1e-4


def test_model_correction_is_applied(planner, T_board, scan_pose):
    q0, T0 = scan_pose
    off = tf.make_T(None, [0.002, -0.003, 0.001])
    p = planner.plan_move(60, 64, T_board, q0, off @ T0, q_return=q0)
    np.testing.assert_allclose(p.C[:3, 3], (off @ T0 @ tf.inv(ur_kin.fk(q0)))[:3, 3], atol=1e-9)
    # with the correction, the "real" TCP (= C * model) lands on the hole
    T = p.C @ ur_kin.fk(p.q['grasp'], planner.tip)
    hole = T_board @ np.append(planner.board.hole_point(60, planner.z['grasp']), 1.0)
    assert np.linalg.norm(T[:3, 3] - hole[:3]) < 1e-4


@pytest.mark.parametrize('a,b,code', [(5, 5, 'INVALID_HOLE'), (-1, 3, 'INVALID_HOLE'),
                                      (0, 121, 'INVALID_HOLE')])
def test_bad_requests(planner, T_board, scan_pose, a, b, code):
    q0, T0 = scan_pose
    with pytest.raises(PlanError) as e:
        planner.plan_move(a, b, T_board, q0, T0)
    assert e.value.code == code


def test_unreachable_board_fails_before_motion(planner, T_board, scan_pose):
    q0, T0 = scan_pose
    far = T_board.copy()
    far[:3, 3] += 0.6 * far[:3, 3] / np.linalg.norm(far[:3, 3])
    with pytest.raises(PlanError) as e:
        planner.plan_move(0, 120, far, q0, T0)
    assert e.value.code in ('IK_FAILED', 'PLAN_FAILED')


def test_grasp_floor_is_enforced(planner, T_board, scan_pose):
    q0, T0 = scan_pose
    with pytest.raises(PlanError):
        planner.plan_move(60, 64, T_board, q0, T0, grasp_dz=-0.01)


def test_retry_grasp(plan, planner, T_board):
    down, lift = planner.retry_grasp(plan, T_board, -0.001)
    z = planner.tip_z(down.q_end, T_board, plan.C)
    assert abs(z - (planner.z['grasp'] - 0.001)) < 1e-4
    np.testing.assert_allclose(lift.q_end, plan.q['handoff_a'], atol=1e-4)
