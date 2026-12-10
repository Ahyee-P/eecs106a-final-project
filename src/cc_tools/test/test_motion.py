"""Kinematics, board-relative poses, placement check and path check (no ROS)."""

import math
import os
import re

import numpy as np
import pytest
import yaml

from cc_tools import board_motion, reach, ur_kin
from cc_tools import transforms as tf

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', '..', 'cc_bringup', 'config')
TIP = 0.16


def _yaml(name):
    with open(os.path.join(CONFIG, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def poses():
    return _yaml('named_poses.yaml')['poses']


@pytest.fixture(scope='module')
def T_board():
    p = _yaml('board_placement.yaml')
    return tf.T_from_xyz_quat(p['translation_m'], p['quaternion_xyzw'])


def moved(T, dx=0.0, dy=0.0, dyaw_deg=0.0):
    """Board slid by (dx, dy) in base_link and turned by dyaw about its own centre."""
    out = T.copy()
    out[:3, :3] = tf.rot_z(math.radians(dyaw_deg)) @ T[:3, :3]
    out[:3, 3] += [dx, dy, 0.0]
    return out


# ------------------------------------------------------------------------------ kinematics
def test_fk_matches_robot_tf(poses):
    for name, p in poses.items():
        T_meas = tf.T_from_xyz_quat(p['tool0_xyz_m'], p['tool0_quat_xyzw'])
        pe, re = ur_kin.pose_error(T_meas, ur_kin.fk(p['joints_rad']))
        assert pe < 0.002 and math.degrees(re) < 0.3, name


def test_jacobian_matches_finite_differences(poses):
    q = np.array(poses['scan_full']['joints_rad'])
    J = ur_kin.jacobian(q, TIP)
    eps = 1e-6
    T0 = ur_kin.fk(q, TIP)
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        T1 = ur_kin.fk(q + dq, TIP)
        np.testing.assert_allclose(J[:3, i], (T1[:3, 3] - T0[:3, 3]) / eps, atol=1e-5)
        np.testing.assert_allclose(J[3:, i], ur_kin.rot_log(T1[:3, :3] @ T0[:3, :3].T) / eps,
                                   atol=1e-5)


def test_ik_round_trip_stays_on_branch(poses):
    q0 = np.array(poses['scan_full']['joints_rad'])
    T = ur_kin.fk(q0, TIP)
    T[:3, 3] += [0.05, -0.08, -0.25]
    q, ok, pe, re = ur_kin.ik(T, q0, TIP)
    assert ok and pe < 1e-5
    assert np.sign(q[2]) == np.sign(q0[2])          # same elbow
    assert abs(q[5] - q0[5]) < math.pi              # no wrist spin


def test_ik_relative_cancels_model_offset(poses):
    q_ref = np.array(poses['scan_full']['joints_rad'])
    # pretend the real robot sits 3 mm off the model everywhere
    offset = tf.make_T(None, [0.003, -0.002, 0.001])
    real = lambda q: offset @ ur_kin.fk(q)  # noqa: E731
    T_target = real(q_ref) @ tf.make_T(None, [0.02, 0.0, 0.0])
    q, ok, _, _ = ur_kin.ik_relative(T_target, q_ref, real(q_ref))
    assert ok
    assert ur_kin.pose_error(T_target, real(q))[0] < 1e-4


# ------------------------------------------------------------------------- board-relative
def test_make_entry_round_trip(T_board, poses):
    p = poses['scan_full']
    T_tool0 = ur_kin.fk(p['joints_rad'])
    e = board_motion.make_entry(p['joints_rad'], T_tool0, 'x', T_board, 'test')
    assert e['frame'] == 'board'
    T_rel = tf.T_from_xyz_quat(e['board_rel']['xyz_m'], e['board_rel']['quat_xyzw'])
    assert ur_kin.pose_error(T_board @ T_rel, T_tool0)[0] < 1e-4


def test_named_pose_unmoved_board_gives_captured_joints(T_board, poses):
    e = poses['scan_full']
    assert e['frame'] == 'board'
    q, info = board_motion.solve_named(e, T_board, np.array(e['joints_rad']), adaptive=False)
    assert info['ok'] and info['board_shift_m'] < 1e-3
    np.testing.assert_allclose(q, e['joints_rad'], atol=2e-3)


@pytest.mark.parametrize('shift', [(0.05, 0.0, 0.0), (0.0, 0.04, 8.0), (-0.03, 0.03, -12.0)])
def test_named_pose_follows_the_board(T_board, poses, shift):
    e = poses['scan_full']
    T_new = moved(T_board, *shift)
    q, info = board_motion.solve_named(e, T_new, np.array(e['joints_rad']), adaptive=False)
    assert info['ok']
    # the measured pose at capture is the reference: predicted real tool0 = target
    T_ref = tf.T_from_xyz_quat(e['tool0_xyz_m'], e['tool0_quat_xyzw'])
    T_pred = T_ref @ tf.inv(ur_kin.fk(e['joints_rad'])) @ ur_kin.fk(q)
    rel_before = tf.inv(T_board) @ T_ref
    rel_after = tf.inv(T_new) @ T_pred
    pe, re = ur_kin.pose_error(rel_before, rel_after)
    assert pe < 0.001 and math.degrees(re) < 0.1


@pytest.mark.parametrize('shift', [(0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (0.0, 0.04, 8.0),
                                   (-0.03, 0.03, -12.0), (0.0, 0.08, 30.0)])
def test_adaptive_scan_pose_sees_all_tags_and_holes(board, T_board, poses, shift):
    from cc_tools import board_pose, scan_pose
    e = poses['scan_full']
    assert e.get('adaptive') is True
    T_new = moved(T_board, *shift)                       # raw registration
    Tc, _ = board_pose.correction()                      # callers pass the corrected pose
    T_corr = T_new @ Tc if Tc is not None else T_new
    q, info = board_motion.solve_named(e, T_corr, np.array(e['joints_rad']))
    assert info['ok'] and info['view']['ok']
    ce = _yaml('camera_extrinsics.yaml')
    T_tc = tf.T_from_xyz_quat(ce['translation_m'], ce['quaternion_xyzw'])
    cfg = _yaml('motion.yaml')['scan_pose']
    # camera pose the robot would reach, relative to the board the view was solved for (the
    # raw registration: no touch correction applied to T_new here, so it is that board)
    T_ref = tf.T_from_xyz_quat(e['tool0_xyz_m'], e['tool0_quat_xyzw'])
    T_tool0 = T_ref @ tf.inv(ur_kin.fk(e['joints_rad'])) @ ur_kin.fk(q)
    T_board_cam = tf.inv(T_new) @ T_tool0 @ T_tc
    uv, z = scan_pose.project(scan_pose.required_points(board), T_board_cam,
                              np.asarray(cfg['K'], float))
    assert scan_pose.margin(uv, z, cfg['image_size']) > cfg['margin_px'] - 3.0


def test_base_frame_pose_ignores_board(T_board, poses):
    e = dict(poses['scan_full'])
    e['frame'] = 'base'
    q, info = board_motion.solve_named(e, moved(T_board, 0.1), None)
    np.testing.assert_allclose(q, e['joints_rad'])


def test_hole_target_puts_tips_above_the_hole(board, T_board, poses):
    q0 = np.array(poses['scan_full']['joints_rad'])
    T_now = ur_kin.fk(q0)   # model == robot here
    for hole in (0, 60, 120, 22, 98):
        q, info = board_motion.hole_target(board, T_board, hole, 0.06, TIP, q0, T_now)
        assert info['ok'], hole
        tip_board = tf.inv(T_board) @ np.append(ur_kin.fk(q, TIP)[:3, 3], 1.0)
        np.testing.assert_allclose(tip_board[:3], board.hole_point(hole, 0.06), atol=1e-4)
        # tool points straight down the board normal
        z_tool = (T_board[:3, :3].T @ ur_kin.fk(q)[:3, :3])[:, 2]
        assert z_tool[2] < -0.9999
        # jaw on an allowed direction (mod 60)
        assert abs((info['jaw_yaw_board_deg'] + 30) % 60 - 30) < 1e-6


# ------------------------------------------------------------------------------ placement
def test_session1_placement_passes(board, T_board):
    r = reach.check(board, T_board, _yaml('placement.yaml')['placement_check'], TIP)
    assert r['ok'], r['message']
    assert r['near_margin_m'] == pytest.approx(0.033, abs=0.002)
    assert r['far_margin_m'] == pytest.approx(0.081, abs=0.002)   # r_max 0.89
    assert abs(r['yaw_err_deg']) < 0.5


def follow_slide_advice(T, msg):
    cm = float(re.search(r'Slide it (\d+) cm', msg).group(1))
    c = T[:3, 3]
    u = np.array([c[0], c[1], 0.0]) / math.hypot(c[0], c[1])   # radial, away from the base
    sign = 1.0 if 'away from the base' in msg else -1.0
    return moved(T, *(sign * cm / 100.0 * u[:2]))


@pytest.mark.parametrize('dy,word', [(-0.06, 'away from the base'), (-0.12, 'away from the base'),
                                     (0.10, 'toward the base'), (0.15, 'toward the base')])
def test_slide_advice_fixes_the_placement(board, T_board, dy, word):
    T = moved(T_board, dy=dy)  # base +y points at the board here
    r = reach.check(board, T, run_ik=False)
    assert not r['ok'] and word in r['message']
    r2 = reach.check(board, follow_slide_advice(T, r['message']))
    assert r2['ok'], r2['message']


def test_rotated_says_rotate(board, T_board):
    r = reach.check(board, moved(T_board, dyaw_deg=12), run_ik=False)
    assert not r['ok'] and 'Rotate it 12 deg clockwise' in r['message']
    r = reach.check(board, moved(T_board, dyaw_deg=-12), run_ik=False)
    assert 'counter-clockwise' in r['message']


def test_valley_symmetry(board, T_board):
    # a 60 deg turn shows another valley to the robot: same reach
    r = reach.check(board, moved(T_board, dyaw_deg=60), run_ik=False)
    assert r['ok'] and abs(r['yaw_err_deg']) < 0.5


def test_ik_check_catches_unreachable(board, T_board):
    # move the band limits out of the way: only IK can fail now
    cfg = {'r_min_m': 0.0, 'r_max_m': 5.0}
    r = reach.check(board, moved(T_board, dy=0.4), cfg)
    assert not r['ok'] and r['ik_failures']


# ------------------------------------------------------------------------- path / timing
def test_path_check(T_board, poses):
    q_hi = np.array(poses['scan_full']['joints_rad'])
    q_home = np.array(poses['home_position']['joints_rad'])
    ok, min_tip, min_arm, _ = board_motion.path_check(q_hi, q_home, T_board, TIP, 0.04, 0.08)
    assert ok and min_tip > 0.3
    # a target with the fingertips 1 cm UNDER the board plane must fail
    T = ur_kin.fk(q_hi, TIP)
    T[:3, 3] = (T_board @ np.array([0.0, 0.0, -0.01, 1.0]))[:3]
    q_low, ok_ik, _, _ = ur_kin.ik(T, q_hi, TIP)
    assert ok_ik
    ok, min_tip, _, at = board_motion.path_check(q_hi, q_low, T_board, TIP, 0.04, 0.08)
    assert not ok and min_tip < 0 and at == pytest.approx(1.0)


def test_joint_move_duration():
    q0 = np.zeros(6)
    q1 = np.array([1.0, 0, 0, 0, 0, 0])
    # speed-limited: 1.875 * 1 / 0.8
    assert board_motion.joint_move_duration(q0, q1, 0.8, 100.0, 0.5) == pytest.approx(2.34375)
    # acceleration-limited: sqrt(5.774 * 1 / 1.5)
    assert board_motion.joint_move_duration(q0, q1, 100.0, 1.5, 0.5) == pytest.approx(
        math.sqrt(5.774 / 1.5))
    assert board_motion.joint_move_duration(q0, q0, 0.8, 1.5, 1.0) == 1.0


def test_plan_path_goes_over_when_the_direct_path_sags(board, T_board, poses):
    q0 = np.array(poses['scan_full']['joints_rad'])
    qa, _ = board_motion.hole_target(board, T_board, 120, 0.06, TIP, q0, ur_kin.fk(q0))
    qb, _ = board_motion.hole_target(board, T_board, 98, 0.06, TIP, qa, ur_kin.fk(qa))
    direct = board_motion.path_check(qa, qb, T_board, TIP, 0.04, 0.08)
    assert not direct[0]                       # the joint-space line dips into the balls
    pts, texts = board_motion.plan_path(qa, qb, T_board, TIP, {}, 0.12)
    assert pts is not None and len(pts) == 3
    assert board_motion.tip_height(pts[0], T_board, TIP) == pytest.approx(0.12, abs=1e-4)
    assert board_motion.tip_height(pts[1], T_board, TIP) == pytest.approx(0.12, abs=1e-4)
    np.testing.assert_allclose(pts[-1], qb)
    # short hops stay direct
    qc, _ = board_motion.hole_target(board, T_board, 0, 0.06, TIP, qa, ur_kin.fk(qa))
    pts, _ = board_motion.plan_path(qa, qc, T_board, TIP, {}, 0.12)
    assert pts is not None


def test_fk_jacobian_matches_fk_and_jacobian():
    import numpy as np

    from cc_tools import ur_kin
    rng = np.random.default_rng(3)
    for _ in range(50):
        q = rng.uniform(-3, 3, 6)
        for tip in (0.0, 0.18):
            T, J = ur_kin.fk_jacobian(q, tip)
            assert np.allclose(T, ur_kin.fk(q, tip), atol=1e-12)
            assert np.allclose(J, ur_kin.jacobian(q, tip), atol=1e-12)
