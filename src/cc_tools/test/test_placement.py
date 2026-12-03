import numpy as np

from cc_tools import placement
from cc_tools import transforms as tf


def test_planar_fit_recovers_pose(board):
    yaw = np.radians(-87.0)
    T = tf.make_T(tf.rot_z(yaw), [0.49, -0.02, -0.01])
    ids = [60, 64, 56, 0, 120]
    lip = board.heights['lip_top']
    pts = np.array([(T @ np.r_[board.xy[i], lip, 1.0])[:3] for i in ids])
    rng = np.random.default_rng(0)
    noisy = pts + rng.normal(0, 0.001, pts.shape)
    fit = placement.fit_planar_rigid(board.xy[ids], noisy, lip)
    assert abs(fit['yaw_deg'] - np.degrees(yaw)) < 0.5
    assert np.linalg.norm(fit['T_base_board'][:3, 3] - T[:3, 3]) < 0.003
    assert fit['rms_mm'] < 3.0


def test_tip_position_along_tool_z():
    T = tf.make_T(tf.so3_exp([np.pi, 0, 0]), [0.5, 0.1, 0.3])  # tool pointing down
    assert np.allclose(placement.tip_position(T, 0.16), [0.5, 0.1, 0.14])


def test_planned_placement_reach(board):
    # architecture.md section 7: +x away from the base, centre 0.49 m out -> 0.263..0.787 m
    T = tf.make_T(None, [0.49, 0.0, 0.0])
    rho = placement.hole_radius_from_base(T, board.xy)
    assert abs(rho.min() - 0.263) < 0.002 and abs(rho.max() - 0.787) < 0.002
