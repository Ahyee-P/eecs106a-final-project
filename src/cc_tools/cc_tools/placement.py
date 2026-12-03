"""Board placement from touched holes (pure numpy).

The fingertip is touched onto known holes; we fit the planar rigid transform
base_link -> board (yaw about vertical + translation), assuming the table is level.
This is a coarse prior for registration and the Phase 3 touch-off reference, not a
replacement for camera registration.
"""

import numpy as np

from cc_tools import transforms as tf


def fit_planar_rigid(board_xy, base_xyz, touch_height_in_board=0.0):
    """Least-squares 2-D rigid fit (Kabsch).

    board_xy: Nx2 hole centres in the board frame.
    base_xyz: Nx3 measured fingertip positions in base_link.
    touch_height_in_board: board-frame z of the touched surface (e.g. insert lip top).
    Returns dict(T_base_board, yaw_deg, residuals_mm, rms_mm, z_spread_mm).
    """
    P = np.asarray(board_xy, dtype=float).reshape(-1, 2)
    Q = np.asarray(base_xyz, dtype=float).reshape(-1, 3)
    if len(P) != len(Q) or len(P) < 2:
        raise ValueError('need >= 2 matching points')
    pc, qc = P.mean(axis=0), Q[:, :2].mean(axis=0)
    H = (P - pc).T @ (Q[:, :2] - qc)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R2 = Vt.T @ D @ U.T
    t2 = qc - R2 @ pc
    yaw = float(np.arctan2(R2[1, 0], R2[0, 0]))
    z_board = float(Q[:, 2].mean() - touch_height_in_board)
    pred = (R2 @ P.T).T + t2
    res = np.linalg.norm(pred - Q[:, :2], axis=1)
    T = tf.make_T(tf.rot_z(yaw), [t2[0], t2[1], z_board])
    return {
        'T_base_board': T,
        'yaw_deg': float(np.degrees(yaw)),
        'residuals_mm': res * 1000.0,
        'rms_mm': float(np.sqrt(np.mean(res ** 2)) * 1000.0),
        'z_spread_mm': float((Q[:, 2].max() - Q[:, 2].min()) * 1000.0),
    }


def tip_position(T_base_tool, flange_to_tip):
    """Fingertip point: on the tool z axis, flange_to_tip from tool0."""
    return (np.asarray(T_base_tool) @ np.array([0.0, 0.0, float(flange_to_tip), 1.0]))[:3]


def hole_radius_from_base(T_base_board, board_xy):
    """Horizontal distance of each board point from the robot base axis (reach check)."""
    P = np.asarray(board_xy, dtype=float).reshape(-1, 2)
    pts = (T_base_board[:2, :2] @ P.T).T + T_base_board[:2, 3]
    return np.hypot(pts[:, 0], pts[:, 1])
