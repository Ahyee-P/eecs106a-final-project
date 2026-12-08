"""Adaptive scan pose: put the wrist camera where it sees all three tags and every hole.

Pure numpy (no ROS). Used by board_motion.solve_named for named poses with `adaptive: true`
(scan_full), so the scan pose follows the board wherever it is placed.

The camera ORIENTATION relative to the board is kept from the captured pose (known reachable,
tags readable, no wrist flip); only its POSITION is solved:
  1. Points that must be in the image: every hole at ball-top height (plus a ball radius around
     it) and the four corners of every tag.
  2. Move the camera along its optical axis to the lowest distance at which all of them
     project inside the image with `margin_px` to spare, re-centring the projected box on the
     principal point at each step (camera frame x/y shift).
  3. Optionally add `extra_distance_m` (a little slack for registration error).
Returns the tool0 pose in the board frame, plus how much image margin is left.
"""

import numpy as np

from cc_tools import transforms as tf

DEFAULTS = {'image_size': [1280, 720],
            'K': [[916.31, 0.0, 632.66], [0.0, 916.63, 372.04], [0.0, 0.0, 1.0]],
            'margin_px': 40.0,
            'extra_distance_m': 0.0,
            'min_distance_m': 0.45,
            'max_distance_m': 1.10}


def required_points(board):
    """Board-frame points that must be visible: hole caps (ball top +- ball radius) and tags."""
    h = board.heights
    r = float(h['ball_top'] - h['ball_rest_centre'])
    z = float(h['ball_top'])
    pts = []
    for i in range(board.num_holes):
        x, y = board.hole_xy(i)
        for dx, dy in ((0, 0), (r, 0), (-r, 0), (0, r), (0, -r)):
            pts.append((x + dx, y + dy, z))
    for t in board.tags.values():
        pts.extend(np.asarray(t['corners'], float).reshape(4, 3).tolist())
    return np.asarray(pts, float)


def project(P_board, T_board_cam, K):
    """Pixel coordinates (N, 2) and depths (N,) of board points seen from T_board_cam."""
    T_cb = tf.inv(T_board_cam)
    Pc = (T_cb[:3, :3] @ P_board.T).T + T_cb[:3, 3]
    z = Pc[:, 2]
    uv = np.stack([K[0, 0] * Pc[:, 0] / z + K[0, 2], K[1, 1] * Pc[:, 1] / z + K[1, 2]], 1)
    return uv, z


def margin(uv, z, size):
    """Smallest distance (px) of any point to the image border (< 0: outside)."""
    if np.any(z <= 0.05):
        return -1e9
    w, h = size
    return float(min(uv[:, 0].min(), uv[:, 1].min(), w - uv[:, 0].max(), h - uv[:, 1].max()))


def solve(board, R_board_cam, cfg=None, points=None):
    """Camera pose (board frame) with orientation R_board_cam that sees all `points`.

    Returns (T_board_cam, info): info has ok, distance_m (camera to the board centre along the
    optical axis), margin_px.
    """
    c = dict(DEFAULTS)
    c.update(cfg or {})
    K = np.asarray(c['K'], float)
    size = c['image_size']
    P = required_points(board) if points is None else np.asarray(points, float)
    target = 0.5 * (P.min(axis=0) + P.max(axis=0))       # board-frame centre of the points
    target[2] = float(board.heights['ball_top'])
    zc = R_board_cam[:, 2]                                # optical axis in the board frame

    def pose_at(d, shift_c):
        T = np.eye(4)
        T[:3, :3] = R_board_cam
        T[:3, 3] = target - d * zc + R_board_cam @ np.array([shift_c[0], shift_c[1], 0.0])
        return T

    def fit(d):
        """Centre the projected box on the principal point at distance d; returns (T, margin)."""
        shift = np.zeros(2)
        for _ in range(6):
            T = pose_at(d, shift)
            uv, z = project(P, T, K)
            if np.any(z <= 0.05):
                return T, -1e9
            du = 0.5 * (uv[:, 0].min() + uv[:, 0].max()) - K[0, 2]
            dv = 0.5 * (uv[:, 1].min() + uv[:, 1].max()) - K[1, 2]
            shift += np.array([du / K[0, 0], dv / K[1, 1]]) * float(np.median(z))
            if abs(du) < 0.5 and abs(dv) < 0.5:
                break
        T = pose_at(d, shift)
        uv, z = project(P, T, K)
        return T, margin(uv, z, size)

    lo, hi = float(c['min_distance_m']), float(c['max_distance_m'])
    T_hi, m_hi = fit(hi)
    if m_hi < c['margin_px']:
        return T_hi, {'ok': False, 'distance_m': hi, 'margin_px': m_hi,
                      'reason': f'the board does not fit in the image even {hi:.2f} m away'}
    T_lo, m_lo = fit(lo)
    if m_lo < c['margin_px']:
        for _ in range(30):                                # bisection on the distance
            mid = 0.5 * (lo + hi)
            if fit(mid)[1] >= c['margin_px']:
                hi = mid
            else:
                lo = mid
        d = hi
    else:
        d = lo
    d += float(c['extra_distance_m'])
    T, m = fit(d)
    return T, {'ok': True, 'distance_m': d, 'margin_px': m}


def tool0_in_board(board, T_board_tool0_ref, T_tool0_cam, cfg=None):
    """Adaptive tool0 pose (board frame) from the captured reference pose and the camera mount."""
    R = (T_board_tool0_ref @ T_tool0_cam)[:3, :3]
    T_board_cam, info = solve(board, R, cfg)
    info['T_board_cam'] = T_board_cam
    return T_board_cam @ tf.inv(T_tool0_cam), info
