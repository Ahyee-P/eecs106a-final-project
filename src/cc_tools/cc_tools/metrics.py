"""Precision-segment metrics, computed the same way for the MPC and the baseline (pure numpy).

Input: a recorded segment (times, joint positions) plus the board pose, the hole and the
fingertip offset. The TCP is computed with the kinematic model and the model correction C
(real = C * model, from the measured tool0 pose at the segment start), expressed in the board
frame. Output matches cc_interfaces/SegmentMetrics.
"""

import numpy as np

from cc_tools import ur_kin


def tcp_in_board(qs, T_base_board, tip, C=None):
    """(N, 3) fingertip positions in the board frame for joint samples qs (N, 6)."""
    Tinv = np.linalg.inv(T_base_board)
    C = np.eye(4) if C is None else C
    out = np.empty((len(qs), 3))
    for i, q in enumerate(qs):
        p = (C @ ur_kin.fk(q, tip))[:, 3]
        out[i] = (Tinv @ p)[:3]
    return out


def _derivative(t, x, n):
    """n-th derivative by repeated finite differences on a ~uniform grid (light smoothing)."""
    for _ in range(n):
        if len(t) < 3:
            return np.zeros((0,) + x.shape[1:])
        dt = np.diff(t)
        dt[dt <= 0] = np.nan
        x = np.diff(x, axis=0) / dt[:, None]
        t = 0.5 * (t[1:] + t[:-1])
        if len(x) >= 5:          # 5-sample moving average: 500 Hz joint data is noisy
            k = np.ones(5) / 5.0
            x = np.column_stack([np.convolve(x[:, j], k, mode='same') for j in range(x.shape[1])])
        x = np.nan_to_num(x)
    return x


def corridor_radius(z, r_corridor, z_engage=None, slope=0.0):
    """Allowed lateral deviation at fingertip height z: r_corridor below z_engage (fingers
    around the ball), widening by `slope` per metre above it (nothing to hit up there)."""
    z = np.asarray(z, float)
    if z_engage is None:
        return np.full_like(z, r_corridor)
    return r_corridor + slope * np.maximum(z - z_engage, 0.0)


def segment_metrics(ts, qs, T_base_board, hole_xy, tip, r_corridor, goal_tip_z, C=None,
                    segment='', controller='', hole_id=0, solver=None, z_engage=None,
                    funnel_slope=0.0):
    """Dict with the SegmentMetrics fields.

    hole_xy: hole axis (board frame); goal_tip_z: the segment's target fingertip height.
    corridor_violations counts samples outside corridor_radius(z) (z_engage None = cylinder).
    solver: optional dict with solve_times_ms (list), deadline_misses, slack_active_steps.
    """
    ts = np.asarray(ts, float)
    qs = np.asarray(qs, float)
    m = {'segment': segment, 'controller': controller, 'hole_id': int(hole_id),
         'duration_s': 0.0, 'max_lateral_deviation_m': 0.0, 'max_lateral_below_engage_m': 0.0,
         'corridor_violations': 0,
         'min_tip_height_m': float('nan'), 'final_position_error_m': float('nan'),
         'peak_tcp_accel_mps2': 0.0, 'peak_tcp_jerk_mps3': 0.0, 'solver_calls': 0,
         'solve_time_mean_ms': 0.0, 'solve_time_max_ms': 0.0, 'deadline_misses': 0,
         'slack_active_steps': 0}
    if len(ts) == 0:
        return m
    P = tcp_in_board(qs, T_base_board, tip, C)
    lat = np.hypot(P[:, 0] - hole_xy[0], P[:, 1] - hole_xy[1])
    m['duration_s'] = float(ts[-1] - ts[0])
    m['max_lateral_deviation_m'] = float(lat.max())
    r_allowed = corridor_radius(P[:, 2], r_corridor, z_engage, funnel_slope)
    m['corridor_violations'] = int(np.sum(lat > r_allowed))
    m['max_lateral_below_engage_m'] = float(lat[P[:, 2] <= z_engage].max()) if (
        z_engage is not None and np.any(P[:, 2] <= z_engage)) else float(lat.max())
    m['min_tip_height_m'] = float(P[:, 2].min())
    goal = np.array([hole_xy[0], hole_xy[1], goal_tip_z])
    m['final_position_error_m'] = float(np.linalg.norm(P[-1] - goal))
    a = _derivative(ts, P, 2)
    j = _derivative(ts, P, 3)
    m['peak_tcp_accel_mps2'] = float(np.linalg.norm(a, axis=1).max()) if len(a) else 0.0
    m['peak_tcp_jerk_mps3'] = float(np.linalg.norm(j, axis=1).max()) if len(j) else 0.0
    if solver:
        st = list(solver.get('solve_times_ms') or [])
        m['solver_calls'] = len(st)
        m['solve_time_mean_ms'] = float(np.mean(st)) if st else 0.0
        m['solve_time_max_ms'] = float(np.max(st)) if st else 0.0
        m['deadline_misses'] = int(solver.get('deadline_misses', 0))
        m['slack_active_steps'] = int(solver.get('slack_active_steps', 0))
    m['lateral_series_m'] = lat
    m['tip_z_series_m'] = P[:, 2]
    return m


def fill_msg(msg, m):
    """Copy a metrics dict into a cc_interfaces/SegmentMetrics message."""
    for k in ('segment', 'controller'):
        setattr(msg, k, str(m[k]))
    msg.hole_id = int(m['hole_id'])
    for k in ('duration_s', 'max_lateral_deviation_m', 'min_tip_height_m',
              'final_position_error_m', 'peak_tcp_accel_mps2', 'peak_tcp_jerk_mps3',
              'solve_time_mean_ms', 'solve_time_max_ms'):
        v = float(m[k])
        setattr(msg, k, v if np.isfinite(v) else 0.0)
    for k in ('corridor_violations', 'solver_calls', 'deadline_misses', 'slack_active_steps'):
        setattr(msg, k, int(m[k]))
    return msg


def summary_row(m):
    """Plain dict for JSON logs (no arrays)."""
    return {k: (float(v) if isinstance(v, (float, np.floating)) else v)
            for k, v in m.items() if not k.endswith('_series_m')}
