"""UR7e kinematics (pure numpy, no ROS): forward kinematics, Jacobian and numerical IK.

Product-of-exponentials model from the lab URDF (prevLabs/lab3 ur7e_flattened.urdf), taken
from tools/placement_analysis/kin.py. Checked against the TF tool0 poses stored in
named_poses.yaml (tests: within ~1 mm).

The model has no per-robot factory calibration. Callers that need mm accuracy should move
*relative to a measured pose* (see `ik_relative`), which cancels most of the model error.
Frames: base_link -> tool0 (the flange). The fingertip TCP is `tip` metres along tool0 +z.
"""

import numpy as np

JOINT_NAMES = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
               'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
# Joint limits (rad). The elbow is +-pi on the UR e-Series; the others turn +-2 pi.
LOWER = np.array([-2 * np.pi, -2 * np.pi, -np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi])
UPPER = -LOWER

_W = np.array([[0, 0, 1], [0, 1, 0], [0, 1, 0], [0, 1, 0], [0, 0, -1], [0, 1, 0]], float)
_Q = np.array([[0, 0, 0.1625], [0, 0, 0.1625], [0.425, 0, 0.1625], [0.817, 0.1333, 0.1625],
               [0.817, 0.1333, 0.06285], [0.817, 0.233, 0.06285]], float)
_V = np.array([-np.cross(w, q) for w, q in zip(_W, _Q)])
_G0 = np.eye(4)
_G0[:3, :3] = [[-1, 0, 0], [0, 0, 1], [0, 1, 0]]
_G0[:3, 3] = [0.817, 0.233, 0.06285]


def hat(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def _exp(i, theta):
    """exp(xi_i theta) for the revolute joint i (unit axis)."""
    w, v = _W[i], _V[i]
    K = hat(w)
    s, c = np.sin(theta), np.cos(theta)
    R = np.eye(3) + s * K + (1 - c) * K @ K
    p = (np.eye(3) - R) @ np.cross(w, v) + np.outer(w, w) @ v * theta
    g = np.eye(4)
    g[:3, :3], g[:3, 3] = R, p
    return g


def fk(q, tip=0.0):
    """Pose of tool0 (tip=0) or of a point `tip` m along tool0 z, in base_link, as 4x4."""
    g = np.eye(4)
    for i, t in enumerate(q):
        g = g @ _exp(i, float(t))
    g = g @ _G0
    if tip:
        g = g.copy()
        g[:3, 3] += g[:3, 2] * tip
    return g


def chain_points(q, tip=0.0):
    """Positions (base_link) of the joint axes 2..6 origins, tool0 and the tip: (7, 3).

    Used to check that a path keeps the arm above the board / table.
    """
    pts = []
    g = np.eye(4)
    for i, t in enumerate(q):
        g = g @ _exp(i, float(t))
        if i >= 1:
            pts.append((g @ np.append(_Q[i], 1.0))[:3])
    gt = g @ _G0
    pts.append(gt[:3, 3])
    pts.append(gt[:3, 3] + gt[:3, 2] * tip)
    return np.array(pts)


def jacobian(q, tip=0.0):
    """Geometric Jacobian (6x6) of the TCP: rows [v_point; omega] in base_link."""
    J = np.zeros((6, 6))
    g = np.eye(4)
    for i, t in enumerate(q):
        R, p = g[:3, :3], g[:3, 3]
        w = R @ _W[i]
        v = R @ _V[i] + np.cross(p, w)
        J[:3, i], J[3:, i] = v, w
        g = g @ _exp(i, float(t))
    p_tcp = fk(q, tip)[:3, 3]
    J[:3] += np.cross(J[3:].T, p_tcp).T   # spatial velocity -> velocity of the TCP point
    return J


_K = np.array([hat(w) for w in _W])
_KK = np.array([k @ k for k in _K])
_WWV = np.array([np.outer(w, w) @ v for w, v in zip(_W, _V)])
_WXV = np.array([np.cross(w, v) for w, v in zip(_W, _V)])
_I3 = np.eye(3)


def fk_jacobian(q, tip=0.0):
    """(fk(q, tip), jacobian(q, tip)) in one pass, for the real-time MPC (~4x faster than
    calling both: precomputed twists, no np.cross / np.outer per joint)."""
    J = np.zeros((6, 6))
    g = np.eye(4)
    for i in range(6):
        R, p = g[:3, :3], g[:3, 3]
        w = R @ _W[i]
        J[3:, i] = w
        J[:3, i] = R @ _V[i] + (p[1] * w[2] - p[2] * w[1], p[2] * w[0] - p[0] * w[2],
                                p[0] * w[1] - p[1] * w[0])
        t = float(q[i])
        s, c = np.sin(t), np.cos(t)
        Ri = _I3 + s * _K[i] + (1 - c) * _KK[i]
        e = np.eye(4)
        e[:3, :3] = Ri
        e[:3, 3] = (_I3 - Ri) @ _WXV[i] + _WWV[i] * t
        g = g @ e
    g = g @ _G0
    if tip:
        g[:3, 3] += g[:3, 2] * tip
    pt = g[:3, 3]
    w = J[3:]
    J[:3] += np.array([w[1] * pt[2] - w[2] * pt[1], w[2] * pt[0] - w[0] * pt[2],
                       w[0] * pt[1] - w[1] * pt[0]])
    return g, J


def rot_log(R):
    """Rotation vector of R (axis * angle)."""
    c = np.clip((np.trace(R) - 1) / 2, -1.0, 1.0)
    a = np.arccos(c)
    if a < 1e-9:
        return np.zeros(3)
    if np.pi - a < 1e-6:
        w = np.sqrt(np.maximum((np.diag(R) + 1) / 2, 0))
        k = int(np.argmax(w))
        w[k] = abs(w[k])
        for j in range(3):
            if j != k:
                w[j] = np.copysign(w[j], R[k, j] + R[j, k])
        return w / np.linalg.norm(w) * a
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0],
                                           R[1, 0] - R[0, 1]])


def pose_error(T_target, T):
    """(position error m, rotation error rad) between two 4x4 poses."""
    return (float(np.linalg.norm(T_target[:3, 3] - T[:3, 3])),
            float(np.linalg.norm(rot_log(T_target[:3, :3] @ T[:3, :3].T))))


def wrap_near(q, seed):
    """Add multiples of 2 pi so each joint is as close to the seed as the limits allow."""
    q = np.array(q, dtype=float)
    for i in range(6):
        k = np.round((seed[i] - q[i]) / (2 * np.pi))
        cand = q[i] + 2 * np.pi * k
        if LOWER[i] <= cand <= UPPER[i]:
            q[i] = cand
    return q


def within_limits(q):
    return bool(np.all(q >= LOWER - 1e-9) and np.all(q <= UPPER + 1e-9))


def ik(T_target, seed, tip=0.0, tol_pos=1e-5, tol_rot=1e-4, max_iter=200):
    """Damped-least-squares IK for the TCP pose T_target, starting from `seed`.

    Stays on the seed's branch (shoulder/elbow/wrist configuration), which is what we want
    when moving relative to a known pose. Returns (q, ok, pos_err_m, rot_err_rad).
    """
    q = np.array(seed, dtype=float)
    lam = 1e-3
    for _ in range(max_iter):
        T = fk(q, tip)
        e = np.hstack([T_target[:3, 3] - T[:3, 3], rot_log(T_target[:3, :3] @ T[:3, :3].T)])
        if np.linalg.norm(e[:3]) < tol_pos and np.linalg.norm(e[3:]) < tol_rot:
            break
        J = jacobian(q, tip)
        step = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        n = np.linalg.norm(step)
        if n > 0.3:   # keep steps small so we do not jump branches
            step *= 0.3 / n
        q = q + step
    q = wrap_near(q, seed)
    pe, re = pose_error(T_target, fk(q, tip))
    ok = pe < max(tol_pos * 10, 1e-4) and re < max(tol_rot * 10, 1e-3) and within_limits(q)
    return q, ok, pe, re


def ik_relative(T_target, q_ref, T_ref_measured, tip=0.0, **kw):
    """IK that cancels the model error at a reference pose.

    q_ref is a configuration whose real TCP pose T_ref_measured is known (e.g. from TF when it
    was captured). The model's error there is assumed to stay the same nearby, so we solve
    for the model pose  fk(q_ref) * (T_ref_measured^-1 * T_target).
    """
    T_model = fk(q_ref, tip) @ np.linalg.inv(T_ref_measured) @ T_target
    return ik(T_model, q_ref, tip, **kw)


def sigma_min(q, tip=0.0):
    """Smallest singular value of the TCP Jacobian (manipulability measure)."""
    return float(np.linalg.svd(jacobian(q, tip), compute_uv=False).min())


def tool_down(p, yaw):
    """4x4 pose with z pointing straight down (-z of the frame p is given in), x at `yaw`."""
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, s, 0], [s, -c, 0], [0, 0, -1.0]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, p
    return T
