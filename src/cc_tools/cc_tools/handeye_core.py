"""Eye-in-hand calibration with one static fiducial (pure numpy; scipy optional).

Unknowns
    X = T_tool_cam   camera (colour optical frame) pose in the tool frame  <- what we want
    Y = T_base_tag   tag pose in the robot base frame (static, nuisance)
Data per sample i
    A_i = T_base_tool (robot FK / TF),  B_i = T_cam_tag (solvePnP on the tag),
    corners_px_i (4x2 detected corners), plus intrinsics K, dist.
Model
    T_base_tool_i @ X @ T_cam_tag_i = Y   for every i.

Solve: Park & Martin closed form for AX = XB over all sample pairs, then (if scipy is
available) refine X and Y jointly by minimising the corner reprojection error, which weights
each sample by how well the tag was actually seen instead of trusting PnP depth.
"""

import itertools

import numpy as np

from cc_tools import transforms as tf


def tag_object_points(marker_length):
    """ArUco corner order (TL, TR, BR, BL) in the tag frame (x right, y up, z out)."""
    h = marker_length / 2.0
    return np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])


def project(points_cam, K, dist=None):
    """Pinhole + plumb_bob (k1, k2, p1, p2, k3) projection of Nx3 camera-frame points."""
    P = np.asarray(points_cam, dtype=float)
    x = P[:, 0] / P[:, 2]
    y = P[:, 1] / P[:, 2]
    if dist is not None and len(dist) >= 4 and np.any(np.abs(dist) > 0):
        d = list(dist) + [0.0] * (5 - len(dist))
        k1, k2, p1, p2, k3 = d[:5]
        r2 = x * x + y * y
        radial = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
        xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
        yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
        x, y = xd, yd
    u = K[0, 0] * x + K[0, 1] * y + K[0, 2]
    v = K[1, 1] * y + K[1, 2]
    return np.stack([u, v], axis=1)


def park_martin(T_base_tool, T_cam_tag, min_pair_angle_deg=5.0):
    """Closed-form AX = XB. Returns X = T_tool_cam."""
    n = len(T_base_tool)
    if n < 3:
        raise ValueError('need at least 3 samples')
    As, Bs = [], []
    for i, j in itertools.combinations(range(n), 2):
        A = tf.inv(T_base_tool[j]) @ T_base_tool[i]
        B = T_cam_tag[j] @ tf.inv(T_cam_tag[i])
        if tf.rotation_angle_deg(A[:3, :3]) < min_pair_angle_deg:
            continue
        As.append(A)
        Bs.append(B)
    if len(As) < 2:
        raise ValueError('not enough rotation between samples (tilt the wrist more)')
    M = np.zeros((3, 3))
    for A, B in zip(As, Bs):
        M += np.outer(tf.so3_log(B[:3, :3]), tf.so3_log(A[:3, :3]))
    # R = (M^T M)^(-1/2) M^T, computed robustly via SVD as the closest rotation to M^T
    R = tf.project_to_so3(M.T)
    C = np.vstack([A[:3, :3] - np.eye(3) for A in As])
    d = np.concatenate([R @ B[:3, 3] - A[:3, 3] for A, B in zip(As, Bs)])
    t, *_ = np.linalg.lstsq(C, d, rcond=None)
    return tf.make_T(R, t)


def estimate_Y(T_base_tool, T_cam_tag, X):
    """Average T_base_tag implied by X over all samples (chordal mean rotation)."""
    Ys = [A @ X @ B for A, B in zip(T_base_tool, T_cam_tag)]
    R = tf.project_to_so3(sum(Y[:3, :3] for Y in Ys))
    t = np.mean([Y[:3, 3] for Y in Ys], axis=0)
    return tf.make_T(R, t)


def consistency(T_base_tool, T_cam_tag, X):
    """Spread of the implied tag pose in the base frame (should be ~0 for a perfect X)."""
    Ys = [A @ X @ B for A, B in zip(T_base_tool, T_cam_tag)]
    Ym = estimate_Y(T_base_tool, T_cam_tag, X)
    pos_err = np.array([np.linalg.norm(Y[:3, 3] - Ym[:3, 3]) for Y in Ys])
    rot_err = np.array([tf.rotation_angle_deg(Ym[:3, :3].T @ Y[:3, :3]) for Y in Ys])
    return {
        'pos_err_mm': pos_err * 1000.0,
        'rot_err_deg': rot_err,
        'pos_rms_mm': float(np.sqrt(np.mean(pos_err ** 2)) * 1000.0),
        'pos_max_mm': float(pos_err.max() * 1000.0),
        'rot_rms_deg': float(np.sqrt(np.mean(rot_err ** 2))),
        'rot_max_deg': float(rot_err.max()),
    }


def reprojection_errors(T_base_tool, corners_px, K, dist, marker_length, X, Y):
    """Per-sample RMS corner reprojection error (px) of the model A X B = Y."""
    obj = tag_object_points(marker_length)
    out = []
    for A, c in zip(T_base_tool, corners_px):
        T_cam_tag = tf.inv(X) @ tf.inv(A) @ Y
        p = (T_cam_tag[:3, :3] @ obj.T).T + T_cam_tag[:3, 3]
        e = project(p, K, dist) - np.asarray(c, dtype=float)
        out.append(float(np.sqrt(np.mean(np.sum(e * e, axis=1)))))
    return np.array(out)


def _pack(X, Y):
    return np.concatenate([tf.so3_log(X[:3, :3]), X[:3, 3], tf.so3_log(Y[:3, :3]), Y[:3, 3]])


def _unpack(p):
    X = tf.make_T(tf.so3_exp(p[0:3]), p[3:6])
    Y = tf.make_T(tf.so3_exp(p[6:9]), p[9:12])
    return X, Y


def refine_reprojection(T_base_tool, corners_px, K, dist, marker_length, X0, Y0):
    """Jointly refine X and Y on corner reprojection error. Needs scipy; else returns input."""
    try:
        from scipy.optimize import least_squares
    except ImportError:  # pragma: no cover
        return X0, Y0, False
    obj = tag_object_points(marker_length)
    corners = [np.asarray(c, dtype=float) for c in corners_px]

    def resid(p):
        X, Y = _unpack(p)
        Xi = tf.inv(X)
        r = []
        for A, c in zip(T_base_tool, corners):
            T = Xi @ tf.inv(A) @ Y
            pc = (T[:3, :3] @ obj.T).T + T[:3, 3]
            if np.any(pc[:, 2] <= 1e-3):
                r.append(np.full(8, 1e3))
                continue
            r.append((project(pc, K, dist) - c).ravel())
        return np.concatenate(r)

    sol = least_squares(resid, _pack(X0, Y0), method='trf', x_scale='jac', loss='soft_l1',
                        f_scale=2.0, max_nfev=2000)
    X, Y = _unpack(sol.x)
    return X, Y, bool(sol.success)


def motion_diversity(T_base_tool):
    """How well the sample set excites the calibration.

    Returns the largest pairwise tool rotation (deg) and the smallest-to-largest eigenvalue
    ratio of the spread of relative rotation axes (0 = all rotations about one axis = bad).
    """
    axes, max_ang = [], 0.0
    for i, j in itertools.combinations(range(len(T_base_tool)), 2):
        w = tf.so3_log((tf.inv(T_base_tool[j]) @ T_base_tool[i])[:3, :3])
        a = np.linalg.norm(w)
        max_ang = max(max_ang, float(np.degrees(a)))
        if a > np.radians(5.0):
            axes.append(w / a)
    if len(axes) < 2:
        return max_ang, 0.0
    S = sum(np.outer(v, v) for v in axes) / len(axes)
    ev = np.sort(np.linalg.eigvalsh(S))
    return max_ang, float(ev[1] / ev[2]) if ev[2] > 0 else 0.0


def calibrate(samples, K, dist, marker_length, refine=True, outlier_factor=3.0):
    """Full pipeline. samples: list of dicts with T_base_tool, T_cam_tag, corners_px.

    Returns a dict with X (T_tool_cam), Y (T_base_tag), metrics and the kept sample indices.
    """
    K = np.asarray(K, dtype=float).reshape(3, 3)
    dist = None if dist is None else np.asarray(dist, dtype=float).ravel()
    keep = list(range(len(samples)))
    dropped = []
    for _ in range(3):
        A = [np.asarray(samples[i]['T_base_tool']) for i in keep]
        B = [np.asarray(samples[i]['T_cam_tag']) for i in keep]
        C = [np.asarray(samples[i]['corners_px']) for i in keep]
        X = park_martin(A, B)
        Y = estimate_Y(A, B, X)
        refined = False
        if refine:
            X, Y, refined = refine_reprojection(A, C, K, dist, marker_length, X, Y)
        rep = reprojection_errors(A, C, K, dist, marker_length, X, Y)
        med = float(np.median(rep))
        bad = [keep[k] for k, e in enumerate(rep) if e > max(outlier_factor * med, 2.0)]
        if not bad or len(keep) - len(bad) < 6:
            break
        dropped.extend(bad)
        keep = [i for i in keep if i not in bad]
    cons = consistency(A, B, X)
    max_ang, axis_ratio = motion_diversity(A)
    return {
        'X': X, 'Y': Y, 'refined': refined, 'kept': keep, 'dropped': dropped,
        'reproj_rms_px': float(np.sqrt(np.mean(rep ** 2))), 'reproj_max_px': float(rep.max()),
        'reproj_per_sample_px': rep, 'consistency': cons,
        'max_pair_rotation_deg': max_ang, 'rotation_axis_spread': axis_ratio,
    }
