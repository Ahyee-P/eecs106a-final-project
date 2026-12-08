"""Board registration from the three ArUco tags (pure numpy + OpenCV, no ROS).

Pipeline for one colour image:
    detect tags -> match ids to the known tag corners in board_geometry.yaml
    -> ONE rigid fit (PnP) of the board frame to every detected corner of every tag
    -> T_cam_board, corner reprojection RMS, confidence.
Then, with T_base_cam from TF (or FK + hand-eye):
    T_base_board = T_base_cam @ T_cam_board
and several frames of a static board are fused (median-gated mean).

Why one joint fit: the tags are 0.46 m apart, so the fitted rotation is constrained by the
whole board instead of a 60 mm square. A single tag's orientation is ~10x noisier (and suffers
from the planar flip ambiguity), and averaging three noisy per-tag poses does not fix that.

Fallbacks: with 2 tags the joint fit is still well conditioned (8 corners, ~0.46 m baseline),
so it is valid with reduced confidence. With 1 tag the pose comes from a 60 mm square: it is
reported but, by default, never marked valid (see registration.yaml: fit.allow_single_tag).
"""

from dataclasses import dataclass, field

import cv2
import numpy as np

from cc_tools import transforms as tf
from cc_tools.aruco_compat import detect

# ---------------------------------------------------------------------------------- models


@dataclass
class TagModel:
    tag_id: int
    slot: int
    corners: np.ndarray          # 4x3, board frame, ArUco order TL, TR, BR, BL

    @property
    def T_board_tag(self):
        """Tag frame (x right, y up, z out of the paper) in the board frame."""
        tl, tr, br, bl = self.corners
        x = tr - tl
        y = tl - bl
        x /= np.linalg.norm(x)
        y -= x * (x @ y)
        y /= np.linalg.norm(y)
        return tf.make_T(np.column_stack([x, y, np.cross(x, y)]), self.corners.mean(axis=0))


def tag_models(board):
    """{tag id: TagModel} from a cc_board BoardGeometry."""
    out = {}
    for slot, t in board.tags.items():
        out[int(t['id'])] = TagModel(int(t['id']), int(slot),
                                     np.asarray(t['corners'], dtype=float).reshape(4, 3))
    return out


def detection_params(board):
    td = board.data['tag_detection']
    return td['aruco_dictionary'], float(td['marker_length'])


# ---------------------------------------------------------------------------------- one frame

DEFAULT_FIT = {
    'min_tags': 2,
    'allow_single_tag': False,
    'max_reprojection_rms_px': 3.0,
    'good_reprojection_rms_px': 1.0,
    'confidence_by_tags': {3: 1.0, 2: 0.7, 1: 0.3},
}


@dataclass
class FrameResult:
    valid: bool
    message: str
    tag_ids: list = field(default_factory=list)
    T_cam_board: np.ndarray = None
    rms_px: float = float('inf')
    per_tag_rms_px: dict = field(default_factory=dict)
    confidence: float = 0.0
    pose_cov: np.ndarray = None   # 6x6 (rvec, tvec) covariance from the corner residuals
    detections: dict = field(default_factory=dict)


def _as_K_dist(K, dist):
    K = np.asarray(K, dtype=float).reshape(3, 3)
    dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=float).ravel()
    if dist.size == 0:
        dist = np.zeros(5)
    return K, dist


def _T_to_rt(T):
    return tf.so3_log(T[:3, :3]).reshape(3, 1), T[:3, 3].reshape(3, 1).copy()


def project_board_points(points_board, T_cam_board, K, dist=None):
    """Nx3 board-frame points -> Nx2 pixels."""
    K, dist = _as_K_dist(K, dist)
    rvec, tvec = _T_to_rt(T_cam_board)
    px, _ = cv2.projectPoints(np.asarray(points_board, dtype=float).reshape(-1, 1, 3),
                              rvec, tvec, K, dist)
    return px.reshape(-1, 2)


def _single_tag_candidates(model, corners_px, K, dist):
    """Both IPPE solutions for one tag, as T_cam_board."""
    h = 0.5 * np.linalg.norm(model.corners[1] - model.corners[0])
    obj = np.array([[-h, h, 0.0], [h, h, 0.0], [h, -h, 0.0], [-h, -h, 0.0]])
    n, rvecs, tvecs, errs = cv2.solvePnPGeneric(obj, corners_px.reshape(-1, 1, 2), K, dist,
                                                flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_tag_board = tf.inv(model.T_board_tag)
    out = []
    for i in range(n):
        T_cam_tag = tf.rvec_tvec_to_T(rvecs[i], tvecs[i])
        err = float(np.ravel(errs[i])[0]) if errs is not None else 0.0
        out.append((T_cam_tag @ T_tag_board, err))
    return out


def _refine(T0, obj, img, K, dist):
    rvec, tvec = _T_to_rt(T0)
    rvec, tvec = cv2.solvePnPRefineLM(obj.reshape(-1, 1, 3), img.reshape(-1, 1, 2), K, dist,
                                      rvec, tvec)
    T = tf.rvec_tvec_to_T(rvec, tvec)
    px, jac = cv2.projectPoints(obj.reshape(-1, 1, 3), rvec, tvec, K, dist)
    res = px.reshape(-1, 2) - img
    return T, res, jac[:, :6]


def register_frame(detections, models, K, dist=None, prior_T_cam_board=None, fit=None):
    """Fit the board pose to detected tag corners.

    detections: {tag id: 4x2 pixel corners (TL, TR, BR, BL)}; unknown ids are ignored.
    prior_T_cam_board: optional rough pose (e.g. from board_placement.yaml); used only to
    pick between ambiguous single-tag solutions, never as a measurement.
    """
    fit = {**DEFAULT_FIT, **(fit or {})}
    K, dist = _as_K_dist(K, dist)
    ids = sorted(i for i in detections if i in models)
    res = FrameResult(False, '', tag_ids=ids, detections={i: detections[i] for i in ids})
    if not ids:
        res.message = 'no board tags detected'
        return res

    obj = np.vstack([models[i].corners for i in ids])
    img = np.vstack([np.asarray(detections[i], dtype=float).reshape(4, 2) for i in ids])

    # candidates: both IPPE solutions of every visible tag (+ the prior), each refined on ALL
    # corners; keep the lowest residual. With >= 2 tags the wrong flips fit very badly.
    cands = [T for k, i in enumerate(ids)
             for T, _ in _single_tag_candidates(models[i], img[4 * k:4 * k + 4], K, dist)]
    if prior_T_cam_board is not None:
        cands.append(np.asarray(prior_T_cam_board, dtype=float))
    best = None
    for T0 in cands:
        if T0[2, 3] <= 0:
            continue
        T, r, J = _refine(T0, obj, img, K, dist)
        if T[2, 3] <= 0:
            continue
        rms = float(np.sqrt(np.mean(np.sum(r * r, axis=1))))
        prior_err = 0.0
        if prior_T_cam_board is not None and len(ids) == 1:
            # planar ambiguity: the two flips fit 4 corners almost equally well
            prior_err = tf.rotation_angle_deg(prior_T_cam_board[:3, :3].T @ T[:3, :3])
        key = (round(rms, 3) + 0.01 * prior_err)
        if best is None or key < best[0]:
            best = (key, T, r, J, rms)
    if best is None:
        res.message = 'PnP failed'
        return res
    _, T, r, J, rms = best
    res.T_cam_board, res.rms_px = T, rms
    for k, i in enumerate(ids):
        rr = r[4 * k:4 * k + 4]
        res.per_tag_rms_px[i] = float(np.sqrt(np.mean(np.sum(rr * rr, axis=1))))

    # covariance of (rvec, tvec): sigma^2 (J^T J)^-1 with sigma from the residuals, floored
    # at 0.3 px so a perfect synthetic fit doesn't claim zero uncertainty
    dof = max(r.size - 6, 1)
    sigma2 = max(float(np.sum(r * r)) / dof, 0.3 ** 2)
    try:
        res.pose_cov = sigma2 * np.linalg.inv(J.T @ J)
    except np.linalg.LinAlgError:
        res.pose_cov = None

    n = len(ids)
    conf_tags = float({int(k): v for k, v in fit['confidence_by_tags'].items()}.get(min(n, 3), 0.0))
    good, worst = fit['good_reprojection_rms_px'], fit['max_reprojection_rms_px']
    conf_rms = 1.0 if rms <= good else max(0.0, (worst - rms) / (worst - good))
    res.confidence = conf_tags * conf_rms

    min_tags = 1 if fit['allow_single_tag'] else max(int(fit['min_tags']), 2)
    if n < min_tags:
        res.message = f'only {n} tag(s) visible (need {min_tags})'
    elif rms > worst:
        res.message = f'reprojection RMS {rms:.2f} px > {worst:.2f} px'
    else:
        res.valid = True
        res.message = f'{n} tags, {rms:.2f} px'
    return res


def register_image(gray, board, K, dist=None, prior_T_cam_board=None, fit=None, models=None):
    """detect + register_frame on a greyscale (or colour) image."""
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_RGB2GRAY)
    dict_name, _ = detection_params(board)
    models = models or tag_models(board)
    return register_frame(detect(gray, dict_name), models, K, dist, prior_T_cam_board, fit)


def point_std_m(T_cam_board, pose_cov, p_board):
    """1-sigma position uncertainty (camera frame, metres, per axis) of a board point."""
    if pose_cov is None:
        return None
    rvec, tvec = _T_to_rt(T_cam_board)
    eps = 1e-6
    p = np.asarray(p_board, dtype=float)
    J = np.zeros((3, 6))
    base = (tf.so3_exp(rvec.ravel()) @ p) + tvec.ravel()
    for k in range(6):
        d = np.zeros(6)
        d[k] = eps
        Rk = tf.so3_exp(rvec.ravel() + d[:3])
        J[:, k] = ((Rk @ p) + tvec.ravel() + d[3:] - base) / eps
    return np.sqrt(np.clip(np.diag(J @ pose_cov @ J.T), 0, None))


def tag_centroid(models, ids):
    """Board-frame centroid of the visible tags' corners (best-determined point of a fit)."""
    return np.vstack([models[i].corners for i in ids]).mean(axis=0)


def apply_level_prior(T_base_board, pivot_board, z_ref=(0.0, 0.0, 1.0)):
    """Tip the board about `pivot_board` so its normal equals z_ref (in the parent frame).

    With only 2 tags the fit cannot see rotation about the line through them, so the far
    side of the board can be several mm too high or low. The table is level (or we know the
    tilt from an earlier 3-tag fit), so replace that poorly observed tilt by the reference.
    The pivot keeps the well-observed region fixed; yaw is untouched.
    """
    z_ref = np.asarray(z_ref, dtype=float)
    z_ref /= np.linalg.norm(z_ref)
    z = T_base_board[:3, 2]
    axis = np.cross(z, z_ref)
    s, c = np.linalg.norm(axis), float(np.clip(z @ z_ref, -1, 1))
    if s < 1e-12:
        return T_base_board.copy()
    R_fix = tf.so3_exp(axis / s * np.arctan2(s, c))
    pivot = T_base_board[:3, :3] @ np.asarray(pivot_board, dtype=float) + T_base_board[:3, 3]
    R = R_fix @ T_base_board[:3, :3]
    return tf.make_T(R, pivot - R @ np.asarray(pivot_board, dtype=float))


def angle_deg(a, b):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    c = a @ b / (np.linalg.norm(a) * np.linalg.norm(b))
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def level_board(T_base_board, models, tag_ids, fit=None, z_depth=None):
    """Replace the tag fit's tilt by a measured board normal; returns (T, source).

    The tag fit's tilt is its weakest direction: at 0.8 m a coplanar 3-tag fit was ~2 deg off
    in Session 1 (consistent across frames, while depth and the touch-off agreed within 0.1 deg),
    and with 2 tags rotation about the line through them is unobserved. So, for fits with fewer
    than fit['level_prior_below_tags'] tags (4 = always), tip the board about the visible tags'
    centroid (which keeps the well-observed height and position there; yaw is untouched) so its
    normal is:
      'depth'  z_depth, the depth-plane normal in the parent frame, if given and within
               fit['depth_normal_max_dev_deg'] of the table normal, else the table normal;
      'table'  fit['table_normal'] (parent frame, default straight up).
    source is 'depth', 'table', 'table (depth rejected)' or 'none'.
    """
    fit = fit or {}
    if len(tag_ids) >= int(fit.get('level_prior_below_tags', 4)):
        return T_base_board, 'none'
    z_table = np.asarray(fit.get('table_normal', (0.0, 0.0, 1.0)), dtype=float)
    z_ref, source = z_table, 'table'
    if fit.get('level_reference', 'depth') == 'depth' and z_depth is not None:
        if angle_deg(z_depth, z_table) <= float(fit.get('depth_normal_max_dev_deg', 3.0)):
            z_ref, source = np.asarray(z_depth, dtype=float), 'depth'
        else:
            source = 'table (depth rejected)'
    return apply_level_prior(T_base_board, tag_centroid(models, tag_ids), z_ref), source


# ---------------------------------------------------------------------------------- fusion

DEFAULT_FILTER = {'outlier_mm': 5.0, 'outlier_deg': 1.0}


@dataclass
class Fused:
    T: np.ndarray
    n_used: int
    n_rejected: int
    pos_spread_mm: float
    rot_spread_deg: float


def mean_pose(Ts):
    R = tf.project_to_so3(sum(T[:3, :3] for T in Ts))
    return tf.make_T(R, np.mean([T[:3, 3] for T in Ts], axis=0))


def fuse(Ts, cfg=None):
    """Median-gated mean of poses of a static board (all in the same parent frame)."""
    cfg = {**DEFAULT_FILTER, **(cfg or {})}
    Ts = [np.asarray(T, dtype=float) for T in Ts]
    if not Ts:
        return None
    med_t = np.median([T[:3, 3] for T in Ts], axis=0)
    ref = mean_pose(Ts)
    ref = tf.make_T(ref[:3, :3], med_t)
    keep = [T for T in Ts
            if np.linalg.norm(T[:3, 3] - med_t) * 1e3 <= cfg['outlier_mm']
            and tf.rotation_angle_deg(ref[:3, :3].T @ T[:3, :3]) <= cfg['outlier_deg']]
    if not keep:
        keep = Ts
    M = mean_pose(keep)
    pos = [np.linalg.norm(T[:3, 3] - M[:3, 3]) * 1e3 for T in keep]
    rot = [tf.rotation_angle_deg(M[:3, :3].T @ T[:3, :3]) for T in keep]
    return Fused(M, len(keep), len(Ts) - len(keep),
                 float(np.sqrt(np.mean(np.square(pos)))), float(np.sqrt(np.mean(np.square(rot)))))


class StaticFilter:
    """Sliding window of base->board estimates for a board assumed static.

    A new estimate far from the current one (board bumped) clears the window instead of being
    averaged in, so the output re-converges within `window` frames instead of drifting.
    """

    def __init__(self, window=15, outlier_mm=5.0, outlier_deg=1.0, jump_reset_mm=20.0,
                 jump_reset_deg=3.0):
        self.window = int(window)
        self.cfg = {'outlier_mm': outlier_mm, 'outlier_deg': outlier_deg}
        self.jump_mm, self.jump_deg = jump_reset_mm, jump_reset_deg
        self.buf = []
        self.resets = 0

    def add(self, T):
        cur = self.estimate()
        if cur is not None:
            d_mm = np.linalg.norm(T[:3, 3] - cur.T[:3, 3]) * 1e3
            d_deg = tf.rotation_angle_deg(cur.T[:3, :3].T @ T[:3, :3])
            if d_mm > self.jump_mm or d_deg > self.jump_deg:
                self.buf.clear()
                self.resets += 1
        self.buf.append(np.asarray(T, dtype=float))
        del self.buf[:-self.window]

    def estimate(self):
        return fuse(self.buf, self.cfg) if self.buf else None

    def clear(self):
        self.buf.clear()


# ---------------------------------------------------------------------------------- checks

DEFAULT_PRIOR = {'max_xy_mm': 30.0, 'max_z_mm': 20.0, 'max_yaw_deg': 10.0, 'max_tilt_deg': 3.0}


def compare_to_prior(T_base_board, T_prior, limits=None):
    """Differences to a rough placement (touch_board) and whether they are plausible."""
    lim = {**DEFAULT_PRIOR, **(limits or {})}
    d = T_base_board[:3, 3] - T_prior[:3, 3]
    R_rel = T_prior[:3, :3].T @ T_base_board[:3, :3]
    yaw = float(np.degrees(np.arctan2(R_rel[1, 0], R_rel[0, 0])))
    tilt = float(np.degrees(np.arccos(np.clip(T_base_board[2, 2], -1, 1))))  # board z vs base z
    out = {'dxy_mm': float(np.hypot(d[0], d[1]) * 1e3), 'dz_mm': float(d[2] * 1e3),
           'dyaw_deg': yaw, 'tilt_deg': tilt}
    # The board is moved between (and sometimes during) sessions, so a shifted or rotated board
    # is only a note unless `position_fixed` is set. Height and tilt stay errors: the board
    # always lies on the same table, so those mean a bad fit.
    problems, notes = [], []
    moved = problems if lim.get('position_fixed', False) else notes
    if out['dxy_mm'] > lim['max_xy_mm']:
        moved.append(f"board {out['dxy_mm']:.0f} mm from the touch_board placement")
    if abs(yaw) > lim['max_yaw_deg']:
        moved.append(f'board rotated {yaw:.1f} deg from the touch_board placement')
    if abs(out['dz_mm']) > lim['max_z_mm']:
        problems.append(f"board height off by {out['dz_mm']:.0f} mm")
    if tilt > lim['max_tilt_deg']:
        problems.append(f'board tilted {tilt:.1f} deg (table is level: bad fit?)')
    out['ok'] = not problems
    out['problems'] = problems
    out['notes'] = notes
    return out


def _inside(poly, pts):
    """Even-odd point-in-polygon, vectorised. poly Mx2, pts Nx2."""
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), dtype=bool)
    for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
        cond = (y0 > y) != (y1 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            xc = (x1 - x0) * (y - y0) / (y1 - y0) + x0
        inside ^= cond & (x < xc)
    return inside


def depth_plane_check(depth_m, K, T_cam_board, board, stride=4, hole_clear_m=0.019,
                      tag_clear_m=0.045, edge_margin_m=0.015):
    """Fit a plane to aligned-depth points on bare wood (between the inserts) in the board frame.

    With a correct registration the fitted plane is z ~= 0 and level. Returns offset of the
    wood top (mm, + = depth sees it higher than registered), tilt (deg), residual RMS (mm),
    point count and normal_cam (unit normal of the fitted plane in the camera frame, on the
    board's +z side), or None if too few points. Depth bias of the D435i (Session 1: ~12 mm at
    0.8 m) shows up in the offset, so the offset is only a consistency check; the normal is
    accurate (agreed with the touch-off within 0.1 deg) and is used by level_board.
    """
    K = np.asarray(K, dtype=float).reshape(3, 3)
    h, w = depth_m.shape
    v, u = np.mgrid[0:h:stride, 0:w:stride]
    z = depth_m[v, u]
    m = (z > 0.1) & np.isfinite(z)
    u, v, z = u[m].astype(float), v[m].astype(float), z[m]
    P = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], axis=1)
    T_board_cam = tf.inv(T_cam_board)
    Q = P @ T_board_cam[:3, :3].T + T_board_cam[:3, 3]
    keep = np.abs(Q[:, 2]) < 0.03
    # inside the hexagon shrunk by edge_margin: test against the outline scaled about the centre
    outline = board.outline
    r_out = np.min(np.linalg.norm(outline, axis=1))
    shrunk = outline * (1 - edge_margin_m / r_out)
    keep &= _inside(shrunk, Q[:, :2])
    from scipy.spatial import cKDTree  # noqa: PLC0415 - optional dependency, only here
    d_hole, _ = cKDTree(board.xy).query(Q[:, :2])
    keep &= d_hole > hole_clear_m
    for t in board.tags.values():
        keep &= np.hypot(Q[:, 0] - t['x'], Q[:, 1] - t['y']) > tag_clear_m
    Q = Q[keep]
    if len(Q) < 50:
        return None
    for _ in range(3):  # least squares z = a x + b y + c with 3-sigma trimming
        A = np.column_stack([Q[:, 0], Q[:, 1], np.ones(len(Q))])
        coef, *_ = np.linalg.lstsq(A, Q[:, 2], rcond=None)
        r = Q[:, 2] - A @ coef
        s = np.std(r)
        inl = np.abs(r) < max(3 * s, 1e-4)
        if inl.all():
            break
        Q = Q[inl]
    a, b, c = coef
    n_board = np.array([-a, -b, 1.0]) / np.sqrt(a * a + b * b + 1.0)
    return {'offset_mm': float(c * 1e3), 'tilt_deg': float(np.degrees(np.arctan(np.hypot(a, b)))),
            'residual_rms_mm': float(np.std(r) * 1e3), 'points': int(len(Q)),
            'normal_cam': T_cam_board[:3, :3] @ n_board}
