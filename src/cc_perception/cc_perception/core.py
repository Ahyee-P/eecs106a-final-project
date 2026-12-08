"""Board-state perception core (pure numpy / OpenCV, no ROS).

For every hole, its known 3-D position (board frame) is projected into the colour image with
the registered board pose; small regions around it are measured. No free-form blob detection.

Features per hole (r = the ball's radius in pixels)
  l_hi        99th percentile of L* in a disc of 0.8 r. A glass ball always shows a specular
              highlight; the matte black insert does not (Session 1: every ball >= 94, empty
              median 26). This is what separates BLACK balls from EMPTY black inserts.
  l_sd        spread of L* in the same disc (glass: highlight + body; insert: uniform)
  dz_mm       depth of the ball's top cap minus depth of a ring just outside the insert lip:
              a local, bias-free height (the D435i reads the whole board ~12 mm off at 0.8 m).
              Weak on glass (balls read ~6 mm instead of ~22 mm), so it only assists.
  height_mm   cap height above the depth-fitted wood plane (reported, not used to decide)
  lab         median L*a*b* (OpenCV 8-bit scale) in a disc of 0.55 r, highlights masked
Classification: occupancy by a two-class linear discriminant on (l_hi, l_sd, dz_mm), colour by
the nearest class centroid (Mahalanobis in L*a*b*) among the six ball colours; both
calibrated from labelled recordings (Model.calibrate). Confidence: the occupancy posterior
and the colour margin; the smaller one is reported.
"""

import math

import cv2
import numpy as np

from cc_tools import transforms as tf

CLASSES = ('empty', 'black', 'red', 'yellow', 'green', 'blue', 'white')
STATE_ID = {'empty': 0, 'black': 1, 'red': 2, 'yellow': 3, 'green': 4, 'blue': 5, 'white': 6}
BALL_R = 0.0127


def project(points_board, T_cam_board, K):
    """Nx3 board points -> (Nx2 pixels, N depths in the camera) for an undistorted camera."""
    P = (T_cam_board[:3, :3] @ np.asarray(points_board, float).T).T + T_cam_board[:3, 3]
    uv = (np.asarray(K)[:2, :2] @ (P[:, :2] / P[:, 2:3]).T).T + np.asarray(K)[:2, 2]
    return uv, P[:, 2]


def level_pose(T_cam_board_raw, normal_cam, pivot_board):
    """Tilt the tag fit about pivot so the board normal equals the depth-plane normal."""
    from cc_registration.core import apply_level_prior
    return apply_level_prior(T_cam_board_raw, pivot_board, normal_cam)


def depth_points_board(depth_m, K, T_cam_board, us, vs):
    """Board-frame points of the depth pixels (us, vs) (integer arrays); NaN where invalid."""
    z = depth_m[vs, us]
    ok = (z > 0.1) & np.isfinite(z)
    K = np.asarray(K)
    P = np.stack([(us - K[0, 2]) * z / K[0, 0], (vs - K[1, 2]) * z / K[1, 1], z], axis=-1)
    T = tf.inv(T_cam_board)
    Q = P @ T[:3, :3].T + T[:3, 3]
    Q[~ok] = np.nan
    return Q


def _disc(cx, cy, r, w, h):
    r = max(1, int(round(r)))
    ys, xs = np.mgrid[-r:r + 1, -r:r + 1]
    m = xs ** 2 + ys ** 2 <= r * r
    xs, ys = xs[m] + int(round(cx)), ys[m] + int(round(cy))
    keep = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
    return xs[keep], ys[keep]


def hole_features(rgb, depth_m, K, T_cam_board, board, cfg, plane_offset_m=0.0):
    """Feature arrays for all holes. rgb: HxWx3 uint8 (RGB order); depth_m: HxW metres or None.

    plane_offset_m: depth-fitted wood height in the board frame (depth_plane_check), used only
    for the reported height_mm.
    """
    h, w = rgb.shape[:2]
    n = board.num_holes
    heights = board.heights
    z_col = float(cfg.get('colour_sample_z_m', heights['ball_rest_centre']))
    pts_c = np.column_stack([board.xy, np.full(n, z_col)])
    uv_c, zc = project(pts_c, T_cam_board, K)
    uv_t, _ = project(np.column_stack([board.xy, np.full(n, float(heights['ball_top']))]),
                      T_cam_board, K)
    f = float(np.asarray(K)[0, 0])
    lab = cv2.cvtColor(rgb, cv2.COLOR_RGB2LAB).astype(np.float32)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV).astype(np.float32)
    spec_v = float(cfg.get('specular_v', 235))
    spec_s = float(cfg.get('specular_s', 60))
    col_frac = float(cfg.get('colour_roi_frac', 0.55))
    hi_frac = float(cfg.get('highlight_roi_frac', 0.8))
    cap_frac = float(cfg.get('depth_roi_frac', 0.45))
    ring = cfg.get('depth_ring_frac', [1.3, 1.7])
    nan = np.full(n, np.nan)
    out = {'uv': uv_c, 'height_mm': nan.copy(), 'dz_mm': nan.copy(), 'depth_valid': np.zeros(n),
           'l_hi': nan.copy(), 'l_sd': nan.copy(), 'lab': np.full((n, 3), np.nan),
           'spec_frac': np.zeros(n), 'in_image': np.zeros(n, bool), 'radius_px': np.zeros(n)}
    for i in range(n):
        r_ball = f * BALL_R / max(zc[i], 1e-3)
        out['radius_px'][i] = r_ball
        cx, cy = uv_c[i]
        m = hi_frac * r_ball           # the depth ring may be clipped at the image edge
        if not (m < cx < w - m and m < cy < h - m):
            continue
        out['in_image'][i] = True
        xs, ys = _disc(cx, cy, hi_frac * r_ball, w, h)
        L = lab[ys, xs, 0]
        out['l_hi'][i] = float(np.percentile(L, 99))
        out['l_sd'][i] = float(L.std())
        xs, ys = _disc(cx, cy, col_frac * r_ball, w, h)
        hv = hsv[ys, xs]
        spec = (hv[:, 2] >= spec_v) & (hv[:, 1] <= spec_s)
        out['spec_frac'][i] = float(spec.mean()) if len(spec) else 0.0
        good = ~spec if (~spec).sum() >= 5 else np.ones_like(spec)
        out['lab'][i] = np.median(lab[ys[good], xs[good]], axis=0)
        if depth_m is not None:
            dx, dy = _disc(uv_t[i][0], uv_t[i][1], cap_frac * r_ball, w, h)
            Q = depth_points_board(depth_m, K, T_cam_board, dx, dy)
            zv = Q[:, 2][np.isfinite(Q[:, 2])]
            out['depth_valid'][i] = len(zv) / max(len(dx), 1)
            rx, ry = _disc(cx, cy, ring[1] * r_ball, w, h)
            keep = (rx - cx) ** 2 + (ry - cy) ** 2 >= (ring[0] * r_ball) ** 2
            Qr = depth_points_board(depth_m, K, T_cam_board, rx[keep], ry[keep])
            zr = Qr[:, 2][np.isfinite(Qr[:, 2])]
            if len(zv) >= 3:
                out['height_mm'][i] = (float(np.median(zv)) - plane_offset_m) * 1000.0
                if len(zr) >= 3:
                    out['dz_mm'][i] = (float(np.median(zv)) - float(np.median(zr))) * 1000.0
    return out


def occupancy_vector(feat, i, use_depth=True):
    v = [feat['l_hi'][i], feat['l_sd'][i]]
    if use_depth:
        v.append(feat['dz_mm'][i])
    return np.array(v, float)


# ------------------------------------------------------------------------------ classifier
class Model:
    """Occupancy discriminant + per-colour statistics (perception.yaml `model`)."""

    def __init__(self, d):
        self.d = d
        reg = float(d.get('cov_reg', 4.0))
        self.classes = [c for c in d['colour'] if c != 'empty']
        self.mean = {c: np.asarray(d['colour'][c]['mean'], float) for c in self.classes}
        self.icov = {c: np.linalg.inv(np.asarray(d['colour'][c]['cov'], float) + np.eye(3) * reg)
                     for c in self.classes}
        occ = d['occupancy']
        self.w3, self.b3 = np.asarray(occ['w'], float), float(occ['b'])
        self.w2, self.b2 = np.asarray(occ['w_no_depth'], float), float(occ['b_no_depth'])
        self.min_conf = float(d.get('min_confidence', 0.5))

    def colour_dist(self, lab):
        """Mahalanobis distance to every ball colour (dict)."""
        out = {}
        for c in self.classes:
            e = lab - self.mean[c]
            out[c] = float(math.sqrt(max(e @ self.icov[c] @ e, 0.0)))
        return out

    def p_occupied(self, feat, i):
        v = occupancy_vector(feat, i, use_depth=True)
        if np.all(np.isfinite(v)):
            s = float(self.w3 @ v + self.b3)
        else:
            s = float(self.w2 @ v[:2] + self.b2)
        return 1.0 / (1.0 + math.exp(-max(min(s, 50.0), -50.0)))

    @staticmethod
    def _lda(X0, X1, reg=1e-6):
        """Equal-prior Fisher discriminant: score = w.x + b, > 0 means class 1."""
        m0, m1 = X0.mean(axis=0), X1.mean(axis=0)
        S = (np.cov(X0.T) * (len(X0) - 1) + np.cov(X1.T) * (len(X1) - 1)) / (len(X0) + len(X1) - 2)
        w = np.linalg.solve(S + np.eye(len(m0)) * reg, m1 - m0)
        return w, float(-w @ (m0 + m1) / 2.0)

    @classmethod
    def calibrate(cls, samples, cfg=None):
        """samples: list of (label, lab(3,), occupancy vector (3,)). Returns a model dict."""
        cfg = dict(cfg or {})
        by = {}
        for name, lab, _ in samples:
            if np.all(np.isfinite(lab)):
                by.setdefault(name, []).append(lab)
        colour = {}
        for c, v in by.items():
            v = np.array(v)
            med = np.median(v, axis=0)
            dist = np.linalg.norm(v - med, axis=1)
            v = v[dist <= np.percentile(dist, 95)]          # drop the worst 5 % (mislabels)
            cov = np.cov(v.T) if len(v) > 3 else np.eye(3) * 25.0
            colour[c] = {'mean': [round(float(x), 2) for x in v.mean(axis=0)],
                         'cov': [[round(float(x), 2) for x in row] for row in cov],
                         'n': int(len(v))}
        X = [(name == 'empty', o) for name, _, o in samples if np.all(np.isfinite(o[:2]))]
        X0 = np.array([o for e, o in X if e])
        X1 = np.array([o for e, o in X if not e])
        full0, full1 = X0[np.all(np.isfinite(X0), axis=1)], X1[np.all(np.isfinite(X1), axis=1)]
        w3, b3 = cls._lda(full0, full1)
        w2, b2 = cls._lda(X0[:, :2], X1[:, :2])
        return {'occupancy': {'features': ['l_hi', 'l_sd', 'dz_mm'],
                              'w': [round(float(x), 6) for x in w3], 'b': round(b3, 6),
                              'w_no_depth': [round(float(x), 6) for x in w2],
                              'b_no_depth': round(b2, 6),
                              'n_empty': int(len(X0)), 'n_ball': int(len(X1))},
                'colour': colour,
                'min_confidence': cfg.get('min_confidence', 0.5),
                'cov_reg': cfg.get('cov_reg', 4.0)}


def classify(feat, model):
    """Per-hole (label, confidence, evidence) from hole_features output.

    label is one of CLASSES or 'unknown' (hole outside the image)."""
    labels, conf, why = [], [], []
    for i in range(len(feat['l_hi'])):
        if not feat['in_image'][i] or not np.all(np.isfinite(feat['lab'][i])):
            labels.append('unknown')
            conf.append(0.0)
            why.append('outside the image')
            continue
        p = model.p_occupied(feat, i)
        ev = f'p_occ={p:.2f} l_hi={feat["l_hi"][i]:.0f} dz={feat["dz_mm"][i]:.1f}'
        if p < 0.5:
            labels.append('empty')
            conf.append(1.0 - p)
            why.append(ev)
            continue
        d = model.colour_dist(feat['lab'][i])
        ranked = sorted(d, key=d.get)
        gap = d[ranked[1]] - d[ranked[0]]
        c_col = 1.0 - math.exp(-max(gap, 0.0) / 2.0)
        labels.append(ranked[0])
        conf.append(float(min(p, c_col)))
        why.append(f'{ev} {ranked[0]} d={d[ranked[0]]:.1f}, next {ranked[1]} {d[ranked[1]]:.1f}')
    return labels, np.array(conf), why


def fuse_frames(per_frame):
    """Majority vote over frames: per_frame = [(labels, conf)] -> (labels, conf)."""
    n = len(per_frame[0][0])
    labels, conf = [], []
    for i in range(n):
        votes = {}
        for lab, c in per_frame:
            if lab[i] != 'unknown':
                votes[lab[i]] = votes.get(lab[i], 0.0) + float(c[i])
        if not votes:
            labels.append('unknown')
            conf.append(0.0)
            continue
        best = max(votes, key=votes.get)
        labels.append(best)
        conf.append(votes[best] / len(per_frame))
    return labels, np.array(conf)


def draw_overlay(rgb, feat, labels, conf, min_conf=0.5):
    """BGR debug image: a circle per hole, coloured by label; low confidence in grey/red."""
    col = {'empty': (128, 128, 128), 'black': (40, 40, 40), 'red': (0, 0, 255),
           'yellow': (0, 255, 255), 'green': (0, 200, 0), 'blue': (255, 0, 0),
           'white': (255, 255, 255), 'unknown': (255, 0, 255)}
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    for i, (u, v) in enumerate(feat['uv']):
        if not feat['in_image'][i]:
            continue
        r = int(max(4, feat['radius_px'][i]))
        c = col.get(labels[i], (255, 0, 255))
        cv2.circle(img, (int(u), int(v)), r, c, 2 if labels[i] != 'empty' else 1)
        if conf[i] < min_conf:
            cv2.circle(img, (int(u), int(v)), r + 3, (0, 0, 255), 1)
        cv2.putText(img, str(i), (int(u) - 8, int(v) - r - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.3,
                    (0, 255, 0), 1)
    return img
