import numpy as np
import pytest

from cc_tools import handeye_core as he
from cc_tools import transforms as tf

K = np.array([[910.0, 0, 640.0], [0, 910.0, 360.0], [0, 0, 1]])
L = 0.06


def make_samples(n=18, px_noise=0.0, seed=0):
    """Synthetic eye-in-hand data: camera 0.3-0.5 m above a flat tag, random tilts."""
    rng = np.random.default_rng(seed)
    X = tf.make_T(tf.so3_exp([0.02, -0.03, 1.57]), [-0.03, 0.08, 0.04])   # tool0 -> cam
    Y = tf.make_T(tf.rot_z(0.3), [0.55, 0.05, 0.02])                        # base -> tag
    obj = he.tag_object_points(L)
    samples = []
    while len(samples) < n:
        R_cam = tf.so3_exp([np.pi + rng.normal(0, 0.35), rng.normal(0, 0.35), 0.0]) @ \
            tf.rot_z(rng.uniform(-0.8, 0.8))
        p_cam = Y[:3, 3] + np.array([rng.normal(0, 0.05), rng.normal(0, 0.05),
                                     rng.uniform(0.3, 0.5)])
        T_base_cam = tf.make_T(R_cam, p_cam)
        T_cam_tag = tf.inv(T_base_cam) @ Y
        if T_cam_tag[2, 3] <= 0.1 or T_cam_tag[2, 2] > -0.3:   # tag must face the camera
            continue
        pc = (T_cam_tag[:3, :3] @ obj.T).T + T_cam_tag[:3, 3]
        corners = he.project(pc, K) + rng.normal(0, px_noise, size=(4, 2))
        if corners.min() < 0 or corners[:, 0].max() > 1280 or corners[:, 1].max() > 720:
            continue
        # PnP from noisy corners is itself noisy; perturb the pose by a comparable amount
        T_noisy = T_cam_tag @ tf.make_T(tf.so3_exp(rng.normal(0, px_noise * 2e-3, 3)),
                                        rng.normal(0, px_noise * 3e-4, 3))
        samples.append({'T_base_tool': T_base_cam @ tf.inv(X), 'T_cam_tag': T_noisy,
                        'corners_px': corners})
    return X, Y, samples


def test_park_martin_exact():
    X, Y, s = make_samples()
    Xe = he.park_martin([d['T_base_tool'] for d in s], [d['T_cam_tag'] for d in s])
    assert np.allclose(Xe, X, atol=1e-8)


def test_calibrate_noisy_recovers_mount():
    X, Y, s = make_samples(px_noise=0.3, seed=3)
    res = he.calibrate(s, K, None, L)
    assert np.linalg.norm(res['X'][:3, 3] - X[:3, 3]) < 0.003          # 3 mm
    assert tf.rotation_angle_deg(res['X'][:3, :3].T @ X[:3, :3]) < 0.3
    assert res['reproj_rms_px'] < 1.0
    assert res['consistency']['pos_rms_mm'] < 3.0


def test_outlier_dropped():
    X, Y, s = make_samples(px_noise=0.2, seed=4)
    bad = dict(s[5])
    bad['T_base_tool'] = bad['T_base_tool'] @ tf.make_T(tf.so3_exp([0.0, 0.08, 0.0]),
                                                        [0.02, 0, 0])
    s[5] = bad
    res = he.calibrate(s, K, None, L)
    assert 5 in res['dropped']
    assert np.linalg.norm(res['X'][:3, 3] - X[:3, 3]) < 0.004


def test_needs_rotation():
    X, Y, s = make_samples(n=6)
    same = [s[0]] * 5
    with pytest.raises(ValueError):
        he.park_martin([d['T_base_tool'] for d in same], [d['T_cam_tag'] for d in same])


def test_projection_matches_pinhole():
    uv = he.project(np.array([[0.1, -0.05, 0.5]]), K)
    assert np.allclose(uv, [[640 + 910 * 0.2, 360 - 910 * 0.1]])
