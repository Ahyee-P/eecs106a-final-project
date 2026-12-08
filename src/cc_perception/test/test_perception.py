import os

import numpy as np
import pytest
import yaml

from cc_perception import core

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, '..', '..', 'cc_bringup', 'config')
FRAMES = os.path.join(HERE, '..', '..', '..', 'bags', 'session1_frames')


def _yaml(name):
    with open(os.path.join(CONFIG, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_project_matches_opencv():
    import cv2
    K = np.array([[920.0, 0, 640], [0, 920, 360], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(np.array([0.1, -0.2, 0.05]))[0]
    T[:3, 3] = [0.02, -0.01, 0.8]
    P = np.random.default_rng(0).uniform(-0.3, 0.3, (20, 3))
    uv, _ = core.project(P, T, K)
    ref, _ = cv2.projectPoints(P, cv2.Rodrigues(T[:3, :3])[0], T[:3, 3], K, None)
    np.testing.assert_allclose(uv, ref.reshape(-1, 2), atol=1e-6)


def _synthetic_samples(rng, n=200):
    s = []
    means = {'empty': [15, 127, 127], 'black': [11, 128, 130], 'red': [105, 166, 145],
             'yellow': [130, 122, 159], 'green': [126, 103, 127], 'blue': [75, 143, 80],
             'white': [171, 130, 117]}
    for c, m in means.items():
        for _ in range(n):
            lab = np.array(m, float) + rng.normal(0, 3, 3)
            if c == 'empty':
                occ = np.array([rng.normal(26, 8), rng.normal(4, 1.5), rng.normal(1, 4)])
            else:
                occ = np.array([rng.normal(150, 30), rng.normal(19, 4), rng.normal(6, 2.5)])
            s.append((c, lab, occ))
    return s


def _feat(labs, occs):
    n = len(labs)
    return {'in_image': np.ones(n, bool), 'lab': np.array(labs, float),
            'l_hi': np.array([o[0] for o in occs]), 'l_sd': np.array([o[1] for o in occs]),
            'dz_mm': np.array([o[2] for o in occs]), 'height_mm': np.zeros(n),
            'uv': np.zeros((n, 2)), 'radius_px': np.full(n, 15.0)}


def test_calibrate_and_classify_synthetic():
    rng = np.random.default_rng(1)
    m = core.Model(core.Model.calibrate(_synthetic_samples(rng)))
    test = _synthetic_samples(np.random.default_rng(2), 30)
    lab, conf, _ = core.classify(_feat([t[1] for t in test], [t[2] for t in test]), m)
    acc = np.mean([p == t[0] for p, t in zip(lab, test)])
    assert acc > 0.98
    assert np.all((conf >= 0) & (conf <= 1))


def test_black_vs_empty_decided_by_highlight():
    rng = np.random.default_rng(3)
    m = core.Model(core.Model.calibrate(_synthetic_samples(rng)))
    same_colour = [11, 128, 130]
    f = _feat([same_colour, same_colour], [[100, 18, 5], [25, 4, 5]])
    lab, _, _ = core.classify(f, m)
    assert lab == ['black', 'empty']


def test_missing_depth_uses_two_feature_discriminant():
    rng = np.random.default_rng(4)
    m = core.Model(core.Model.calibrate(_synthetic_samples(rng)))
    f = _feat([[105, 166, 145]], [[160, 20, float('nan')]])
    lab, _, _ = core.classify(f, m)
    assert lab == ['red']


def test_outside_image_is_unknown():
    rng = np.random.default_rng(5)
    m = core.Model(core.Model.calibrate(_synthetic_samples(rng)))
    f = _feat([[105, 166, 145]], [[160, 20, 5]])
    f['in_image'][0] = False
    assert core.classify(f, m)[0] == ['unknown']


def test_fuse_frames_votes():
    a = (['red', 'empty', 'unknown'], np.array([0.9, 0.9, 0.0]))
    b = (['red', 'black', 'unknown'], np.array([0.9, 0.6, 0.0]))
    c = (['blue', 'empty', 'unknown'], np.array([0.5, 0.9, 0.0]))
    lab, conf = core.fuse_frames([a, b, c])
    assert lab == ['red', 'empty', 'unknown']
    assert conf[2] == 0.0


def test_repo_model_loads():
    m = core.Model(_yaml('perception_model.yaml'))
    assert set(m.classes) == {'black', 'red', 'yellow', 'green', 'blue', 'white'}


@pytest.mark.skipif(not os.path.isdir(FRAMES), reason='Session 1 frames not present (git-ignored)')
def test_session1_frames_accuracy(board):
    from cc_perception import offline
    cfg = _yaml('perception.yaml')
    model = core.Model(_yaml('perception_model.yaml'))
    import glob
    bags = sorted(d for d in glob.glob(os.path.join(FRAMES, '*'))
                  if os.path.exists(os.path.join(d, 'frames.yaml')))
    feats = [offline.bag_features(b, board, cfg) for b in bags[:2]]
    conf_m, per_bag, _ = offline.evaluate(feats, lambda n: model)
    for name, r in per_bag.items():
        assert r['fused_accuracy'] > 0.99, (name, r['fused_errors'])
