"""End-to-end: fake an extract_frames output from the Session 1 geometry and evaluate it."""

import os

import numpy as np
import yaml
from PIL import Image

from cc_registration import evaluate, synth
from cc_tools import transforms as tf

from conftest import CONFIG_DIR


def _cfg(name):
    with open(os.path.join(CONFIG_DIR, name), encoding='utf-8') as f:
        return yaml.safe_load(f)


def make_frames(root, board, T_base_board, hide=()):
    ext = _cfg('camera_extrinsics.yaml')
    scan = _cfg('named_poses.yaml')['poses']['scan_full']
    T_base_tool = tf.T_from_xyz_quat(scan['tool0_xyz_m'], scan['tool0_quat_xyzw'])
    T_base_cam = T_base_tool @ evaluate.T_tool_cam_from_extrinsics(ext)
    T_cam_board = tf.inv(T_base_cam) @ T_base_board
    d = os.path.join(root, 'bag_a')
    os.makedirs(d)
    frames = []
    for i in range(3):
        g = synth.render(board, T_cam_board, hide_tags=hide, seed=i)
        Image.fromarray(np.stack([g] * 3, axis=-1)).save(os.path.join(d, f'color_{i}.png'))
        dep = synth.render_depth(board, T_cam_board, noise_m=0.001, seed=i)
        Image.fromarray(np.round(dep * 1000).astype(np.uint16)).save(
            os.path.join(d, f'depth_{i}.png'))
        frames.append({'index': i, 'color_png': f'color_{i}.png', 'depth_png': f'depth_{i}.png'})
    K = synth.DEFAULT_K
    fy = {'bag': 'bag_a', 'frames': frames, 'depth_scale_m_per_unit': 0.001,
          'camera_info': {'color': {'k': K.ravel().tolist(), 'd': [0.0] * 5}},
          'tf': {'base_link_to_tool0': {'matrix': T_base_tool.tolist()}},
          'meta': {'layout': 'empty'}}
    with open(os.path.join(d, 'frames.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(fy, f)
    return root


def test_evaluate_matches_placement(board, tmp_path):
    pl = _cfg('board_placement.yaml')
    T_true = tf.T_from_xyz_quat(pl['translation_m'], pl['quaternion_xyzw'])
    root = make_frames(str(tmp_path / 'frames'), board, T_true)
    assert evaluate.main([root, '--out', str(tmp_path / 'out')]) == 0
    with open(tmp_path / 'out' / 'report.yaml', encoding='utf-8') as f:
        rep = yaml.safe_load(f)['bags'][0]
    assert all(fr['valid'] and fr['tags'] == [1, 2, 3] for fr in rep['frames'])
    vs = rep['vs_touch_board']
    assert vs['ok'] and vs['dxy_mm'] < 1.0 and abs(vs['dz_mm']) < 1.5
    # synthetic board == touch_board fit, so touched-hole errors are the fit residuals
    for t, src in zip(rep['touched_holes'], pl['touched']):
        assert t['hole'] == src['hole']
        assert t['dxy_mm'] < src['residual_mm'] + 1.0
    fr = rep['frames'][0]
    assert abs(fr['depth_plane']['offset_mm']) < 1.0
    # level source follows registration.yaml (Session 2 switched depth -> table)
    fit = _cfg('registration.yaml')['fit']
    assert fr['level_source'] == fit['level_reference']
    # table levelling is off the synthetic board by the configured normal's angle to it
    n = np.asarray(fit.get('table_normal', [0, 0, 1]), float)
    off = 0.0 if fit['level_reference'] == 'depth' else float(
        np.degrees(np.arccos(np.clip(n @ T_true[:3, 2] / np.linalg.norm(n), -1, 1))))
    assert fr['raw_fit_tilt_error_deg'] < 0.3 + off
    assert fr['depth_plane']['tilt_deg'] < 0.1 + off
    assert set(fr['drop_one_tag']) == {1, 2, 3}
    assert max(v['level_z_mm'] for v in fr['drop_one_tag'].values()) < 2.0
    assert os.path.exists(tmp_path / 'out' / 'bag_a_f0.jpg')
    assert (tmp_path / 'out' / 'report.md').read_text().startswith('# Board registration')
