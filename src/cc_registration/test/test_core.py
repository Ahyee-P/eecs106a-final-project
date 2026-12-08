import numpy as np
import pytest

from cc_registration import core, synth
from cc_tools import transforms as tf
from cc_tools.handeye_core import tag_object_points

K = synth.DEFAULT_K
T_TRUE = synth.look_down_pose(0.8, 0.0, (0.02, -0.01), (3.0, -2.0))


def hole_errors_mm(board, T_est, T_true=T_TRUE):
    """(max in-plane, max height) error over all holes, in the board frame."""
    E = tf.inv(T_true) @ T_est
    holes = np.column_stack([board.xy, np.zeros(len(board.xy))])
    d = holes @ E[:3, :3].T + E[:3, 3] - holes
    return np.hypot(d[:, 0], d[:, 1]).max() * 1e3, np.abs(d[:, 2]).max() * 1e3


def exact_detections(board, T, ids=None, noise=0.0, seed=0):
    rng = np.random.default_rng(seed)
    out = {}
    for i, m in core.tag_models(board).items():
        if ids is None or i in ids:
            out[i] = core.project_board_points(m.corners, T, K) + rng.normal(0, noise, (4, 2))
    return out


def test_tag_models_match_tag_frames(board):
    models = core.tag_models(board)
    assert sorted(models) == [1, 2, 3]
    for m in models.values():
        side = np.linalg.norm(m.corners[1] - m.corners[0])
        assert side == pytest.approx(board.data['tag_detection']['marker_length'], abs=1e-6)
        obj = tag_object_points(side)
        T = m.T_board_tag
        np.testing.assert_allclose(obj @ T[:3, :3].T + T[:3, 3], m.corners, atol=1e-9)
        assert T[2, 2] == pytest.approx(1.0)  # tags face up


def test_exact_corners_recover_pose(board):
    r = core.register_frame(exact_detections(board, T_TRUE), core.tag_models(board), K)
    assert r.valid and r.rms_px < 1e-6 and r.confidence == pytest.approx(1.0)
    xy, z = hole_errors_mm(board, r.T_cam_board)
    assert xy < 1e-3 and z < 1e-3


def test_rendered_three_tags(board):
    r = core.register_image(synth.render(board, T_TRUE), board, K)
    assert r.valid and r.tag_ids == [1, 2, 3]
    assert r.rms_px < 1.0
    xy, z = hole_errors_mm(board, r.T_cam_board)
    assert xy < 0.5 and z < 1.0
    sd = core.point_std_m(r.T_cam_board, r.pose_cov, [*board.xy[0], 0.0])
    assert sd is not None and np.all(sd < 0.002)


@pytest.mark.parametrize('hidden', [1, 2, 3])
def test_two_tags_valid_with_reduced_confidence(board, hidden):
    r = core.register_image(synth.render(board, T_TRUE, hide_tags=(hidden,)), board, K)
    assert r.valid and len(r.tag_ids) == 2
    assert r.confidence == pytest.approx(0.7)
    xy, _ = hole_errors_mm(board, r.T_cam_board)
    assert xy < 1.5


@pytest.mark.parametrize('hidden', [1, 2, 3])
def test_level_prior_fixes_two_tag_tilt(board, hidden):
    models = core.tag_models(board)
    r = core.register_image(synth.render(board, T_TRUE, hide_tags=(hidden,)), board, K)
    # put the base frame on the (level) board: T_base_cam = inv(T_cam_board_true)
    T_base_board = tf.inv(T_TRUE) @ r.T_cam_board
    fixed = core.apply_level_prior(T_base_board, core.tag_centroid(models, r.tag_ids))
    xy, z = hole_errors_mm(board, T_TRUE @ fixed)
    assert xy < 1.5 and z < 1.0


def test_level_prior_keeps_pivot_and_yaw():
    T = tf.make_T(tf.rot_z(0.4) @ tf.so3_exp([0.03, -0.02, 0.0]), [0.1, 0.5, -0.2])
    pivot = np.array([0.2, -0.1, 0.0])
    F = core.apply_level_prior(T, pivot)
    np.testing.assert_allclose(F[:3, 2], [0, 0, 1], atol=1e-12)
    np.testing.assert_allclose(F[:3, :3] @ pivot + F[:3, 3], T[:3, :3] @ pivot + T[:3, 3],
                               atol=1e-12)
    yaw = lambda M: np.arctan2(M[1, 0], M[0, 0])  # noqa: E731
    assert yaw(F) == pytest.approx(yaw(T), abs=0.001)


def test_single_tag_not_valid_by_default(board):
    models = core.tag_models(board)
    det = exact_detections(board, T_TRUE, ids=[1], noise=0.2)
    r = core.register_frame(det, models, K)
    assert not r.valid and 'only 1 tag' in r.message
    r = core.register_frame(det, models, K, fit={'allow_single_tag': True})
    assert r.valid and r.confidence == pytest.approx(0.3)


def test_single_tag_prior_resolves_flip(board):
    models = core.tag_models(board)
    det = exact_detections(board, T_TRUE, ids=[2], noise=0.3, seed=3)
    r = core.register_frame(det, models, K, prior_T_cam_board=T_TRUE,
                            fit={'allow_single_tag': True})
    assert tf.rotation_angle_deg(T_TRUE[:3, :3].T @ r.T_cam_board[:3, :3]) < 3.0


def test_no_tags(board):
    r = core.register_frame({}, core.tag_models(board), K)
    assert not r.valid and r.T_cam_board is None
    r = core.register_frame({42: np.zeros((4, 2))}, core.tag_models(board), K)
    assert not r.valid and r.tag_ids == []


def test_bad_corners_rejected(board):
    det = exact_detections(board, T_TRUE)
    det[2] = det[2] + np.array([[12.0, 0], [12, 0], [-12, 0], [-12, 0]])  # mis-detected tag
    r = core.register_frame(det, core.tag_models(board), K)
    assert not r.valid and 'reprojection' in r.message
    assert r.per_tag_rms_px[2] > r.per_tag_rms_px[1]


def test_fuse_rejects_outliers():
    rng = np.random.default_rng(1)
    base = tf.make_T(tf.rot_z(1.55), [0.01, 0.51, -0.21])
    Ts = [base @ tf.make_T(tf.so3_exp(rng.normal(0, 0.0005, 3)), rng.normal(0, 0.0005, 3))
          for _ in range(12)]
    Ts.append(base @ tf.make_T(None, [0.02, 0, 0]))          # 20 mm off
    Ts.append(base @ tf.make_T(tf.so3_exp([0, 0, 0.05])))    # ~3 deg off
    f = core.fuse(Ts)
    assert f.n_used == 12 and f.n_rejected == 2
    assert np.linalg.norm(f.T[:3, 3] - base[:3, 3]) < 0.0005
    assert f.pos_spread_mm < 1.5


def test_static_filter_resets_on_jump():
    flt = core.StaticFilter(window=5)
    A = tf.make_T(None, [0, 0.5, 0])
    for _ in range(7):
        flt.add(A)
    assert len(flt.buf) == 5 and flt.resets == 0
    B = tf.make_T(None, [0.05, 0.5, 0])
    flt.add(B)
    assert flt.resets == 1 and len(flt.buf) == 1
    np.testing.assert_allclose(flt.estimate().T, B)


def test_compare_to_prior():
    P = tf.make_T(tf.rot_z(np.radians(88.9)), [0.009, 0.512, -0.208])
    ok = core.compare_to_prior(P @ tf.make_T(tf.rot_z(0.02), [0.003, 0.002, 0.001]), P)
    assert ok['ok'] and ok['dyaw_deg'] == pytest.approx(np.degrees(0.02), abs=1e-6)
    bad = core.compare_to_prior(P @ tf.make_T(tf.so3_exp([0.1, 0, 0]), [0.05, 0, 0]), P)
    # moved 50 mm: only a note (the board may move); tilted 5.7 deg: an error
    assert not bad['ok'] and len(bad['problems']) == 1 and len(bad['notes']) == 1
    moved = core.compare_to_prior(P @ tf.make_T(tf.rot_z(0.5), [0.2, 0, 0]), P)
    assert moved['ok'] and len(moved['notes']) == 2
    fixed = core.compare_to_prior(P @ tf.make_T(None, [0.05, 0, 0]), P, {'position_fixed': True})
    assert not fixed['ok']


def test_depth_plane_check(board):
    depth = synth.render_depth(board, T_TRUE, noise_m=0.001)
    r = core.depth_plane_check(depth, K, T_TRUE, board)
    assert r['points'] > 1000
    assert abs(r['offset_mm']) < 0.3 and r['tilt_deg'] < 0.1
    # registration 5 mm too low along the board normal -> depth sees the wood 5 mm higher
    T_low = T_TRUE @ tf.make_T(None, [0, 0, -0.005])
    r = core.depth_plane_check(depth, K, T_low, board)
    assert r['offset_mm'] == pytest.approx(5.0, abs=0.3)


def tilt_about(T, pivot_board, axis_board, deg):
    """T with the board tipped by `deg` about `axis_board` through `pivot_board` (board frame)."""
    R = tf.so3_exp(np.radians(deg) * np.asarray(axis_board, dtype=float))
    p = np.asarray(pivot_board, dtype=float)
    return T @ tf.make_T(R, p - R @ p)


def test_depth_plane_normal_ignores_registration_tilt(board):
    depth = synth.render_depth(board, T_TRUE, noise_m=0.001)
    wrong = tilt_about(T_TRUE, [0, 0, 0], [0, 1, 0], 2.0)
    r = core.depth_plane_check(depth, K, wrong, board)
    assert r['tilt_deg'] == pytest.approx(2.0, abs=0.1)
    assert core.angle_deg(r['normal_cam'], T_TRUE[:3, 2]) < 0.05


def test_level_board_fixes_three_tag_tilt(board):
    """Session 1 failure: a 3-tag fit ~2 deg off in tilt. Levelled to the depth normal, the
    holes come back to sub-mm (here the parent frame is the camera frame)."""
    models = core.tag_models(board)
    ids = [1, 2, 3]
    T_fit = tilt_about(T_TRUE, core.tag_centroid(models, ids), [0.6, 0.8, 0.0], 2.0)
    _, z_raw = hole_errors_mm(board, T_fit)
    assert z_raw > 8.0
    depth = synth.render_depth(board, T_TRUE, noise_m=0.001)
    z_depth = core.depth_plane_check(depth, K, T_fit, board)['normal_cam']
    # table normal 1 deg off the truth: depth must win
    fit = {'table_normal': tf.so3_exp([np.radians(1.0), 0, 0]) @ T_TRUE[:3, 2]}
    T, source = core.level_board(T_fit, models, ids, fit, z_depth)
    assert source == 'depth'
    xy, z = hole_errors_mm(board, T)
    assert xy < 0.5 and z < 0.5


def test_level_board_reference_choice(board):
    models = core.tag_models(board)
    T = tf.make_T(tf.rot_z(0.3) @ tf.so3_exp([0.02, -0.01, 0.0]), [0.0, 0.5, -0.21])
    ids = [1, 2, 3]
    z_depth = tf.so3_exp([0.0, np.radians(1.0), 0.0]) @ [0, 0, 1.0]
    # depth within the gate is used
    F, src = core.level_board(T, models, ids, {}, z_depth)
    assert src == 'depth' and core.angle_deg(F[:3, 2], z_depth) < 1e-6
    # depth too far from the table normal -> table normal
    z_bad = tf.so3_exp([0.0, np.radians(5.0), 0.0]) @ [0, 0, 1.0]
    F, src = core.level_board(T, models, ids, {}, z_bad)
    assert src == 'table (depth rejected)' and core.angle_deg(F[:3, 2], [0, 0, 1]) < 1e-6
    # no depth, or table mode -> table normal
    for fit, zd in (({}, None), ({'level_reference': 'table'}, z_depth)):
        F, src = core.level_board(T, models, ids, fit, zd)
        assert src == 'table' and core.angle_deg(F[:3, 2], [0, 0, 1]) < 1e-6
    # old behaviour (only below 3 tags) leaves a 3-tag fit alone
    F, src = core.level_board(T, models, ids, {'level_prior_below_tags': 3}, z_depth)
    assert src == 'none' and np.allclose(F, T)
    # the visible tags' centroid does not move, yaw is kept
    F, _ = core.level_board(T, models, ids, {}, z_depth)
    c = core.tag_centroid(models, ids)
    np.testing.assert_allclose(F[:3, :3] @ c + F[:3, 3], T[:3, :3] @ c + T[:3, 3], atol=1e-12)
