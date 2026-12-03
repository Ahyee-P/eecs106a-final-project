import numpy as np

from cc_tools import transforms as tf


def random_T(rng):
    return tf.make_T(tf.so3_exp(rng.normal(size=3)), rng.normal(size=3))


def test_quat_roundtrip():
    rng = np.random.default_rng(0)
    for _ in range(200):
        R = tf.so3_exp(rng.normal(size=3) * 2)
        assert np.allclose(tf.quat_to_matrix(tf.matrix_to_quat(R)), R, atol=1e-10)


def test_log_exp_roundtrip_including_near_pi():
    rng = np.random.default_rng(1)
    for _ in range(200):
        w = rng.normal(size=3)
        w = w / np.linalg.norm(w) * rng.uniform(0, np.pi - 1e-4)
        assert np.allclose(tf.so3_exp(tf.so3_log(tf.so3_exp(w))), tf.so3_exp(w), atol=1e-8)
    for axis in np.eye(3):
        R = tf.so3_exp(axis * np.pi)
        assert np.isclose(tf.rotation_angle_deg(R), 180.0)
        assert np.allclose(tf.so3_exp(tf.so3_log(R)), R, atol=1e-6)


def test_inverse():
    rng = np.random.default_rng(2)
    T = random_T(rng)
    assert np.allclose(T @ tf.inv(T), np.eye(4), atol=1e-12)


def test_quat_convention_xyzw():
    q = [0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)]  # +90 deg about z
    assert np.allclose(tf.quat_to_matrix(q) @ [1, 0, 0], [0, 1, 0], atol=1e-12)
