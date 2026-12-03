"""Small ROS 2 helpers shared by the cc_tools nodes."""

import threading
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from cc_tools import transforms as tf

UR_JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
             'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


def transform_msg_to_T(msg):
    t, q = msg.translation, msg.rotation
    return tf.T_from_xyz_quat([t.x, t.y, t.z], [q.x, q.y, q.z, q.w])


def fill_transform_msg(msg, T):
    xyz, q = tf.T_to_xyz_quat(T)
    msg.translation.x, msg.translation.y, msg.translation.z = (float(v) for v in xyz)
    msg.rotation.x, msg.rotation.y, msg.rotation.z, msg.rotation.w = (float(v) for v in q)
    return msg


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class Spinner:
    """Spin a node in a background thread so the main thread can run a script."""

    def __init__(self, node):
        self.executor = MultiThreadedExecutor(num_threads=2)
        self.executor.add_node(node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def shutdown(self):
        self.executor.shutdown()


class TfReader:
    def __init__(self, node):
        self.node = node
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node, spin_thread=False)

    def get(self, target, source, stamp=None, timeout=1.0):
        """T_target_source as 4x4 (pose of `source` in `target`)."""
        when = Time() if stamp is None else Time.from_msg(stamp)
        msg = self.buffer.lookup_transform(target, source, when, timeout=Duration(seconds=timeout))
        return transform_msg_to_T(msg.transform)


class JointStateCache:
    """Latest /joint_states in UR joint order, plus a short history for stillness checks."""

    def __init__(self, node, topic='/joint_states'):
        from sensor_msgs.msg import JointState
        self.lock = threading.Lock()
        self.q = None
        self.qd = None
        self.stamp = None
        self.recv = None
        self.history = []
        self.callbacks = []
        node.create_subscription(JointState, topic, self._cb, 50)

    def _cb(self, msg):
        idx = {n: i for i, n in enumerate(msg.name)}
        if not all(j in idx for j in UR_JOINTS):
            return
        q = np.array([msg.position[idx[j]] for j in UR_JOINTS])
        qd = (np.array([msg.velocity[idx[j]] for j in UR_JOINTS])
              if len(msg.velocity) == len(msg.name) else np.zeros(6))
        now = time.monotonic()
        with self.lock:
            self.q, self.qd, self.stamp, self.recv = q, qd, stamp_to_sec(msg.header.stamp), now
            self.history.append((now, q))
            while self.history and now - self.history[0][0] > 2.0:
                self.history.pop(0)
        for cb in self.callbacks:
            cb(msg, q, qd, now)

    def latest(self):
        with self.lock:
            return (None if self.q is None else self.q.copy(),
                    None if self.qd is None else self.qd.copy(), self.recv)

    def wait(self, timeout=5.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.q is not None:
                return True
            time.sleep(0.02)
        return False

    def is_still(self, window=0.5, tol=1e-3):
        with self.lock:
            now = time.monotonic()
            pts = [q for t, q in self.history if now - t <= window]
        if len(pts) < 3:
            return False
        pts = np.array(pts)
        return bool(np.max(pts.max(axis=0) - pts.min(axis=0)) < tol)


def wait_until(pred, timeout, period=0.02):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if pred():
            return True
        time.sleep(period)
    return False


def call_service(node, client, request, timeout=5.0):
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f'service {client.srv_name} not available')
    fut = client.call_async(request)
    if not wait_until(fut.done, timeout):
        raise RuntimeError(f'service {client.srv_name} timed out')
    return fut.result()


def init_node(name, argv=None):
    rclpy.init(args=argv)
    return rclpy.create_node(name)
