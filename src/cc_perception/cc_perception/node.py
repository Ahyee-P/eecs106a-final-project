"""board_scan: the ScanBoard service (per-hole EMPTY / colour + confidence).

    ros2 run cc_perception board_scan

/cc/scan_board (cc_interfaces/ScanBoard): waits for the arm to be still, takes num_frames
colour + aligned-depth pairs, and for each:
  * registers the board from the tags IN THAT IMAGE (self-consistent projection, no hand-eye
    error), levelled by the depth-plane normal; falls back to TF base_link -> board composed
    with base_link -> camera if fewer than 2 tags are visible;
  * measures and classifies every hole (cc_perception.core);
then fuses the frames by vote. Holes below perception.yaml calibration.min_confidence are
reported UNKNOWN (255). The arm is NOT moved: callers move it to the scan pose first
(move_ball returns there after every move; `cc pose scan_full` otherwise).
Also publishes /cc/scan_debug (overlay) and saves every scan (colour, depth, labels) under
bags/scans/ so future scans can be labelled and used to recalibrate.
"""

import os
import threading
import time

import numpy as np
import rclpy
import yaml
from cv_bridge import CvBridge
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState

from cc_interfaces.msg import HoleState
from cc_interfaces.srv import ScanBoard
from cc_perception import core, offline
from cc_tools import paths
from cc_tools import transforms as tf
from cc_tools.ros_util import TfReader, stamp_to_sec


class BoardScan(Node):
    def __init__(self):
        super().__init__('board_scan')
        self.cfg = paths.load_yaml('perception.yaml')
        self.model = core.Model(paths.load_yaml(offline.MODEL_FILE))
        self.reg_cfg = paths.load_yaml('registration.yaml')
        self.board = paths.load_board()
        cam = self.reg_cfg['camera']
        self.optical = cam['optical_frame']
        self.bridge = CvBridge()
        self.tfr = TfReader(self)
        self.lock = threading.Lock()
        self.K = None
        self.rgb = None        # (stamp, rgb)
        self.depth = None      # (stamp, depth m)
        self.joint_speed, self.joint_t = None, 0.0
        cb = ReentrantCallbackGroup()
        self.create_subscription(CameraInfo, cam['info_topic'], self.on_info, 2, callback_group=cb)
        self.create_subscription(Image, cam['image_topic'], self.on_image, 2, callback_group=cb)
        self.create_subscription(Image, cam['depth_topic'], self.on_depth, 2, callback_group=cb)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=cb)
        self.debug_pub = self.create_publisher(Image, '/cc/scan_debug', 1)
        self.create_service(ScanBoard, '/cc/scan_board', self.on_scan, callback_group=cb)
        self.get_logger().info('board_scan ready (/cc/scan_board)')

    def on_info(self, m):
        self.K = np.array(m.k, float).reshape(3, 3)

    def on_image(self, m):
        rgb = self.bridge.imgmsg_to_cv2(m, desired_encoding='rgb8')
        with self.lock:
            self.rgb = (stamp_to_sec(m.header.stamp), rgb, m.header.stamp)

    def on_depth(self, m):
        d = self.bridge.imgmsg_to_cv2(m, desired_encoding='passthrough')
        d = d.astype(np.float32) * (0.001 if m.encoding == '16UC1' else 1.0)
        with self.lock:
            self.depth = (stamp_to_sec(m.header.stamp), d)

    def on_joints(self, m):
        if m.velocity:
            self.joint_speed = float(np.max(np.abs(m.velocity)))
            self.joint_t = time.monotonic()

    def _still(self):
        return (self.joint_speed is not None and time.monotonic() - self.joint_t < 0.5
                and self.joint_speed <= float(self.cfg['scan'].get('max_joint_speed_rad_s', 0.01)))

    def _next_pair(self, after, timeout):
        """Next colour image newer than `after` with a depth image within 50 ms."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                c, d = self.rgb, self.depth
            if c is not None and d is not None and c[0] > after and abs(c[0] - d[0]) < 0.05:
                return c, d
            time.sleep(0.01)
        return None, None

    def _pose(self, rgb, depth, stamp):
        T, off, info = offline.frame_pose(rgb, depth, self.K, self.board,
                                          self.reg_cfg.get('fit'))
        if T is not None:
            return T, off, f"tags {info['tags']}"
        try:   # fall back to TF: registration (base -> board) and camera (base -> optical)
            T_base_board = self.tfr.get('base_link', 'board', timeout=0.5)
            T_base_cam = self.tfr.get('base_link', self.optical, stamp, timeout=0.5)
        except Exception as e:  # noqa: BLE001
            return None, 0.0, f'no tags in view and no TF ({type(e).__name__})'
        return tf.inv(T_base_cam) @ T_base_board, 0.0, 'TF fallback'

    def on_scan(self, req, resp):
        sc = self.cfg['scan']
        n = int(req.num_frames) or int(sc.get('num_frames', 3))
        if self.K is None:
            resp.success, resp.message = False, 'no camera_info yet'
            return resp
        t0 = time.monotonic()
        while not self._still():
            if time.monotonic() - t0 > 5.0:
                resp.success, resp.message = False, 'arm is moving (or no /joint_states)'
                return resp
            time.sleep(0.05)
        per_frame, feats, notes = [], [], []
        last = time.time() - 0.05 if self.rgb is None else self.rgb[0]
        for _ in range(n):
            c, d = self._next_pair(last, float(sc.get('frame_timeout_s', 3.0)))
            if c is None:
                break
            last = c[0]
            T, off, how = self._pose(c[1], d[1], c[2])
            if T is None:
                notes.append(how)
                continue
            f = core.hole_features(c[1], d[1], self.K, T, self.board, self.cfg['features'], off)
            lab, cf, _ = core.classify(f, self.model)
            per_frame.append((lab, cf))
            feats.append((c, d, f, how))
        if not per_frame:
            resp.success = False
            resp.message = 'no usable frame: ' + ('; '.join(notes) or 'no images')
            return resp
        labels, conf = core.fuse_frames(per_frame)
        f0 = feats[-1][2]
        min_c = self.model.min_conf
        resp.state.header.stamp = feats[-1][0][2]
        resp.state.header.frame_id = 'board'
        resp.state.num_frames = len(per_frame)
        resp.state.registration_confidence = 1.0 if 'tags' in feats[-1][3] else 0.5
        unknown = 0
        for h in range(self.board.num_holes):
            hs = HoleState()
            hs.hole_id = h
            lab = labels[h]
            if lab == 'unknown' or conf[h] < min_c:
                hs.state = HoleState.UNKNOWN
                unknown += 1
            else:
                hs.state = core.STATE_ID[lab]
            hs.confidence = float(conf[h])
            hgt = f0['height_mm'][h]
            hs.occupancy_height = float(hgt / 1000.0) if np.isfinite(hgt) else float('nan')
            resp.state.holes.append(hs)
        balls = sum(1 for lab in labels if lab not in ('empty', 'unknown'))
        resp.success = True
        resp.message = (f'{balls} balls, {unknown} unknown, {len(per_frame)} frame(s), pose from '
                        f'{feats[-1][3]}')
        self.get_logger().info('scan: ' + resp.message)
        self._debug_and_save(feats[-1], labels, conf)
        return resp

    def _debug_and_save(self, fr, labels, conf):
        (c, d, f, how) = fr
        img = core.draw_overlay(c[1], f, labels, conf, self.model.min_conf)
        sc = self.cfg['scan']
        if sc.get('debug_image', True):
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            msg.header.stamp = c[2]
            self.debug_pub.publish(msg)
        if sc.get('save_dir'):
            try:
                import cv2
                out = os.path.join(paths.data_dir(sc['save_dir']), paths.timestamp())
                os.makedirs(out, exist_ok=True)
                cv2.imwrite(os.path.join(out, 'color.png'), cv2.cvtColor(c[1], cv2.COLOR_RGB2BGR))
                cv2.imwrite(os.path.join(out, 'depth.png'),
                            np.clip(d[1] * 1000.0, 0, 65535).astype(np.uint16))
                cv2.imwrite(os.path.join(out, 'overlay.jpg'), img)
                with open(os.path.join(out, 'scan.yaml'), 'w', encoding='utf-8') as fh:
                    yaml.safe_dump({'labels': {i: lab for i, lab in enumerate(labels)},
                                    'confidence': [round(float(x), 3) for x in conf],
                                    'pose': how, 'K': self.K.tolist(),
                                    'stamp': float(c[0])}, fh, default_flow_style=None)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f'could not save the scan: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = BoardScan()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
