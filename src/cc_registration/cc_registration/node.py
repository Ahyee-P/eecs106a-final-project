"""board_registration node: publishes base_link -> board from the three ArUco tags.

    ros2 run cc_registration board_registration

Subscribes to the colour image + camera_info and /joint_states. While the arm is still, each
image is registered (core.register_frame) and T_base_board = T_base_optical(TF at the image
stamp) @ T_cam_board is levelled (core.level_board: tilt from the aligned-depth plane normal,
else the table normal; the tag fit's own tilt is ~2 deg off at 0.8 m) and goes into a
sliding-window filter. Publishes, at node.rate_hz:
    TF  base_link -> board            (only once a valid estimate exists)
    TF  board -> board_tag_<slot>     (static, expected tag poses, for RViz)
    /cc/registration_status           (cc_interfaces/RegistrationStatus)
    /cc/registration/debug_image      (overlay, ~1 Hz, only when someone subscribes)
Every published pose is also run through the placement check (cc_tools.reach, annulus rule):
status.placement_ok / placement_message say whether every hole is reachable, and a warning
tells the operator how to move the board when it is not.
Service /cc/register_board (cc_interfaces/RegisterBoard): clear the window, fuse num_frames
fresh frames, optionally lock (freeze) the result. A locked pose is republished unchanged
until the next RegisterBoard call.
"""

import threading
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from cc_interfaces.msg import RegistrationStatus
from cc_interfaces.srv import RegisterBoard
from cc_tools import paths, reach
from cc_tools import transforms as tf
from cc_tools.aruco_compat import detect, image_to_gray
from cc_tools.ros_util import TfReader, fill_transform_msg, stamp_to_sec, transform_msg_to_T
from cc_registration import core


class BoardRegistration(Node):
    def __init__(self):
        super().__init__('board_registration')
        self.cfg = paths.load_yaml('registration.yaml')
        self.board = paths.load_board()
        self.models = core.tag_models(self.board)
        self.dict_name, _ = core.detection_params(self.board)
        c, f, n = self.cfg['camera'], self.cfg['filter'], self.cfg['node']
        self.base, self.board_frame = self.cfg['base_frame'], self.cfg['board_frame']
        self.optical = c['optical_frame']
        self.filter = core.StaticFilter(f['window'], f['outlier_mm'], f['outlier_deg'],
                                        f['jump_reset_mm'], f['jump_reset_deg'])
        pr = self.cfg.get('prior', {})
        pl = paths.load_yaml(pr.get('file', 'board_placement.yaml'), default={})
        self.T_prior = (tf.T_from_xyz_quat(pl['translation_m'], pl['quaternion_xyzw'])
                        if pl.get('translation_m') else None)
        if self.T_prior is None:
            self.get_logger().warn('no board_placement.yaml: placement sanity check disabled')

        self.placement_cfg = (paths.load_yaml('placement.yaml', default={})
                              .get('placement_check', {}))
        self.tip = float(paths.load_yaml('gripper.yaml')['flange_to_tip_m'])
        self.placement = None            # (T it was computed for, result)

        self.lock = threading.Lock()
        self.K = self.dist = None
        self.joint_speed, self.joint_stamp, self.last_pos = None, 0.0, None
        self.last_moving_s = float('inf')  # joint_states stamp (s) when the arm last moved
        self.depth = None                # (stamp s, depth in m) of the latest aligned depth image
        self.locked_T = None
        self.status = {'valid': False, 'tags': [], 'rms': float('nan'), 'conf': 0.0}
        self.collect = None              # list being filled by a RegisterBoard call
        self.last_debug = 0.0

        self.bridge = CvBridge()
        self.tfr = TfReader(self)
        self.tfb = TransformBroadcaster(self)
        self.static_tfb = StaticTransformBroadcaster(self)
        self.publish_tag_frames()
        cb = ReentrantCallbackGroup()
        self.create_subscription(CameraInfo, c['info_topic'], self.on_info, 2, callback_group=cb)
        self.create_subscription(Image, c['image_topic'], self.on_image, 2, callback_group=cb)
        if self.cfg['fit'].get('level_reference', 'depth') == 'depth':
            self.create_subscription(Image, c.get('depth_topic',
                                     '/camera/camera/aligned_depth_to_color/image_raw'),
                                     self.on_depth, 2, callback_group=cb)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10, callback_group=cb)
        self.status_pub = self.create_publisher(RegistrationStatus, '/cc/registration_status', 10)
        self.debug_pub = self.create_publisher(Image, '/cc/registration/debug_image', 1)
        self.create_service(RegisterBoard, '/cc/register_board', self.on_register,
                            callback_group=cb)
        self.create_timer(1.0 / float(n['rate_hz']), self.publish, callback_group=cb)
        self.get_logger().info(f'board_registration: tags {sorted(self.models)} '
                               f'({self.dict_name}), camera {self.optical}')

    # ------------------------------------------------------------------ inputs
    def on_info(self, m):
        self.K = np.array(m.k, dtype=float).reshape(3, 3)
        self.dist = np.array(m.d, dtype=float) if len(m.d) else np.zeros(5)

    def on_depth(self, m):
        d = self.bridge.imgmsg_to_cv2(m, desired_encoding='passthrough')
        d = d.astype(np.float32) * (0.001 if m.encoding == '16UC1' else 1.0)
        self.depth = (stamp_to_sec(m.header.stamp), d)

    def depth_normal_base(self, stamp, T_base_cam, T_cam_board):
        """Board normal from the aligned-depth plane, in the base frame, or None."""
        dep = self.depth
        if dep is None or self.K is None:
            return None
        if abs(dep[0] - stamp) > float(self.cfg['camera'].get('max_depth_age_s', 0.5)):
            return None
        chk = core.depth_plane_check(dep[1], self.K, T_cam_board, self.board,
                                     stride=int(self.cfg['fit'].get('depth_stride_px', 8)))
        return None if chk is None else T_base_cam[:3, :3] @ chk['normal_cam']

    def on_joints(self, m):
        """Max joint speed: reported velocities, else finite differences of positions."""
        now = time.monotonic()
        if m.velocity:
            self.joint_speed = float(np.max(np.abs(m.velocity)))
        elif m.position:
            pos, t = np.array(m.position, dtype=float), stamp_to_sec(m.header.stamp)
            if self.last_pos is not None:
                p0, t0 = self.last_pos
                if len(pos) == len(p0) and t - t0 > 1e-3:
                    self.joint_speed = float(np.max(np.abs(pos - p0)) / (t - t0))
            self.last_pos = (pos, t)
        else:
            return
        self.joint_stamp = now
        if self.joint_speed > float(self.cfg['node']['max_joint_speed_rad_s']):
            self.last_moving_s = stamp_to_sec(m.header.stamp)
        elif self.last_moving_s == float('inf'):
            self.last_moving_s = stamp_to_sec(m.header.stamp)   # first message: still from now on

    def camera_pose(self, stamp):
        """T_base_cam at the image stamp. This Python node can fall ~1 s behind on /tf (~430 Hz
        plus two image streams), so a stamped lookup may hit 'extrapolation into the future'.
        Frames are only used while the arm is still, so then the newest transform in the buffer
        is exact if the arm has not moved since that transform's stamp; use it in that case."""
        try:
            return self.tfr.get(self.base, self.optical, stamp, timeout=0.05)
        except Exception:  # noqa: BLE001 - fall back to the latest transform below
            pass
        msg = self.tfr.buffer.lookup_transform(self.base, self.optical, Time())
        if min(stamp_to_sec(msg.header.stamp), stamp_to_sec(stamp)) <= self.last_moving_s:
            raise RuntimeError('newest TF or image is from before the arm stopped; waiting')
        return transform_msg_to_T(msg.transform)

    def arm_still(self):
        n = self.cfg['node']
        return (self.joint_speed is not None and time.monotonic() - self.joint_stamp < 0.5
                and self.joint_speed <= float(n['max_joint_speed_rad_s']))

    def on_image(self, m):
        if self.K is None or (self.locked_T is not None and self.collect is None):
            return
        if not self.arm_still():
            return
        try:
            T_base_cam = self.camera_pose(m.header.stamp)
        except Exception as e:  # noqa: BLE001 - TF not ready yet
            self.get_logger().warn(f'TF {self.base}->{self.optical}: {e}', throttle_duration_sec=5)
            return
        gray = image_to_gray(self.bridge, m)
        prior = tf.inv(T_base_cam) @ self.T_prior if self.T_prior is not None else None
        res = core.register_frame(detect(gray, self.dict_name), self.models, self.K, self.dist,
                                  prior, self.cfg['fit'])
        self.maybe_debug(m, gray, res)
        z_depth = None
        if res.valid and self.cfg['fit'].get('level_reference', 'depth') == 'depth':
            z_depth = self.depth_normal_base(stamp_to_sec(m.header.stamp), T_base_cam,
                                             res.T_cam_board)
        with self.lock:
            self.status.update(tags=res.tag_ids, rms=res.rms_px, conf=res.confidence)
            if not res.valid:
                self.get_logger().info(f'frame rejected: {res.message}', throttle_duration_sec=5)
                return
            T, source = core.level_board(T_base_cam @ res.T_cam_board, self.models, res.tag_ids,
                                         self.cfg['fit'], z_depth)
            if source.startswith('table') and self.cfg['fit'].get('level_reference') == 'depth':
                self.get_logger().warn(f'level prior from table normal ({source}): no usable '
                                       'aligned depth', throttle_duration_sec=10)
            if self.collect is not None:
                self.collect.append(T)
            else:
                self.filter.add(T)

    # ------------------------------------------------------------------ outputs
    def current(self):
        """(T_base_board, n_frames, ok, problems)"""
        if self.locked_T is not None:
            return self.locked_T, 0, True, []
        est = self.filter.estimate()
        if est is None:
            return None, 0, False, ['no valid frame yet']
        problems = []
        if self.T_prior is not None:
            chk = core.compare_to_prior(est.T, self.T_prior, self.cfg.get('prior'))
            if self.cfg.get('prior', {}).get('enforce', True):
                problems = chk['problems']
        return est.T, est.n_used, not problems, problems

    def publish(self):
        with self.lock:
            T, _, ok, problems = self.current()
            st = dict(self.status)
        now = self.get_clock().now().to_msg()
        msg = RegistrationStatus()
        msg.header.stamp, msg.header.frame_id = now, self.base
        msg.valid = bool(T is not None and ok)
        msg.tag_ids_used = [int(i) for i in st['tags']]
        msg.reprojection_rms_px = float(st['rms'])
        msg.confidence = float(st['conf']) if msg.valid else 0.0
        msg.locked = self.locked_T is not None
        if T is not None:
            pl = self.placement_for(T)
            msg.placement_ok = bool(pl['ok'])
            msg.placement_message = pl['message']
            xyz, q = tf.T_to_xyz_quat(T)
            p = msg.board_pose
            p.header = msg.header
            p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in xyz)
            o = p.pose.orientation
            o.x, o.y, o.z, o.w = (float(v) for v in q)
        self.status_pub.publish(msg)
        if problems and T is not None:
            self.get_logger().warn('pose withheld: ' + '; '.join(problems), throttle_duration_sec=5)
        if msg.valid:
            ts = TransformStamped()
            ts.header.stamp, ts.header.frame_id = now, self.base
            ts.child_frame_id = self.board_frame
            fill_transform_msg(ts.transform, T)
            self.tfb.sendTransform(ts)

    def placement_for(self, T):
        """Placement check (annulus rule; IK is left to the motion tools), cached per pose."""
        if self.placement is not None:
            T0, res = self.placement
            if (np.linalg.norm(T0[:3, 3] - T[:3, 3]) < 0.002
                    and tf.rotation_angle_deg(T0[:3, :3].T @ T[:3, :3]) < 0.2):
                return res
        res = reach.check(self.board, T, self.placement_cfg, self.tip, run_ik=False)
        if self.placement is None or res['ok'] != self.placement[1]['ok']:
            if res['ok']:   # separate calls: rclpy fixes the severity of each call site
                self.get_logger().info('placement: ' + res['message'])
            else:
                self.get_logger().warn('placement: ' + res['message'])
        self.placement = (T.copy(), res)
        return res

    def publish_tag_frames(self):
        out = []
        for m in self.models.values():
            ts = TransformStamped()
            ts.header.stamp = self.get_clock().now().to_msg()
            ts.header.frame_id = self.board_frame
            ts.child_frame_id = f'board_tag_{m.slot}'
            fill_transform_msg(ts.transform, m.T_board_tag)
            out.append(ts)
        self.static_tfb.sendTransform(out)

    def maybe_debug(self, m, gray, res):
        if self.debug_pub.get_subscription_count() == 0 or time.monotonic() - self.last_debug < 1.0:
            return
        self.last_debug = time.monotonic()
        if res.T_cam_board is None:
            return
        from cc_registration.evaluate import draw_overlay  # noqa: PLC0415 - debug only
        rgb = np.stack([gray] * 3, axis=-1)
        img = draw_overlay(rgb, self.board, res, res.T_cam_board, self.K, self.dist,
                           [f'tags {res.tag_ids} rms {res.rms_px:.2f}px conf {res.confidence:.2f}'])
        out = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
        out.header = m.header
        self.debug_pub.publish(out)

    # ------------------------------------------------------------------ service
    def on_register(self, req, resp):
        n = int(req.num_frames) or int(self.cfg['filter']['default_num_frames'])
        timeout = float(self.cfg['node']['register_timeout_s'])
        with self.lock:
            self.locked_T = None
            self.filter.clear()
            self.collect = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            with self.lock:
                if len(self.collect) >= n:
                    break
            time.sleep(0.02)
        with self.lock:
            got, self.collect = self.collect, None
            for T in got:
                self.filter.add(T)
            T, used, ok, problems = self.current()
            st = dict(self.status)
        resp.status.header.stamp = self.get_clock().now().to_msg()
        resp.status.header.frame_id = self.base
        resp.status.tag_ids_used = [int(i) for i in st['tags']]
        resp.status.reprojection_rms_px = float(st['rms'])
        if len(got) < max(3, n // 2) or T is None:
            resp.success = False
            resp.message = (f'only {len(got)}/{n} valid frames in {timeout:.0f} s '
                            f'(last: tags {st["tags"]}, arm still: {self.arm_still()})')
            return resp
        if not ok:
            resp.success = False
            resp.message = ('registration failed the sanity check (height / tilt vs the table): '
                            + '; '.join(problems))
            return resp
        est = self.filter.estimate()
        with self.lock:
            if req.lock:
                self.locked_T = T.copy()
        resp.success = True
        resp.status.valid = True
        resp.status.confidence = float(st['conf'])
        resp.status.locked = bool(req.lock)
        xyz, q = tf.T_to_xyz_quat(T)
        p = resp.status.board_pose
        p.header = resp.status.header
        p.pose.position.x, p.pose.position.y, p.pose.position.z = (float(v) for v in xyz)
        p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = (
            float(v) for v in q)
        pl = self.placement_for(T)
        resp.status.placement_ok = bool(pl['ok'])
        resp.status.placement_message = pl['message']
        resp.message = (f'{used} frames fused ({len(got)} collected), spread '
                        f'{est.pos_spread_mm:.2f} mm / {est.rot_spread_deg:.3f} deg'
                        + (', locked' if req.lock else '') + '. ' + pl['message'])
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = BoardRegistration()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
