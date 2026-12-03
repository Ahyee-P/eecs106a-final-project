"""Publish the wrist-camera mount as ONE static transform  <parent> -> camera_link.

camera_extrinsics.yaml stores T_parent_optical (parent = tool0 after hand-eye calibration;
the lab's hand-measured wrist_3_link guess before). The RealSense driver already publishes
camera_link -> camera_color_optical_frame, so we read that once from TF and publish
    T_parent_camera_link = T_parent_optical @ inv(T_camera_link_optical)
which keeps a single tree (the lab code gave the optical frame a second parent).

Run by cc_bringup/launch/bringup.launch.py; standalone:  ros2 run cc_tools camera_tf
"""

import sys

import rclpy
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster

from cc_tools import paths
from cc_tools import transforms as tf
from cc_tools.ros_util import TfReader, fill_transform_msg


def main(argv=None):
    rclpy.init(args=argv)
    node = rclpy.create_node('camera_tf')
    cfg = paths.load_yaml('camera_extrinsics.yaml')
    parent = cfg['parent_frame']
    optical = cfg.get('optical_frame', 'camera_color_optical_frame')
    link = cfg.get('camera_link_frame', 'camera_link')
    T_parent_optical = tf.T_from_xyz_quat(cfg['translation_m'], cfg['quaternion_xyzw'])
    node.get_logger().info(f'camera extrinsics ({cfg.get("source", "?")}): {parent} -> {optical}')
    if cfg.get('calibrated') is not True:
        node.get_logger().warn('camera_extrinsics.yaml is NOT calibrated (hand-measured guess). '
                               'Run handeye_calibrate before trusting camera-based poses.')

    reader = TfReader(node)
    br = StaticTransformBroadcaster(node)
    state = {'done': False}

    def try_publish():
        if state['done']:
            return
        try:
            T_link_optical = reader.get(link, optical, timeout=0.0)
        except Exception:  # noqa: BLE001 - RealSense TF not up yet
            node.get_logger().info(f'waiting for {link} -> {optical} from the RealSense driver...',
                                   throttle_duration_sec=5.0)
            return
        msg = TransformStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = parent
        msg.child_frame_id = link
        fill_transform_msg(msg.transform, T_parent_optical @ tf.inv(T_link_optical))
        br.sendTransform(msg)
        state['done'] = True
        node.get_logger().info(f'published static {parent} -> {link}')

    node.create_timer(0.5, try_publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
