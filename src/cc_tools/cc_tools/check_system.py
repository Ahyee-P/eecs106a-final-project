"""Bring-up health check: topics, rates, TF, controllers, camera intrinsics, gripper.

    ros2 run cc_tools check_system [--duration 3]

Prints a PASS / WARN / FAIL table and saves it to bags/<session>/check_system_<time>.yaml.
Read-only: it never commands the robot.
"""

import argparse
import sys
import time

import numpy as np
import yaml
from sensor_msgs.msg import CameraInfo, Image, JointState

from cc_tools import paths
from cc_tools.latency import rate_stats
from cc_tools.ros_util import Spinner, TfReader, init_node, stamp_to_sec

CAM = '/camera/camera'
TOPICS = [  # (topic, type, minimum acceptable Hz)
    ('/joint_states', JointState, 100.0),
    (f'{CAM}/color/image_raw', Image, 10.0),
    (f'{CAM}/color/camera_info', CameraInfo, 10.0),
    (f'{CAM}/aligned_depth_to_color/image_raw', Image, 10.0),
    (f'{CAM}/aligned_depth_to_color/camera_info', CameraInfo, 10.0),
]
TF_PAIRS = [('base_link', 'tool0'), ('tool0', 'camera_link'),
            ('camera_link', 'camera_color_optical_frame'),
            ('base_link', 'camera_color_optical_frame')]
EXPECTED_CONTROLLERS = ['scaled_joint_trajectory_controller', 'forward_velocity_controller',
                        'joint_state_broadcaster']


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--duration', type=float, default=3.0, help='seconds to measure rates')
    ap.add_argument('--session', default='session1')
    args = ap.parse_args(argv)

    node = init_node('cc_check_system')
    stamps = {t: [] for t, _, _ in TOPICS}
    recv_lag = {t: [] for t, _, _ in TOPICS}
    last = {}

    def make_cb(topic):
        def cb(msg):
            now = node.get_clock().now().nanoseconds * 1e-9
            s = stamp_to_sec(msg.header.stamp)
            stamps[topic].append(now)
            recv_lag[topic].append(now - s)
            last[topic] = msg
        return cb

    for topic, typ, _ in TOPICS:
        node.create_subscription(typ, topic, make_cb(topic), 50)
    tfr = TfReader(node)
    spin = Spinner(node)
    print(f'Measuring for {args.duration:.1f} s ...')
    time.sleep(args.duration)

    report, rows = {'topics': {}, 'tf': {}, 'controllers': {}, 'camera': {}}, []

    def row(status, item, detail):
        rows.append((status, item, detail))

    for topic, _, min_hz in TOPICS:
        rs = rate_stats(stamps[topic])
        lag = np.array(recv_lag[topic]) * 1000.0 if recv_lag[topic] else np.array([np.nan])
        report['topics'][topic] = {**rs, 'age_ms_mean': float(np.nanmean(lag)),
                                   'age_ms_max': float(np.nanmax(lag))}
        if rs['n'] == 0:
            row('FAIL', topic, 'no messages')
        else:
            st = 'PASS' if rs['hz'] >= min_hz else 'WARN'
            row(st, topic, f'{rs["hz"]:.1f} Hz (min {min_hz:.0f}), '
                f'max gap {rs["dt_max_ms"]:.0f} ms,'
                f' age {np.nanmean(lag):.1f}/{np.nanmax(lag):.1f} ms mean/max')

    for a, b in TF_PAIRS:
        try:
            T = tfr.get(a, b, timeout=1.0)
            report['tf'][f'{a}->{b}'] = T[:3, 3].round(4).tolist()
            row('PASS', f'TF {a} -> {b}', f'xyz = {np.round(T[:3, 3], 4).tolist()}')
        except Exception as e:  # noqa: BLE001
            row('FAIL', f'TF {a} -> {b}', type(e).__name__)

    info = last.get(f'{CAM}/color/camera_info')
    if info is not None:
        K = np.array(info.k).reshape(3, 3)
        report['camera'] = {'width': int(info.width), 'height': int(info.height),
                            'fx': float(K[0, 0]), 'fy': float(K[1, 1]),
                            'cx': float(K[0, 2]), 'cy': float(K[1, 2]),
                            'distortion_model': str(info.distortion_model),
                            'd': [float(v) for v in info.d]}
        row('INFO', 'colour intrinsics', f'{info.width}x{info.height} fx={K[0, 0]:.1f} '
            f'fy={K[1, 1]:.1f} cx={K[0, 2]:.1f} cy={K[1, 2]:.1f} {info.distortion_model} '
            f'd={np.round(info.d, 4).tolist()}')
        dinfo = last.get(f'{CAM}/aligned_depth_to_color/camera_info')
        if dinfo is not None:
            same = (dinfo.width, dinfo.height) == (info.width, info.height)
            row('PASS' if same else 'FAIL', 'depth aligned to colour',
                f'depth {dinfo.width}x{dinfo.height} vs colour {info.width}x{info.height}')

    try:
        from controller_manager_msgs.srv import ListControllers
        from cc_tools.ros_util import call_service
        cli = node.create_client(ListControllers, '/controller_manager/list_controllers')
        res = call_service(node, cli, ListControllers.Request(), timeout=3.0)
        states = {c.name: c.state for c in res.controller}
        report['controllers'] = states
        for name in EXPECTED_CONTROLLERS:
            st = states.get(name)
            row('PASS' if st else 'FAIL', f'controller {name}', st or 'not loaded')
        others = sorted(set(states) - set(EXPECTED_CONTROLLERS))
        row('INFO', 'other controllers', ', '.join(f'{n}={states[n]}' for n in others) or '-')
    except Exception as e:  # noqa: BLE001
        row('FAIL', 'controller_manager', str(e))

    names = node.get_service_names_and_types()
    grip = [f'{n} [{",".join(t)}]' for n, t in names if 'grip' in n.lower()]
    row('PASS' if grip else 'WARN', 'gripper services', '; '.join(grip) or 'none found')
    report['gripper_services'] = grip
    gtopics = [n for n, _ in node.get_topic_names_and_types() if 'grip' in n.lower()]
    row('INFO', 'gripper topics', ', '.join(gtopics) or 'none')
    report['gripper_topics'] = gtopics

    print()
    for st, item, detail in rows:
        print(f'[{st:4s}] {item:45s} {detail}')
    out = f'{paths.data_dir(args.session)}/check_system_{paths.timestamp()}.yaml'
    with open(out, 'w', encoding='utf-8') as f:
        yaml.safe_dump(report, f, sort_keys=False)
    print(f'\nSaved {out}')
    spin.shutdown()
    node.destroy_node()
    return 1 if any(r[0] == 'FAIL' for r in rows) else 0


if __name__ == '__main__':
    sys.exit(main())
