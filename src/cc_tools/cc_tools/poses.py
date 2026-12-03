"""Record and replay named arm poses (scan poses, home, calibration start).

    ros2 run cc_tools capture_pose scan_high --note "whole board in view"
    ros2 run cc_tools go_to_pose scan_high [--speed 0.15]

capture_pose writes joint angles + the tool0 pose into src/cc_bringup/config/named_poses.yaml.
go_to_pose sends ONE slow joint-space trajectory to the scaled joint trajectory controller.
It does NOT check collisions (MoveIt-planned named poses come in Phase 4): only use it between
poses that are high above the board, with the e-stop in hand. It refuses joint moves > 90 deg.
"""

import argparse
import sys
import time

import numpy as np

from cc_tools import paths
from cc_tools import transforms as tf
from cc_tools.ros_util import UR_JOINTS, JointStateCache, Spinner, TfReader, init_node, wait_until

FILE = 'named_poses.yaml'
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
MAX_DELTA = np.radians(90.0)


def capture_main(argv=None):
    ap = argparse.ArgumentParser(description='Save the current arm pose under a name.')
    ap.add_argument('name')
    ap.add_argument('--note', default='')
    args = ap.parse_args(argv)
    node = init_node('cc_capture_pose')
    js = JointStateCache(node)
    tfr = TfReader(node)
    spin = Spinner(node)
    if not js.wait(5.0):
        print('FAIL: no /joint_states')
        return 1
    if not wait_until(lambda: js.is_still(0.5, 5e-4), 5.0):
        print('FAIL: arm is moving')
        return 1
    q, _, _ = js.latest()
    try:
        xyz, quat = tf.T_to_xyz_quat(tfr.get('base_link', 'tool0', timeout=2.0))
    except Exception as e:  # noqa: BLE001
        print(f'FAIL: TF base_link -> tool0: {e}')
        return 1
    data = paths.load_yaml(FILE, default={'joint_names': UR_JOINTS, 'poses': {}})
    data.setdefault('poses', {})
    replaced = args.name in data['poses']
    data['poses'][args.name] = {
        'joints_rad': [round(float(v), 6) for v in q],
        'tool0_xyz_m': [round(float(v), 5) for v in xyz],
        'tool0_quat_xyzw': [round(float(v), 6) for v in quat],
        'captured': paths.timestamp(), 'note': args.note}
    path = paths.save_yaml(FILE, data, header=(
        'Named arm poses (joint angles in joint_names order).\n'
        'Written by `ros2 run cc_tools capture_pose NAME`; replay with `go_to_pose NAME`.'))
    print(f'{"replaced" if replaced else "saved"} pose "{args.name}" in {path}\n'
          f'  q = {np.round(q, 4).tolist()}\n  tool0 = {np.round(xyz, 4).tolist()}')
    spin.shutdown()
    return 0


def go_main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name')
    ap.add_argument('--speed', type=float, default=0.15, help='max joint speed rad/s (<= 0.5)')
    ap.add_argument('--yes', action='store_true')
    args = ap.parse_args(argv)
    if not 0.01 <= args.speed <= 0.5:
        print('speed must be in [0.01, 0.5] rad/s')
        return 2
    poses = paths.load_yaml(FILE, default={}).get('poses', {})
    if args.name not in poses:
        print(f'unknown pose {args.name}; known: {sorted(poses)}')
        return 1
    target = np.array(poses[args.name]['joints_rad'], dtype=float)

    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    node = init_node('cc_go_to_pose')
    js = JointStateCache(node)
    client = ActionClient(node, FollowJointTrajectory, TRAJ_ACTION)
    spin = Spinner(node)
    if not js.wait(5.0):
        print('FAIL: no /joint_states')
        return 1
    q, _, _ = js.latest()
    dq = target - q
    if np.max(np.abs(dq)) > MAX_DELTA:
        print(f'refusing: joint move of {np.degrees(np.max(np.abs(dq))):.0f} deg > 90 deg. '
              'Move closer first (freedrive).')
        return 1
    dur = max(3.0, float(np.max(np.abs(dq))) / args.speed * 1.5)
    print(f'go to "{args.name}" in {dur:.1f} s; joint deltas (deg): '
          f'{np.round(np.degrees(dq), 1).tolist()}')
    if not args.yes and input("Path above the board clear, e-stop in hand? type 'go': ") != 'go':
        return 0
    if not client.wait_for_server(timeout_sec=3.0):
        print(f'FAIL: {TRAJ_ACTION} not available (is scaled_joint_trajectory_controller active?)')
        return 1
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(UR_JOINTS)
    pt = JointTrajectoryPoint()
    pt.positions = [float(v) for v in target]
    pt.velocities = [0.0] * 6
    pt.time_from_start = Duration(sec=int(dur), nanosec=int((dur % 1) * 1e9))
    goal.trajectory.points = [pt]
    fut = client.send_goal_async(goal)
    if not wait_until(fut.done, 5.0) or not fut.result().accepted:
        print('FAIL: goal rejected')
        return 1
    res_fut = fut.result().get_result_async()
    try:
        wait_until(res_fut.done, dur + 30.0)
    except KeyboardInterrupt:
        fut.result().cancel_goal_async()
        print('cancelled')
        time.sleep(0.5)
        return 1
    res = res_fut.result()
    code = res.result.error_code if res else None
    q, _, _ = js.latest()
    err = np.degrees(np.max(np.abs(q - target)))
    print(f'done: error_code={code}, max joint error {err:.2f} deg')
    spin.shutdown()
    return 0 if code == 0 else 1


if __name__ == '__main__':
    sys.exit(capture_main())
