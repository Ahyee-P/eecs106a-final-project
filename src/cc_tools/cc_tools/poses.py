"""Record and replay arm poses RELATIVE TO THE BOARD, and hover over holes.

    ros2 run cc_tools capture_pose scan_full --note "whole board in view"
    ros2 run cc_tools capture_pose stow --frame base        # a pose that ignores the board
    ros2 run cc_tools go_to_pose scan_full
    ros2 run cc_tools go_to_pose --hole 60 [--height 0.06]  # fingertips 6 cm above hole 60
    ros2 run cc_tools go_to_pose --list

Poses are stored as the tool0 pose in the board frame (plus the joints they were captured
with). go_to_pose looks up where the board is NOW (board_registration TF), so a pose follows
the board when it is moved, and solves IK near the captured configuration.

Before moving, go_to_pose checks that:
  * the board placement lets the arm reach every hole (placement check; for --hole it
    refuses, for named poses it warns and tells you how to move the board),
  * the straight joint path keeps the fingertips and wrist above the board/table plane,
  * no joint turns more than max_joint_delta_deg.
Speed and timing: motion.yaml `go_to_pose` (default 0.8 rad/s peak, 1.5 rad/s^2), scaled
again by the pendant speed slider. It does NOT check collisions with anything but that
plane: keep the e-stop in hand.
"""

import argparse
import sys
import time

import numpy as np

from cc_tools import board_motion, board_pose, paths, reach
from cc_tools.ros_util import UR_JOINTS, JointStateCache, Spinner, TfReader, init_node, wait_until

FILE = 'named_poses.yaml'
TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
HEADER = ('Named arm poses. frame: board = stored relative to the board (board_rel = tool0 in '
          'the board frame)\nand replayed wherever the board is now; frame: base = fixed joints.\n'
          'Written by `ros2 run cc_tools capture_pose NAME`; replay with `go_to_pose NAME`.')


def go_cfg():
    return dict(paths.load_yaml('motion.yaml').get('go_to_pose') or {})


def capture_main(argv=None):
    ap = argparse.ArgumentParser(description='Save the current arm pose under a name.')
    ap.add_argument('name')
    ap.add_argument('--note', default='')
    ap.add_argument('--frame', choices=['board', 'base'], default='board',
                    help='board (default): follow the board; base: fixed joint angles')
    ap.add_argument('--board-source', choices=['auto', 'placement'], default='auto')
    args = ap.parse_args(argv)
    node = init_node('cc_capture_pose')
    js = JointStateCache(node)
    tfr = TfReader(node)
    spin = Spinner(node)
    try:
        if not js.wait(5.0):
            print('FAIL: no /joint_states')
            return 1
        if not wait_until(lambda: js.is_still(0.5, 5e-4), 5.0):
            print('FAIL: arm is moving')
            return 1
        q, _, _ = js.latest()
        try:
            T_tool0 = tfr.get('base_link', 'tool0', timeout=2.0)
        except Exception as e:  # noqa: BLE001
            print(f'FAIL: TF base_link -> tool0: {e}')
            return 1
        T_board, src = None, None
        if args.frame == 'board':
            try:
                T_board, src = board_pose.get(node, tfr, args.board_source,
                                              float(go_cfg().get('board_tf_max_age_s', 2.0)))
            except board_pose.BoardPoseError as e:
                print(f'FAIL: {e}\n  (or capture with --frame base for a board-independent pose)')
                return 1
        entry = board_motion.make_entry(q, T_tool0, args.note, T_board, src)
        data = paths.load_yaml(FILE, default={'joint_names': UR_JOINTS, 'poses': {}})
        data.setdefault('poses', {})
        replaced = args.name in data['poses']
        data['poses'][args.name] = entry
        path = paths.save_yaml(FILE, data, header=HEADER)
        print(f'{"replaced" if replaced else "saved"} pose "{args.name}" ({args.frame} frame) in '
              f'{path}\n  q = {np.round(q, 4).tolist()}\n  tool0 = '
              f'{np.round(T_tool0[:3, 3], 4).tolist()}' + (f'\n  board from {src}' if src else ''))
        return 0
    finally:
        spin.shutdown()


def go_main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('name', nargs='?')
    ap.add_argument('--hole', type=int, help='hover over this hole instead of a named pose')
    ap.add_argument('--height', type=float, help='fingertip height above the wood for --hole (m)')
    ap.add_argument('--speed', type=float, help='peak joint speed rad/s (default from motion.yaml)')
    ap.add_argument('--board-source', choices=['auto', 'placement'], default='auto')
    ap.add_argument('--ignore-placement', action='store_true',
                    help='move even if the placement check fails (named poses only warn anyway)')
    ap.add_argument('--dry-run', action='store_true', help='plan and check, do not move')
    ap.add_argument('--yes', action='store_true', help='no confirmation prompt')
    ap.add_argument('--list', action='store_true')
    args = ap.parse_args(argv)
    cfg = go_cfg()
    poses = paths.load_yaml(FILE, default={}).get('poses', {})
    if args.list:
        for n, e in poses.items():
            print(f"{n:16s} {e.get('frame', 'base'):5s}  {e.get('note', '')}")
        return 0
    if (args.name is None) == (args.hole is None):
        ap.error('give a pose name or --hole N')
    if args.name is not None and args.name not in poses:
        print(f'unknown pose {args.name}; known: {sorted(poses)}')
        return 1
    vmax = float(args.speed or cfg.get('max_joint_speed_rad_s', 0.8))
    if not 0.01 <= vmax <= float(cfg.get('speed_limit_rad_s', 1.5)):
        print(f"speed must be in [0.01, {cfg.get('speed_limit_rad_s', 1.5)}] rad/s")
        return 2
    tip = float(paths.load_yaml('gripper.yaml')['flange_to_tip_m'])
    entry = poses.get(args.name)
    needs_board = args.hole is not None or entry.get('frame', 'base') == 'board'

    node = init_node('cc_go_to_pose')
    js = JointStateCache(node)
    tfr = TfReader(node)
    spin = Spinner(node)
    try:
        return _go(args, cfg, entry, tip, vmax, needs_board, node, js, tfr)
    finally:
        spin.shutdown()


def _go(args, cfg, entry, tip, vmax, needs_board, node, js, tfr):
    if not js.wait(5.0):
        print('FAIL: no /joint_states')
        return 1
    q_now, _, _ = js.latest()
    board = paths.load_board()

    # ---- where is the board, and is it placed so every hole is reachable? -----------------
    T_board = None
    try:
        T_board, src = board_pose.get(node, tfr, args.board_source,
                                      float(cfg.get('board_tf_max_age_s', 2.0)))
        print(f'board pose: {src}')
    except board_pose.BoardPoseError as e:
        if needs_board:
            print(f'FAIL: {e}')
            return 1
        print(f'WARNING: no board pose, so no path check ({e})')
    if T_board is not None and needs_board:
        pc = paths.load_yaml('placement.yaml', default={}).get('placement_check', {})
        res = reach.check(board, T_board, pc, tip)
        print(res['message'] if res['ok'] else 'PLACEMENT CHECK FAILED: ' + res['message'])
        if not res['ok'] and args.hole is not None and not args.ignore_placement:
            print('refusing to move to a hole with this placement (--ignore-placement overrides)')
            return 1

    # ---- target joints ---------------------------------------------------------------------
    if args.hole is not None:
        try:
            board.check_id(args.hole)
            T_now = tfr.get('base_link', 'tool0', timeout=2.0)
        except Exception as e:  # noqa: BLE001
            print(f'FAIL: {e}')
            return 1
        h = float(args.height if args.height is not None else cfg.get('hover_height_m', 0.06))
        floor = float(cfg.get('min_hole_height_m', board.heights['ball_top'] + 0.01))
        if h < floor:
            print(f'refusing: --height {h} is below min_hole_height_m ({floor:.3f} m, '
                  'motion.yaml). Lower approaches belong to the grasp controller.')
            return 1
        if h < float(board.heights['ball_top']) + 0.01:
            print(f'WARNING: tips {h * 100:.1f} cm above the wood is below ball tops + 1 cm '
                  f"({(board.heights['ball_top'] + 0.01) * 100:.1f} cm). Open the gripper and "
                  'make sure the jaws line up with a row of holes (A4b).')
        grip = paths.load_yaml('gripper.yaml')
        q_t, info = board_motion.hole_target(board, T_board, args.hole, h, tip, q_now, T_now,
                                             float(grip.get('jaw_axis_in_tool0_deg', 0.0)))
        what = f'hole {args.hole}, tips {h * 100:.1f} cm above the wood, jaw yaw ' \
               f"{info.get('jaw_yaw_board_deg', 0):.0f} deg (board frame)"
    else:
        q_t, info = board_motion.solve_named(entry, T_board, q_now)
        what = f'"{args.name}" ({info["frame"]} frame'
        if info['frame'] == 'board':
            what += f", moved {info['board_shift_m'] * 100:.1f} cm with the board since capture"
        if info.get('view'):
            v = info['view']
            what += (f"; adaptive view: camera {v['distance_m']:.2f} m from the board, all tags "
                     f"and holes in the image with {v['margin_px']:.0f} px to spare")
        what += ')'
    if not info['ok']:
        print(f"FAIL: {info['reason']}")
        return 1

    # ---- checks ----------------------------------------------------------------------------
    dq = q_t - q_now
    max_d = float(np.degrees(np.max(np.abs(dq))))
    if max_d > float(cfg.get('max_joint_delta_deg', 150)):
        print(f'refusing: joint move of {max_d:.0f} deg > {cfg.get("max_joint_delta_deg", 150)} '
              'deg. Go through an intermediate pose.')
        return 1
    waypoints = [q_t]
    if T_board is not None:
        via = float(cfg.get('via_tip_height_m', board.heights.get('safe_transit_tip', 0.12)))
        waypoints, texts = board_motion.plan_path(q_now, q_t, T_board, tip,
                                                  cfg.get('path_check') or {}, via)
        for t in texts:
            print(f'path: {t}')
        if waypoints is None:
            print('refusing: the joint path dips too close to the board/balls even via '
                  f'{via * 100:.0f} cm. Go through a higher pose first (e.g. scan_full).')
            return 1
        if len(waypoints) > 1:
            print(f'path: going up, across at {via * 100:.0f} cm and down ({len(waypoints)} '
                  'segments) because the direct joint path dips too low')
    acc = float(cfg.get('max_joint_accel_rad_s2', 1.5))
    tmin = float(cfg.get('min_duration_s', 1.0))
    times, prev, t = [], q_now, 0.0
    for q in waypoints:
        t += board_motion.joint_move_duration(prev, q, vmax, acc, tmin)
        times.append(t)
        prev = q
    print(f'go to {what} in {t:.1f} s (peak {vmax:.2f} rad/s); joint deltas (deg): '
          f'{np.round(np.degrees(dq), 1).tolist()}')
    if args.dry_run:
        return 0
    if not (args.yes or cfg.get('confirm', 'enter') == 'none'):
        try:
            input('Enter = go, Ctrl+C = abort (e-stop in hand) > ')
        except (KeyboardInterrupt, EOFError):
            print('aborted')
            return 0
    return _execute(node, js, waypoints, times, info.get('T_base_tool0'), tfr)


def _execute(node, js, waypoints, times, T_expected, tfr):
    """One trajectory through the waypoints, stopping at each (zero velocity/acceleration)."""
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    client = ActionClient(node, FollowJointTrajectory, TRAJ_ACTION)
    if not client.wait_for_server(timeout_sec=3.0):
        print(f'FAIL: {TRAJ_ACTION} not available (is scaled_joint_trajectory_controller active?)')
        return 1
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(UR_JOINTS)
    for q, t in zip(waypoints, times):
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.velocities = [0.0] * 6
        pt.accelerations = [0.0] * 6      # quintic segments: smooth start and stop
        pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        goal.trajectory.points.append(pt)
    target, dur = waypoints[-1], times[-1]
    fut = client.send_goal_async(goal)
    if not wait_until(fut.done, 5.0) or not fut.result().accepted:
        print('FAIL: goal rejected')
        return 1
    res_fut = fut.result().get_result_async()
    try:
        # the pendant speed slider stretches the motion, so allow plenty of time
        wait_until(res_fut.done, dur * 10 + 30.0)
    except KeyboardInterrupt:
        fut.result().cancel_goal_async()
        print('cancelled')
        time.sleep(0.5)
        return 1
    res = res_fut.result()
    code = res.result.error_code if res else None
    q, _, _ = js.latest()
    err = np.degrees(np.max(np.abs(q - target)))
    msg = f'done: error_code={code}, max joint error {err:.2f} deg'
    if T_expected is not None:
        try:
            T = tfr.get('base_link', 'tool0', timeout=1.0)
            d = np.linalg.norm(T[:3, 3] - T_expected[:3, 3]) * 1000
            msg += f', tool0 {d:.1f} mm from target'
        except Exception:  # noqa: BLE001
            pass
    print(msg)
    return 0 if code == 0 else 1


if __name__ == '__main__':
    sys.exit(capture_main())
