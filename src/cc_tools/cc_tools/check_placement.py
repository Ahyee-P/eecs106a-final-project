"""Check that the arm can reach every hole where the board is now; say how to move it if not.

    ros2 run cc_tools check_placement            # re-register, check, repeat until it passes
    ros2 run cc_tools check_placement --lock     # lock the registration once it passes
    ros2 run cc_tools check_placement --board-source placement --once   # touch_board pose

Run it from a scan pose (all three tags in view) at the start of every session and whenever
the board was bumped. Each round asks board_registration for a fresh fused pose
(/cc/register_board), then runs cc_tools.reach.check: every hole inside the reach band
(placement.yaml) and an IK solution, tool down, above every hole at grasp and transit height.
If it fails it prints ONE instruction (rotate / slide away / slide toward), waits for Enter
and checks again.
"""

import argparse
import sys

from cc_tools import board_pose, paths, reach
from cc_tools.ros_util import Spinner, TfReader, call_service, init_node


def register(node, client, num_frames, lock):
    from cc_interfaces.srv import RegisterBoard
    req = RegisterBoard.Request()
    req.num_frames = int(num_frames)
    req.lock = bool(lock)
    r = call_service(node, client, req, timeout=30.0)
    return r.success, r.message


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--board-source', choices=['auto', 'placement'], default='auto')
    ap.add_argument('--frames', type=int, default=10, help='frames to fuse per registration')
    ap.add_argument('--lock', action='store_true', help='lock the registration once it passes')
    ap.add_argument('--once', action='store_true', help='check once, do not wait for a re-try')
    args = ap.parse_args(argv)
    board = paths.load_board()
    pc = paths.load_yaml('placement.yaml', default={}).get('placement_check', {})
    tip = float(paths.load_yaml('gripper.yaml')['flange_to_tip_m'])
    node = init_node('cc_check_placement')
    tfr = TfReader(node)
    spin = Spinner(node)
    client = None
    if args.board_source == 'auto':
        try:
            from cc_interfaces.srv import RegisterBoard
            client = node.create_client(RegisterBoard, '/cc/register_board')
        except ImportError:
            print('WARNING: cc_interfaces not built: using whatever board TF is published')
    try:
        while True:
            if client is not None:
                try:
                    ok, msg = register(node, client, args.frames, lock=False)
                    print(('registered: ' if ok else 'registration FAILED: ') + msg)
                except RuntimeError as e:
                    print(f'registration service: {e}')
            try:
                T, src = board_pose.get(node, tfr, args.board_source)
            except board_pose.BoardPoseError as e:
                print(f'FAIL: {e}')
                return 1
            res = reach.check(board, T, pc, tip)
            print(f'board pose from {src}')
            print(f"  holes {res['r_min_hole_m']:.3f}-{res['r_max_hole_m']:.3f} m from the base "
                  f"(allowed {pc.get('r_min_m', 0.25)}-{pc.get('r_max_m', 0.87)}), centre "
                  f"{res['centre_r_m']:.3f} m, yaw {res['yaw_err_deg']:+.1f} deg from "
                  f"valley-facing, IK failures {len(res['ik_failures'])}")
            print(('PASS: ' if res['ok'] else 'MOVE THE BOARD: ') + res['message'])
            if res['ok']:
                if args.lock and client is not None:
                    ok, msg = register(node, client, max(args.frames, 20), lock=True)
                    print(('locked: ' if ok else 'lock FAILED: ') + msg)
                return 0
            if args.once:
                return 1
            try:
                input('Move the board, keep the arm still, then press Enter to re-check '
                      '(Ctrl+C to quit) > ')
            except (KeyboardInterrupt, EOFError):
                return 1
    finally:
        spin.shutdown()


if __name__ == '__main__':
    sys.exit(main())
