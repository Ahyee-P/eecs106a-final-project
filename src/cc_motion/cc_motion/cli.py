"""Manual test CLI for the hardware stack (Phase 7): move, plan, scan, sequences, stop.

    ros2 run cc_motion cc move 60 64 [--controller baseline|mpc] [--verify]
    ros2 run cc_motion cc plan 60 64            # plan + checks only, no motion
    ros2 run cc_motion cc pose scan_full        # GoToNamedPose
    ros2 run cc_motion cc scan                  # ScanBoard -> board picture
    ros2 run cc_motion cc sequence trials.yaml [--scan-each] [--repeat N]
    ros2 run cc_motion cc stop                  # safety stop (also clears 'holding')

`sequence` files (YAML): {moves: [[from, to], ...]} or {out_and_back: [[a, b], ...]}
(a -> b then b -> a, so the board ends as it started: good for long unattended trials).
Results are appended to bags/moves/sequence_<time>.jsonl (MoveBall itself also logs).
"""

import argparse
import json
import os
import sys
import time

import numpy as np

CTRL = {'default': 0, 'baseline': 1, 'mpc': 2}
COLOUR = {0: '.', 1: 'K', 2: 'R', 3: 'Y', 4: 'G', 5: 'B', 6: 'W', 255: '?'}
NAMES = {1: 'black', 2: 'red', 3: 'yellow', 4: 'green', 5: 'blue', 6: 'white'}


class Client:
    def __init__(self):
        import rclpy
        from rclpy.action import ActionClient

        from cc_interfaces.action import GoToNamedPose, MoveBall
        from cc_interfaces.srv import ScanBoard
        from cc_tools.ros_util import Spinner
        from std_srvs.srv import Trigger
        rclpy.init()
        self.node = rclpy.create_node('cc_cli')
        self.spin = Spinner(self.node)
        self.MoveBall, self.GoToNamedPose, self.ScanBoard, self.Trigger = (
            MoveBall, GoToNamedPose, ScanBoard, Trigger)
        self.move = ActionClient(self.node, MoveBall, '/cc/move_ball')
        self.pose = ActionClient(self.node, GoToNamedPose, '/cc/go_to_named_pose')
        self.scan_c = self.node.create_client(ScanBoard, '/cc/scan_board')
        self.stop_c = self.node.create_client(Trigger, '/cc/safety_stop')

    @staticmethod
    def wait(fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('timed out')
            time.sleep(0.02)
        return fut.result()

    def move_ball(self, a, b, controller=0, verify=False, quiet=False):
        if not self.move.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/cc/move_ball not available: ros2 run cc_motion move_ball')
        goal = self.MoveBall.Goal()
        goal.from_hole, goal.to_hole, goal.controller = int(a), int(b), int(controller)
        goal.verify_with_scan = bool(verify)

        def fb(m):
            if not quiet:
                f = m.feedback
                print(f'  [{f.stage_name}]' + (f' attempt {f.attempt}' if f.attempt > 1 else ''),
                      flush=True)
        gh = self.wait(self.move.send_goal_async(goal, feedback_callback=fb), 10.0)
        if not gh.accepted:
            return None
        try:
            return self.wait(gh.get_result_async(), 600.0).result
        except KeyboardInterrupt:
            print('cancelling (Ctrl+C) ...')
            self.wait(gh.cancel_goal_async(), 5.0)
            raise

    def scan(self, frames=0):
        if not self.scan_c.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('/cc/scan_board not available: ros2 run cc_perception board_scan')
        req = self.ScanBoard.Request()
        req.num_frames = int(frames)
        return self.wait(self.scan_c.call_async(req), 60.0)

    def go_pose(self, name):
        if not self.pose.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('/cc/go_to_named_pose not available')
        goal = self.GoToNamedPose.Goal()
        goal.name = name
        gh = self.wait(self.pose.send_goal_async(goal), 10.0)
        if not gh.accepted:
            return False, 'rejected (busy?)'
        r = self.wait(gh.get_result_async(), 300.0).result
        return r.success, r.message

    def stop(self):
        if not self.stop_c.wait_for_service(timeout_sec=3.0):
            raise RuntimeError('/cc/safety_stop not available')
        return self.wait(self.stop_c.call_async(self.Trigger.Request()), 5.0)


def print_result(r):
    if r is None:
        print('goal REJECTED (another motion running?)')
        return
    status = 'OK' if r.error_code == 0 else f'FAILED code {r.error_code}'
    print(f'{status}: {r.message}  ({r.duration_s:.1f} s'
          + (', STILL HOLDING A BALL' if r.robot_holding_ball else '') + ')')
    if r.segments:
        print(f'  {"segment":20s} {"ctrl":8s} {"time s":>7s} {"max lat mm":>10s} {"viol":>5s} '
              f'{"min tip mm":>10s} {"final mm":>9s} {"solve ms":>9s}')
        for s in r.segments:
            print(f'  {s.segment:20s} {s.controller:8s} {s.duration_s:7.2f} '
                  f'{s.max_lateral_deviation_m * 1e3:10.2f} {s.corridor_violations:5d} '
                  f'{s.min_tip_height_m * 1e3:10.1f} {s.final_position_error_m * 1e3:9.2f} '
                  + (f'{s.solve_time_mean_ms:4.1f}/{s.solve_time_max_ms:4.1f}'
                     if s.solver_calls else ''))


def scan_to_state(res):
    return {h.hole_id: h.state for h in res.state.holes}


def print_scan(res):
    from cc_tools import paths
    from cc_tools.layouts import render_ascii
    if not res.success:
        print('scan FAILED:', res.message)
        return
    board = paths.load_board()
    st = scan_to_state(res)
    names = {h: NAMES.get(s, 'unknown') for h, s in st.items() if s not in (0,)}
    pic = render_ascii(board, {h: n for h, n in names.items() if n != 'unknown'}, show_ids=True)
    print(pic)
    unknown = sorted(h for h, s in st.items() if s == 255)
    low = sorted((h.hole_id, round(h.confidence, 2)) for h in res.state.holes
                 if h.state != 255 and h.confidence < 0.6)
    print(f'{sum(1 for s in st.values() if s not in (0, 255))} balls; unknown holes: {unknown}; '
          f'low confidence: {low[:12]}; {res.message}')


def load_sequence(path, repeat):
    import yaml
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f) or {}
    moves = [tuple(m) for m in d.get('moves', [])]
    for a, b in d.get('out_and_back', []):
        moves += [(a, b), (b, a)]
    return moves * int(repeat)


def plan_only(a, b):
    """Plan a move against the live robot/board state and print it (no motion)."""
    from cc_motion.plan import Planner, PlanError
    from cc_tools import board_pose, paths
    from cc_tools.gripper import load_cfg
    from cc_tools.ros_util import JointStateCache, Spinner, TfReader, init_node
    node = init_node('cc_plan')
    js, tfr = JointStateCache(node), TfReader(node)
    Spinner(node)
    if not js.wait(5.0):
        print('FAIL: no /joint_states')
        return 1
    q, _, _ = js.latest()
    T_now = tfr.get('base_link', 'tool0', timeout=2.0)
    try:
        T_board, src = board_pose.get(node, tfr, 'auto')
    except board_pose.BoardPoseError as e:
        print('FAIL:', e)
        return 1
    board = paths.load_board()
    P = Planner(board, paths.load_yaml('motion.yaml'), load_cfg())
    t0 = time.monotonic()
    try:
        plan = P.plan_move(a, b, T_board, q, T_now, q)
    except PlanError as e:
        print(f'PLAN FAILED ({e.code}): {e}')
        return 1
    print(f'board from {src}; planned in {time.monotonic() - t0:.2f} s; {plan.notes[0]}')
    C = plan.C
    print(f'model correction at the current pose: {np.linalg.norm(C[:3, 3]) * 1000:.1f} mm')
    for k, s in plan.segments.items():
        print(f'  {k:20s} {len(s.points):3d} points {s.duration:6.2f} s')
    print(f'total arm motion {sum(s.duration for s in plan.segments.values()):.1f} s')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    m = sub.add_parser('move')
    m.add_argument('a', type=int)
    m.add_argument('b', type=int)
    m.add_argument('--controller', choices=list(CTRL), default='default')
    m.add_argument('--verify', action='store_true')
    p = sub.add_parser('plan')
    p.add_argument('a', type=int)
    p.add_argument('b', type=int)
    po = sub.add_parser('pose')
    po.add_argument('name')
    s = sub.add_parser('scan')
    s.add_argument('--frames', type=int, default=0)
    q = sub.add_parser('sequence')
    q.add_argument('file')
    q.add_argument('--repeat', type=int, default=1)
    q.add_argument('--scan-each', action='store_true')
    q.add_argument('--controller', choices=list(CTRL), default='default')
    q.add_argument('--stop-on-fail', action='store_true')
    sub.add_parser('stop')
    args = ap.parse_args(argv)

    if args.cmd == 'plan':
        return plan_only(args.a, args.b)
    c = Client()
    if args.cmd == 'move':
        r = c.move_ball(args.a, args.b, CTRL[args.controller], args.verify)
        print_result(r)
        return 0 if r is not None and r.error_code == 0 else 1
    if args.cmd == 'pose':
        ok, msg = c.go_pose(args.name)
        print(('OK: ' if ok else 'FAILED: ') + msg)
        return 0 if ok else 1
    if args.cmd == 'scan':
        print_scan(c.scan(args.frames))
        return 0
    if args.cmd == 'stop':
        r = c.stop()
        print(r.message)
        return 0
    if args.cmd == 'sequence':
        from cc_tools import paths
        moves = load_sequence(args.file, args.repeat)
        out = os.path.join(paths.data_dir('moves'), f'sequence_{paths.timestamp()}.jsonl')
        print(f'{len(moves)} moves; log {out}')
        ok_n = 0
        for i, (a, b) in enumerate(moves, 1):
            print(f'--- {i}/{len(moves)}: {a} -> {b}')
            t0 = time.monotonic()
            r = c.move_ball(a, b, CTRL[args.controller], quiet=True)
            print_result(r)
            rec = {'i': i, 'from': a, 'to': b, 'wall_s': time.monotonic() - t0,
                   'error_code': None if r is None else r.error_code,
                   'message': None if r is None else r.message,
                   'segments': [] if r is None else [
                       {'segment': s.segment, 'controller': s.controller,
                        'max_lat_mm': s.max_lateral_deviation_m * 1e3,
                        'viol': s.corridor_violations, 'final_mm': s.final_position_error_m * 1e3,
                        'duration_s': s.duration_s, 'solve_mean_ms': s.solve_time_mean_ms,
                        'solve_max_ms': s.solve_time_max_ms} for s in r.segments]}
            if args.scan_each:
                try:
                    sr = c.scan()
                    st = scan_to_state(sr)
                    rec['scan'] = {'from_state': st.get(a), 'to_state': st.get(b)}
                    print(f'  scan: hole {a} = {COLOUR.get(st.get(a), "?")}, '
                          f'hole {b} = {COLOUR.get(st.get(b), "?")}')
                except Exception as e:  # noqa: BLE001
                    rec['scan'] = str(e)
            with open(out, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec) + '\n')
            ok = r is not None and r.error_code == 0
            ok_n += ok
            if not ok and (args.stop_on_fail or (r is not None and r.robot_holding_ball)):
                print('stopping the sequence')
                break
        print(f'=== {ok_n}/{len(moves)} moves OK; log {out}')
        return 0 if ok_n == len(moves) else 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
