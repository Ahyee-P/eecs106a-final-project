"""move_ball: the MoveBall action server (Phase 4 baseline + MPC hand-off), GoToNamedPose and
a safety stop.

    ros2 run cc_motion move_ball [--ros-args -p gripper:=auto|socket|toggle|none]

Actions / services
  /cc/move_ball          cc_interfaces/action/MoveBall
  /cc/go_to_named_pose   cc_interfaces/action/GoToNamedPose (named_poses.yaml, board-relative)
  /cc/safety_stop        std_srvs/Trigger: cancel everything, arm holds still

Precision segments run on the joint trajectory controller (baseline: dense Cartesian waypoints
on the hole axis) or, per motion.yaml `move_ball.controller`, on the MPC
(/cc/mpc_segment from cc_mpc). Every segment is recorded and scored the same way
(cc_tools.metrics) and returned in the result, so baseline and MPC compare directly.
Each move is also appended to bags/moves/moves_<date>.jsonl.
"""

import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from cc_motion import grippers
from cc_motion.plan import PRECISION, Planner, PlanError
from cc_tools import board_motion, board_pose, metrics, paths, reach
from cc_tools.ros_util import UR_JOINTS, JointStateCache, TfReader

TRAJ_ACTION = '/scaled_joint_trajectory_controller/follow_joint_trajectory'
STAGE = {'CHECKS': 0, 'OPEN_GRIPPER': 1, 'TRANSIT_TO_PICK': 2, 'DESCEND_TO_GRASP': 3,
         'CLOSE_GRIPPER': 4, 'LIFT_OUT': 5, 'TRANSIT_TO_PLACE': 6, 'DESCEND_TO_RELEASE': 7,
         'OPEN_TO_RELEASE': 8, 'RETREAT': 9, 'RETURN': 10, 'VERIFY': 11}
MPC_SEG = {'DESCEND_TO_GRASP': 0, 'LIFT_OUT': 1, 'DESCEND_TO_RELEASE': 2, 'RETREAT': 3}
# MpcSegment errors raised before the arm moved: safe to redo the segment with the baseline
MPC_PRE_MOTION_ERRORS = {1, 2, 10}   # NOT_AT_START, CONTROLLER_SWITCH_FAILED, NOT_REGISTERED


class MoveError(RuntimeError):
    def __init__(self, code, message, holding=False):
        super().__init__(message)
        self.code, self.holding = code, holding


class Recorder:
    """Collects (t, q) from /joint_states while a segment runs."""

    def __init__(self, js):
        self.on = False
        self.buf = []
        js.callbacks.append(self._cb)

    def _cb(self, msg, q, qd, now):
        if self.on:
            self.buf.append((now, q))

    def start(self):
        self.buf = []
        self.on = True

    def stop(self):
        self.on = False
        if not self.buf:
            return np.zeros(0), np.zeros((0, 6))
        t = np.array([b[0] for b in self.buf])
        return t - t[0], np.array([b[1] for b in self.buf])


class MoveBallNode(Node):
    def __init__(self):
        super().__init__('move_ball')
        self.declare_parameter('gripper', '')
        self.cb = ReentrantCallbackGroup()
        self.motion_cfg = paths.load_yaml('motion.yaml')
        self.mcfg = dict(self.motion_cfg.get('move_ball') or {})
        from cc_tools.gripper import load_cfg
        self.gripper_cfg = load_cfg()
        self.board = paths.load_board()
        self.planner = Planner(self.board, self.motion_cfg, self.gripper_cfg)
        self.js = JointStateCache(self)
        self.rec = Recorder(self.js)
        fun = dict((paths.load_yaml('mpc.yaml', default={}).get('mpc') or {}).get('funnel') or {})
        # same funnel-shaped corridor as the MPC, so both controllers are scored alike
        self.funnel = (float(self.board.heights['ball_top'])
                       + float(fun.get('engage_above_ball_top_m', 0.010)),
                       float(fun.get('slope', 0.3)))
        self.tfr = TfReader(self)
        self.traj_client = ActionClient(self, FollowJointTrajectory(), TRAJ_ACTION,
                                        callback_group=self.cb)
        from cc_interfaces.action import GoToNamedPose, MoveBall, MpcSegment
        from cc_interfaces.srv import ScanBoard
        from std_srvs.srv import Trigger
        self.MoveBall, self.MpcSegment, self.ScanBoard = MoveBall, MpcSegment, ScanBoard
        self.mpc_client = ActionClient(self, MpcSegment, '/cc/mpc_segment', callback_group=self.cb)
        self.scan_client = self.create_client(ScanBoard, '/cc/scan_board', callback_group=self.cb)
        from cc_interfaces.srv import RegisterBoard
        self.RegisterBoard = RegisterBoard
        self.reg_client = self.create_client(RegisterBoard, '/cc/register_board',
                                             callback_group=self.cb)
        self._last_board = None
        self.lock = threading.Lock()
        self.busy = False
        self.stop_flag = False
        self.active_traj = None
        self.active_mpc = None
        self.holding = False
        self.speed_scaling = None
        self._placement_cache = (None, None)
        from std_msgs.msg import Float64
        self.create_subscription(Float64, '/speed_scaling_state_broadcaster/speed_scaling',
                                 self._on_scaling, 10, callback_group=self.cb)
        ActionServer(self, MoveBall, '/cc/move_ball', execute_callback=self.exec_move_ball,
                     goal_callback=self._goal_cb, cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=self.cb)
        ActionServer(self, GoToNamedPose, '/cc/go_to_named_pose',
                     execute_callback=self.exec_named_pose, goal_callback=self._goal_cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self.cb)
        self.create_service(Trigger, '/cc/safety_stop', self.on_safety_stop,
                            callback_group=self.cb)
        kind = self.get_parameter('gripper').value or self.mcfg.get('gripper', 'auto')
        try:
            ow = float(self.board.grasp['open_width'])
            self.gripper = grippers.make(kind, self, self.gripper_cfg, self.mcfg, ow,
                                         self.get_logger().warn)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'gripper "{kind}" unavailable: {e}; moves will refuse to '
                                    'run. Restart with -p gripper:=toggle or none.')
            self.gripper = None
        log_dir = paths.data_dir('moves')
        self.log_path = os.path.join(log_dir, f'moves_{paths.timestamp()[:8]}.jsonl')
        self.get_logger().info(
            f'move_ball ready. gripper: {self.gripper.describe() if self.gripper else "NONE"}; '
            f'segment controllers: {self._controllers()}; log: {self.log_path}')

    # ---- small helpers ---------------------------------------------------------------------
    def _on_scaling(self, m):
        self.speed_scaling = float(m.data)

    def _goal_cb(self, goal):
        with self.lock:
            if self.busy:
                self.get_logger().warn('rejecting goal: another motion is running')
                return GoalResponse.REJECT
            self.busy = True
            self.stop_flag = False
        return GoalResponse.ACCEPT

    def _done(self):
        with self.lock:
            self.busy = False

    def _controllers(self):
        c = dict(self.mcfg.get('controller') or {})
        return {s: c.get(s, 'baseline') for s in PRECISION}

    def _check_stop(self, gh):
        if self.stop_flag:
            raise MoveError(13, 'safety stop', self.holding)
        if gh is not None and gh.is_cancel_requested:
            raise MoveError(14, 'cancelled', self.holding)

    def _state(self):
        q, _, recv = self.js.latest()
        if q is None or time.monotonic() - recv > 0.5:
            raise MoveError(7, 'no fresh /joint_states')
        return q

    def _reregister(self, gh):
        """Fresh camera registration (locked) at the start of a move, so a board that was moved
        between moves is followed. The arm is at the return pose (scan_full) and still."""
        client = getattr(self, 'reg_client', None)   # unit tests build the node without it
        if client is None or not self.mcfg.get('reregister_each_move', True):
            return
        self.get_logger().info('re-registering the board (stage CHECKS)')
        req = self.RegisterBoard.Request()
        req.num_frames = int(self.mcfg.get('reregister_frames', 10))
        req.lock = True
        try:
            from cc_tools.ros_util import call_service
            r = call_service(self, client, req,
                             timeout=float(self.mcfg.get('reregister_timeout_s', 15.0)))
            ok, msg = bool(r.success), r.message
        except RuntimeError as e:
            ok, msg = False, str(e)
        if not ok:
            raise MoveError(4, f'could not re-register the board ({msg}). Go to scan_full with '
                               'all three tags in view and the arm still, then retry.')

    def _board(self):
        try:
            T, src = board_pose.get(self, self.tfr, 'auto',
                                    float(self.motion_cfg.get('go_to_pose', {})
                                          .get('board_tf_max_age_s', 2.0)))
        except board_pose.BoardPoseError as e:
            raise MoveError(4, str(e)) from None
        return T

    def _placement_ok(self, T):
        key, res = self._placement_cache
        if key is not None and np.allclose(key, T, atol=1e-3):
            return res
        pc = paths.load_yaml('placement.yaml', default={}).get('placement_check', {})
        res = reach.check(self.board, T, pc, self.planner.tip, run_ik=False)
        self._placement_cache = (T.copy(), res)
        return res

    # ---- trajectory execution --------------------------------------------------------------
    def run_traj(self, traj, gh=None, record=False):
        """Send a Trajectory to the scaled JTC and wait. Returns (t, q) samples if record."""
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        self._check_stop(gh)
        if not traj.points:
            return np.zeros(0), np.zeros((0, 6))
        if not self.traj_client.wait_for_server(timeout_sec=3.0):
            raise MoveError(7, f'{TRAJ_ACTION} not available (scaled JTC active?)')
        goal = FollowJointTrajectory().Goal()
        goal.trajectory.joint_names = list(UR_JOINTS)
        for t, q, v in traj.points:
            pt = JointTrajectoryPoint()
            pt.positions = [float(x) for x in q]
            pt.velocities = [float(x) for x in v]
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))
            goal.trajectory.points.append(pt)
        if record:
            self.rec.start()
        fut = self.traj_client.send_goal_async(goal)
        if not self._wait(fut, 5.0) or not fut.result().accepted:
            self.rec.stop()
            raise MoveError(7, f'{traj.name}: trajectory rejected by the controller')
        h = fut.result()
        self.active_traj = h
        res_fut = h.get_result_async()
        scale = max(0.05, (self.speed_scaling or 100.0) / 100.0)
        timeout = traj.duration / scale * 1.5 + 10.0
        t0 = time.monotonic()
        while not res_fut.done():
            if self.stop_flag or (gh is not None and gh.is_cancel_requested):
                h.cancel_goal_async()
                self._wait(res_fut, 2.0)
                self.rec.stop()
                self.active_traj = None
                self._check_stop(gh)
            if time.monotonic() - t0 > timeout:
                h.cancel_goal_async()
                self.rec.stop()
                raise MoveError(7, f'{traj.name}: timed out ({timeout:.0f} s)', self.holding)
            time.sleep(0.01)
        self.active_traj = None
        samples = self.rec.stop() if record else None
        r = res_fut.result()
        code = r.result.error_code if r else -999
        if code != 0:
            raise MoveError(7, f'{traj.name}: controller error {code} '
                               f'{getattr(r.result, "error_string", "")}', self.holding)
        q = self._state()
        err = float(np.degrees(np.max(np.abs(q - traj.q_end))))
        if err > float(self.mcfg.get('max_final_joint_error_deg', 1.0)):
            raise MoveError(7, f'{traj.name}: ended {err:.2f} deg from the target', self.holding)
        return samples

    def _wait(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                return False
            time.sleep(0.01)
        return True

    # ---- precision segments ----------------------------------------------------------------
    def precision(self, name, traj, plan, T_board, hole, goal_z, gh, results):
        ctrl = self._controllers()[name]
        if self.goal_controller == 1:
            ctrl = 'baseline'
        elif self.goal_controller == 2:
            ctrl = 'mpc'
        if ctrl == 'mpc':
            m = self.run_mpc(name, plan, hole, gh)
            if m is not None:
                results.append(m)
                return
            self.get_logger().warn(f'{name}: MPC could not start; running the baseline instead')
        t, qs = self.run_traj(traj, gh, record=True)
        m = metrics.segment_metrics(t, qs, T_board, self.board.hole_xy(hole), self.planner.tip,
                                    self.planner.r_corridor, goal_z, plan.C, name, 'baseline',
                                    hole, None, *self.funnel)
        results.append(m)

    def run_mpc(self, name, plan, hole, gh):
        """Run one MPC segment. Returns metrics dict, None if it failed before moving (the
        caller then uses the baseline), raises MoveError if it failed mid-motion."""
        if not self.mpc_client.wait_for_server(timeout_sec=2.0):
            if self.mcfg.get('mpc_fallback_before_motion', True):
                return None
            raise MoveError(12, '/cc/mpc_segment not available (start cc_mpc mpc_controller)')
        goal = self.MpcSegment.Goal()
        goal.segment = MPC_SEG[name]
        goal.hole_id = int(hole)
        goal.jaw_yaw_deg = float(math.degrees(plan.tool_yaw_board_rad))
        goal.max_duration_s = 0.0
        fut = self.mpc_client.send_goal_async(goal)
        if not self._wait(fut, 5.0) or not fut.result().accepted:
            return None
        h = fut.result()
        self.active_mpc = h
        rf = h.get_result_async()
        while not rf.done():
            if self.stop_flag or (gh is not None and gh.is_cancel_requested):
                h.cancel_goal_async()
                self._wait(rf, 3.0)
                self.active_mpc = None
                self._check_stop(gh)
            time.sleep(0.01)
        self.active_mpc = None
        res = rf.result().result
        if res.error_code == 0:
            mm = res.metrics
            return {k: getattr(mm, k) for k in (
                'segment', 'controller', 'hole_id', 'duration_s', 'max_lateral_deviation_m',
                'corridor_violations', 'min_tip_height_m', 'final_position_error_m',
                'peak_tcp_accel_mps2', 'peak_tcp_jerk_mps3', 'solver_calls',
                'solve_time_mean_ms', 'solve_time_max_ms', 'deadline_misses',
                'slack_active_steps')}
        if res.error_code in MPC_PRE_MOTION_ERRORS and self.mcfg.get('mpc_fallback_before_motion',
                                                                     True):
            self.get_logger().warn(f'MPC {name}: {res.message}')
            return None
        raise MoveError(12, f'MPC {name} aborted: {res.message}', self.holding)

    # ---- MoveBall --------------------------------------------------------------------------
    def feedback(self, gh, stage, attempt=1):
        fb = self.MoveBall.Feedback()
        fb.stage, fb.stage_name, fb.attempt = STAGE[stage], stage, attempt
        gh.publish_feedback(fb)
        self.get_logger().info(f'[{stage}]' + (f' attempt {attempt}' if attempt > 1 else ''))

    def exec_move_ball(self, gh):
        g = gh.request
        res = self.MoveBall.Result()
        t0 = time.monotonic()
        seg_metrics = []
        self.goal_controller = int(g.controller)
        log = {'from': int(g.from_hole), 'to': int(g.to_hole), 'start': time.time()}
        try:
            self._move(gh, int(g.from_hole), int(g.to_hole), bool(g.verify_with_scan),
                       seg_metrics, log)
            res.error_code, res.message = 0, 'ok'
            gh.succeed()
        except MoveError as e:
            res.error_code, res.message = int(e.code), str(e)
            self.get_logger().error(f'MoveBall {g.from_hole}->{g.to_hole}: {e}')
            if e.code == 14:
                gh.canceled()
            else:
                gh.abort()
        except Exception as e:  # noqa: BLE001 - never leave the action hanging
            res.error_code, res.message = 7, f'internal error: {type(e).__name__}: {e}'
            self.get_logger().error(res.message)
            gh.abort()
        finally:
            self._done()
        res.robot_holding_ball = bool(self.holding)
        res.duration_s = float(time.monotonic() - t0)
        from cc_interfaces.msg import SegmentMetrics
        for m in seg_metrics:
            res.segments.append(metrics.fill_msg(SegmentMetrics(), m))
        log.update({'error_code': res.error_code, 'message': res.message,
                    'duration_s': res.duration_s, 'holding': self.holding,
                    'segments': [metrics.summary_row(m) for m in seg_metrics]})
        self._append_log(log)
        return res

    def _append_log(self, rec):
        try:
            with open(self.log_path, 'a', encoding='utf-8') as f:
                f.write(json.dumps(rec, default=float) + '\n')
        except OSError as e:
            self.get_logger().warn(f'cannot write {self.log_path}: {e}')

    def _move(self, gh, a, b, verify, seg_metrics, log):
        self.feedback(gh, 'CHECKS')
        if self.gripper is None:
            raise MoveError(8, 'no gripper backend (see the node start-up error)')
        if self.holding:
            raise MoveError(8, 'the gripper may still hold a ball from a failed move: take it '
                               'out and call /cc/safety_stop to clear', True)
        self._reregister(gh)
        T_board = self._board()
        if getattr(self, '_last_board', None) is not None:
            dmm = float(np.linalg.norm(T_board[:3, 3] - self._last_board[:3, 3]) * 1e3)
            ddeg = float(np.degrees(abs(math.atan2(T_board[1, 0], T_board[0, 0])
                                        - math.atan2(self._last_board[1, 0],
                                                     self._last_board[0, 0]))))
            if dmm > 2.0 or ddeg > 0.3:
                self.get_logger().warn(f'board moved {dmm:.1f} mm / {ddeg:.1f} deg since the '
                                       'last move: following it')
            log['board_moved_mm'] = round(dmm, 1)
        self._last_board = T_board.copy()
        pres = self._placement_ok(T_board)
        if not pres['ok']:
            raise MoveError(4, 'board placement check failed: ' + pres['message'])
        q_now = self._state()
        try:
            T_now = self.tfr.get('base_link', 'tool0', timeout=1.0)
        except Exception:  # noqa: BLE001
            T_now = None
        if self.mcfg.get('pre_check_with_scan', False) or verify:
            self._pre_scan(a, b)
        q_ret = self._return_q(T_board, q_now)
        try:
            plan = self.planner.plan_move(a, b, T_board, q_now, T_now, q_ret)
        except PlanError as e:
            raise MoveError({'INVALID_HOLE': 1, 'IK_FAILED': 5}.get(e.code, 6), str(e)) from None
        log['plan'] = {'jaw_yaw_board_deg': plan.jaw_yaw_board_deg,
                       'durations_s': {k: round(s.duration, 2) for k, s in plan.segments.items()}}
        z = self.planner.z
        S = plan.segments
        self.feedback(gh, 'OPEN_GRIPPER')
        self._gripper('open')
        self.feedback(gh, 'TRANSIT_TO_PICK')
        self.run_traj(S['TRANSIT_TO_PICK'], gh)

        offsets = [0.0] + [float(d) for d in self.mcfg.get('grasp_retry_z_offsets_m', [])]
        down, lift = S['DESCEND_TO_GRASP'], S['LIFT_OUT']
        for attempt, dz in enumerate(offsets, 1):
            if attempt > 1:
                down, lift = self.planner.retry_grasp(plan, T_board, dz)
            self.feedback(gh, 'DESCEND_TO_GRASP', attempt)
            self.precision('DESCEND_TO_GRASP', down, plan, T_board, a, z['grasp'] + dz, gh,
                           seg_metrics)
            self.feedback(gh, 'CLOSE_GRIPPER', attempt)
            st = self._gripper('close')
            log.setdefault('grasp', []).append({'attempt': attempt, 'dz': dz,
                                                'held': st.get('held'),
                                                'width_m': st.get('width_m')})
            if st.get('held') is False:
                self.get_logger().warn(f'grasp attempt {attempt}: nothing held ({st["message"]})')
                self._gripper('open')
                self.feedback(gh, 'LIFT_OUT', attempt)
                self.run_traj(lift, gh)
                if attempt == len(offsets):
                    self.feedback(gh, 'RETURN')
                    self.run_traj(self._return_from(T_board, plan, a), gh)
                    raise MoveError(9, f'no ball held after {attempt} grasp attempt(s) at hole {a}')
                continue
            self.holding = True
            self.feedback(gh, 'LIFT_OUT', attempt)
            self.precision('LIFT_OUT', lift, plan, T_board, a, z['handoff'], gh, seg_metrics)
            break
        if self.gripper.gives_feedback and self.mcfg.get('check_held_after_lift', True):
            if not self._still_held():
                self.holding = False
                raise MoveError(10, f'ball dropped while lifting out of hole {a}')
        self.feedback(gh, 'TRANSIT_TO_PLACE')
        self.run_traj(S['TRANSIT_TO_PLACE'], gh)
        if self.gripper.gives_feedback and not self._still_held():
            self.holding = False
            raise MoveError(10, f'ball dropped during the transit {a} -> {b}')
        self.feedback(gh, 'DESCEND_TO_RELEASE')
        self.precision('DESCEND_TO_RELEASE', S['DESCEND_TO_RELEASE'], plan, T_board, b,
                       z['release'], gh, seg_metrics)
        self.feedback(gh, 'OPEN_TO_RELEASE')
        self._gripper('open')
        self.holding = False
        time.sleep(float(self.mcfg.get('settle_s', 0.3)))
        self.feedback(gh, 'RETREAT')
        self.precision('RETREAT', S['RETREAT'], plan, T_board, b, z['handoff'], gh, seg_metrics)
        self.feedback(gh, 'RETURN')
        self.run_traj(S['RETURN'], gh)
        if verify:
            self.feedback(gh, 'VERIFY')
            self._post_scan(a, b)

    def _return_q(self, T_board, q_now):
        name = self.mcfg.get('return_pose', 'scan_full')
        entry = paths.load_yaml('named_poses.yaml', default={}).get('poses', {}).get(name)
        if entry is None:
            return np.array(q_now, float)
        q, info = board_motion.solve_named(entry, T_board, q_now)
        if not info['ok']:
            self.get_logger().warn(f'return pose {name}: {info.get("reason")}; returning to the '
                                   'start configuration')
            return np.array(q_now, float)
        return q

    def _return_from(self, T_board, plan, hole):
        z = self.planner.z
        traj = self.planner.vertical(T_board, hole, z['handoff'], z['transit'],
                                     plan.tool_yaw_board_rad, plan.q['handoff_a'], plan.C,
                                     self.planner.cfg['vertical_speed_m_s'], 'pick exit')
        q_ret = self._return_q(T_board, self._state())
        traj.append(self.planner.joint_move(plan.q['transit_a'], q_ret, T_board, 'return'))
        return traj

    def _gripper(self, what):
        try:
            st = getattr(self.gripper, what)()
        except Exception as e:  # noqa: BLE001
            raise MoveError(8, f'gripper {what} failed: {e}', self.holding) from None
        if not st.get('ok', False):
            raise MoveError(8, f'gripper {what} failed: {st.get("message")}', self.holding)
        return st

    def _still_held(self):
        try:
            return self.gripper.g.c.get('OBJ') == 2
        except Exception:  # noqa: BLE001
            return True          # no answer: do not claim a drop

    def _scan(self):
        if not self.scan_client.wait_for_service(timeout_sec=2.0):
            return None
        req = self.ScanBoard.Request()
        fut = self.scan_client.call_async(req)
        if not self._wait(fut, 30.0):
            return None
        r = fut.result()
        return {h.hole_id: h.state for h in r.state.holes} if r.success else None

    def _pre_scan(self, a, b):
        s = self._scan()
        if s is None:
            self.get_logger().warn('pre-check scan unavailable; skipping it')
            return
        if s.get(a) == 0:
            raise MoveError(2, f'hole {a} looks empty')
        if s.get(b) not in (0, 255):
            raise MoveError(3, f'hole {b} looks occupied')

    def _post_scan(self, a, b):
        s = self._scan()
        if s is None:
            return
        if s.get(a) not in (0, 255) or s.get(b) == 0:
            raise MoveError(11, f'after the move hole {a} is {s.get(a)} and hole {b} is '
                                f'{s.get(b)} (0 = empty)')

    # ---- named poses -----------------------------------------------------------------------
    def exec_named_pose(self, gh):
        from cc_interfaces.action import GoToNamedPose
        res = GoToNamedPose.Result()
        try:
            name = gh.request.name
            entry = paths.load_yaml('named_poses.yaml', default={}).get('poses', {}).get(name)
            if entry is None:
                raise MoveError(1, f'unknown pose {name}')
            q_now = self._state()
            T_board = None
            if entry.get('frame', 'base') == 'board':
                T_board = self._board()
            q_t, info = board_motion.solve_named(entry, T_board, q_now)
            if not info['ok']:
                raise MoveError(5, info['reason'])
            if T_board is not None:
                traj = self.planner.joint_move(q_now, q_t, T_board, name)
            else:
                from cc_motion.plan import Trajectory
                d = board_motion.joint_move_duration(q_now, q_t, 0.5, 1.0, 1.0)
                traj = Trajectory(q_now, [(d, q_t, np.zeros(6))], name)
            self.run_traj(traj, gh)
            res.success, res.message = True, f'at {name}'
            gh.succeed()
        except (MoveError, PlanError) as e:
            res.success, res.message = False, str(e)
            gh.abort()
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'internal error: {e}'
            gh.abort()
        finally:
            self._done()
        return res

    # ---- safety stop -----------------------------------------------------------------------
    def on_safety_stop(self, req, resp):
        self.stop_flag = True
        for h in (self.active_traj, self.active_mpc):
            if h is not None:
                h.cancel_goal_async()
        was_holding = self.holding
        if not self.busy:
            self.holding = False      # operator acknowledged / cleared the gripper
            self.stop_flag = False
        resp.success = True
        resp.message = ('stop requested' + (' (holding flag cleared)' if was_holding and
                                            not self.busy else ''))
        self.get_logger().warn(resp.message)
        return resp


def FollowJointTrajectory():
    from control_msgs.action import FollowJointTrajectory as F
    return F


def main(args=None):
    rclpy.init(args=args)
    node = MoveBallNode()
    ex = MultiThreadedExecutor(num_threads=4)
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
