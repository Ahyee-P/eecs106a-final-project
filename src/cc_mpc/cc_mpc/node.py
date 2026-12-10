"""mpc_controller: the /cc/mpc_segment action server (constrained MPC on the precision segments).

    ros2 run cc_mpc mpc_controller
    ros2 service call /cc/mpc_benchmark std_srvs/srv/Trigger {}   # timing check, NO motion

Called by move_ball when motion.yaml `move_ball.controller.<SEGMENT>` is `mpc` (or a MoveBall
goal asks for controller=2). For one goal:

  1. board pose from TF (base_link -> board, registration) and the model correction C from
     the measured tool0 pose (TF) at the segment start;
  2. pre-motion checks (nothing has moved yet, move_ball may fall back to the baseline):
     pendant speed slider at 100 % (velocity commands are scaled by it), TCP on the hole axis
     at the start height (NOT_AT_START), board registered (NOT_REGISTERED);
     then one warm-up solve at the start state (the first real step starts warm);
  3. switch scaled_joint_trajectory_controller -> forward_velocity_controller
     (CONTROLLER_SWITCH_FAILED if refused);
  4. run the loop (cc_mpc.runner: 50 Hz MPC, 250 Hz velocity ramp, safety layer);
  5. ALWAYS: zero velocity, switch back to scaled_joint_trajectory_controller;
  6. score the recorded segment with cc_tools.metrics (same scoring as the baseline) and
     write bags/mpc/<time>_<segment>_h<hole>.csv.

/cc/mpc_benchmark (std_srvs/Trigger): runs the control loop's timing for node.benchmark_s
seconds at the current arm pose WITHOUT moving it (no controller switch; zero commands go to
/cc/mpc_benchmark_cmd, not to the robot) and reports solve times and deadline misses with the
whole stack running. Run it before the first MPC move of a session.

Config: src/cc_bringup/config/mpc.yaml (mpc / safety / node).
"""

import math
import os
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from cc_mpc import runner as R
from cc_mpc import safety as S
from cc_mpc.mpc import SegmentMPC
from cc_tools import board_pose, metrics, paths, ur_kin
from cc_tools import transforms as tf
from cc_tools.ros_util import JointStateCache, TfReader

VEL_TOPIC = '/forward_velocity_controller/commands'
VEL_CTRL = 'forward_velocity_controller'
TRAJ_CTRL = 'scaled_joint_trajectory_controller'
SEGMENTS = ['DESCEND_TO_GRASP', 'LIFT_OUT', 'DESCEND_TO_RELEASE', 'RETREAT']
CONTROLLER_SWITCH_FAILED, NOT_REGISTERED = 2, 10


def segment_heights(board, seg):
    """(z_start, z_goal) fingertip heights (board frame) of a precision segment."""
    h = board.heights
    hand, grasp, rel = (float(h['mpc_handoff_tip']), float(h['grasp_tip']),
                        float(h['release_tip']))
    return {'DESCEND_TO_GRASP': (hand, grasp), 'LIFT_OUT': (grasp, hand),
            'DESCEND_TO_RELEASE': (hand, rel), 'RETREAT': (rel, hand)}[seg]


def write_csv(path, log):
    """Per-step log: time, joints, commanded velocities (one row per stream tick)."""
    with open(path, 'w') as f:
        f.write('t,' + ','.join(f'q{i}' for i in range(6)) + ','
                + ','.join(f'v{i}' for i in range(6)) + '\n')
        for t, q, v in zip(log['t'], log['q'], log['v_cmd']):
            f.write(f'{t:.4f},' + ','.join(f'{x:.6f}' for x in q) + ','
                    + ','.join(f'{x:.5f}' for x in v) + '\n')


class RosIO:
    """The runner's I/O on ROS: joint states, velocity publisher, cancel flags."""

    def __init__(self, node, gh):
        self.node, self.gh = node, gh

    def now(self):
        return time.monotonic()

    def sleep_until(self, t):
        d = t - time.monotonic()
        if d > 0:
            time.sleep(d)

    def state(self):
        q, _, recv = self.node.js.latest()
        if q is None:
            return None, float('inf')
        return q, time.monotonic() - recv

    def publish(self, v):
        from std_msgs.msg import Float64MultiArray
        self.node.pub.publish(Float64MultiArray(data=[float(x) for x in v]))

    def cancelled(self):
        return self.node.stop_flag or self.gh.is_cancel_requested

    def fault(self):
        """Abort if the speed scaling drops while streaming (it scales velocity commands)."""
        need = float(self.node.node_cfg.get('require_speed_scaling', 100.0))
        sc = self.node.speed_scaling
        if need > 0 and sc is not None and sc < need - 0.5:
            return S.TRACKING_ERROR, f'speed scaling dropped to {sc:.0f}% while streaming'
        return None

    def feedback(self, info):
        now = time.monotonic()
        if now - getattr(self, '_last_fb', 0.0) < 0.1:      # 10 Hz is plenty
            return
        self._last_fb = now
        fb = self.node.MpcSegment.Feedback()
        fb.tip_height_m = float(info['p'][2])
        fb.lateral_deviation_m = float(info['lateral'])
        fb.solve_time_ms = float(info['solve_ms'])
        fb.slack_active = bool(info['slack_active'])
        self.gh.publish_feedback(fb)


class MpcNode(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        from cc_interfaces.action import MpcSegment
        from std_msgs.msg import Float64, Float64MultiArray
        from std_srvs.srv import Trigger

        from cc_tools.gripper import load_cfg
        from cc_tools.velocity_test import ControllerSwitcher
        self.MpcSegment = MpcSegment
        self.cb = ReentrantCallbackGroup()
        cfg = paths.load_yaml('mpc.yaml', default={})
        self.mpc_cfg = dict(cfg.get('mpc') or {})
        self.safety_cfg = dict(cfg.get('safety') or {})
        self.node_cfg = dict(R.NODE_DEFAULTS)
        self.node_cfg.update(cfg.get('node') or {})
        self.motion_cfg = paths.load_yaml('motion.yaml')
        self.board = paths.load_board()
        self.tip = float(load_cfg()['flange_to_tip_m'])
        self.r_corridor = float(self.board.grasp['r_corridor'])
        self.z_floor = float(self.board.heights['min_tip'])
        fun = dict(self.mpc_cfg.get('funnel') or {})
        self.z_engage = (float(self.board.heights['ball_top'])
                         + float(fun.get('engage_above_ball_top_m', 0.010)))
        self.funnel_slope = float(fun.get('slope', 0.3))
        self.js = JointStateCache(self)
        self.tfr = TfReader(self)
        self.pub = self.create_publisher(Float64MultiArray, VEL_TOPIC, 10)
        self.switcher = ControllerSwitcher(self)
        self.speed_scaling = None
        self.create_subscription(Float64, '/speed_scaling_state_broadcaster/speed_scaling',
                                 self._on_scaling, 10, callback_group=self.cb)
        self.lock = threading.Lock()
        self.busy = False
        self.stop_flag = False
        ActionServer(self, MpcSegment, '/cc/mpc_segment', execute_callback=self.execute,
                     goal_callback=self._goal_cb, cancel_callback=lambda g: CancelResponse.ACCEPT,
                     callback_group=self.cb)
        self.create_service(Trigger, '/cc/mpc_stop', self._on_stop, callback_group=self.cb)
        self.bench_pub = self.create_publisher(Float64MultiArray, '/cc/mpc_benchmark_cmd', 10)
        self.create_service(Trigger, '/cc/mpc_benchmark', self._on_benchmark,
                            callback_group=self.cb)
        self.log_dir = paths.data_dir('mpc')
        self.get_logger().info(
            f'mpc_controller ready: dt {self.mpc_cfg.get("dt", 0.02)} s, horizon '
            f'{self.mpc_cfg.get("horizon", 20)}, corridor {self.r_corridor * 1000:.1f} mm '
            f'(funnel above {self.z_engage * 1000:.1f} mm), logs in {self.log_dir}')

    # ------------------------------------------------------------------------------------
    def _on_scaling(self, m):
        self.speed_scaling = float(m.data)

    def _on_stop(self, req, res):
        self.stop_flag = True
        res.success, res.message = True, 'MPC stop requested'
        return res

    def _goal_cb(self, goal):
        with self.lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def _result(self, gh, code, msg, m=None, abort=True):
        res = self.MpcSegment.Result()
        res.error_code, res.message = int(code), str(msg)
        if m is not None:
            metrics.fill_msg(res.metrics, m)
        if code == 0:
            gh.succeed()
        elif code == R.CANCELLED:
            gh.canceled()
        else:
            gh.abort()
        if code == 0:   # separate calls: rclpy fixes the severity of each call site
            self.get_logger().info(f'mpc_segment -> {code}: {msg}')
        else:
            self.get_logger().error(f'mpc_segment -> {code}: {msg}')
        return res

    # ------------------------------------------------------------------------------------
    def execute(self, gh):
        try:
            return self._execute(gh)
        finally:
            with self.lock:
                self.busy = False
                self.stop_flag = False

    def _execute(self, gh):
        g = gh.request
        if g.segment >= len(SEGMENTS):
            return self._result(gh, S.SOLVER_FAILED, f'unknown segment {g.segment}')
        seg = SEGMENTS[g.segment]
        hole = int(g.hole_id)
        # ---- inputs: board, correction, state --------------------------------------------
        try:
            T_board, _ = board_pose.get(self, self.tfr, 'auto', float(
                self.motion_cfg.get('go_to_pose', {}).get('board_tf_max_age_s', 2.0)))
        except board_pose.BoardPoseError as e:
            return self._result(gh, NOT_REGISTERED, str(e))
        q, _, recv = self.js.latest()
        if q is None or time.monotonic() - recv > 0.5:
            return self._result(gh, S.STALE_JOINT_STATES, 'no fresh /joint_states')
        try:
            T_meas = self.tfr.get('base_link', 'tool0', timeout=1.0)
            C = T_meas @ tf.inv(ur_kin.fk(q))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'no tool0 TF ({e}); using C = identity')
            C = np.eye(4)
        need = float(self.node_cfg.get('require_speed_scaling', 100.0))
        if need > 0 and (self.speed_scaling is None or self.speed_scaling < need - 0.5):
            return self._result(gh, R.NOT_AT_START, (
                f'speed scaling is {self.speed_scaling}% (needs {need:.0f}%: velocity commands '
                'are scaled by the pendant slider, the MPC would run slower than it plans)'))
        z0, z1 = segment_heights(self.board, seg)
        mpc = SegmentMPC(self.mpc_cfg, self.tip, T_board, C, self.board.hole_xy(hole),
                         self.r_corridor, self.z_floor, math.radians(g.jaw_yaw_deg),
                         z_engage=self.z_engage)
        mpc.set_reference(z0, z1)
        scfg = dict(self.safety_cfg)
        if g.max_duration_s > 0:
            scfg['max_duration_s'] = float(g.max_duration_s)
        io = RosIO(self, gh)
        run = R.SegmentRunner(mpc, S.Safety(scfg), io, self.node_cfg)
        ok, why = run.check_start(z0)
        if not ok:
            return self._result(gh, R.NOT_AT_START, why)
        q_now, _ = io.state()
        mpc.prime(q_now)                      # warm start before anything moves
        # ---- switch, run, switch back ------------------------------------------------------
        tout = float(self.node_cfg.get('switch_timeout_s', 2.0))
        try:
            self.switcher.switch([VEL_CTRL], [TRAJ_CTRL], tout)
        except Exception as e:  # noqa: BLE001
            self._switch_back(tout)
            return self._result(gh, CONTROLLER_SWITCH_FAILED, (
                f'{e}. Is {VEL_CTRL} loaded? `ros2 control list_controllers`; if missing: '
                f'`ros2 control load_controller --set-state inactive {VEL_CTRL}`'))
        try:
            code, msg, log = run.run()
            time.sleep(float(self.node_cfg.get('settle_s', 0.1)))
        finally:
            back_err = self._switch_back(tout)
        if back_err:
            code, msg = CONTROLLER_SWITCH_FAILED, f'{msg}; SWITCH BACK FAILED: {back_err}'
        # ---- score and log -------------------------------------------------------------------
        solver = {'solve_times_ms': log['solve_ms'], 'deadline_misses': log['deadline_misses'],
                  'slack_active_steps': log['slack_active_steps']}
        m = metrics.segment_metrics(np.array(log['t']), np.array(log['q']).reshape(-1, 6),
                                    T_board, self.board.hole_xy(hole), self.tip, self.r_corridor,
                                    z1, C, seg, 'mpc', hole, solver, self.z_engage,
                                    self.funnel_slope)
        try:
            name = f'{paths.timestamp()}_{seg}_h{hole}.csv'
            write_csv(os.path.join(self.log_dir, name), log)
        except OSError as e:
            self.get_logger().warn(f'could not write the MPC log: {e}')
        self.get_logger().info(
            f'{seg} h{hole}: {m["duration_s"]:.2f} s, max lateral '
            f'{m["max_lateral_deviation_m"] * 1000:.2f} mm, final error '
            f'{m["final_position_error_m"] * 1000:.2f} mm, solve '
            f'{m["solve_time_mean_ms"]:.1f}/{m["solve_time_max_ms"]:.1f} ms, '
            f'{m["deadline_misses"]} misses, {m["slack_active_steps"]} slack steps')
        return self._result(gh, code, msg, m)

    # ------------------------------------------------------------------------------------
    def _on_benchmark(self, req, res):
        with self.lock:
            if self.busy:
                res.success, res.message = False, 'busy: an MPC segment is running'
                return res
            self.busy = True
        try:
            res.success, res.message = self._benchmark()
        except Exception as e:  # noqa: BLE001
            res.success, res.message = False, f'benchmark failed: {type(e).__name__}: {e}'
        finally:
            with self.lock:
                self.busy = False
        (self.get_logger().info if res.success else self.get_logger().warn)(
            f'mpc_benchmark: {res.message}')
        return res

    def _benchmark(self):
        """The real loop timing at the current pose, arm still: an MPC holding the TCP where
        it is (same QP size as a segment), zero commands on /cc/mpc_benchmark_cmd."""
        q, _, recv = self.js.latest()
        if q is None or time.monotonic() - recv > 0.5:
            return False, 'no fresh /joint_states'
        try:
            T_board, _ = board_pose.get(self, self.tfr, 'auto', 2.0)
            z_engage, z_floor = self.z_engage, self.z_floor
        except board_pose.BoardPoseError:
            T_board, z_engage, z_floor = np.eye(4), None, None   # base frame stands in
        T = np.linalg.inv(T_board) @ ur_kin.fk(q, self.tip)
        p, R = T[:3, 3], T[:3, :3]
        yaw = math.atan2(R[1, 0], R[0, 0])
        if z_floor is None or p[2] < z_floor:
            z_floor = p[2] - 0.05
        mpc = SegmentMPC(self.mpc_cfg, self.tip, T_board, np.eye(4), p[:2], self.r_corridor,
                         z_floor, yaw, z_engage=z_engage)
        mpc.set_reference(p[2], p[2])
        node = self

        class BenchIO:
            now = staticmethod(time.monotonic)

            @staticmethod
            def sleep_until(t):
                d = t - time.monotonic()
                if d > 0:
                    time.sleep(d)

            @staticmethod
            def state():
                qq, _, rr = node.js.latest()
                return qq, time.monotonic() - rr

            @staticmethod
            def publish(v):
                from std_msgs.msg import Float64MultiArray
                node.bench_pub.publish(Float64MultiArray(data=[float(x) for x in v]))

        stats = R.benchmark(mpc, BenchIO, float(self.node_cfg.get('benchmark_s', 5.0)),
                            float(self.node_cfg.get('stream_rate_hz', 250.0)),
                            float(self.safety_cfg.get('deadline_factor', 1.5)),
                            self.node_cfg.get('gil_switch_interval_s', 0.02))
        return R.benchmark_verdict(stats, self.safety_cfg)

    def _switch_back(self, tout):
        """Back to the trajectory controller (retried). Returns an error string or ''."""
        err = ''
        for _ in range(3):
            try:
                st = self.switcher.states()
                if st.get(TRAJ_CTRL) == 'active' and st.get(VEL_CTRL) != 'active':
                    return ''
                self.switcher.switch([TRAJ_CTRL], [VEL_CTRL], tout)
                return ''
            except Exception as e:  # noqa: BLE001
                err = str(e)
                time.sleep(0.2)
        self.get_logger().fatal(
            f'COULD NOT SWITCH BACK TO {TRAJ_CTRL}: {err}. Run: ros2 control switch_controllers '
            f'--deactivate {VEL_CTRL} --activate {TRAJ_CTRL}')
        return err


def main(argv=None):
    rclpy.init(args=argv)
    node = MpcNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            from std_msgs.msg import Float64MultiArray
            node.pub.publish(Float64MultiArray(data=[0.0] * 6))
        except Exception:  # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
