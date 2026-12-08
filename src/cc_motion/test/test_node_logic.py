"""MoveBall node sequencing with ROS stubbed out: stages, grasp retries, drops, MPC fallback,
safety stop and result codes. The ROS plumbing itself is only exercised in the lab."""

import sys
import types

import numpy as np
import pytest


# ---------------------------------------------------------------- minimal ROS stand-ins
def _install_fake_ros():
    if 'rclpy' in sys.modules and not getattr(sys.modules['rclpy'], '_fake', False):
        return                                    # real ROS available: use it

    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        m._fake = True
        sys.modules[name] = m
        return m

    class Any:
        def __init__(self, *a, **k):
            pass

    mod('rclpy', init=lambda *a, **k: None, create_node=lambda *a, **k: None,
        shutdown=lambda: None)
    mod('rclpy.action', ActionClient=Any, ActionServer=Any,
        CancelResponse=types.SimpleNamespace(ACCEPT=1),
        GoalResponse=types.SimpleNamespace(ACCEPT=1, REJECT=0))
    mod('rclpy.callback_groups', ReentrantCallbackGroup=Any)
    mod('rclpy.executors', MultiThreadedExecutor=Any)
    mod('rclpy.node', Node=type('Node', (), {}))
    mod('rclpy.duration', Duration=Any)
    mod('rclpy.time', Time=Any)
    mod('rclpy.qos', QoSProfile=Any, DurabilityPolicy=types.SimpleNamespace(TRANSIENT_LOCAL=1))
    mod('tf2_ros', Buffer=Any, TransformListener=Any)

    class SegmentMetrics:
        pass
    ci = mod('cc_interfaces')
    ci.msg = mod('cc_interfaces.msg', SegmentMetrics=SegmentMetrics)


_install_fake_ros()
from cc_motion import node as N            # noqa: E402
from cc_motion.plan import PRECISION        # noqa: E402


class FakeGH:
    def __init__(self, a=60, b=64, controller=0):
        self.request = types.SimpleNamespace(from_hole=a, to_hole=b, controller=controller,
                                             verify_with_scan=False)
        self.is_cancel_requested = False
        self.stages = []
        self.status = None

    def publish_feedback(self, fb):
        self.stages.append((fb.stage_name, fb.attempt))

    def succeed(self):
        self.status = 'succeeded'

    def abort(self):
        self.status = 'aborted'

    def canceled(self):
        self.status = 'canceled'


class FakeGripper:
    def __init__(self, held=(True,), feedback=True):
        self.held = list(held)
        self.gives_feedback = feedback
        self.calls = []
        self.g = types.SimpleNamespace(c=types.SimpleNamespace(get=lambda v: 2))

    def open(self):
        self.calls.append('open')
        return {'ok': True, 'width_m': 0.0334, 'message': 'open'}

    def close(self):
        self.calls.append('close')
        h = self.held.pop(0) if self.held else True
        return {'ok': True, 'held': h if self.gives_feedback else None, 'width_m': 0.025,
                'message': 'held' if h else 'nothing'}

    def describe(self):
        return 'fake'


class Log:
    def info(self, *a):
        pass

    warn = error = info


@pytest.fixture
def node(board, planner, T_board, scan_pose):
    q0, T0 = scan_pose
    n = object.__new__(N.MoveBallNode)
    n.board, n.planner = board, planner
    n.mcfg = {'grasp_retry_z_offsets_m': [-0.001], 'controller': {}}
    n.motion_cfg = {}
    n.holding, n.stop_flag, n.busy = False, False, True
    n.goal_controller = 0
    n.gripper = FakeGripper()
    n.lock = __import__('threading').Lock()
    n.active_traj = n.active_mpc = None
    n.speed_scaling = 100.0
    n.funnel = (0.032, 0.3)
    n.ran = []
    n.MoveBall = types.SimpleNamespace(
        Feedback=lambda: types.SimpleNamespace(stage=0, stage_name='', attempt=1),
        Result=lambda: types.SimpleNamespace(error_code=0, message='', robot_holding_ball=False,
                                             duration_s=0.0, segments=[]))
    n.get_logger = lambda: Log()
    n._board = lambda: T_board
    n._state = lambda: q0
    n.tfr = types.SimpleNamespace(get=lambda *a, **k: T0)
    n._placement_ok = lambda T: {'ok': True, 'message': 'ok'}
    n._return_q = lambda T, q: q0
    n._append_log = lambda rec: None

    def run_traj(traj, gh=None, record=False):
        n._check_stop(gh)
        n.ran.append(traj.name)
        if record:
            ts = np.array([0.0] + [p[0] for p in traj.points])
            qs = np.array([traj.q0] + [p[1] for p in traj.points])
            return ts, qs
        return None
    n.run_traj = run_traj
    return n


def stage_names(gh):
    return [s for s, _ in gh.stages]


def test_full_sequence(node):
    gh = FakeGH()
    segs, log = [], {}
    node._move(gh, 60, 64, False, segs, log)
    assert stage_names(gh) == ['CHECKS', 'OPEN_GRIPPER', 'TRANSIT_TO_PICK', 'DESCEND_TO_GRASP',
                               'CLOSE_GRIPPER', 'LIFT_OUT', 'TRANSIT_TO_PLACE',
                               'DESCEND_TO_RELEASE', 'OPEN_TO_RELEASE', 'RETREAT', 'RETURN']
    assert [m['segment'] for m in segs] == list(PRECISION)
    assert all(m['controller'] == 'baseline' for m in segs)
    assert all(m['corridor_violations'] == 0 for m in segs)
    assert node.gripper.calls == ['open', 'close', 'open']
    assert node.holding is False
    assert log['grasp'][0]['held'] is True


def test_grasp_retry_then_success(node):
    node.gripper = FakeGripper(held=[False, True])
    gh = FakeGH()
    segs = []
    node._move(gh, 60, 64, False, segs, {})
    assert ('DESCEND_TO_GRASP', 2) in gh.stages
    assert [m['segment'] for m in segs].count('DESCEND_TO_GRASP') == 2
    assert node.gripper.calls == ['open', 'close', 'open', 'close', 'open']


def test_grasp_fails_every_attempt(node):
    node.gripper = FakeGripper(held=[False, False])
    with pytest.raises(N.MoveError) as e:
        node._move(FakeGH(), 60, 64, False, [], {})
    assert e.value.code == 9 and not node.holding
    assert node.ran[-1] in ('pick exit', 'return') or 'return' in node.ran[-1]


def test_drop_after_lift(node):
    node.gripper.g = types.SimpleNamespace(c=types.SimpleNamespace(get=lambda v: 3))
    with pytest.raises(N.MoveError) as e:
        node._move(FakeGH(), 60, 64, False, [], {})
    assert e.value.code == 10 and not node.holding


def test_toggle_gripper_has_no_grasp_check(node):
    node.gripper = FakeGripper(held=[False], feedback=False)    # would be a miss, but unknown
    segs = []
    node._move(FakeGH(), 60, 64, False, segs, {})
    assert len(segs) == 4


def test_mpc_falls_back_before_motion(node):
    node.mcfg['controller'] = {s: 'mpc' for s in PRECISION}
    node.run_mpc = lambda name, plan, hole, gh: None
    segs = []
    node._move(FakeGH(), 60, 64, False, segs, {})
    assert all(m['controller'] == 'baseline' for m in segs)


def test_mpc_segments_used_when_ok(node):
    node.goal_controller = 2
    node.run_mpc = lambda name, plan, hole, gh: {'segment': name, 'controller': 'mpc'}
    segs = []
    node._move(FakeGH(), 60, 64, False, segs, {})
    assert [m['controller'] for m in segs] == ['mpc'] * 4


def test_safety_stop_mid_move(node):
    node.stop_flag = True
    with pytest.raises(N.MoveError) as e:
        node._move(FakeGH(), 60, 64, False, [], {})
    assert e.value.code == 13


def test_refuses_while_holding(node):
    node.holding = True
    with pytest.raises(N.MoveError) as e:
        node._move(FakeGH(), 60, 64, False, [], {})
    assert e.value.code == 8


def test_plan_errors_map_to_codes(node):
    with pytest.raises(N.MoveError) as e:
        node._move(FakeGH(60, 60), 60, 60, False, [], {})
    assert e.value.code == 1


def test_exec_result_and_busy_flag(node):
    gh = FakeGH()
    res = node.exec_move_ball(gh)
    assert gh.status == 'succeeded' and res.error_code == 0 and len(res.segments) == 4
    assert node.busy is False
    node.busy = True
    node.gripper = FakeGripper(held=[False, False])
    gh = FakeGH()
    res = node.exec_move_ball(gh)
    assert gh.status == 'aborted' and res.error_code == 9 and not res.robot_holding_ball
