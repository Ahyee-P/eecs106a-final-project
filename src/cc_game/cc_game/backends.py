"""Backends for the orchestrator: simulated hardware (tests, terminal play) and ROS."""

import random
import time

from cc_game.orchestrator import MoveResult

# cc_interfaces/HoleState constants
HOLE_COLOURS = {1: 'black', 2: 'red', 3: 'yellow', 4: 'green', 5: 'blue', 6: 'white'}
EMPTY, UNKNOWN = 0, 255


class Console:
    """Operator I/O on the terminal."""

    def ask(self, prompt):
        try:
            return input(prompt)
        except EOFError:
            return 'q'

    def say(self, text):
        print(text, flush=True)


class SimBackend(Console):
    """Perfect (or noisy) perception and a robot that always (or sometimes) succeeds.

    truth: the real board. Human moves must be typed (there is no physical board), unless
    `human_policy` is given (a function state -> path) to simulate the human player.
    """

    def __init__(self, truth, perception=True, fail_prob=0.0, unreadable_prob=0.0, seed=0,
                 scripted_answers=None, quiet=False):
        self.truth = dict(truth)
        self.perception = perception
        self.fail_prob = fail_prob
        self.unreadable_prob = unreadable_prob
        self.rng = random.Random(seed)
        self.answers = list(scripted_answers) if scripted_answers is not None else None
        self.quiet = quiet
        self.log = []
        self.moves = []

    def ask(self, prompt):
        self.log.append(('ask', prompt))
        if self.answers is None:
            return super().ask(prompt)
        ans = self.answers.pop(0) if self.answers else 'q'
        if callable(ans):
            ans = ans(self)
        return ans

    def say(self, text):
        self.log.append(('say', text))
        if not self.quiet:
            super().say(text)

    def scan(self):
        if not self.perception:
            return None
        unknown = {h for h in self.truth if self.rng.random() < self.unreadable_prob}
        return dict(self.truth), unknown

    def move_ball(self, a, b):
        self.moves.append((a, b))
        if self.rng.random() < self.fail_prob:
            return MoveResult(False, 9, 'simulated grasp failure (ball left in place)')
        if a not in self.truth or b in self.truth:
            return MoveResult(False, 2, 'source empty or target occupied')
        self.truth[b] = self.truth.pop(a)
        return MoveResult(True, 0, 'ok', duration_s=0.0)

    def human_move(self, a, b):
        """Simulate the human physically moving a ball (for scripted tests)."""
        self.truth[b] = self.truth.pop(a)

    def typed_move(self, path):
        """A typed human move: in the simulator nobody moves the ball, so do it here."""
        if path[0] in self.truth and path[-1] not in self.truth:
            self.human_move(path[0], path[-1])

    def home(self):
        pass


class RosBackend(Console):
    """MoveBall action + ScanBoard service on the real robot (cc_motion / cc_perception)."""

    def __init__(self, perception=True, scan_frames=0, verify_in_moveball=False,
                 controller=0, home_pose='scan_full'):
        import rclpy
        from rclpy.action import ActionClient

        from cc_interfaces.action import GoToNamedPose, MoveBall
        from cc_interfaces.srv import ScanBoard
        from cc_tools.ros_util import Spinner

        rclpy.init()
        self.node = rclpy.create_node('cc_game')
        self.spin = Spinner(self.node)
        self.MoveBall, self.ScanBoard, self.GoToNamedPose = MoveBall, ScanBoard, GoToNamedPose
        self.move_client = ActionClient(self.node, MoveBall, '/cc/move_ball')
        self.pose_client = ActionClient(self.node, GoToNamedPose, '/cc/go_to_named_pose')
        self.scan_client = self.node.create_client(ScanBoard, '/cc/scan_board')
        self.perception = perception
        self.scan_frames = scan_frames
        self.verify_in_moveball = verify_in_moveball
        self.controller = controller
        self.home_pose = home_pose
        self.on_stage = None            # callback(stage_name, attempt): MoveBall feedback (UI)
        if not self.move_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('/cc/move_ball not available: start `ros2 launch cc_bringup '
                               'game.launch.py` (or `ros2 run cc_motion move_ball`)')
        if perception and not self.scan_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('/cc/scan_board not available (start cc_perception board_scan, '
                               'or play with --no-perception)')

    def _wait(self, fut, timeout):
        t0 = time.monotonic()
        while not fut.done():
            if time.monotonic() - t0 > timeout:
                raise TimeoutError('timed out')
            time.sleep(0.02)
        return fut.result()

    def scan(self):
        if not self.perception:
            return None
        req = self.ScanBoard.Request()
        req.num_frames = int(self.scan_frames)
        req.refresh_registration = False
        try:
            res = self._wait(self.scan_client.call_async(req), 60.0)
        except TimeoutError:
            self.say('scan timed out')
            return {}, set(range(121))
        if not res.success:
            self.say(f'scan failed: {res.message}')
            return {}, set(range(121))
        state, unknown = {}, set()
        for hs in res.state.holes:
            if hs.state == UNKNOWN:
                unknown.add(int(hs.hole_id))
            elif hs.state != EMPTY:
                state[int(hs.hole_id)] = HOLE_COLOURS[int(hs.state)]
        return state, unknown

    def move_ball(self, a, b):
        goal = self.MoveBall.Goal()
        goal.from_hole, goal.to_hole = int(a), int(b)
        goal.controller = int(self.controller)
        goal.verify_with_scan = bool(self.verify_in_moveball)

        def fb(msg):
            f = msg.feedback
            print(f'  [{f.stage_name}]' + (f' attempt {f.attempt}' if f.attempt > 1 else ''),
                  flush=True)
            if self.on_stage is not None:
                self.on_stage(f.stage_name, int(f.attempt))

        t0 = time.monotonic()
        gh = self._wait(self.move_client.send_goal_async(goal, feedback_callback=fb), 10.0)
        if not gh.accepted:
            return MoveResult(False, -1, 'MoveBall goal rejected')
        try:
            res = self._wait(gh.get_result_async(), 300.0).result
        except KeyboardInterrupt:
            gh.cancel_goal_async()
            raise
        segs = [{'segment': s.segment, 'controller': s.controller,
                 'max_lateral_mm': s.max_lateral_deviation_m * 1e3,
                 'duration_s': s.duration_s} for s in res.segments]
        return MoveResult(res.error_code == 0, int(res.error_code), res.message,
                          bool(res.robot_holding_ball), time.monotonic() - t0, {'segments': segs})

    def home(self):
        goal = self.GoToNamedPose.Goal()
        goal.name = self.home_pose
        if self.pose_client.wait_for_server(timeout_sec=2.0):
            gh = self._wait(self.pose_client.send_goal_async(goal), 10.0)
            if gh.accepted:
                self._wait(gh.get_result_async(), 120.0)
