"""Gripper back-ends for MoveBall: one interface, three implementations.

    open()  -> dict(ok, width_m or None, message)
    close() -> dict(ok, held: True / False / None (unknown), width_m, message)

socket  Robotiq URCap server (cc_tools.gripper.Gripper): commanded widths, force, and an
        object-detected flag, so a missed grasp is detected right away.
toggle  the lab /toggle_gripper service (full open / full close, no feedback). We track the
        jaw state ourselves from a state the operator confirms at start-up
        (move_ball.toggle_initial_state); `held` is always None (unknown).
none    no gripper (dry runs: plans and arm motion only).
"""

import time


class GripperBackend:
    kind = 'none'
    gives_feedback = False

    def open(self):
        return {'ok': True, 'width_m': None, 'message': 'no gripper'}

    def close(self):
        return {'ok': True, 'held': None, 'width_m': None, 'message': 'no gripper'}

    def describe(self):
        return self.kind


class SocketGripper(GripperBackend):
    kind = 'socket'
    gives_feedback = True

    def __init__(self, gripper_cfg, robot_ip, open_width_default):
        from cc_tools.gripper import Gripper, RobotiqSocket
        port = int((gripper_cfg.get('socket') or {}).get('port', 63352))
        self.client = RobotiqSocket(robot_ip, port)
        self.g = Gripper(self.client, gripper_cfg, open_width_default)
        self.g.require_active()

    def open(self):
        st = self.g.open()
        return {'ok': True, 'width_m': st['width_m'], 'message': st['obj_text']}

    def close(self):
        st = self.g.close()
        return {'ok': True, 'held': bool(st['held']), 'width_m': st['width_m'],
                'message': st['obj_text']}

    def describe(self):
        return (f'socket (open {self.g.open_width * 1000:.1f} mm, close '
                f'{self.g.closed_width * 1000:.1f} mm, force {self.g.force:.2f})')


class ToggleGripper(GripperBackend):
    kind = 'toggle'

    def __init__(self, node, service='/toggle_gripper', initial_state='open', wait_s=1.0):
        from std_srvs.srv import Trigger
        self.Trigger = Trigger
        self.node = node
        self.client = node.create_client(Trigger, service)
        if initial_state not in ('open', 'closed'):
            raise ValueError('toggle_initial_state must be open or closed')
        self.state = initial_state
        self.wait_s = float(wait_s)

    def _toggle(self):
        from cc_tools.ros_util import call_service
        r = call_service(self.node, self.client, self.Trigger.Request(), timeout=5.0)
        time.sleep(self.wait_s)              # no feedback: give the jaws time to move
        self.state = 'closed' if self.state == 'open' else 'open'
        return r.success, r.message

    def open(self):
        if self.state == 'open':
            return {'ok': True, 'width_m': None, 'message': 'already open (tracked)'}
        ok, msg = self._toggle()
        return {'ok': ok, 'width_m': None, 'message': msg}

    def close(self):
        if self.state == 'closed':
            return {'ok': True, 'held': None, 'width_m': None,
                    'message': 'already closed (tracked)'}
        ok, msg = self._toggle()
        return {'ok': ok, 'held': None, 'width_m': None, 'message': msg}

    def describe(self):
        return f'toggle (tracked state: {self.state}; full open/close, no grasp feedback)'


def make(kind, node, gripper_cfg, move_cfg, open_width_default, logger=print):
    """Build the configured gripper backend. 'auto' = socket if reachable, else toggle."""
    if kind == 'none':
        return GripperBackend()
    if kind in ('socket', 'auto'):
        from cc_tools.gripper import find_robot_ip
        ip = find_robot_ip(gripper_cfg, None, node)
        try:
            if ip is None:
                raise OSError('robot IP unknown (set CC_ROBOT_IP or gripper.yaml socket.robot_ip)')
            return SocketGripper(gripper_cfg, ip, open_width_default)
        except Exception as e:  # noqa: BLE001
            if kind == 'socket':
                raise
            logger(f'gripper: URCap socket not usable ({e}); falling back to /toggle_gripper')
    svc = (gripper_cfg.get('interface') or {}).get('toggle_service', '/toggle_gripper')
    return ToggleGripper(node, svc, move_cfg.get('toggle_initial_state', 'open'),
                         move_cfg.get('toggle_wait_s', 1.0))
