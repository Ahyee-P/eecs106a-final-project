"""Hand-E gripper with custom open / closed widths, speed and force.

    ros2 run cc_tools gripper status
    ros2 run cc_tools gripper open                 # to states.open_width (not the full 50 mm)
    ros2 run cc_tools gripper close                # grasp: aims past the ball, low force
    ros2 run cc_tools gripper width 30             # any width in mm
    ros2 run cc_tools gripper calibrate            # EMPTY jaws: measure the register range

The lab's /toggle_gripper only flips between the driver's full open and full close. The
Robotiq URCap on the UR controller also runs a small ASCII server (TCP port 63352) that takes
position (0 = open .. 255 = closed), speed and force, and reports the position and whether
the jaws stopped on an object. This module talks to that server directly, so we get:
  * open  = a width that clears the ball but keeps the fingers away from the neighbours
            (default: board_geometry.yaml grasp.open_width, the width the corridor math uses)
  * close = a target a few mm narrower than the ball, so the jaws always stop ON the ball and
            the squeeze is set by `force` (the lowest setting is ~20 N, plenty for a 20 g ball)
  * real feedback: jaw position and object detection (grasp check).
If the socket is not reachable, use `gripper toggle` (flips via /toggle_gripper; no widths).

Settings: src/cc_bringup/config/gripper.yaml, `states` and `socket`.
"""

import argparse
import os
import re
import socket
import sys
import time

PORT = 63352
# Robotiq Hand-E ranges (manual): force register 0..255 -> 20..185 N, speed 20..150 mm/s
FORCE_N = (20.0, 185.0)
SPEED_MM_S = (20.0, 150.0)
OBJ_TEXT = {0: 'moving', 1: 'stopped on an object while opening',
            2: 'stopped on an object while closing (object held)', 3: 'at the requested width'}


class GripperError(RuntimeError):
    pass


class WidthMap:
    """Linear map between the position register and the jaw opening (m)."""

    def __init__(self, reg_open=0, reg_closed=255, width_open_m=0.050, width_closed_m=0.0):
        self.ro, self.rc = float(reg_open), float(reg_closed)
        self.wo, self.wc = float(width_open_m), float(width_closed_m)
        if self.ro == self.rc or self.wo == self.wc:
            raise ValueError('degenerate gripper calibration')

    @classmethod
    def from_cfg(cls, cal):
        cal = cal or {}
        return cls(cal.get('reg_open', 0), cal.get('reg_closed', 255),
                   cal.get('width_open_m', 0.050), cal.get('width_closed_m', 0.0))

    def reg(self, width_m):
        r = self.ro + (float(width_m) - self.wo) * (self.rc - self.ro) / (self.wc - self.wo)
        return int(min(255, max(0, round(r))))

    def width(self, reg):
        return self.wo + (float(reg) - self.ro) * (self.wc - self.wo) / (self.rc - self.ro)


def frac_to_reg(f):
    return int(min(255, max(0, round(float(f) * 255))))


class RobotiqSocket:
    """Minimal client for the Robotiq URCap gripper server (ASCII, one command per line)."""

    def __init__(self, host, port=PORT, timeout=2.0):
        self.host, self.port = host, int(port)
        self.sock = socket.create_connection((host, self.port), timeout=timeout)
        self.sock.settimeout(timeout)

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    def _cmd(self, line):
        self.sock.sendall((line + '\n').encode('ascii'))
        data = b''
        while not data.endswith(b'\n') and data != b'ack':
            chunk = self.sock.recv(1024)
            if not chunk:
                raise GripperError('gripper server closed the connection')
            data += chunk
        return data.decode('ascii', 'replace').strip()

    def set(self, **vars_):
        # order matters: GTO must come last so the move starts with the new POS/SPE/FOR
        items = [(k, v) for k, v in vars_.items() if k != 'GTO']
        if 'GTO' in vars_:
            items.append(('GTO', vars_['GTO']))
        reply = self._cmd('SET ' + ' '.join(f'{k} {int(v)}' for k, v in items))
        if reply != 'ack':
            raise GripperError(f'gripper did not ack SET ({reply!r})')

    def get(self, var):
        reply = self._cmd(f'GET {var}')
        m = re.match(rf'{var}\s+(-?\d+)', reply)
        if not m:
            raise GripperError(f'unexpected reply to GET {var}: {reply!r}')
        return int(m.group(1))


class Gripper:
    """Commanded-width gripper. `cfg` is gripper.yaml; `open_width_default` from the board."""

    def __init__(self, client, cfg, open_width_default=None):
        self.c = client
        st = dict(cfg.get('states') or {})
        self.map = WidthMap.from_cfg(cfg.get('calibration'))
        ow = st.get('open_width_m', 'auto')
        self.open_width = float(open_width_default if ow in (None, 'auto') else ow)
        self.closed_width = float(st.get('closed_width_m', 0.018))
        self.speed = float(st.get('speed', 0.5))
        self.force = float(st.get('force', 0.1))
        self.timeout = float(st.get('move_timeout_s', 5.0))
        stroke = float(cfg.get('stroke_m', 0.050))
        if not 0.0 <= self.closed_width < self.open_width <= stroke:
            raise ValueError(f'need 0 <= closed_width ({self.closed_width}) < open_width '
                             f'({self.open_width}) <= stroke ({stroke})')

    def status(self):
        sta, obj, pos, flt = (self.c.get(v) for v in ('STA', 'OBJ', 'POS', 'FLT'))
        return {'activated': sta == 3, 'sta': sta, 'obj': obj, 'obj_text': OBJ_TEXT.get(obj, '?'),
                'pos_reg': pos, 'width_m': self.map.width(pos), 'fault': flt}

    def require_active(self):
        if self.c.get('STA') != 3:
            raise GripperError('gripper is not activated (STA != 3). Activate it from the '
                               'pendant/lab tools, or run `gripper activate` with clear jaws '
                               '(activation opens and closes the jaws fully).')

    def activate(self):
        self.c.set(ACT=0)
        time.sleep(0.2)
        self.c.set(ACT=1)
        t0 = time.monotonic()
        while self.c.get('STA') != 3:
            if time.monotonic() - t0 > 10.0:
                raise GripperError('activation timed out')
            time.sleep(0.1)

    def move_width(self, width_m, speed=None, force=None):
        """Move to width_m and wait. Returns the status dict when the jaws stop."""
        self.require_active()
        reg = self.map.reg(width_m)
        spd = frac_to_reg(self.speed if speed is None else speed)
        frc = frac_to_reg(self.force if force is None else force)
        self.c.set(POS=reg, SPE=spd, FOR=frc, GTO=1)
        t0 = time.monotonic()
        while self.c.get('PRE') != reg:     # wait until the request is taken
            if time.monotonic() - t0 > 1.0:
                raise GripperError('gripper did not take the position request')
            time.sleep(0.01)
        while True:
            obj = self.c.get('OBJ')
            if obj != 0:
                break
            if time.monotonic() - t0 > self.timeout:
                raise GripperError('gripper move timed out')
            time.sleep(0.02)
        st = self.status()
        st['target_width_m'] = float(width_m)
        st['target_reg'] = reg
        return st

    def open(self, **kw):
        return self.move_width(self.open_width, **kw)

    def close(self, **kw):
        """Grasp. 'held' is True when the jaws stopped on an object (OBJ = 2)."""
        st = self.move_width(self.closed_width, **kw)
        st['held'] = st['obj'] == 2
        return st


# ------------------------------------------------------------------------------- ROS / CLI
def find_robot_ip(cfg, cli_ip=None, node=None, timeout=3.0):
    """--robot-ip, $CC_ROBOT_IP, gripper.yaml socket.robot_ip, else robot_ip in the URDF."""
    for ip in (cli_ip, os.environ.get('CC_ROBOT_IP'), (cfg.get('socket') or {}).get('robot_ip')):
        if ip:
            return str(ip)
    if node is None:
        return None
    # Read /robot_description with a private probe node spun right here: the caller's node may
    # not be spinning yet (move_ball calls this from its constructor), and then a subscription
    # on it never fires and the socket silently fell back to the toggle gripper.
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    got = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    probe = rclpy.create_node('cc_robot_ip_probe')
    ex = SingleThreadedExecutor()
    try:
        probe.create_subscription(String, '/robot_description',
                                  lambda m: got.setdefault('u', m.data), qos)
        ex.add_node(probe)
        t0 = time.monotonic()
        while 'u' not in got and time.monotonic() - t0 < timeout:
            ex.spin_once(timeout_sec=0.05)
    finally:
        ex.shutdown()
        probe.destroy_node()
    m = re.search(r'name="robot_ip"\s*>\s*([0-9.]+)\s*<', got.get('u', ''))
    return m.group(1) if m else None


def _fmt(st):
    s = (f"width {st['width_m'] * 1000:5.1f} mm (reg {st['pos_reg']:3d}), {st['obj_text']}")
    if 'target_width_m' in st:
        s = f"target {st['target_width_m'] * 1000:5.1f} mm -> " + s
    if st.get('fault'):
        s += f", FAULT {st['fault']}"
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['status', 'open', 'close', 'width', 'calibrate', 'activate',
                                    'toggle'])
    ap.add_argument('value', nargs='?', type=float, help='width in mm (for `width`)')
    ap.add_argument('--speed', type=float, help='0..1 (overrides gripper.yaml)')
    ap.add_argument('--force', type=float, help='0..1 (overrides gripper.yaml)')
    ap.add_argument('--robot-ip')
    args = ap.parse_args(argv)

    from cc_tools import paths
    cfg = load_cfg()

    if args.cmd == 'toggle':
        from std_srvs.srv import Trigger
        from cc_tools.ros_util import Spinner, call_service, init_node
        node = init_node('cc_gripper')
        Spinner(node)
        svc = (cfg.get('interface') or {}).get('toggle_service', '/toggle_gripper')
        r = call_service(node, node.create_client(Trigger, svc), Trigger.Request())
        print(f'{svc}: success={r.success} {r.message} (full open/close; no width control)')
        return 0

    ip = find_robot_ip(cfg, args.robot_ip)
    node = None
    if ip is None:
        from cc_tools.ros_util import Spinner, init_node
        node = init_node('cc_gripper')
        Spinner(node)
        ip = find_robot_ip(cfg, None, node)
    if ip is None:
        print('FAIL: robot IP unknown. Pass --robot-ip, set CC_ROBOT_IP, or set socket.robot_ip '
              'in gripper.yaml.')
        return 1
    port = int((cfg.get('socket') or {}).get('port', PORT))
    try:
        client = RobotiqSocket(ip, port)
    except OSError as e:
        print(f'FAIL: cannot reach the Robotiq URCap server at {ip}:{port} ({e}).\n'
              '  Is the Robotiq URCap installed/running on the pendant? Without it only '
              '`gripper toggle` (full open/close) works.')
        return 1
    try:
        open_default = None
        try:
            open_default = paths.load_board().grasp['open_width']
        except Exception:  # noqa: BLE001
            pass
        g = Gripper(client, cfg, open_default)
        kw = {'speed': args.speed, 'force': args.force}
        if args.cmd == 'status':
            st = g.status()
            print(_fmt(st), '| activated' if st['activated'] else '| NOT activated')
        elif args.cmd == 'activate':
            input('Activation drives the jaws fully open and closed. Jaws clear? Enter > ')
            g.activate()
            print('activated:', _fmt(g.status()))
        elif args.cmd == 'open':
            print('open:', _fmt(g.open(**kw)))
        elif args.cmd == 'close':
            st = g.close(**kw)
            print('close:', _fmt(st), '| BALL HELD' if st['held'] else '| nothing held')
        elif args.cmd == 'width':
            if args.value is None:
                ap.error('width needs a value in mm')
            print(_fmt(g.move_width(args.value / 1000.0, **kw)))
        elif args.cmd == 'calibrate':
            return calibrate(g)
    except GripperError as e:
        print('FAIL:', e)
        return 1
    finally:
        client.close()
    return 0


def load_cfg():
    """gripper.yaml with the measured register calibration (gripper_calibration.yaml) merged in."""
    from cc_tools import paths
    cfg = paths.load_yaml('gripper.yaml')
    cal = paths.load_yaml(CAL_FILE, default={})
    if cal:
        cfg['calibration'] = cal
    return cfg


def calibrate(g):
    """Measure the position register at full open / full close (empty jaws) and save it."""
    from cc_tools import paths
    input('EMPTY jaws, nothing between the fingers. Enter to drive full open then full close > ')
    g.require_active()
    regs = {}
    for name, target in (('open', 0), ('closed', 255)):
        g.c.set(POS=target, SPE=128, FOR=0, GTO=1)
        time.sleep(0.3)
        t0 = time.monotonic()
        while g.c.get('OBJ') == 0 and time.monotonic() - t0 < 5.0:
            time.sleep(0.02)
        regs[name] = g.c.get('POS')
        w = input(f'  {name}: register {regs[name]}. Fingertip gap in mm (calipers; Enter = '
                  f'{"50" if name == "open" else "0"}) > ').strip()
        regs[name + '_w'] = float(w) / 1000.0 if w else (0.050 if name == 'open' else 0.0)
    cal = {'reg_open': regs['open'], 'reg_closed': regs['closed'],
           'width_open_m': regs['open_w'], 'width_closed_m': regs['closed_w'],
           'captured': paths.timestamp()}
    path = paths.save_yaml(CAL_FILE, cal, header=(
        'Hand-E position register <-> fingertip gap. Written by `ros2 run cc_tools gripper '
        'calibrate`.'))
    g.map = WidthMap.from_cfg(cal)
    print(f'saved calibration in {path}: {cal}')
    return 0


CAL_FILE = 'gripper_calibration.yaml'

if __name__ == '__main__':
    sys.exit(main())
