"""Session-1 velocity-controller test: switch controllers, move ONE joint a few degrees and back.

    ros2 run cc_tools velocity_test --joint wrist_3_joint --vel 0.05

What it measures (saved to bags/<session>/velocity_test_<time>.{csv,yaml}):
  * controller switch time (trajectory -> velocity and back)
  * /joint_states rate, jitter and message age
  * command -> response latency (10 % / 50 % threshold and cross-correlation)
  * plateau gain measured/commanded (run at two pendant speed-slider settings to see whether
    the slider scales velocity commands)

Safety: hard caps |v| <= 0.2 rad/s and displacement <= 0.3 rad; trapezoid profile; aborts to
zero velocity if /joint_states goes stale (> 0.1 s), any other joint moves > 0.02 rad, or the
tested joint deviates > 0.05 rad from the integrated command. On EVERY exit (normal, abort,
Ctrl+C, exception) it streams zeros, waits for the arm to stop and switches back to the
controller(s) that were active before. Keep the pendant e-stop in hand anyway.
"""

import argparse
import csv
import sys
import time

import numpy as np
import yaml
from builtin_interfaces.msg import Duration as DurationMsg
from std_msgs.msg import Float64MultiArray

from cc_tools import paths
from cc_tools.latency import analyse, trapezoid_profile
from cc_tools.ros_util import UR_JOINTS, JointStateCache, Spinner, call_service, init_node

VEL_TOPIC = '/forward_velocity_controller/commands'
VEL_CTRL = 'forward_velocity_controller'
# controllers that claim the arm's joint command interfaces and must be off while streaming
MOTION_CTRLS = ['scaled_joint_trajectory_controller', 'joint_trajectory_controller',
                'forward_position_controller', 'passthrough_trajectory_controller',
                'freedrive_mode_controller']
MAX_VEL, MAX_DISP = 0.2, 0.3
STALE_S, OTHER_TOL, TRACK_TOL = 0.1, 0.02, 0.05


class Abort(RuntimeError):
    pass


class ControllerSwitcher:
    def __init__(self, node):
        from controller_manager_msgs.srv import ListControllers, SwitchController
        self.node = node
        self.SwitchController = SwitchController
        self.ListControllers = ListControllers
        self.list_cli = node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.switch_cli = node.create_client(SwitchController,
                                             '/controller_manager/switch_controller')

    def states(self):
        res = call_service(self.node, self.list_cli, self.ListControllers.Request(), 3.0)
        return {c.name: c.state for c in res.controller}

    def switch(self, activate, deactivate, timeout=2.0):
        req = self.SwitchController.Request()
        req.activate_controllers = list(activate)
        req.deactivate_controllers = list(deactivate)
        req.strictness = self.SwitchController.Request.STRICT
        req.activate_asap = True
        req.timeout = DurationMsg(sec=int(timeout), nanosec=int((timeout % 1) * 1e9))
        t0 = time.monotonic()
        res = call_service(self.node, self.switch_cli, req, timeout + 3.0)
        dt = (time.monotonic() - t0) * 1000.0
        if not res.ok:
            raise RuntimeError(f'switch_controller refused (activate={activate}, '
                               f'deactivate={deactivate})')
        st = self.states()
        bad = [c for c in activate if st.get(c) != 'active'] + \
              [c for c in deactivate if st.get(c) == 'active']
        if bad:
            raise RuntimeError(f'controller states after switch are wrong: {bad} ({st})')
        return dt


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--joint', default='wrist_3_joint', choices=UR_JOINTS)
    ap.add_argument('--vel', type=float, default=0.05, help='peak |velocity| rad/s (<= 0.2)')
    ap.add_argument('--ramp', type=float, default=0.5, help='ramp time s')
    ap.add_argument('--hold', type=float, default=1.0, help='constant-velocity time s')
    ap.add_argument('--rate', type=float, default=50.0, help='command rate Hz (MPC uses 50)')
    ap.add_argument('--label', default='', help='free text saved with the results, e.g. slider=30')
    ap.add_argument('--session', default='session1')
    ap.add_argument('--dry-run', action='store_true', help='check everything, do not switch/move')
    ap.add_argument('--yes', action='store_true', help='skip the confirmation prompt')
    args = ap.parse_args(argv)

    v, T, disp = trapezoid_profile(abs(args.vel), args.ramp, args.hold)
    if abs(args.vel) > MAX_VEL or disp > MAX_DISP or not 5.0 <= args.rate <= 500.0:
        print(f'refusing: |vel| <= {MAX_VEL} rad/s, displacement <= {MAX_DISP} rad '
              f'(got {disp:.3f}), 5 <= rate <= 500 Hz')
        return 2
    j = UR_JOINTS.index(args.joint)

    node = init_node('cc_velocity_test')
    js = JointStateCache(node)
    pub = node.create_publisher(Float64MultiArray, VEL_TOPIC, 10)
    sw = ControllerSwitcher(node)
    log_js = []  # (recv_monotonic, ros_now, stamp, q_j, qd_j)

    def on_js(msg, q, qd, now):
        log_js.append((now, node.get_clock().now().nanoseconds * 1e-9,
                       msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, q[j], qd[j]))
    js.callbacks.append(on_js)
    spin = Spinner(node)

    def publish(vel_j):
        m = Float64MultiArray()
        cmd = [0.0] * 6
        cmd[j] = float(np.clip(vel_j, -MAX_VEL, MAX_VEL))
        m.data = cmd
        pub.publish(m)

    if not js.wait(5.0):
        print('FAIL: no /joint_states (is enable_comms running?)')
        return 1
    states = sw.states()
    print('controllers:', ', '.join(f'{k}={v_}' for k, v_ in sorted(states.items())))
    if VEL_CTRL not in states:
        print(f'FAIL: {VEL_CTRL} is not loaded by the controller manager')
        return 1
    was_active = [c for c in MOTION_CTRLS if states.get(c) == 'active']
    if not js.is_still(0.5, 2e-3):
        print('FAIL: the arm is moving (stop freedrive / other motion first)')
        return 1
    q0, _, _ = js.latest()
    print(f'\nPLAN: {args.joint} (index {j}) from {q0[j]:+.4f} rad:\n'
          f'  +{disp:.3f} rad ({np.degrees(disp):.1f} deg) at up to {abs(args.vel):.3f} rad/s, '
          f'pause, then back; {2 * T + 1.0:.1f} s of motion, commands at {args.rate:.0f} Hz.\n'
          f'  switch: deactivate {was_active or "-"} -> activate {VEL_CTRL}, and back afterwards.')
    if args.dry_run:
        print('dry run: nothing switched or moved.')
        spin.shutdown()
        return 0
    if not args.yes and input("E-stop in hand, area clear? type 'go': ").strip() != 'go':
        print('cancelled')
        spin.shutdown()
        return 0

    dt = 1.0 / args.rate
    log_cmd = []  # (monotonic, v)
    result = {'joint': args.joint, 'vel': abs(args.vel), 'ramp': args.ramp, 'hold': args.hold,
              'rate': args.rate, 'label': args.label, 'previously_active': was_active}
    switched, aborted = False, None
    try:
        result['switch_in_ms'] = sw.switch([VEL_CTRL], was_active)
        switched = True
        print(f'switched to {VEL_CTRL} in {result["switch_in_ms"]:.0f} ms')
        segments = [(0.3, lambda t: 0.0), (T, v), (1.0, lambda t: 0.0),
                    (T, lambda t: -v(t)), (0.5, lambda t: 0.0)]
        expected = q0[j]
        t_next = time.monotonic()
        for duration, prof in segments:
            t_seg = time.monotonic()
            while True:
                t = time.monotonic() - t_seg
                if t > duration:
                    break
                cmd = prof(t)
                publish(cmd)
                now = time.monotonic()
                log_cmd.append((now, cmd))
                expected += cmd * dt
                q, _, recv = js.latest()
                if now - recv > STALE_S:
                    raise Abort(f'/joint_states stale ({(now - recv) * 1000:.0f} ms)')
                others = np.delete(np.abs(q - q0), j)
                if others.max() > OTHER_TOL:
                    raise Abort(f'another joint moved {others.max():.3f} rad')
                if abs(q[j] - expected) > TRACK_TOL:
                    raise Abort(f'tracking error {q[j] - expected:+.3f} rad')
                t_next += dt
                time.sleep(max(0.0, t_next - time.monotonic()))
    except (Abort, KeyboardInterrupt, Exception) as e:  # noqa: BLE001 - always stop safely
        aborted = f'{type(e).__name__}: {e}'
        print(f'\nABORT: {aborted}')
    finally:
        t_stop = time.monotonic()
        while time.monotonic() - t_stop < 0.5 or (time.monotonic() - t_stop < 3.0
                                                 and not js.is_still(0.3, 1e-3)):
            publish(0.0)
            time.sleep(dt)
        if switched:
            try:
                result['switch_out_ms'] = sw.switch(was_active, [VEL_CTRL])
                print(f'switched back to {was_active} in {result["switch_out_ms"]:.0f} ms')
            except Exception as e:  # noqa: BLE001
                print(f'!!! FAILED TO SWITCH BACK: {e}\n!!! run: ros2 control switch_controllers '
                      f'--deactivate {VEL_CTRL} --activate {" ".join(was_active)}')
                result['switch_out_error'] = str(e)
    result['aborted'] = aborted

    if log_cmd and log_js:
        c = np.array(log_cmd)
        m = np.array(log_js)
        sel = (m[:, 0] >= c[0, 0] - 0.5) & (m[:, 0] <= c[-1, 0] + 0.5)
        m = m[sel]
        t0 = c[0, 0]
        summary = analyse(c[:, 0] - t0, c[:, 1], m[:, 0] - t0, m[:, 4], m[:, 3],
                          js_stamps=m[:, 2], js_recv=m[:, 1])
        result['analysis'] = summary
        base = f'{paths.data_dir(args.session)}/velocity_test_{paths.timestamp()}'
        with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['kind', 't', 'cmd_or_q', 'qd', 'stamp'])
            for t, cv in log_cmd:
                w.writerow(['cmd', f'{t - t0:.6f}', f'{cv:.6f}', '', ''])
            for row in m:
                w.writerow(['js', f'{row[0] - t0:.6f}', f'{row[3]:.6f}', f'{row[4]:.6f}',
                            f'{row[2]:.6f}'])
        with open(base + '.yaml', 'w', encoding='utf-8') as f:
            yaml.safe_dump(_plain(result), f, sort_keys=False)
        print('\nRESULTS')
        print(yaml.safe_dump(_plain(result), sort_keys=False))
        print(f'saved {base}.csv / .yaml')
    spin.shutdown()
    return 1 if aborted else 0


def _plain(x):
    if isinstance(x, dict):
        return {k: _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    return x


if __name__ == '__main__':
    sys.exit(main())
