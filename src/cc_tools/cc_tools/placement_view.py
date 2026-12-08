"""Live placement check in RViz: the reach ring, every hole green/red, and the verdict.

    ros2 run cc_tools placement_view                          # follow the live board TF
    ros2 run cc_tools placement_view --board-source placement # touch_board pose instead
    ros2 run cc_tools placement_view --center-band            # + 0.48-0.57 m reference circles

RViz: Add -> By topic -> /cc/placement_view -> MarkerArray (Fixed Frame: base_link).

What it does, twice a second:
  1. Reads TF base_link -> board (board_registration) or board_placement.yaml.
  2. Runs cc_tools.reach.check, the same function check_placement and go_to_pose use, so
     the verdict and the wording are identical to what check_placement prints. The cheap part
     (every hole inside the reach band, 4 ms) runs every tick; the per-hole IK (~0.6 s) runs
     again only when the board has moved more than 2 mm / 0.5 deg since the last IK run.
  3. Publishes /cc/placement_view (visualization_msgs/MarkerArray, latched):
       - the allowed band r_min..r_max from placement.yaml as a translucent green ring at
         wood height, with solid edge circles;
       - a dot on every hole: green = OK, red = outside the band, orange = inside the band but
         no tool-down IK solution;
       - text over the board: the check's message (green on a pass, red on a fail), or what
         is missing (no TF / stale TF).
     and /cc/placement_ok (std_msgs/Bool, latched).

Live checking needs a live pose: board_registration only follows a moved board while it is
NOT locked and the arm is still. Lock (check_placement --lock) once the placement passes.

It never moves the robot and never blocks anything; check_placement / go_to_pose do that.
Design: docs/placement_check.md.
"""

import argparse
import math
import sys

import numpy as np

from cc_tools import paths, reach

TOPIC = '/cc/placement_view'
OK_TOPIC = '/cc/placement_ok'
CENTER_BAND = (0.476, 0.574)       # valley-facing centre band, docs/placement_check.md
MOVE_TOL_M, MOVE_TOL_DEG = 0.002, 0.5   # re-run the IK when the board moved more than this

GREEN = (0.10, 0.70, 0.25, 1.0)
RED = (0.90, 0.10, 0.10, 1.0)
ORANGE = (1.00, 0.55, 0.00, 1.0)
GREY = (0.45, 0.45, 0.45, 1.0)


# ------------------------------------------------------------------------------------------
# Pure geometry / logic (no ROS): unit-tested in test/test_placement_view.py
# ------------------------------------------------------------------------------------------
def circle_points(radius, n):
    """n+1 points on a circle (the last repeats the first, so a strip closes)."""
    a = np.linspace(0.0, 2 * math.pi, n + 1)
    return np.column_stack([radius * np.cos(a), radius * np.sin(a)])


def ring_triangles(r_in, r_out, n=128):
    """(2n, 3, 2) triangles covering r_in <= r <= r_out. RViz has no annulus marker, so the
    ring is a TRIANGLE_LIST: n wedges, each wedge = 2 triangles (inner_k, outer_k, outer_k+1)
    and (inner_k, outer_k+1, inner_k+1)."""
    i, o = circle_points(r_in, n), circle_points(r_out, n)
    tris = []
    for k in range(n):
        tris.append([i[k], o[k], o[k + 1]])
        tris.append([i[k], o[k + 1], i[k + 1]])
    return np.array(tris)


def pose_moved(T_a, T_b, tol_m=MOVE_TOL_M, tol_deg=MOVE_TOL_DEG):
    """True if two board poses differ by more than tol (translation, or rotation angle)."""
    if T_a is None or T_b is None:
        return True
    if np.linalg.norm(T_a[:3, 3] - T_b[:3, 3]) > tol_m:
        return True
    R = T_a[:3, :3].T @ T_b[:3, :3]
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))
    return ang > tol_deg


def hole_colours(n_holes, holes_outside, ik_failures):
    """One RGBA per hole: red outside the band, orange no IK solution, else green."""
    out = set(holes_outside)
    no_ik = {f['hole'] for f in ik_failures}
    return [RED if h in out else ORANGE if h in no_ik else GREEN for h in range(n_holes)]


def verdict_text(res, ik_pending=False, note=None):
    """Text for the label over the board: the check's message, split after the first
    sentence so it doesn't run off the screen, plus any note."""
    msg = ('PASS: ' if res['ok'] else 'MOVE THE BOARD: ') + res['message']
    if ' Then re-run the check' in msg:            # check_placement's Enter prompt
        msg = msg.split(' Then re-run the check')[0]
    cut = msg.find('. ')
    if cut > 0:
        msg = msg[:cut + 1] + '\n' + msg[cut + 2:]
    if ik_pending:
        msg += '\n(arm-solution check running...)'
    if note:
        msg += '\n' + note
    return msg


class LiveChecker:
    """Holds the last IK result and re-runs the IK only when the board has moved."""

    def __init__(self, board, cfg, tip):
        self.board, self.cfg, self.tip = board, cfg, tip
        self.ik_T = None
        self.ik_failures = []

    def check(self, T, run_ik=True):
        """reach.check with a cached IK. Returns (result, ik_was_rerun)."""
        rerun = run_ik and pose_moved(self.ik_T, T)
        if rerun:
            res = reach.check(self.board, T, self.cfg, self.tip, run_ik=True)
            self.ik_T, self.ik_failures = T.copy(), res['ik_failures']
            return res, True
        # Board hasn't moved: cheap band check + the cached IK failures, verdict recomputed
        # with exactly the same rules reach.check uses.
        res = reach.check(self.board, T, self.cfg, self.tip, run_ik=False)
        if run_ik and self.ik_failures:
            res['ik_failures'] = list(self.ik_failures)
            if res['ok']:
                res['ok'] = False
                c = dict(reach.DEFAULTS)
                c.update(self.cfg or {})
                near = c['r_min_m'] - res['r_min_hole_m']
                far = res['r_max_hole_m'] - c['r_max_m']
                res['message'] = reach.advice(near, far, res['yaw_err_deg'], c, res)
        return res, False


# ------------------------------------------------------------------------------------------
# ROS
# ------------------------------------------------------------------------------------------
def build_markers(stamp, frame, cfg, wood_z, center_band, res=None, pts=None, text=''):
    from geometry_msgs.msg import Point
    from std_msgs.msg import ColorRGBA
    from visualization_msgs.msg import Marker, MarkerArray

    def colour(c):
        return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(c[3]))

    def pt(x, y, z):
        return Point(x=float(x), y=float(y), z=float(z))

    def marker(mid, mtype):
        m = Marker()
        m.header.frame_id, m.header.stamp = frame, stamp
        m.ns, m.id, m.type, m.action = 'placement_view', mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.frame_locked = True
        return m

    r_min, r_max = float(cfg['r_min_m']), float(cfg['r_max_m'])
    z = wood_z + 0.001                    # 1 mm above the wood so it doesn't flicker
    arr = MarkerArray()

    fill = marker(0, Marker.TRIANGLE_LIST)
    fill.color = colour((0.10, 0.75, 0.30, 0.30))
    fill.points = [pt(x, y, z) for tri in ring_triangles(r_min, r_max) for x, y in tri]
    arr.markers.append(fill)

    for mid, r in ((1, r_min), (2, r_max)):
        e = marker(mid, Marker.LINE_STRIP)
        e.scale.x = 0.004
        e.color = colour((0.0, 0.55, 0.15, 1.0))
        e.points = [pt(x, y, z) for x, y in circle_points(r, 256)]
        arr.markers.append(e)

    for mid, r in ((3, CENTER_BAND[0]), (4, CENTER_BAND[1])):
        b = marker(mid, Marker.LINE_LIST)
        if not center_band:
            b.action = Marker.DELETE
        else:
            b.scale.x = 0.002
            b.color = colour((0.95, 0.45, 0.10, 0.9))
            c = circle_points(r, 180)
            b.points = [pt(*c[k + d], z) for k in range(0, 180, 2) for d in (0, 1)]
        arr.markers.append(b)

    lab = marker(5, Marker.TEXT_VIEW_FACING)
    lab.pose.position = pt(0.0, r_max + 0.06, z + 0.02)
    lab.scale.z = 0.035
    lab.color = colour((0.0, 0.45, 0.12, 1.0))
    lab.text = f'every hole {r_min:.2f}-{r_max:.2f} m from the base'
    arr.markers.append(lab)

    holes = marker(6, Marker.SPHERE_LIST)
    holes.scale.x = holes.scale.y = holes.scale.z = 0.014
    verdict = marker(7, Marker.TEXT_VIEW_FACING)
    verdict.scale.z = 0.035
    verdict.text = text
    if res is None:
        holes.action = Marker.DELETE
        verdict.pose.position = pt(0.0, (r_min + r_max) / 2, z + 0.15)
        verdict.color = colour(GREY)
    else:
        cols = hole_colours(len(pts), res['holes_outside'], res['ik_failures'])
        holes.points = [pt(x, y, hz + 0.005) for x, y, hz in pts]
        holes.colors = [colour(c) for c in cols]
        cx, cy = pts[:, 0].mean(), pts[:, 1].mean()
        verdict.pose.position = pt(cx, cy, z + 0.15)
        verdict.color = colour(GREEN if res['ok'] else RED)
    arr.markers += [holes, verdict]
    return arr


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--board-source', choices=['auto', 'placement'], default='auto',
                    help='auto = live TF base_link->board; placement = board_placement.yaml')
    ap.add_argument('--rate', type=float, default=2.0, help='checks per second')
    ap.add_argument('--no-ik', action='store_true', help='band check only (skip per-hole IK)')
    ap.add_argument('--center-band', action='store_true',
                    help='also draw the 0.48-0.57 m valley-facing centre band')
    args = ap.parse_args(argv)

    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool
    from visualization_msgs.msg import MarkerArray

    from cc_tools import board_pose
    from cc_tools.ros_util import Spinner, TfReader, init_node

    board = paths.load_board()
    cfg = dict(reach.DEFAULTS)
    cfg.update(paths.load_yaml('placement.yaml', default={}).get('placement_check', {}))
    tip = float(paths.load_yaml('gripper.yaml')['flange_to_tip_m'])
    placed = paths.load_yaml('board_placement.yaml')
    frame = placed.get('parent_frame', 'base_link')
    checker = LiveChecker(board, cfg, tip)

    node = init_node('cc_placement_view')
    tfr = TfReader(node)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(MarkerArray, TOPIC, latched)
    ok_pub = node.create_publisher(Bool, OK_TOPIC, latched)
    last = {'line': None, 'wood_z': float(placed['translation_m'][2])}

    def say(line):
        if line != last['line']:              # log only when the verdict changes
            last['line'] = line
            node.get_logger().info(line)

    def tick():
        stamp = node.get_clock().now().to_msg()
        try:
            if args.board_source == 'placement':
                T, src = board_pose.from_placement_file()
            else:
                T, src = board_pose.from_tf(node, tfr, max_age_s=2.0, wait_s=0.3)
        except board_pose.BoardPoseError as e:
            text = f'waiting for the board pose:\n{e}'
            pub.publish(build_markers(stamp, frame, cfg, last['wood_z'], args.center_band,
                                      text=text))
            ok_pub.publish(Bool(data=False))
            say(text.replace('\n', ' '))
            return
        last['wood_z'] = float(T[2, 3])
        res, rerun = checker.check(T, run_ik=not args.no_ik)
        pts = reach.hole_points_base(board, T)
        note = None if args.board_source == 'auto' else '(touch_board pose, not live)'
        pub.publish(build_markers(stamp, frame, cfg, last['wood_z'], args.center_band, res, pts,
                                  verdict_text(res, note=note)))
        ok_pub.publish(Bool(data=bool(res['ok'])))
        say(('PASS: ' if res['ok'] else 'MOVE THE BOARD: ') + res['message']
            + f"  [{src}; {len(res['holes_outside'])} outside, "
              f"{len({f['hole'] for f in res['ik_failures']})} no IK]")

    # Same pattern as check_placement: ROS spins in a background thread (TF arrives there),
    # and the check runs in this thread, so a slow IK run never blocks TF or publishing.
    spin = Spinner(node)
    node.get_logger().info(f'Publishing {TOPIC} and {OK_TOPIC} ({args.rate:g} Hz). '
                           'RViz: Add -> By topic -> /cc/placement_view. Ctrl+C to stop.')
    import time
    period = 1.0 / args.rate
    try:
        while True:
            t0 = time.monotonic()
            tick()
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        spin.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
