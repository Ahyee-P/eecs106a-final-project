"""Robot check of the camera registration: touch holes, compare with base_link -> board.

    # T1-T2 as usual (bringup), T3: ros2 run cc_registration board_registration
    ros2 run cc_tools go_to_pose scan_full
    ros2 service call /cc/register_board cc_interfaces/srv/RegisterBoard "{num_frames: 20, lock: true}"
    ros2 run cc_registration check_registration                  # holes 60 64 56 0 120 10 110
    ros2 run cc_registration check_registration --holes 0 10 110 120 22 98

For each hole: close the gripper, freedrive the closed fingertips into the divot of that
(empty) hole, tool pointing straight down, let go, Enter. No commanded motion.
Prints the horizontal error between the touched fingertip and the registered hole axis and
compares it with the divot capture radius; writes bags/<session>/check_registration_<time>.yaml.

The registration MUST be locked first: otherwise the node keeps registering from the low,
close-up views while you touch holes.
"""

import argparse
import sys

import numpy as np
import yaml

from cc_tools import paths
from cc_tools import placement
from cc_tools.ros_util import JointStateCache, Spinner, TfReader, init_node, wait_until

DEFAULT_HOLES = [60, 64, 56, 0, 120, 10, 110]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--holes', type=int, nargs='+', default=DEFAULT_HOLES)
    ap.add_argument('--session', default='session2')
    ap.add_argument('--allow-unlocked', action='store_true')
    args = ap.parse_args(argv)

    board = paths.load_board()
    L = float(paths.load_yaml('gripper.yaml')['flange_to_tip_m'])
    capture = float(board.data['insert']['capture_radius'])

    node = init_node('cc_check_registration')
    from cc_interfaces.msg import RegistrationStatus  # noqa: PLC0415 - needs the built interfaces
    status = {}
    node.create_subscription(RegistrationStatus, '/cc/registration_status',
                             lambda m: status.update(msg=m), 5)
    js = JointStateCache(node)
    tfr = TfReader(node)
    spin = Spinner(node)
    if not js.wait(5.0) or not wait_until(lambda: 'msg' in status, 5.0):
        print('FAIL: no /joint_states or /cc/registration_status (is board_registration running?)')
        return 1
    st = status['msg']
    if not st.valid:
        print('FAIL: registration not valid yet')
        return 1
    if not st.locked and not args.allow_unlocked:
        print('FAIL: registration is not locked. At scan_full call /cc/register_board with '
              'lock: true first (or pass --allow-unlocked).')
        return 1
    T_bb = tfr.get('base_link', 'board', timeout=2.0)
    print(f'registration: tags {list(st.tag_ids_used)}, {st.reprojection_rms_px:.2f} px, '
          f'confidence {st.confidence:.2f}, locked {st.locked}')
    print(__doc__.split('\n\n')[2])

    rows = []
    try:
        for h in args.holes:
            board.check_id(h)
            k = input(f'hole {h:3d} - touch, let go, Enter (s = skip, q = finish) > ').strip().lower()
            if k == 'q':
                break
            if k == 's':
                continue
            if not wait_until(lambda: js.is_still(0.5, 3e-4), 5.0):
                print('  arm still moving - skipped')
                continue
            T = tfr.get('base_link', 'tool0', timeout=1.0)
            tilt = float(np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1))))
            tip = placement.tip_position(T, L)
            # tip in the board frame: horizontal offset from the hole axis, height above wood
            p = np.linalg.solve(T_bb, np.append(tip, 1.0))[:3]
            d = p[:2] - board.hole_xy(h)
            err = float(np.hypot(*d) * 1e3)
            flag = 'OK' if err < capture * 1e3 / 3 else ('MARGINAL' if err < capture * 1e3 / 2 else 'BAD')
            print(f'  horiz. error {err:5.1f} mm  (dx {d[0] * 1e3:+.1f}, dy {d[1] * 1e3:+.1f} board)'
                  f'  tip z above wood {p[2] * 1e3:+.1f} mm  tilt {tilt:.1f} deg  -> {flag}')
            rows.append({'hole': h, 'horiz_error_mm': round(err, 2),
                         'd_board_mm': [round(float(v) * 1e3, 2) for v in d],
                         'tip_z_board_mm': round(float(p[2]) * 1e3, 2), 'tool_tilt_deg': round(tilt, 2),
                         'tip_xyz_base_m': [round(float(v), 5) for v in tip]})
    except (KeyboardInterrupt, EOFError):
        pass
    spin.shutdown()
    if not rows:
        return 1
    e = np.array([r['horiz_error_mm'] for r in rows])
    print(f'\n{len(rows)} holes: horizontal error mean {e.mean():.1f}, max {e.max():.1f} mm '
          f'(capture radius {capture * 1e3:.1f} mm; aim for max < {capture * 1e3 / 3:.1f})')
    out = {'captured': paths.timestamp(), 'flange_to_tip_m': L,
           'registration': {'tags': list(st.tag_ids_used), 'rms_px': float(st.reprojection_rms_px),
                            'confidence': float(st.confidence), 'locked': bool(st.locked),
                            'T_base_board': T_bb.round(6).tolist()},
           'holes': rows, 'horiz_error_mm': {'mean': round(float(e.mean()), 2),
                                             'max': round(float(e.max()), 2)}}
    path = f'{paths.data_dir(args.session)}/check_registration_{out["captured"]}.yaml'
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(out, f, sort_keys=False, default_flow_style=None, width=110)
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
