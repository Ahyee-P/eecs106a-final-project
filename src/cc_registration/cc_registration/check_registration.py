"""Robot check of the camera registration: touch holes, compare with base_link -> board.

    # T1-T2 as usual (bringup), T3: ros2 run cc_registration board_registration
    ros2 run cc_tools go_to_pose scan_full
    ros2 service call /cc/register_board cc_interfaces/srv/RegisterBoard \
        "{num_frames: 20, lock: true}"
    ros2 run cc_registration check_registration                  # holes 60 64 56 0 120 10 110
    ros2 run cc_registration check_registration --holes 0 10 110 120 22 98
    ros2 run cc_registration check_registration --save           # also store the correction

For each hole: close the gripper, freedrive the closed fingertips into the divot of that
(empty) hole, tool pointing straight down, let go, Enter. No commanded motion.
Prints the horizontal error between the touched fingertip and the registered hole axis and
compares it with the divot capture radius; writes bags/<session>/check_registration_<time>.yaml.

With >= 3 holes it also fits the systematic error as a board-frame correction (dx, dy, dyaw,
dz: a 2-D rigid fit of the touched tips to the hole centres, z from the touched surface) and
prints the error left after it. --save writes it to config/registration_correction.yaml;
every board-relative motion tool (move_ball, mpc_controller, go_to_pose, cc) then applies it
on top of the live registration (cc_tools.board_pose). The holes measured here are always
compared with the RAW registration, so rerunning never compounds the correction.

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
    ap.add_argument('--surface', choices=['lip', 'wood'], default='lip',
                    help='what the fingertips touch (board-frame z of the contact; as touch_board)')
    ap.add_argument('--save', action='store_true',
                    help='write the fitted correction to registration_correction.yaml')
    ap.add_argument('--max-rms-mm', type=float, default=3.0,
                    help='do not save a correction whose residual rms is above this (bad touch)')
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
            k = input(f'hole {h:3d} - touch, let go, Enter (s = skip, q = finish) > ')
            k = k.strip().lower()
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
            dup = [r['hole'] for r in rows
                   if np.linalg.norm(np.array(r['tip_xyz_base_m']) - tip) < 0.01]
            if dup:   # Enter pressed twice / arm not moved: would poison the fit
                print(f'  SKIPPED: the tip is where hole {dup[0]} was touched (arm not moved?). '
                      f'Touch hole {h} again with --holes {h} ... later.')
                continue
            # tip in the board frame: horizontal offset from the hole axis, height above wood
            p = np.linalg.solve(T_bb, np.append(tip, 1.0))[:3]
            d = p[:2] - board.hole_xy(h)
            err = float(np.hypot(*d) * 1e3)
            cap_mm = capture * 1e3
            flag = 'OK' if err < cap_mm / 3 else ('MARGINAL' if err < cap_mm / 2 else 'BAD')
            print(f'  horiz. error {err:5.1f} mm  (dx {d[0] * 1e3:+.1f}, '
                  f'dy {d[1] * 1e3:+.1f} board)'
                  f'  tip z above wood {p[2] * 1e3:+.1f} mm  tilt {tilt:.1f} deg  -> {flag}')
            rows.append({'hole': h, 'horiz_error_mm': round(err, 2),
                         'd_board_mm': [round(float(v) * 1e3, 2) for v in d],
                         'tip_z_board_mm': round(float(p[2]) * 1e3, 2),
                         'tool_tilt_deg': round(tilt, 2),
                         'tip_xyz_base_m': [round(float(v), 5) for v in tip],
                         'tip_board_m': [round(float(v), 5) for v in p]})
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
    corr = placement.fit_correction(board, rows, args.surface)
    if corr is not None:
        out['correction'] = corr
        print(f"correction (board frame): dx {corr['dx_mm']:+.1f} dy {corr['dy_mm']:+.1f} "
              f"dz {corr['dz_mm']:+.1f} mm, dyaw {corr['dyaw_deg']:+.2f} deg; horizontal error "
              f"after it: rms {corr['rms_after_mm']:.1f}, max {corr['max_after_mm']:.1f} mm")
        if args.save and corr['rms_after_mm'] > args.max_rms_mm:
            print(f"NOT SAVED: residual rms {corr['rms_after_mm']:.1f} mm > {args.max_rms_mm} mm: "
                  'a touch is on the wrong hole. Check the per-hole errors above and redo it '
                  '(or pass --max-rms-mm).')
        elif args.save:
            hdr = ('Touch-measured correction of the camera registration (written by\n'
                   '`ros2 run cc_registration check_registration --save`). cc_tools.board_pose\n'
                   'applies T_base_board = T_registration * T_correction to the live TF.\n'
                   'Set enabled: false (or delete the file) to use the raw registration.\n'
                   'Re-measure after a new hand-eye calibration or a new scan pose.')
            cp = paths.save_yaml('registration_correction.yaml',
                                 dict(corr, captured=paths.timestamp(), enabled=True), hdr)
            print(f'wrote {cp} (applies from the next motion command)')
    elif args.save:
        print('not saved: need >= 3 touched holes for a correction')
    path = f'{paths.data_dir(args.session)}/check_registration_{out["captured"]}.yaml'
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump(out, f, sort_keys=False, default_flow_style=None, width=110)
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
