"""Record the board placement by touching the fingertips onto known holes.

    ros2 run cc_tools touch_board                       # default holes 60 64 56 0 120
    ros2 run cc_tools touch_board --holes 60 64 0 120 22 110

For each hole: close the gripper, freedrive the closed fingertips onto the insert LIP of that
(empty) hole, centred by eye, tool pointing straight down; let go; press Enter.
Fits base_link -> board (x, y, z, yaw) and writes src/cc_bringup/config/board_placement.yaml.
This is a coarse (~2-3 mm) prior and reach check, not the camera registration (Phase 3).
Needs gripper.yaml flange_to_tip_m to be MEASURED first.
"""

import argparse
import sys

import numpy as np

from cc_tools import paths
from cc_tools import placement
from cc_tools import transforms as tf
from cc_tools.ros_util import JointStateCache, Spinner, TfReader, init_node, wait_until


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--holes', type=int, nargs='+', default=[60, 64, 56, 0, 120])
    ap.add_argument('--surface', choices=['lip', 'wood'], default='lip',
                    help='what the fingertips touch (sets the board-frame z of the contact)')
    args = ap.parse_args(argv)

    board = paths.load_board()
    grip = paths.load_yaml('gripper.yaml')
    L = float(grip['flange_to_tip_m'])
    if 'flange_to_tip_m' in (grip.get('unverified') or []):
        print(f'WARNING: gripper.yaml flange_to_tip_m = {L} is NOT measured; z will be off.')
    z_touch = board.heights['lip_top'] if args.surface == 'lip' else 0.0

    node = init_node('cc_touch_board')
    js = JointStateCache(node)
    tfr = TfReader(node)
    spin = Spinner(node)
    if not js.wait(5.0):
        print('FAIL: no /joint_states')
        return 1

    used, tips = [], []
    print(__doc__)
    try:
        for h in args.holes:
            board.check_id(h)
            k = input(f'hole {h:3d} at board ({board.xy[h][0]:+.3f}, {board.xy[h][1]:+.3f}) '
                      '- touch, let go, Enter (s = skip, q = finish) > ').strip().lower()
            if k == 'q':
                break
            if k == 's':
                continue
            if not wait_until(lambda: js.is_still(0.5, 3e-4), 5.0):
                print('  arm still moving - skipped')
                continue
            T = tfr.get('base_link', 'tool0', timeout=1.0)
            tilt = np.degrees(np.arccos(np.clip(-T[2, 2], -1, 1)))
            tip = placement.tip_position(T, L)
            print(f'  tip at {np.round(tip, 4).tolist()}  (tool tilt from vertical {tilt:.1f} deg)')
            if tilt > 5.0:
                print('  WARNING: tool not vertical; tip estimate depends on flange_to_tip')
            used.append(h)
            tips.append(tip)
    except (KeyboardInterrupt, EOFError):
        pass
    spin.shutdown()
    if len(used) < 2:
        print('need >= 2 touched holes')
        return 1

    fit = placement.fit_planar_rigid(board.xy[used], np.array(tips), z_touch)
    T = fit['T_base_board']
    rho = placement.hole_radius_from_base(T, board.xy)
    print(f'\nbase_link -> board: x {T[0, 3]:+.4f}  y {T[1, 3]:+.4f}  z {T[2, 3]:+.4f} m, '
          f'yaw {fit["yaw_deg"]:+.2f} deg')
    print(f'fit residuals (mm): {np.round(fit["residuals_mm"], 2).tolist()}  '
          f'RMS {fit["rms_mm"]:.2f}'
          f'  | tip z spread {fit["z_spread_mm"]:.1f} mm (board level?)')
    print(f'hole distance from base axis: {rho.min():.3f} .. {rho.max():.3f} m '
          f'(planned 0.263 .. 0.787; reach ~0.15 .. 0.90)')
    if input('Write board_placement.yaml? [y/N] ').lower() != 'y':
        return 0
    xyz, q = tf.T_to_xyz_quat(T)
    data = {
        'parent_frame': 'base_link', 'child_frame': 'board',
        'translation_m': [round(float(v), 5) for v in xyz],
        'yaw_deg': round(fit['yaw_deg'], 3),
        'quaternion_xyzw': [round(float(v), 7) for v in q],
        'method': f'touch_board ({args.surface}), flange_to_tip_m={L}',
        'captured': paths.timestamp(),
        'fit_rms_mm': round(fit['rms_mm'], 3), 'tip_z_spread_mm': round(fit['z_spread_mm'], 2),
        'hole_radius_from_base_m': [round(float(rho.min()), 4), round(float(rho.max()), 4)],
        'touched': [{'hole': int(h), 'tip_xyz_m': [round(float(v), 5) for v in p],
                     'residual_mm': round(float(r), 2)}
                    for h, p, r in zip(used, tips, fit['residuals_mm'])],
    }
    path = paths.save_yaml('board_placement.yaml', data, header=(
        'Board placement on the table, measured by touching holes (coarse prior; the camera\n'
        'registration in Phase 3 supersedes it). Written by `ros2 run cc_tools touch_board`.\n'
        'Mark the board corners on the table with tape so this placement can be reproduced.'))
    print(f'wrote {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
