"""Offline Phase 3 check: register the board in frames pulled from bags and compare with the
touch-off placement. No ROS needed.

    ros2 run cc_registration evaluate_registration bags/session1_frames
    # or without ROS, from the repo root:
    PYTHONPATH="src/cc_registration:src/cc_tools:src/cc_board" \\
        python3 -m cc_registration.evaluate bags/session1_frames

Input is the output of `cc_tools extract_frames` (one folder per bag with color_<i>.png,
depth_<i>.png and frames.yaml). For every frame it
  * detects the tags and fits the board pose (all tags jointly);
  * composes base_link -> tool0 (bag TF) with tool0 -> camera from camera_extrinsics.yaml
    (NOT the bag's /tf_static, which may hold an older calibration);
  * leaves each tag out in turn (occlusion fallback) and measures how far the holes move;
  * fits a plane to the depth image on bare wood (registration vs depth consistency).
Per bag the frames are fused, and the predicted hole centres are compared with the holes the
fingertip touched in board_placement.yaml: that horizontal error is the number to compare
with the divot capture radius. Writes report.yaml, report.md and overlay images.
"""

import argparse
import glob
import os
import sys

import cv2
import numpy as np
import yaml
from PIL import Image

from cc_tools import paths
from cc_tools import transforms as tf
from cc_registration import core


def load_T(d):
    if 'matrix' in d:
        return np.asarray(d['matrix'], dtype=float)
    xyz = d.get('xyz', d.get('translation_m'))
    q = d.get('quat_xyzw', d.get('quaternion_xyzw'))
    return tf.T_from_xyz_quat(xyz, q)


def T_tool_cam_from_extrinsics(ext):
    if ext.get('parent_frame') != 'tool0':
        raise ValueError(f"camera_extrinsics.yaml parent is {ext.get('parent_frame')}, "
                         'expected tool0')
    return tf.T_from_xyz_quat(ext['translation_m'], ext['quaternion_xyzw'])


def hole_points(board, z):
    return np.column_stack([board.xy, np.full(len(board.xy), z)])


def hole_shift_mm(board, T_a, T_b, z=0.0):
    """Max in-plane and max vertical distance (mm, parent frame) between the holes under two
    board poses."""
    P = hole_points(board, z)
    d = (P @ T_a[:3, :3].T + T_a[:3, 3]) - (P @ T_b[:3, :3].T + T_b[:3, 3])
    return float(np.hypot(d[:, 0], d[:, 1]).max() * 1e3), float(np.abs(d[:, 2]).max() * 1e3)


def touched_errors(board, T_base_board, placement):
    """Predicted hole centre (on the lip-top plane) vs touched fingertip, per touched hole."""
    lip = float(board.heights['lip_top'])
    out = []
    for t in placement.get('touched', []):
        p = T_base_board @ np.array([*board.hole_xy(int(t['hole'])), lip, 1.0])
        tip = np.asarray(t['tip_xyz_m'], dtype=float)
        out.append({'hole': int(t['hole']),
                    'dxy_mm': round(float(np.hypot(*(tip[:2] - p[:2])) * 1e3), 2),
                    'dx_mm': round(float((tip[0] - p[0]) * 1e3), 2),
                    'dy_mm': round(float((tip[1] - p[1]) * 1e3), 2),
                    'dz_tip_minus_lip_mm': round(float((tip[2] - p[2]) * 1e3), 2)})
    return out


def draw_overlay(rgb, board, res, T_cam_board, K, dist, text_lines):
    img = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR).copy()
    r_hole = 0.5 * float(board.data.get('lattice', {}).get('hole_diameter', 0.03))
    ang = np.linspace(0, 2 * np.pi, 20, endpoint=False)
    ring = r_hole * np.column_stack([np.cos(ang), np.sin(ang), np.zeros_like(ang)])
    for hid, (x, y) in enumerate(board.xy):
        px = core.project_board_points(ring + [x, y, board.heights['lip_top']], T_cam_board, K,
                                       dist)
        cv2.polylines(img, [np.round(px).astype(np.int32)], True, (0, 255, 0), 1, cv2.LINE_AA)
        if hid % 10 == 0:
            c = core.project_board_points([[x, y, 0.0]], T_cam_board, K, dist)[0]
            cv2.putText(img, str(hid), (int(c[0]) - 8, int(c[1]) + 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.35, (0, 255, 255), 1, cv2.LINE_AA)
    models = core.tag_models(board)
    for i, m in models.items():
        proj = core.project_board_points(m.corners, T_cam_board, K, dist)
        cv2.polylines(img, [np.round(proj).astype(np.int32)], True, (255, 128, 0), 1, cv2.LINE_AA)
        if i in res.detections:
            for u, v in res.detections[i]:
                cv2.circle(img, (int(round(u)), int(round(v))), 3, (0, 0, 255), 1, cv2.LINE_AA)
    axes = core.project_board_points([[0, 0, 0], [0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]],
                                     T_cam_board, K, dist)
    o = tuple(int(v) for v in np.round(axes[0]))
    for k, col in zip(range(1, 4), ((0, 0, 255), (0, 255, 0), (255, 0, 0))):
        cv2.line(img, o, tuple(int(v) for v in np.round(axes[k])), col, 2, cv2.LINE_AA)
    for k, line in enumerate(text_lines):
        cv2.putText(img, line, (10, 22 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3,
                    cv2.LINE_AA)
        cv2.putText(img, line, (10, 22 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (255, 255, 255), 1, cv2.LINE_AA)
    return img


def evaluate_bag(bag_dir, board, T_tool_cam, T_prior, placement, cfg, out_dir, images=True):
    with open(os.path.join(bag_dir, 'frames.yaml'), encoding='utf-8') as f:
        fy = yaml.safe_load(f)
    name = fy.get('bag', os.path.basename(bag_dir))
    rep = {'bag': name, 'layout': (fy.get('meta') or {}).get('layout')}
    info = (fy.get('camera_info') or {}).get('color')
    if not info:
        rep['error'] = 'no colour camera_info'
        return rep, None
    K = np.asarray(info['k'], dtype=float).reshape(3, 3)
    dist = np.asarray(info.get('d') or [0.0] * 5, dtype=float)
    tfs = fy.get('tf') or {}
    if 'base_link_to_tool0' not in tfs:
        rep['error'] = 'no base_link -> tool0 in the bag TF'
        return rep, None
    T_base_tool = load_T(tfs['base_link_to_tool0'])
    T_base_cam = T_base_tool @ T_tool_cam
    if 'base_link_to_camera_color_optical_frame' in tfs:
        T_bag = load_T(tfs['base_link_to_camera_color_optical_frame'])
        rep['bag_tf_camera_vs_extrinsics'] = {
            'pos_mm': round(float(np.linalg.norm(T_bag[:3, 3] - T_base_cam[:3, 3]) * 1e3), 2),
            'rot_deg': round(tf.rotation_angle_deg(T_bag[:3, :3].T @ T_base_cam[:3, :3]), 3)}
    js = fy.get('joint_states') or {}
    if js.get('position_max_dev'):
        rep['arm_still_max_joint_dev_rad'] = float(max(js['position_max_dev']))

    fit = cfg.get('fit', {})
    models = core.tag_models(board)
    prior_cam = tf.inv(T_base_cam) @ T_prior if T_prior is not None else None
    frames, poses = [], []
    for fr in fy.get('frames', []):
        rgb = np.asarray(Image.open(os.path.join(bag_dir, fr['color_png'])).convert('RGB'))
        res = core.register_image(rgb, board, K, dist, prior_cam, fit, models)
        e = {'index': fr['index'], 'tags': res.tag_ids, 'valid': res.valid,
             'message': res.message, 'rms_px': round(res.rms_px, 3),
             'per_tag_rms_px': {int(k): round(v, 3) for k, v in res.per_tag_rms_px.items()},
             'confidence': round(res.confidence, 3)}
        if res.T_cam_board is not None:
            T_raw = T_base_cam @ res.T_cam_board
            # depth plane against the raw fit: its normal is the level reference
            dep, z_depth = None, None
            dpath = os.path.join(bag_dir, fr.get('depth_png', ''))
            if fr.get('depth_png') and os.path.exists(dpath):
                dep = np.asarray(Image.open(dpath), dtype=float) * float(
                    fy.get('depth_scale_m_per_unit', 0.001))
                if dep.shape[:2] != rgb.shape[:2]:
                    dep = None
            if dep is not None:
                chk = core.depth_plane_check(dep, K, res.T_cam_board, board)
                if chk is not None:
                    z_depth = T_base_cam[:3, :3] @ chk['normal_cam']
            T_bb, source = core.level_board(T_raw, models, res.tag_ids, fit, z_depth)
            T_cam_lev = tf.inv(T_base_cam) @ T_bb
            e['T_base_board'] = core_pose(T_bb)
            e['level_source'] = source
            e['raw_fit_tilt_error_deg'] = round(core.angle_deg(T_raw[:3, 2], T_bb[:3, 2]), 3)
            e['T_base_board_raw_fit'] = core_pose(T_raw)
            if res.pose_cov is not None:
                far = max(range(len(board.xy)), key=lambda i: np.hypot(*board.xy[i]))
                sd = core.point_std_m(res.T_cam_board, res.pose_cov, [*board.xy[far], 0.0])
                e['far_hole_1sigma_mm_cam_xyz'] = [round(float(v) * 1e3, 2) for v in sd]
            if res.valid:
                poses.append(T_bb)
            # occlusion fallback: drop each tag, fit again, level it the same way, and see how
            # far the holes move (raw: unlevelled 2-tag fit vs unlevelled 3-tag fit)
            if len(res.tag_ids) == 3:
                loo = {}
                for drop in res.tag_ids:
                    det = {i: c for i, c in res.detections.items() if i != drop}
                    r2 = core.register_frame(det, models, K, dist, prior_cam, fit)
                    if r2.T_cam_board is None:
                        continue
                    T2 = T_base_cam @ r2.T_cam_board
                    T2l, _ = core.level_board(T2, models, r2.tag_ids, fit, z_depth)
                    raw = hole_shift_mm(board, T2, T_raw)
                    lev = hole_shift_mm(board, T2l, T_bb)
                    loo[int(drop)] = {'raw_xy_mm': round(raw[0], 2), 'raw_z_mm': round(raw[1], 2),
                                      'level_xy_mm': round(lev[0], 2),
                                      'level_z_mm': round(lev[1], 2), 'rms_px': round(r2.rms_px, 3)}
                e['drop_one_tag'] = loo
            if dep is not None:  # residual offset / tilt against the final (levelled) pose
                chk = core.depth_plane_check(dep, K, T_cam_lev, board)
                if chk is not None:
                    chk.pop('normal_cam')
                    e['depth_plane'] = chk
            if images and out_dir:
                lines = [f'{name} frame {fr["index"]}: tags {res.tag_ids}  rms {res.rms_px:.2f} px'
                         f'  conf {res.confidence:.2f}',
                         f'level: {source}, raw fit tilt off by '
                         f'{e["raw_fit_tilt_error_deg"]:.2f} deg']
                cv2.imwrite(os.path.join(out_dir, f'{name}_f{fr["index"]}.jpg'),
                            draw_overlay(rgb, board, res, T_cam_lev, K, dist, lines),
                            [cv2.IMWRITE_JPEG_QUALITY, 90])
        frames.append(e)
    rep['frames'] = frames
    if not poses:
        rep['error'] = 'no valid frame'
        return rep, None
    fused = core.fuse(poses, cfg.get('filter'))
    rep['fused'] = {'T_base_board': core_pose(fused.T), 'n_used': fused.n_used,
                    'n_rejected': fused.n_rejected, 'pos_spread_mm': round(fused.pos_spread_mm, 3),
                    'rot_spread_deg': round(fused.rot_spread_deg, 4)}
    if T_prior is not None:
        rep['vs_touch_board'] = {k: (round(v, 3) if isinstance(v, float) else v)
                                 for k, v in core.compare_to_prior(fused.T, T_prior,
                                                                   cfg.get('prior')).items()}
        rep['vs_touch_board']['hole_shift_mm_xy_z'] = [round(v, 2) for v in
                                                       hole_shift_mm(board, fused.T, T_prior)]
        rep['touched_holes'] = touched_errors(board, fused.T, placement)
    return rep, fused.T


def core_pose(T):
    xyz, q = tf.T_to_xyz_quat(T)
    yaw = float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))
    tilt = float(np.degrees(np.arccos(np.clip(T[2, 2], -1, 1))))
    return {'xyz_m': [round(float(v), 5) for v in xyz],
            'quat_xyzw': [round(float(v), 6) for v in q],
            'yaw_deg': round(yaw, 3), 'tilt_deg': round(tilt, 3)}


def summarise(reports, capture_radius_mm):
    L = ['# Board registration on recorded frames', '',
         '| Bag | Layout | Frames valid | Tags | RMS px | Spread mm '
         '| vs touch_board xy / z mm, yaw deg '
         '| Touched holes: max horiz. error mm | Level source, raw fit tilt error deg '
         '| Depth plane offset mm / tilt deg |',
         '|---|---|---|---|---|---|---|---|---|---|']
    for r in reports:
        fr = r.get('frames', [])
        nv = sum(f['valid'] for f in fr)
        tags = sorted({t for f in fr for t in f['tags']})
        rms = [f['rms_px'] for f in fr if f['valid']]
        fu, vs = r.get('fused', {}), r.get('vs_touch_board', {})
        th = r.get('touched_holes', [])
        dp = [f['depth_plane'] for f in fr if f.get('depth_plane')]
        lv = [f for f in fr if 'level_source' in f]
        L.append('| {} | {} | {}/{} | {} | {} | {} | {} | {} | {} | {} |'.format(
            r['bag'], r.get('layout') or '', nv, len(fr), tags,
            f'{np.mean(rms):.2f}' if rms else '-',
            f"{fu['pos_spread_mm']:.2f}" if fu else '-',
            f"{vs['dxy_mm']:.1f} / {vs['dz_mm']:.1f}, {vs['dyaw_deg']:.2f}" if vs else '-',
            f"{max(t['dxy_mm'] for t in th):.1f}" if th else '-',
            '{}, {:.2f}'.format('/'.join(sorted({f['level_source'] for f in lv})),
                                max(f['raw_fit_tilt_error_deg'] for f in lv)) if lv else '-',
            f"{np.median([d['offset_mm'] for d in dp]):.1f} / "
            f"{np.median([d['tilt_deg'] for d in dp]):.2f}" if dp else '-')
            + (f" **{r['error']}**" if r.get('error') else ''))
    L += ['', f'Divot capture radius: {capture_radius_mm:.1f} mm. The touched-hole error includes '
          'the touch_board error itself (3.6 mm RMS fit, fingertip tilt at full reach). Poses are '
          'levelled (core.level_board); the depth plane columns are measured against the levelled '
          'pose, so the offset is the depth bias plus any height error.', '']
    loo = [(d, v) for r in reports for f in r.get('frames', []) for d, v in
           (f.get('drop_one_tag') or {}).items()]
    if loo:
        L += ['## One tag hidden (fallback), worst over all frames', '',
              '| Dropped tag | holes move xy / z mm (raw) | with level prior |', '|---|---|---|']
        for d in sorted({d for d, _ in loo}):
            vs = [v for dd, v in loo if dd == d]
            L.append(f"| {d} | {max(v['raw_xy_mm'] for v in vs):.1f} / "
                     f"{max(v['raw_z_mm'] for v in vs):.1f} | "
                     f"{max(v['level_xy_mm'] for v in vs):.1f} / "
                     f"{max(v['level_z_mm'] for v in vs):.1f} |")
    return '\n'.join(L) + '\n'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('frames_dir',
                    help='output folder of extract_frames (e.g. bags/session1_frames)')
    ap.add_argument('--out', help='report folder (default <frames_dir>/registration_eval)')
    ap.add_argument('--extrinsics', help='camera_extrinsics.yaml (default: repo config)')
    ap.add_argument('--placement', help='board_placement.yaml (default: repo config)')
    ap.add_argument('--no-images', action='store_true')
    args = ap.parse_args(argv)

    board = paths.load_board()
    cfg = paths.load_yaml('registration.yaml', default={})

    def load(p, name):
        if p:
            with open(p, encoding='utf-8') as f:
                return yaml.safe_load(f)
        return paths.load_yaml(name, default={})

    ext = load(args.extrinsics, 'camera_extrinsics.yaml')
    if not ext.get('calibrated'):
        print('WARNING: camera_extrinsics.yaml is not marked calibrated')
    T_tool_cam = T_tool_cam_from_extrinsics(ext)
    placement = load(args.placement, 'board_placement.yaml')
    T_prior = (tf.T_from_xyz_quat(placement['translation_m'], placement['quaternion_xyzw'])
               if placement.get('translation_m') else None)

    bag_dirs = sorted(os.path.dirname(p) for p in
                      glob.glob(os.path.join(args.frames_dir, '*', 'frames.yaml')))
    if not bag_dirs:
        print(f'no <bag>/frames.yaml under {args.frames_dir}')
        return 1
    out = args.out or os.path.join(args.frames_dir, 'registration_eval')
    os.makedirs(out, exist_ok=True)

    reports, fused = [], []
    for b in bag_dirs:
        print(os.path.basename(b))
        rep, T = evaluate_bag(b, board, T_tool_cam, T_prior, placement, cfg, out,
                              images=not args.no_images)
        reports.append(rep)
        if T is not None:
            fused.append(T)
        if rep.get('error'):
            print('  ', rep['error'])

    overall = {}
    if len(fused) > 1:
        f = core.fuse(fused, {'outlier_mm': 1e9, 'outlier_deg': 1e9})
        overall = {'bags': len(fused), 'between_bag_pos_spread_mm': round(f.pos_spread_mm, 3),
                   'between_bag_rot_spread_deg': round(f.rot_spread_deg, 4),
                   'T_base_board': core_pose(f.T)}
        if T_prior is not None:
            overall['touched_holes'] = touched_errors(board, f.T, placement)
    with open(os.path.join(out, 'report.yaml'), 'w', encoding='utf-8') as fh:
        yaml.safe_dump({'overall': overall, 'bags': reports}, fh, sort_keys=False,
                       default_flow_style=None, width=120)
    md = summarise(reports, float(board.data['insert']['capture_radius']) * 1e3)
    if overall:
        md += (f"\n## All bags together\n\nBetween-bag spread "
               f"{overall['between_bag_pos_spread_mm']:.2f} mm,"
               f" {overall['between_bag_rot_spread_deg']:.3f} deg (the board was not moved between "
               'bags, so this is the repeatability).\n')
        if overall.get('touched_holes'):
            md += ('\n| Touched hole | horiz. error mm | dx | dy | tip z - lip z mm |\n'
                   '|---|---|---|---|---|\n')
            for t in overall['touched_holes']:
                md += (f"| {t['hole']} | {t['dxy_mm']} | {t['dx_mm']} | {t['dy_mm']} | "
                       f"{t['dz_tip_minus_lip_mm']} |\n")
    with open(os.path.join(out, 'report.md'), 'w', encoding='utf-8') as fh:
        fh.write(md)
    print(md)
    print(f'wrote {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
