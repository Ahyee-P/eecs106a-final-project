"""Offline perception on extracted bag frames (no ROS): calibrate the classifier and evaluate it.

    ros2 run cc_perception perception_offline calibrate bags/session1_frames
    ros2 run cc_perception perception_offline evaluate bags/session1_frames [--overlays]
    # without ROS, from the repo root:
    PYTHONPATH="src/cc_perception:src/cc_registration:src/cc_tools:src/cc_board" \\
        python3 -m cc_perception.offline evaluate bags/session1_frames

Input: `cc_tools extract_frames` output (one folder per bag: color_<i>.png, depth_<i>.png,
frames.yaml whose `meta.labels` is the ground-truth layout recorded with `record_bag`).
calibrate: fits the colour model + occupancy threshold on the labelled frames and writes
  perception.yaml `model` (by default leave-one-bag-out results are printed too).
evaluate: per-colour confusion matrix and accuracy, per bag; overlays with --overlays.
"""

import argparse
import glob
import os
import sys

import numpy as np
import yaml

from cc_perception import core

FIT_DEFAULT = {'min_tags': 2, 'allow_single_tag': False, 'max_reprojection_rms_px': 3.0}


def load_bag(bag_dir, corrections=None):
    from PIL import Image
    with open(os.path.join(bag_dir, 'frames.yaml'), encoding='utf-8') as f:
        fy = yaml.safe_load(f)
    info = fy['camera_info']['color']
    K = np.asarray(info['k'], float).reshape(3, 3)
    scale = float(fy.get('depth_scale_m_per_unit', 0.001))
    labels = (fy.get('meta') or {}).get('labels')
    frames = []
    for fr in fy['frames']:
        rgb = np.asarray(Image.open(os.path.join(bag_dir, fr['color_png'])).convert('RGB'))
        dep = None
        if fr.get('depth_png'):
            dep = np.asarray(Image.open(os.path.join(bag_dir, fr['depth_png'])), float) * scale
        frames.append((rgb, dep))
    name = fy.get('bag', os.path.basename(bag_dir))
    if labels is not None:
        labels = {int(k): v for k, v in labels.items()}
        layout = (fy.get('meta') or {}).get('layout')
        fixes = (corrections or {}).get(layout) or (corrections or {}).get(name) or {}
        for h, v in fixes.items():
            labels[int(h)] = v
    return name, K, frames, labels


def frame_pose(rgb, depth, K, board, fit=None):
    """(T_cam_board levelled by depth, wood plane offset m, info) or (None, 0, info)."""
    from cc_registration import core as reg
    fit = dict(FIT_DEFAULT, **(fit or {}))
    models = reg.tag_models(board)
    res = reg.register_image(rgb, board, K, None, None, fit, models)
    if res.T_cam_board is None:
        return None, 0.0, {'message': res.message}
    T = res.T_cam_board
    offset = 0.0
    if depth is not None:
        chk = reg.depth_plane_check(depth, K, T, board)
        if chk is not None:
            T = core.level_pose(T, chk['normal_cam'], reg.tag_centroid(models, res.tag_ids))
            chk2 = reg.depth_plane_check(depth, K, T, board)
            if chk2 is not None:
                offset = chk2['offset_mm'] / 1000.0
    return T, offset, {'tags': res.tag_ids, 'rms_px': res.rms_px}


def bag_features(bag_dir, board, cfg):
    name, K, frames, labels = load_bag(bag_dir, cfg.get('label_corrections'))
    out = []
    for rgb, dep in frames:
        T, off, info = frame_pose(rgb, dep, K, board, cfg.get('fit'))
        if T is None:
            continue
        out.append((rgb, core.hole_features(rgb, dep, K, T, board, cfg.get('features') or {},
                                            off), off))
    return name, labels, out


def samples_from(feats_by_bag, exclude=None):
    s = []
    for name, labels, frames in feats_by_bag:
        if labels is None or name == exclude:
            continue
        for _, f, _ in frames:
            for h in range(len(f['height_mm'])):
                if f['in_image'][h]:
                    s.append((labels[h], f['lab'][h], core.occupancy_vector(f, h)))
    return s


def evaluate(feats_by_bag, model_for_bag, overlay_dir=None):
    """Confusion counts over all labelled frames. model_for_bag(name) -> core.Model."""
    classes = list(core.CLASSES) + ['unknown']
    conf_m = {t: {p: 0 for p in classes} for t in core.CLASSES}
    per_bag, errors = {}, []
    for name, labels, frames in feats_by_bag:
        if labels is None:
            continue
        model = model_for_bag(name)
        ok = tot = 0
        per_frame = []
        for k, (rgb, f, off) in enumerate(frames):
            lab, cf, why = core.classify(f, model)
            per_frame.append((lab, cf))
            for h, p in enumerate(lab):
                t = labels[h]
                conf_m[t][p] += 1
                tot += 1
                ok += p == t
                if p != t:
                    errors.append((name, k, h, t, p, round(float(cf[h]), 2), why[h]))
            if overlay_dir:
                import cv2
                os.makedirs(overlay_dir, exist_ok=True)
                cv2.imwrite(os.path.join(overlay_dir, f'{name}_f{k}.jpg'),
                            core.draw_overlay(rgb, f, lab, cf, model.min_conf))
        fl, fc = core.fuse_frames(per_frame) if per_frame else ([], [])
        fused_ok = sum(1 for h, p in enumerate(fl) if p == labels[h])
        per_bag[name] = {'frames': len(frames), 'per_frame_accuracy': ok / max(tot, 1),
                         'fused_accuracy': fused_ok / max(len(fl), 1),
                         'fused_errors': [(h, labels[h], p) for h, p in enumerate(fl)
                                          if p != labels[h]]}
    return conf_m, per_bag, errors


def print_confusion(conf_m):
    cols = list(core.CLASSES) + ['unknown']
    print('truth \\ predicted ' + ' '.join(f'{c[:6]:>7s}' for c in cols) + '   recall')
    for t in core.CLASSES:
        row = conf_m[t]
        n = sum(row.values())
        print(f'{t:17s} ' + ' '.join(f'{row[c]:7d}' for c in cols)
              + f'   {row[t] / max(n, 1):6.3f}')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['calibrate', 'evaluate', 'explore'])
    ap.add_argument('frames_dir')
    ap.add_argument('--overlays', action='store_true')
    ap.add_argument('--no-write', action='store_true', help='calibrate: do not save the model')
    args = ap.parse_args(argv)
    from cc_tools import paths
    board = paths.load_board()
    cfg = paths.load_yaml('perception.yaml')
    bags = sorted(d for d in glob.glob(os.path.join(args.frames_dir, '*'))
                  if os.path.exists(os.path.join(d, 'frames.yaml')))
    feats = [bag_features(b, board, cfg) for b in bags]
    print(f'{len(bags)} bags, {sum(len(f[2]) for f in feats)} registered frames')
    if args.cmd == 'explore':
        s = samples_from(feats)
        for c in core.CLASSES:
            v = [x for x in s if x[0] == c]
            if not v:
                continue
            occ = np.array([x[2] for x in v])
            L = np.array([x[1] for x in v])
            pct = [1, 50, 99]
            print(f'{c:7s} n={len(v):4d}  l_hi p1/50/99 {np.nanpercentile(occ[:, 0], pct).round(0)}'
                  f'  l_sd {np.nanpercentile(occ[:, 1], pct).round(1)}'
                  f'  dz {np.nanpercentile(occ[:, 2], pct).round(1)}'
                  f'  Lab {np.round(np.nanmedian(L, axis=0), 1)}')
        return 0
    mcfg = cfg.get('calibration') or {}
    if args.cmd == 'calibrate':
        model = core.Model.calibrate(samples_from(feats), mcfg)
        # leave-one-bag-out: the honest accuracy estimate
        loo = {n: core.Model(core.Model.calibrate(samples_from(feats, n), mcfg))
               for n, _, _ in feats}
        conf_m, per_bag, errors = evaluate(feats, lambda n: loo[n])
        print('leave-one-bag-out:')
        print_confusion(conf_m)
        for n, r in per_bag.items():
            print(f'  {n}: per-frame {r["per_frame_accuracy"]:.4f}  fused '
                  f'{r["fused_accuracy"]:.4f}  {r["fused_errors"][:6]}')
        if not args.no_write:
            model['calibrated_from'] = [os.path.basename(b) for b in bags]
            model['captured'] = paths.timestamp()
            path = paths.save_yaml(MODEL_FILE, model, header=HEADER)
            print(f'model written to {path}')
        return 0
    model = core.Model(paths.load_yaml(MODEL_FILE))
    out = os.path.join(args.frames_dir, 'perception_eval') if args.overlays else None
    conf_m, per_bag, errors = evaluate(feats, lambda n: model, out)
    print_confusion(conf_m)
    for n, r in per_bag.items():
        print(f'  {n}: per-frame {r["per_frame_accuracy"]:.4f}  fused {r["fused_accuracy"]:.4f}'
              f'  {r["fused_errors"][:6]}')
    for e in errors[:25]:
        print('  error', e)
    return 0


MODEL_FILE = 'perception_model.yaml'
HEADER = ('GENERATED by `ros2 run cc_perception perception_offline calibrate <frames dir>`.\n'
          'Occupancy: equal-prior linear discriminant on (l_hi, l_sd, dz_mm), score > 0 = ball.\n'
          'Colour: mean / covariance of the median L*a*b* (OpenCV 8-bit scale) per class.')


if __name__ == '__main__':
    sys.exit(main())
