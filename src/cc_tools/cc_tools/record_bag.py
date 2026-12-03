"""Record a short labelled bag of the board (perception / registration dataset).

    ros2 run cc_tools record_bag --layout start --pose scan_high [--duration 3] [--notes "..."]

Saves bags/<session>/<time>_<layout>_<pose>/ (the rosbag) plus <same name>.meta.yaml, which
holds the layout name AND the expanded per-hole ground truth, so each bag is self-describing.
Hold the arm still while recording. Topics: colour + aligned depth (+ camera_info), TF,
joint_states. ~1 GB/min at 1280x720 - keep recordings short.
"""

import argparse
import os
import signal
import subprocess
import sys
import time

import yaml

from cc_tools import layouts as lay
from cc_tools import paths

CAM = '/camera/camera'
TOPICS = [f'{CAM}/color/image_raw', f'{CAM}/color/camera_info',
          f'{CAM}/aligned_depth_to_color/image_raw', f'{CAM}/aligned_depth_to_color/camera_info',
          '/tf', '/tf_static', '/joint_states']


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--layout', required=True, help='layout name (ros2 run cc_tools layouts)')
    ap.add_argument('--pose', required=True, help='scan pose name, e.g. scan_high / scan_a')
    ap.add_argument('--duration', type=float, default=3.0)
    ap.add_argument('--notes', default='', help='deviations from the layout, lighting, etc.')
    ap.add_argument('--session', default='session1')
    ap.add_argument('--extra-topics', nargs='*', default=[])
    args = ap.parse_args(argv)

    board = paths.load_board()
    with open(paths.config_path('session_layouts.yaml'), encoding='utf-8') as f:
        layouts = lay.build_layouts(yaml.safe_load(f), board)
    if args.layout not in layouts:
        print(f'unknown layout {args.layout}; known: {list(layouts)}')
        return 1
    if not 0.5 <= args.duration <= 60:
        print('duration must be 0.5..60 s')
        return 2

    name = f'{paths.timestamp()}_{args.layout}_{args.pose}'
    root = paths.data_dir(args.session)
    bag_dir = os.path.join(root, name)
    cmd = ['ros2', 'bag', 'record', '-o', bag_dir] + TOPICS + list(args.extra_topics)
    print(f'recording {args.duration:.1f} s -> {bag_dir}')
    proc = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    time.sleep(1.5)  # recorder discovery
    if proc.poll() is not None:
        print('ros2 bag record exited early:\n' + proc.stderr.read().decode(errors='replace'))
        return 1
    time.sleep(args.duration)
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=15)
    except subprocess.TimeoutExpired:
        proc.kill()

    L = layouts[args.layout]
    meta = {
        'layout': args.layout, 'pose': args.pose, 'duration_s': args.duration,
        'notes': args.notes, 'recorded': paths.timestamp(), 'topics': TOPICS + args.extra_topics,
        'layout_base': L['base'], 'layout_moves': [list(m) for m in L['moves']],
        'labels': lay.labels_dict(L['state'], board.num_holes),
    }
    with open(os.path.join(root, name + '.meta.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False, default_flow_style=None, width=120)
    size = sum(os.path.getsize(os.path.join(dp, fn))
               for dp, _, fns in os.walk(bag_dir) for fn in fns) if os.path.isdir(bag_dir) else 0
    print(f'done: {size / 1e6:.0f} MB, labels in {name}.meta.yaml')
    if size == 0:
        print('WARNING: empty bag - are the camera topics publishing?')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
