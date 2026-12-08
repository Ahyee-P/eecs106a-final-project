"""Find out which ArUco dictionary / ids the printed board tags use, and how big they are.

    ros2 run cc_tools identify_tags [--frames 15]

Point the camera at the board so all three tags are visible, then run. For every predefined
dictionary it reports the ids it finds; for each id it estimates the black-border side length
from the aligned depth image (cross-check against a ruler). It never writes tags.yaml: copy
the values in by hand after checking which id sits next to 1, 2 and 3 engraved dots.
"""

import argparse
import sys
import time
from collections import defaultdict

import cv2
import numpy as np
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

from cc_tools.aruco_compat import DICTIONARIES, detect, image_to_gray
from cc_tools.ros_util import Spinner, init_node

CAM = '/camera/camera'


def deproject(u, v, z, K):
    return np.array([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z])


def depth_at(depth, u, v, r=3):
    h, w = depth.shape
    ui, vi = int(round(u)), int(round(v))
    patch = depth[max(vi - r, 0):min(vi + r + 1, h), max(ui - r, 0):min(ui + r + 1, w)]
    vals = patch[patch > 0]
    return float(np.median(vals)) if vals.size else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--frames', type=int, default=15)
    args = ap.parse_args(argv)

    node = init_node('cc_identify_tags')
    bridge = CvBridge()
    buf = {'img': [], 'depth': None, 'K': None, 'depth_scale': None}

    def on_img(m):
        if len(buf['img']) < args.frames:
            buf['img'].append(image_to_gray(bridge, m))

    def on_depth(m):
        d = bridge.imgmsg_to_cv2(m, desired_encoding='passthrough')
        buf['depth'] = d.astype(float) * (0.001 if d.dtype == np.uint16 else 1.0)

    def on_info(m):
        buf['K'] = np.array(m.k).reshape(3, 3)

    node.create_subscription(Image, f'{CAM}/color/image_raw', on_img, 5)
    node.create_subscription(Image, f'{CAM}/aligned_depth_to_color/image_raw', on_depth, 5)
    node.create_subscription(CameraInfo, f'{CAM}/color/camera_info', on_info, 5)
    spin = Spinner(node)
    t0 = time.monotonic()
    while (len(buf['img']) < args.frames or buf['depth'] is None or buf['K'] is None) \
            and time.monotonic() - t0 < 15.0:
        time.sleep(0.05)
    if not buf['img'] or buf['K'] is None:
        print('FAIL: no colour image / camera_info (is the RealSense running?)')
        return 1

    found = defaultdict(lambda: defaultdict(list))  # dict -> id -> list of corners
    for name in DICTIONARIES:
        if not hasattr(cv2.aruco, name):
            continue
        for g in buf['img']:
            for i, c in detect(g, name).items():
                found[name][i].append(c)
    if not found:
        print('No ArUco/AprilTag markers found in any dictionary. Check focus/lighting/view.')
        return 1

    K = buf['K']
    print(f'Detections over {len(buf["img"])} frames (id: frames seen, estimated side length):')
    for name, ids in found.items():
        print(f'\n  {name}')
        for i, cs in sorted(ids.items()):
            c = np.mean(cs, axis=0)
            side = ''
            if buf['depth'] is not None:
                pts = [depth_at(buf['depth'], u, v) for u, v in c]
                if all(z is not None for z in pts):
                    P = [deproject(u, v, z, K) for (u, v), z in zip(c, pts)]
                    s = np.mean([np.linalg.norm(P[k] - P[(k + 1) % 4]) for k in range(4)])
                    side = f'~{s * 1000:.1f} mm (depth)'
            px = np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)])
            print(f'    id {i:4d}: {len(cs):2d}/{len(buf["img"])} frames, {px:.0f} px side, {side}'
                  f'  centre px ({c[:, 0].mean():.0f}, {c[:, 1].mean():.0f})')
    print('\nThe SMALLEST dictionary of the right bit size that finds all 3 tags is the one to use'
          '\n(e.g. 5X5_50 / 5X5_100 / 5X5_250 all contain ids < 50). '
          'Measure the black border with'
          '\na ruler; then edit src/cc_bringup/config/tags.yaml and regenerate '
          'board_geometry.yaml.')
    spin.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
