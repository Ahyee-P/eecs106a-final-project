"""Extract a few still frames from each recorded bag so the dataset is small enough to share.

    ros2 run cc_tools extract_frames [--session session1] [--frames 3] [--zip]
    # or, with no ROS installed (only numpy, Pillow, PyYAML needed):
    PYTHONPATH=src/cc_tools python3 -m cc_tools.extract_frames --session session1 --zip

For every bag in bags/<session>/ it writes bags/<session>_frames/<bag name>/:
    color_<i>.png    colour frame (8-bit RGB), spread evenly over the recording
    depth_<i>.png    aligned depth at the nearest timestamp, 16-bit PNG, raw units (see depth_scale)
    frames.yaml      timestamps, colour + depth camera_info, base_link->tool0 (and
                     base_link->camera optical frame if in TF), mean joint_states, and the
                     layout / labels copied from the bag's .meta.yaml
The arm is still during each recording, so one pose per bag is enough.

Reads the .db3 files directly (sqlite3 + a small CDR decoder), so it does not need ROS and
also works on bags whose metadata.yaml is missing (recorder interrupted).
"""

import argparse
import glob
import os
import shutil
import sqlite3
import struct
import sys

import numpy as np
import yaml
from PIL import Image

from cc_tools import paths
from cc_tools import transforms as tf

CAM = '/camera/camera'
COLOR = f'{CAM}/color/image_raw'
COLOR_INFO = f'{CAM}/color/camera_info'
DEPTH = f'{CAM}/aligned_depth_to_color/image_raw'
DEPTH_INFO = f'{CAM}/aligned_depth_to_color/camera_info'
BASE, TOOL = 'base_link', 'tool0'
CAMERA_FRAMES = ['camera_color_optical_frame', 'camera_link']


# ---------------------------------------------------------------- minimal CDR (little endian)
class _Cdr:
    def __init__(self, buf):
        if buf[1] != 1:
            raise ValueError('only little-endian CDR is supported')
        self.b, self.o = memoryview(buf)[4:], 0  # skip the 4-byte encapsulation header

    def _align(self, n):
        self.o += (-self.o) % n

    def _unpack(self, fmt, size):
        self._align(size)
        v = struct.unpack_from('<' + fmt, self.b, self.o)[0]
        self.o += size
        return v

    def u8(self):
        v = self.b[self.o]
        self.o += 1
        return v

    def i32(self):
        return self._unpack('i', 4)

    def u32(self):
        return self._unpack('I', 4)

    def f64(self):
        return self._unpack('d', 8)

    def string(self):
        n = self.u32()
        s = bytes(self.b[self.o:self.o + n - 1]).decode()
        self.o += n
        return s

    def f64s(self, n=None):
        n = self.u32() if n is None else n
        if n == 0:
            return []
        self._align(8)
        v = np.frombuffer(self.b, '<f8', n, self.o).tolist()
        self.o += 8 * n
        return v

    def blob(self):
        n = self.u32()
        v = self.b[self.o:self.o + n]
        self.o += n
        return v

    def header(self):
        sec, nsec = self.i32(), self.u32()
        return {'stamp': sec + nsec * 1e-9, 'frame_id': self.string()}


def decode_image(buf):
    r = _Cdr(buf)
    h = r.header()
    height, width, enc = r.u32(), r.u32(), r.string()
    bigendian, step = r.u8(), r.u32()
    data = r.blob()
    if enc in ('rgb8', 'bgr8'):
        a = np.frombuffer(data, np.uint8).reshape(height, step)[:, :width * 3]
        a = a.reshape(height, width, 3)
        if enc == 'bgr8':
            a = a[:, :, ::-1]
    elif enc in ('16UC1', 'mono16'):
        a = np.frombuffer(data, '>u2' if bigendian else '<u2').reshape(height, step // 2)[:, :width]
    else:
        raise ValueError(f'unsupported image encoding {enc}')
    return h, enc, np.ascontiguousarray(a)


def decode_camera_info(buf):
    r = _Cdr(buf)
    h = r.header()
    info = {'frame_id': h['frame_id'], 'height': r.u32(), 'width': r.u32(),
            'distortion_model': r.string()}
    info['d'] = r.f64s()
    info['k'] = r.f64s(9)
    info['r'] = r.f64s(9)
    info['p'] = r.f64s(12)
    return info


def decode_joint_state(buf):
    r = _Cdr(buf)
    h = r.header()
    names = [r.string() for _ in range(r.u32())]
    return h['stamp'], names, r.f64s()


def decode_tf(buf):
    r = _Cdr(buf)
    out = []
    for _ in range(r.u32()):
        h = r.header()
        child = r.string()
        xyz = r.f64s(3)
        q = r.f64s(4)
        out.append((h['frame_id'].lstrip('/'), child.lstrip('/'), xyz, q))
    return out


# ---------------------------------------------------------------- bag access
def read_bag(db3):
    con = sqlite3.connect(f'file:{db3}?mode=ro', uri=True)
    topics = {name: tid for tid, name in con.execute('SELECT id, name FROM topics')}

    def rows(topic):
        if topic not in topics:
            return []
        return con.execute('SELECT timestamp, data FROM messages WHERE topic_id=? '
                           'ORDER BY timestamp', (topics[topic],)).fetchall()
    return con, rows


def lookup(edges, src, dst):
    """4x4 transform src->dst (pose of dst in src) from a parent->child edge dict, or None."""
    adj = {}
    for (p, c), T in edges.items():
        adj.setdefault(p, []).append((c, T))
        adj.setdefault(c, []).append((p, tf.inv(T)))
    stack, seen = [(src, np.eye(4))], {src}
    while stack:
        f, T = stack.pop()
        if f == dst:
            return T
        for n, Tn in adj.get(f, []):
            if n not in seen:
                seen.add(n)
                stack.append((n, T @ Tn))
    return None


def pose_dict(T):
    xyz, q = tf.T_to_xyz_quat(T)
    return {'xyz': [round(float(v), 6) for v in xyz],
            'quat_xyzw': [round(float(v), 7) for v in q],
            'matrix': [[round(float(v), 7) for v in row] for row in T]}


def extract_bag(bag_dir, out_dir, n_frames):
    db3s = sorted(glob.glob(os.path.join(bag_dir, '*.db3')))
    if not db3s:
        return None
    con, rows = read_bag(db3s[0])
    color, depth = rows(COLOR), rows(DEPTH)
    if not color or not depth:
        con.close()
        print('  skip: no colour/depth messages')
        return None
    os.makedirs(out_dir, exist_ok=True)

    # colour frames spread over the recording, each paired with the nearest depth by stamp
    depth_stamps = np.array([decode_image(d)[0]['stamp'] for _, d in depth])
    picks = np.unique(np.linspace(0, len(color) - 1, n_frames + 2)[1:-1].round().astype(int))
    frames = []
    for i, ci in enumerate(picks):
        ch, cenc, rgb = decode_image(color[ci][1])
        di = int(np.argmin(np.abs(depth_stamps - ch['stamp'])))
        dh, denc, dep = decode_image(depth[di][1])
        Image.fromarray(rgb, 'RGB').save(os.path.join(out_dir, f'color_{i}.png'), optimize=True)
        Image.fromarray(dep.astype(np.uint16)).save(os.path.join(out_dir, f'depth_{i}.png'))
        frames.append({'index': i, 'color_png': f'color_{i}.png', 'depth_png': f'depth_{i}.png',
                       'color_stamp': round(ch['stamp'], 6), 'depth_stamp': round(dh['stamp'], 6),
                       'depth_minus_color_ms': round((dh['stamp'] - ch['stamp']) * 1e3, 2),
                       'color_encoding': cenc, 'depth_encoding': denc,
                       'depth_valid_fraction': round(float((dep > 0).mean()), 4)})

    # TF: static edges + the latest dynamic edges (arm is still)
    edges = {}
    for topic in ('/tf_static', '/tf'):
        for _, data in rows(topic):
            for parent, child, xyz, q in decode_tf(data):
                edges[(parent, child)] = tf.T_from_xyz_quat(xyz, q)
    poses = {}
    T = lookup(edges, BASE, TOOL)
    if T is not None:
        poses[f'{BASE}_to_{TOOL}'] = pose_dict(T)
    for cf in CAMERA_FRAMES:
        T = lookup(edges, BASE, cf)
        if T is not None:
            poses[f'{BASE}_to_{cf}'] = pose_dict(T)

    js = [decode_joint_state(d) for _, d in rows('/joint_states')]
    joints = None
    if js:
        names = js[-1][1]
        pos = np.array([p for _, n, p in js if n == names and len(p) == len(names)])
        joints = {'names': names, 'position_mean': [round(float(v), 6) for v in pos.mean(0)],
                  'position_max_dev': [round(float(v), 6)
                                       for v in np.abs(pos - pos.mean(0)).max(0)],
                  'samples': int(len(pos))}

    info = {}
    for key, topic in (('color', COLOR_INFO), ('depth', DEPTH_INFO)):
        r = rows(topic)
        if r:
            info[key] = decode_camera_info(r[0][1])
    con.close()

    result = {'bag': os.path.basename(bag_dir), 'frames': frames,
              'depth_scale_m_per_unit': 0.001,  # RealSense 16UC1 default; check camera config
              'camera_info': info, 'tf': poses, 'joint_states': joints,
              'tf_frames_seen': sorted({f for e in edges for f in e})}
    meta = bag_dir.rstrip('/') + '.meta.yaml'
    if os.path.exists(meta):
        with open(meta, encoding='utf-8') as f:
            result['meta'] = yaml.safe_load(f)
    with open(os.path.join(out_dir, 'frames.yaml'), 'w', encoding='utf-8') as f:
        yaml.safe_dump(result, f, sort_keys=False, default_flow_style=None, width=120)
    return result


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--session', default='session1')
    ap.add_argument('--frames', type=int, default=3, help='frames per bag (default 3)')
    ap.add_argument('--bags', nargs='*', help='only these bag directory names')
    ap.add_argument('--out', help='output dir (default bags/<session>_frames)')
    ap.add_argument('--zip', action='store_true', help='also write <out>.zip')
    args = ap.parse_args(argv)

    src = paths.data_dir(args.session)
    out = args.out or src.rstrip('/') + '_frames'
    bags = sorted(d for d in os.listdir(src) if os.path.isdir(os.path.join(src, d))
                  and glob.glob(os.path.join(src, d, '*.db3')))
    if args.bags:
        bags = [b for b in bags if b in args.bags]
    if not bags:
        print(f'no bags in {src}')
        return 1

    for b in bags:
        print(f'{b}')
        res = extract_bag(os.path.join(src, b), os.path.join(out, b), args.frames)
        if res:
            missing = [k for k in (f'{BASE}_to_{TOOL}',) if k not in res['tf']]
            print(f"  {len(res['frames'])} frames, depth valid "
                  f"{min(f['depth_valid_fraction'] for f in res['frames']):.0%}"
                  + (f'  WARNING: no {missing[0]} in TF' if missing else ''))

    # small session-level result files (calibration / checks) travel with the frames
    extra = os.path.join(out, '_session_files')
    os.makedirs(extra, exist_ok=True)
    for f in os.listdir(src):
        p = os.path.join(src, f)
        if os.path.isfile(p) and f.endswith(('.yaml', '.csv')):
            shutil.copy2(p, extra)

    size = sum(os.path.getsize(os.path.join(dp, fn)) for dp, _, fns in os.walk(out) for fn in fns)
    print(f'wrote {out} ({size / 1e6:.1f} MB)')
    if args.zip:
        z = shutil.make_archive(out, 'zip', os.path.dirname(out), os.path.basename(out))
        print(f'zip: {z} ({os.path.getsize(z) / 1e6:.1f} MB)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
