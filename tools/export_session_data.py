#!/usr/bin/env python3
"""Pack the useful part of bags/ into one zip small enough to email or put on a shared drive.

    python3 tools/export_session_data.py                       # everything, scan overlays shrunk
    python3 tools/export_session_data.py --since 20261208      # only files from Dec 8 on
    python3 tools/export_session_data.py --images none         # text data only (smallest)
    python3 tools/export_session_data.py --images all          # also colour/depth PNGs (large)
    python3 tools/export_session_data.py --out ~/Desktop/session2.zip

Run from the repo root (or anywhere: paths are relative to this file). No ROS needed.

What goes in (bags/ is git-ignored, so this is the only copy that leaves the lab PC):
  * every result file: *.yaml, *.jsonl, *.csv, *.json, *.txt, *.md (moves, games, MPC segment
    logs, check_registration / check_system reports, hand-eye samples, velocity tests, scan
    results, bag .meta.yaml labels, frames.yaml);
  * scan overlays (bags/scans/*/overlay.jpg): shrunk to --overlay-width px if OpenCV or Pillow
    is available (in the ros2 container, OpenCV is), else copied as they are;
  * a snapshot of src/cc_bringup/config/*.yaml (the calibration that produced the data) and
    docs/sessions/session2_*.md;
  * MANIFEST.txt: every file, its size and where it came from.
What stays out: raw ROS bags (*.db3, *.mcap, hundreds of MB each), existing zips, the colour /
depth PNGs (unless --images all), and *.bak backups.
"""

import argparse
import io
import os
import sys
import time
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BAGS = ROOT / 'bags'
TEXT_EXT = {'.yaml', '.yml', '.jsonl', '.json', '.csv', '.txt', '.md'}
RAW_EXT = {'.db3', '.mcap', '.zip', '.bak'}
IMAGE_EXT = {'.png', '.jpg', '.jpeg'}
EMAIL_LIMIT_MB = 25.0


def shrinker(width):
    """Return f(path) -> jpeg bytes at `width` px, or None if no image library is available."""
    try:
        import cv2  # noqa: PLC0415

        def f(path):
            img = cv2.imread(str(path))
            if img is None:
                return None
            h, w = img.shape[:2]
            if w > width:
                img = cv2.resize(img, (width, int(h * width / w)), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            return buf.tobytes() if ok else None
        return f, 'OpenCV'
    except ImportError:
        pass
    try:
        from PIL import Image  # noqa: PLC0415

        def f(path):
            with Image.open(path) as im:
                im = im.convert('RGB')
                if im.width > width:
                    im = im.resize((width, int(im.height * width / im.width)))
                out = io.BytesIO()
                im.save(out, 'JPEG', quality=80)
                return out.getvalue()
        return f, 'Pillow'
    except ImportError:
        return None, None


def stamp_of(path):
    """The YYYYMMDD in a file or folder name under bags/, else the file's modification date."""
    for part in reversed(path.relative_to(BAGS).parts):
        digits = ''.join(c for c in part if c.isdigit())
        for i in range(len(digits) - 7):
            s = digits[i:i + 8]
            if s.startswith('20') and '01' <= s[4:6] <= '12' and '01' <= s[6:8] <= '31':
                return s
    return time.strftime('%Y%m%d', time.localtime(path.stat().st_mtime))


def collect(args):
    """Yield (path in zip, source path, kind) for everything to export."""
    exports = BAGS / 'exports'
    for p in sorted(BAGS.rglob('*')):
        if not p.is_file() or exports in p.parents:
            continue
        ext = p.suffix.lower()
        if ext in RAW_EXT:
            continue
        if args.since and stamp_of(p) < args.since:
            continue
        rel = Path('bags') / p.relative_to(BAGS)
        if ext in TEXT_EXT:
            yield rel, p, 'text'
        elif ext in IMAGE_EXT:
            if args.images == 'all':
                yield rel, p, 'image'
            elif args.images == 'overlays' and p.name.startswith('overlay'):
                yield rel, p, 'overlay'
    for p in sorted((ROOT / 'src' / 'cc_bringup' / 'config').glob('*.yaml')):
        yield Path('config_snapshot') / p.name, p, 'text'
    for p in sorted((ROOT / 'docs' / 'sessions').glob('session2_*.md')):
        yield Path('docs') / 'sessions' / p.name, p, 'text'


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', help='zip to write (default bags/exports/session_data_<time>.zip)')
    ap.add_argument('--since', help='only data dated on/after YYYYMMDD (by the name\'s date)')
    ap.add_argument('--images', choices=['none', 'overlays', 'all'], default='overlays')
    ap.add_argument('--overlay-width', type=int, default=960,
                    help='shrink scan overlays to this width in px (0 = keep as recorded)')
    args = ap.parse_args(argv)
    if args.since and not (len(args.since) == 8 and args.since.isdigit()):
        ap.error('--since must look like 20261208')
    if not BAGS.is_dir():
        print(f'no bags/ folder at {BAGS}')
        return 1

    stamp = time.strftime('%Y%m%d_%H%M%S')
    out = Path(args.out).expanduser() if args.out else BAGS / 'exports' / f'session_data_{stamp}.zip'
    out.parent.mkdir(parents=True, exist_ok=True)

    shrink, lib = (None, None)
    if args.images != 'none' and args.overlay_width > 0:
        shrink, lib = shrinker(args.overlay_width)
        if shrink is None:
            print('note: no OpenCV or Pillow here, so overlays are copied full size. Run this '
                  'inside the ros2 container (it has OpenCV) for a smaller zip.')

    manifest, n, raw_total = [], 0, 0
    with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for arc, src, kind in collect(args):
            size = src.stat().st_size
            raw_total += size
            data = None
            if kind == 'overlay' and shrink is not None:
                try:
                    data = shrink(src)
                except Exception as e:  # noqa: BLE001 - a broken image must not stop the export
                    print(f'  could not shrink {src.name}: {e}; copied as is')
            if data is not None:
                z.writestr(str(arc), data)
                manifest.append(f'{len(data):>10}  {arc}  (shrunk from {size} bytes)')
            else:
                z.write(src, str(arc))
                manifest.append(f'{size:>10}  {arc}')
            n += 1
        head = [f'Exported {time.strftime("%Y-%m-%d %H:%M")} from {ROOT}',
                f'options: since={args.since or "all"} images={args.images} '
                f'overlay_width={args.overlay_width} ({lib or "no resizing"})',
                'Raw ROS bags (*.db3) are not included; they stay on the lab PC under bags/.',
                '', '      bytes  path', '']
        z.writestr('MANIFEST.txt', '\n'.join(head + manifest) + '\n')

    mb = out.stat().st_size / 1e6
    print(f'wrote {out}')
    print(f'  {n} files, {raw_total / 1e6:.1f} MB before packing, zip {mb:.1f} MB')
    if mb > EMAIL_LIMIT_MB:
        print(f'  over the usual {EMAIL_LIMIT_MB:.0f} MB email limit: upload it to Google Drive, or '
              'make it smaller with --images none, --since YYYYMMDD or a lower --overlay-width.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
