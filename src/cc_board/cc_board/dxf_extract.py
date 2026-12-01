"""Read the board DXF into a RawBoard (millimetres). Needs `ezdxf` (generation time only)."""

import hashlib

import numpy as np

from cc_board.geometry import GeometryError, RawBoard

# DXF $INSUNITS code -> millimetres per drawing unit
_INSUNITS_TO_MM = {1: 25.4, 2: 304.8, 4: 1.0, 5: 10.0, 6: 1000.0}


def dxf_sha256(path):
    """Hash of the DXF with line endings normalised (git may check it out as CRLF)."""
    with open(path, 'rb') as f:
        data = f.read().replace(b'\r\n', b'\n')
    return hashlib.sha256(data).hexdigest()


def read_dxf(path, layers):
    """Extract holes, outline and tag marks.

    layers: dict with keys 'holes', 'outline', 'tags' naming the DXF layers.
    """
    import ezdxf  # local import: runtime code never needs ezdxf

    doc = ezdxf.readfile(path)
    units = doc.header.get('$INSUNITS', 0)
    if units not in _INSUNITS_TO_MM:
        raise GeometryError(f'unsupported or missing $INSUNITS={units}; refusing to guess units')
    s = _INSUNITS_TO_MM[units]
    msp = doc.modelspace()

    holes, dots, squares, outlines = [], [], [], []
    for e in msp:
        t, layer = e.dxftype(), e.dxf.layer
        if t == 'CIRCLE':
            c = (e.dxf.center.x * s, e.dxf.center.y * s, e.dxf.radius * s)
            if layer == layers['holes']:
                holes.append(c)
            elif layer == layers['tags']:
                dots.append(c[:2])
        elif t == 'LWPOLYLINE':
            pts = np.array([p for p in e.get_points('xy')], dtype=float) * s
            if layer == layers['outline']:
                outlines.append(pts)
            elif layer == layers['tags']:
                squares.append(pts)

    if len(outlines) != 1:
        raise GeometryError(f'expected exactly one outline polyline, found {len(outlines)}')
    return RawBoard(holes=np.array(holes), outline=outlines[0], tag_squares=squares,
                    tag_dots=np.array(dots).reshape(-1, 2)), units
