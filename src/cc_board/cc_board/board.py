"""Runtime access to board_geometry.yaml (pure Python, no ROS, no ezdxf)."""

import math

import numpy as np
import yaml

AXIAL_DIRECTIONS = ((1, 0), (0, 1), (-1, 1), (-1, 0), (0, -1), (1, -1))


class BoardGeometry:
    """Hole positions, ids, star triangles, tags and motion heights in the board frame."""

    def __init__(self, data):
        self.data = data
        holes = sorted(data['holes'], key=lambda h: h['id'])
        if [h['id'] for h in holes] != list(range(len(holes))):
            raise ValueError('hole ids must be 0..N-1')
        self.num_holes = len(holes)
        self.xy = np.array([[h['x'], h['y']] for h in holes], dtype=float)
        self.axial = [(int(h['q']), int(h['r'])) for h in holes]
        self._id_of_axial = {a: i for i, a in enumerate(self.axial)}
        self.triangles = {t['name']: list(t['hole_ids']) for t in data['triangles']}
        self.opposite = {t['name']: t['opposite'] for t in data['triangles']}
        self.pitch = float(data['lattice']['pitch'])
        self.center_hole_id = int(data['center_hole_id'])
        self.heights = dict(data['heights'])
        self.grasp = dict(data['grasp'])
        self.tags = {int(t['slot']): t for t in data['tags']}
        self.outline = np.array(data['outline'], dtype=float)

    @classmethod
    def from_yaml(cls, path):
        with open(path, encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    # ---- holes ---------------------------------------------------------------------------
    def check_id(self, hole_id):
        if not (isinstance(hole_id, (int, np.integer)) and 0 <= hole_id < self.num_holes):
            raise ValueError(f'invalid hole id {hole_id!r}')
        return int(hole_id)

    def hole_xy(self, hole_id):
        return self.xy[self.check_id(hole_id)].copy()

    def hole_point(self, hole_id, z=0.0):
        """3-D point on the hole axis at height z (board frame)."""
        x, y = self.hole_xy(hole_id)
        return np.array([x, y, float(z)])

    def id_from_axial(self, q, r):
        return self._id_of_axial.get((int(q), int(r)))

    def cube(self, hole_id):
        q, r = self.axial[self.check_id(hole_id)]
        return q, r, -q - r

    def neighbours(self, hole_id):
        """Ids of the existing holes adjacent to hole_id (2 to 6 of them)."""
        q, r = self.axial[self.check_id(hole_id)]
        out = []
        for dq, dr in AXIAL_DIRECTIONS:
            n = self.id_from_axial(q + dq, r + dr)
            if n is not None:
                out.append(n)
        return out

    def nearest_hole(self, x, y):
        d = np.hypot(self.xy[:, 0] - x, self.xy[:, 1] - y)
        i = int(np.argmin(d))
        return i, float(d[i])

    # ---- triangles -----------------------------------------------------------------------
    def triangle_of_hole(self, hole_id):
        hole_id = self.check_id(hole_id)
        for name, ids in self.triangles.items():
            if hole_id in ids:
                return name
        return None

    # ---- grasp ---------------------------------------------------------------------------
    def jaw_yaw_for_hole(self, hole_id, preferred_yaw_deg=0.0):
        """Board-frame yaw of the jaw axis closest to preferred_yaw_deg (mod 180).

        The lattice looks the same around every hole, so the allowed set is global.
        """
        self.check_id(hole_id)
        best, best_err = None, math.inf
        for a in self.grasp['jaw_axis_angles_deg']:
            err = abs(((a - preferred_yaw_deg) + 90.0) % 180.0 - 90.0)
            if err < best_err:
                best, best_err = a, err
        return float(best)
