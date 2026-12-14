"""Pure board / insert / grasp geometry for the Chinese-checkers board.

No ROS imports here: everything is plain numpy so it can be unit-tested anywhere.

Conventions
-----------
Board frame ("board"):
  * origin at the board centre (centroid of the hexagonal outline),
  * z up, z = 0 on the TOP surface of the wood,
  * x points from the centre toward the tag in slot 1 (the tag engraved with one dot),
  * y = z cross x.
All outputs are in metres; the DXF itself is in millimetres.

Hex lattice: hole p = q * a1 + r * a2 with a1 = pitch * (cos phi, sin phi),
a2 = pitch * (cos(phi + 60 deg), sin(phi + 60 deg)), phi = lattice angle (0 for our board).
Cube coordinates are (q, r, s = -q - r).
"""

from dataclasses import dataclass, field
import math

import numpy as np

INCH = 0.0254
STAR_ARM = 4      # a standard 121-hole star = all |q|,|r|,|s| <= 8 with one coord > 4 or centre hex
STAR_RADIUS = 8


# --------------------------------------------------------------------------------------
# Raw DXF content (millimetres, DXF coordinates)
# --------------------------------------------------------------------------------------
@dataclass
class RawBoard:
    holes: np.ndarray                      # (N, 3): x, y, radius  [mm]
    outline: np.ndarray                    # (V, 2) closed polygon  [mm]
    tag_squares: list = field(default_factory=list)   # list of (4, 2) arrays [mm]
    tag_dots: np.ndarray = field(default_factory=lambda: np.zeros((0, 2)))  # (M, 2) [mm]


class GeometryError(ValueError):
    """The DXF does not match what the rest of the system assumes."""


def rot2(deg):
    t = math.radians(deg)
    return np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])


def wrap_deg(a):
    """Wrap an angle to [0, 360)."""
    a = math.fmod(a, 360.0)
    return a + 360.0 if a < 0 else (0.0 if a == 360.0 else a)


# --------------------------------------------------------------------------------------
# Lattice / star analysis
# --------------------------------------------------------------------------------------
def nearest_neighbour_distances(points):
    d = np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2)
    np.fill_diagonal(d, np.inf)
    return d.min(axis=1), d


def standard_star_axial():
    """Axial (q, r) of the standard 121-hole six-point star."""
    out = set()
    for q in range(-STAR_RADIUS, STAR_RADIUS + 1):
        for r in range(-STAR_RADIUS, STAR_RADIUS + 1):
            s = -q - r
            if abs(s) > STAR_RADIUS:
                continue
            up = q >= -STAR_ARM and r >= -STAR_ARM and s >= -STAR_ARM
            down = q <= STAR_ARM and r <= STAR_ARM and s <= STAR_ARM
            if up or down:
                out.add((q, r))
    return out


def lattice_basis(pitch, angle_deg):
    a1 = pitch * np.array([math.cos(math.radians(angle_deg)), math.sin(math.radians(angle_deg))])
    a2 = pitch * np.array([math.cos(math.radians(angle_deg + 60)),
                           math.sin(math.radians(angle_deg + 60))])
    return np.column_stack([a1, a2])


def fit_lattice(points, pitch, angle_deg, tol):
    """Integer axial coords of points (already centred). Raises if any point is off-lattice."""
    B = lattice_basis(pitch, angle_deg)
    A = np.linalg.solve(B, points.T).T
    Ai = np.round(A).astype(int)
    resid_mm = np.linalg.norm((A - Ai) @ B.T, axis=1)
    if resid_mm.max() > tol:
        raise GeometryError(f'hole off the hex lattice by {resid_mm.max():.4f} (tol {tol})')
    return Ai, float(resid_mm.max())


def triangle_of(q, r):
    """Return (axis, sign) of the star point containing axial (q, r), or None for the centre."""
    s = -q - r
    for axis, v in (('q', q), ('r', r), ('s', s)):
        if abs(v) > STAR_ARM:
            return axis, int(np.sign(v))
    return None


# --------------------------------------------------------------------------------------
# Insert / ball geometry
# --------------------------------------------------------------------------------------
def ball_rest_geometry(lip_top_z, cone_rim_radius, cone_depth, ball_radius):
    """Resting position of a sphere in a conical divot.

    The cone opens at height lip_top_z with radius cone_rim_radius and has its apex
    cone_depth below that. Returns a dict of heights (same units as the inputs).
    """
    k = cone_depth / cone_rim_radius            # wall slope dz/dr
    apex_z = lip_top_z - cone_depth
    centre_above_apex = ball_radius * math.sqrt(1.0 + k * k)
    contact_r = centre_above_apex * k / (1.0 + k * k)
    contact_z = apex_z + k * contact_r
    if contact_r >= cone_rim_radius:
        raise GeometryError('ball is too large for the cone: it would rest on the rim')
    centre_z = apex_z + centre_above_apex
    return {
        'apex_z': apex_z,
        'cone_half_angle_deg': math.degrees(math.atan2(cone_rim_radius, cone_depth)),
        'wall_slope_deg': math.degrees(math.atan(k)),
        'ball_centre_z': centre_z,
        'ball_top_z': centre_z + ball_radius,
        'ball_bottom_z': centre_z - ball_radius,
        'ball_bottom_above_apex': centre_z - ball_radius - apex_z,
        'contact_circle_radius': contact_r,
        'contact_circle_z': contact_z,
        'protrusion_above_lip': centre_z + ball_radius - lip_top_z,
        'equator_above_lip': centre_z - lip_top_z,
        # A released ball whose centre is inside the rim circle always meets either the
        # cone wall or the rim edge with an inward-pointing normal, so it rolls to the centre.
        'capture_radius': cone_rim_radius,
    }


# --------------------------------------------------------------------------------------
# Parallel-jaw grasp clearance (2-D, top view)
# --------------------------------------------------------------------------------------
def _rect_circle_gap(x0, x1, y0, y1, cx, cy, rad):
    dx = max(x0 - cx, 0.0, cx - x1)
    dy = max(y0 - cy, 0.0, cy - y1)
    return math.hypot(dx, dy) - rad


def finger_neighbour_clearance(pitch, ball_radius, finger_width, finger_thickness,
                               open_clearance, jaw_axis_deg, lattice_angle_deg=0.0,
                               neighbour_radius=None):
    """Smallest top-view gap between the two open fingers and the 6 neighbouring balls.

    The gripper is centred on a hole. Each finger is a rectangle `finger_thickness` long
    along the jaw axis and `finger_width` across it, with its inner face
    `ball_radius + open_clearance` from the axis. jaw_axis_deg is measured in the same
    frame as lattice_angle_deg. All neighbour holes are assumed occupied (worst case), by balls
    of neighbour_radius (default: ball_radius). neighbour_radius 0 = neighbour holes empty.
    """
    nr = ball_radius if neighbour_radius is None else neighbour_radius
    if nr <= 0:
        return math.inf
    inner = ball_radius + open_clearance
    outer = inner + finger_thickness
    worst = math.inf
    for k in range(6):
        a = math.radians(lattice_angle_deg + 60.0 * k - jaw_axis_deg)
        cx, cy = pitch * math.cos(a), pitch * math.sin(a)
        for x0, x1 in ((inner, outer), (-outer, -inner)):
            worst = min(worst, _rect_circle_gap(x0, x1, -finger_width / 2, finger_width / 2,
                                                cx, cy, nr))
    return worst


def corridor_radius(open_clearance, neighbour_clearance, capture_radius,
                    margin_target, margin_neighbour, margin_capture):
    """Allowed lateral TCP deviation from the hole axis during descent / lift.

    A rigid lateral shift d reduces the distance between two convex shapes by at most d,
    so each term is simply (gap - margin):
      * open fingers vs the target ball      -> open_clearance - margin_target
      * open fingers vs the neighbour balls  -> neighbour_clearance - margin_neighbour
      * released ball must still be captured -> capture_radius - margin_capture
    """
    terms = {
        'fingers_vs_target_ball': open_clearance - margin_target,
        'fingers_vs_neighbour_balls': neighbour_clearance - margin_neighbour,
        'release_capture': capture_radius - margin_capture,
    }
    binding = min(terms, key=terms.get)
    return terms[binding], binding, terms


def best_open_clearance(pitch, ball_radius, finger_width, finger_thickness, jaw_axis_deg,
                        capture_radius, margins, max_open_clearance, lattice_angle_deg=0.0,
                        step=1e-4, neighbour_radius=None):
    """Open clearance per side that maximises the corridor radius (grid search)."""
    best = (-math.inf, None)
    c = step
    while c <= max_open_clearance + 1e-12:
        nc = finger_neighbour_clearance(pitch, ball_radius, finger_width, finger_thickness,
                                        c, jaw_axis_deg, lattice_angle_deg, neighbour_radius)
        r, _, _ = corridor_radius(c, nc, capture_radius, *margins)
        if r > best[0]:
            best = (r, c)
        c += step
    return best[1], best[0]


def friction_contact_window(ball_radius, mu):
    """Max height of a flat-jaw contact above the ball equator before the squeeze pushes
    the lifted ball out of the jaws (contact angle beta needs tan(beta) < mu)."""
    return ball_radius * math.sin(math.atan(mu))
