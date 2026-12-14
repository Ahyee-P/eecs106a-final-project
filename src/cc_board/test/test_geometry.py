"""Pure geometry functions (no DXF, no YAML)."""

import math

import pytest

from cc_board import geometry as g

IN = g.INCH


def test_standard_star_has_121_holes_and_six_points():
    star = g.standard_star_axial()
    assert len(star) == 121
    tris = {}
    for q, r in star:
        t = g.triangle_of(q, r)
        if t is not None:
            tris.setdefault(t, 0)
            tris[t] += 1
    assert len(tris) == 6 and all(v == 10 for v in tris.values())


def test_ball_rest_geometry_matches_hand_calculation():
    # insert from the spec: lip 0.14", cone rim dia 1.2", depth 0.35"; ball 1"
    r = g.ball_rest_geometry(0.14 * IN, 0.6 * IN, 0.35 * IN, 0.5 * IN)
    k = 0.35 / 0.6
    centre_above_apex = 0.5 * IN * math.sqrt(1 + k * k)
    assert r['apex_z'] == pytest.approx(-0.21 * IN)
    assert r['ball_centre_z'] == pytest.approx(-0.21 * IN + centre_above_apex)
    assert r['ball_centre_z'] == pytest.approx(0.0093688, abs=1e-7)
    assert r['ball_top_z'] == pytest.approx(0.0220688, abs=1e-7)
    assert r['protrusion_above_lip'] == pytest.approx(0.0185128, abs=1e-7)
    assert r['cone_half_angle_deg'] == pytest.approx(59.744, abs=1e-3)
    assert r['capture_radius'] == pytest.approx(0.6 * IN)
    # contact point lies on the cone wall and at distance R from the centre
    cz = r['contact_circle_z']
    cr = r['contact_circle_radius']
    assert cz - r['apex_z'] == pytest.approx(k * cr)
    assert math.hypot(cr, r['ball_centre_z'] - cz) == pytest.approx(0.5 * IN)


def test_ball_too_big_for_cone_raises():
    with pytest.raises(g.GeometryError):
        g.ball_rest_geometry(0.0, 0.005, 0.01, 0.02)


def test_finger_clearance_on_lattice_is_simple_gap():
    # Jaw axis pointing at a neighbour: gap = pitch - 2R - c - t (finger narrower than ball)
    clr = g.finger_neighbour_clearance(46.7, 12.7, 10.0, 10.0, 4.0, jaw_axis_deg=0.0)
    assert clr == pytest.approx(46.7 - 25.4 - 4.0 - 10.0)


def test_finger_clearance_between_neighbours_thin_finger_limited_by_next_ring():
    # A very narrow finger between two neighbours sees them at +-30 deg.
    clr = g.finger_neighbour_clearance(46.7, 12.7, 0.0, 10.0, 4.0, jaw_axis_deg=30.0)
    # nearest neighbour centre at (pitch cos30, pitch sin30) in jaw frame; finger on the x axis
    cx, cy = 46.7 * math.cos(math.radians(30)), 46.7 * math.sin(math.radians(30))
    expect = math.hypot(max(16.7 - cx, 0, cx - 26.7), cy) - 12.7
    assert clr == pytest.approx(expect)


def test_corridor_radius_picks_binding_term():
    r, binding, terms = g.corridor_radius(0.004, 0.0073, 0.01524, 0.001, 0.001, 0.005)
    assert binding == 'fingers_vs_target_ball'
    assert r == pytest.approx(0.003)
    assert terms['fingers_vs_neighbour_balls'] == pytest.approx(0.0063)


def test_best_open_clearance_balances_terms():
    margins = (0.001, 0.001, 0.005)
    c, r = g.best_open_clearance(0.0467, 0.0127, 0.021, 0.010, 0.0, 0.01524, margins, 0.0123)
    # on lattice: c - 1 mm == (21.3 - c - 10) - 1 mm  ->  c = 5.65 mm
    assert c == pytest.approx(0.00565, abs=1.5e-4)
    assert r == pytest.approx(c - 0.001, abs=1e-9)


def test_friction_window():
    assert g.friction_contact_window(12.7, 0.3) == pytest.approx(12.7 * 0.3 / math.sqrt(1.09))


def test_wrap_deg():
    assert g.wrap_deg(-90) == 270
    assert g.wrap_deg(360) == 0
    assert g.wrap_deg(725) == 5


def test_finger_clearance_with_other_neighbours():
    # 40 mm ball, 46.7 mm pitch: neighbours of the same size overlap the open fingers,
    # 25.4 mm neighbours leave room, empty neighbours (radius 0) never limit the corridor
    args = (0.0467, 0.020, 0.021, 0.008, 0.004, 0.0)
    assert g.finger_neighbour_clearance(*args) < 0
    assert g.finger_neighbour_clearance(*args, neighbour_radius=0.0127) > 0
    assert math.isinf(g.finger_neighbour_clearance(*args, neighbour_radius=0.0))
