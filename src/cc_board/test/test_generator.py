"""Generator output checked against the DXF itself. Skipped when ezdxf is not installed."""

import copy
import math

import numpy as np
import pytest
import yaml

from conftest import CONFIG_DIR, DXF, GEOMETRY_YAML

ezdxf = pytest.importorskip('ezdxf')

from cc_board import generate as gen  # noqa: E402
from cc_board import geometry as g  # noqa: E402
from cc_board.dxf_extract import dxf_sha256, read_dxf  # noqa: E402

INPUTS = {k: v.replace(gen.CONFIG_DIR, CONFIG_DIR) for k, v in gen.DEFAULT_INPUTS.items()}


@pytest.fixture(scope='module')
def cfg():
    return gen.load_inputs(INPUTS)


@pytest.fixture(scope='module')
def raw(cfg):
    return read_dxf(DXF, cfg['board']['dxf']['layers'])[0]


@pytest.fixture(scope='module')
def out(raw, cfg):
    return gen.build_board(raw, cfg, 'board_single_layer.dxf', dxf_sha256(DXF), 4)


def test_committed_yaml_is_up_to_date():
    text = gen.dump(gen.generate(DXF, INPUTS))
    with open(GEOMETRY_YAML, encoding='utf-8') as f:
        assert f.read() == text, 'board_geometry.yaml is stale: run python -m cc_board.generate'


def test_counts_and_pitch(out):
    assert len(out['holes']) == 121
    assert out['lattice']['pitch'] == pytest.approx(0.0467, abs=1e-9)
    assert out['lattice']['hole_diameter'] == pytest.approx(0.030, abs=1e-9)
    assert len(out['triangles']) == 6
    ids = [i for t in out['triangles'] for i in t['hole_ids']]
    assert len(ids) == 60 and len(set(ids)) == 60
    assert 121 - len(ids) == 61  # centre hexagon


def test_every_hole_maps_back_to_a_dxf_circle(out, raw):
    f = out['frame']['dxf_to_board']
    c = np.array(f['dxf_centre_mm'])
    R = g.rot2(-f['rotation_deg'])  # board -> dxf
    xy = np.array([[h['x'], h['y']] for h in out['holes']]) * 1000.0
    back = (R @ xy.T).T + c
    d = np.linalg.norm(back[:, None, :] - raw.holes[None, :, :2], axis=2)
    assert d.min(axis=1).max() < 1e-3  # < 1 micron
    assert len(set(d.argmin(axis=1))) == 121  # one-to-one


def test_neighbour_counts_and_pitch_consistency(out):
    P = np.array([[h['x'], h['y']] for h in out['holes']])
    d = np.linalg.norm(P[:, None] - P[None], axis=2)
    n = ((np.abs(d - 0.0467) < 1e-6)).sum(axis=1)
    hist = {k: int((n == k).sum()) for k in set(n.tolist())}
    assert hist == {2: 6, 4: 36, 5: 6, 6: 73}
    # axial coordinates agree with positions
    for h in out['holes']:
        x = 0.0467 * (h['q'] + h['r'] / 2)
        y = 0.0467 * h['r'] * math.sqrt(3) / 2
        assert (h['x'], h['y']) == pytest.approx((x, y), abs=2e-7)


def test_sixfold_symmetry(out):
    P = np.array([[h['x'], h['y']] for h in out['holes']])
    for deg in (60, 120, 180):
        Q = (g.rot2(deg) @ P.T).T
        assert np.linalg.norm(Q[:, None] - P[None], axis=2).min(axis=1).max() < 1e-6


def test_frame_x_toward_slot1_tag_and_tags_120_apart(out):
    tags = {t['slot']: t for t in out['tags']}
    assert tags[1]['y'] == pytest.approx(0.0, abs=1e-9) and tags[1]['x'] > 0
    angs = sorted(math.degrees(math.atan2(t['y'], t['x'])) % 360 for t in out['tags'])
    assert np.diff(angs + [angs[0] + 360]) == pytest.approx([120, 120, 120], abs=1e-6)
    for t in out['tags']:
        assert math.hypot(t['x'], t['y']) == pytest.approx(0.2637, abs=1e-6)
        corners = np.array(t['corners'])[:, :2]
        assert corners.mean(axis=0) == pytest.approx([t['x'], t['y']], abs=1e-7)
        side = np.linalg.norm(np.roll(corners, -1, 0) - corners, axis=1)
        assert side == pytest.approx([0.06] * 4, abs=1e-7)
        # TL->TR edge (marker top) is the edge farthest from the board centre
        top_mid = corners[:2].mean(axis=0)
        assert np.linalg.norm(top_mid) > np.linalg.norm([t['x'], t['y']])


def test_tags_on_alternate_edge_midpoints(out):
    outline = np.array(out['outline'])
    mids = [(outline[k] + outline[(k + 1) % 6]) / 2 for k in range(6)]
    hits = []
    for t in out['tags']:
        a = math.atan2(t['y'], t['x'])
        k = min(range(6), key=lambda i: abs(math.remainder(a - math.atan2(*mids[i][::-1]),
                                                           2 * math.pi)))
        assert abs(math.remainder(a - math.atan2(*mids[k][::-1]), 2 * math.pi)) < 1e-6
        hits.append(k)
    assert sorted(h % 2 for h in hits) in ([0, 0, 0], [1, 1, 1])


def test_ids_row_major_and_triangles_opposite(out):
    ys = [h['y'] for h in out['holes']]
    assert ys == sorted(ys, reverse=True)
    rows = sorted({round(y, 6) for y in ys}, reverse=True)
    assert [sum(round(y, 6) == r for y in ys) for r in rows] == \
        [1, 2, 3, 4, 13, 12, 11, 10, 9, 10, 11, 12, 13, 4, 3, 2, 1]
    tri = {t['name']: t for t in out['triangles']}
    for t in tri.values():
        o = tri[t['opposite']]
        assert (o['angle_deg'] - t['angle_deg']) % 360 == 180
        assert o['opposite'] == t['name']
    assert tri['tri_090']['hole_ids'] == list(range(10))
    assert tri['tri_270']['hole_ids'] == list(range(111, 121))


def test_heights_are_ordered(out):
    h = out['heights']
    assert h['cone_apex'] < 0 < h['lip_top'] < h['min_tip'] <= h['grasp_tip']
    assert h['grasp_tip'] < h['release_tip'] < h['mpc_handoff_tip'] < h['safe_transit_tip']
    assert h['grasp_tip'] <= h['grasp_tip_max_for_friction']
    assert out['grasp']['r_corridor'] > 0
    assert out['grasp']['r_corridor'] < out['insert']['capture_radius']


def test_unverified_inputs_are_reported(raw, cfg):
    marked = copy.deepcopy(cfg)
    marked['gripper']['unverified'] = ['finger_thickness_m']
    marked['tags']['unverified'] = ['slots']
    meta = gen.build_board(raw, marked)['meta']
    assert {'gripper.finger_thickness_m', 'tags.slots'} <= set(meta['unverified_inputs'])


def test_bad_inputs_are_rejected(raw, cfg):
    bad = copy.deepcopy(cfg)
    bad['motion']['grasp']['grasp_tip_height_m'] = 0.001          # below the lip
    with pytest.raises(g.GeometryError):
        gen.build_board(raw, bad)
    bad = copy.deepcopy(cfg)
    bad['tags']['marker_length_m'] = 0.07                         # bigger than the engraving
    with pytest.raises(g.GeometryError):
        gen.build_board(raw, bad)
    bad = copy.deepcopy(cfg)
    bad['motion']['grasp']['open_clearance_per_side_m'] = 0.02    # beyond Hand-E stroke
    with pytest.raises(g.GeometryError):
        gen.build_board(raw, bad)
    short = copy.deepcopy(raw)
    short.holes = short.holes[:-1]
    with pytest.raises(g.GeometryError):
        gen.build_board(short, cfg)


def test_thin_wood_warns(raw, cfg):
    c = copy.deepcopy(cfg)
    c['board']['wood']['thickness_m'] = 0.0052
    w = gen.build_board(raw, c)['meta']['warnings']
    assert any('protrude' in x for x in w)


def test_yaml_round_trip(out):
    assert yaml.safe_load(gen.dump(out)) == out
