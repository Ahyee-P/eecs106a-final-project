"""DXF + physical config -> board_geometry.yaml.

Usage (from the repo root):
    python -m cc_board.generate                       # default paths below
    python -m cc_board.generate --check               # exit 1 if the committed YAML is stale

Default inputs live in src/cc_bringup/config/. Requires `ezdxf` (pip install ezdxf);
nothing at runtime needs it, only this generator.
"""

import argparse
import math
import os
import sys

import numpy as np
import yaml

from cc_board import geometry as g

GENERATOR_VERSION = 1
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
CONFIG_DIR = os.path.join(REPO_ROOT, 'src', 'cc_bringup', 'config')
DEFAULT_INPUTS = {
    'board': os.path.join(CONFIG_DIR, 'board_physical.yaml'),
    'tags': os.path.join(CONFIG_DIR, 'tags.yaml'),
    'gripper': os.path.join(CONFIG_DIR, 'gripper.yaml'),
    'motion': os.path.join(CONFIG_DIR, 'motion.yaml'),
}
DEFAULT_OUTPUT = os.path.join(CONFIG_DIR, 'board_geometry.yaml')


def _f(v, nd=7):
    if not math.isfinite(float(v)):
        return None                      # e.g. neighbour clearance with the neighbours empty
    return round(float(v), nd) + 0.0     # + 0.0 turns -0.0 into 0.0


class _FlowList(list):
    pass


class _FlowDict(dict):
    pass


class _Dumper(yaml.SafeDumper):
    pass


_Dumper.add_representer(_FlowList, lambda d, v: d.represent_sequence(
    'tag:yaml.org,2002:seq', v, flow_style=True))
_Dumper.add_representer(_FlowDict, lambda d, v: d.represent_mapping(
    'tag:yaml.org,2002:map', v.items(), flow_style=True))


def _scalar(v):
    return not isinstance(v, (list, dict))


def _flowify(v, in_list=False):
    """Scalar lists and small scalar records inside lists -> flow style; the rest block."""
    if isinstance(v, dict):
        out = {k: _flowify(x) for k, x in v.items()}
        if in_list and all(_scalar(x) for x in v.values()):
            return _FlowDict(out)
        return out
    if isinstance(v, list):
        if all(_scalar(x) for x in v):
            return _FlowList(v)
        return [_flowify(x, in_list=True) for x in v]
    return v


def load_inputs(paths):
    cfg = {}
    for key, path in paths.items():
        with open(path, encoding='utf-8') as f:
            cfg[key] = yaml.safe_load(f)
    return cfg


def _assign_tag_slots(raw, centre):
    """Slot number of each engraved tag square = number of engraved dots nearest to it."""
    centres = np.array([sq.mean(axis=0) for sq in raw.tag_squares])
    counts = np.zeros(len(centres), dtype=int)
    for d in raw.tag_dots:
        counts[np.argmin(np.linalg.norm(centres - d, axis=1))] += 1
    if sorted(counts.tolist()) != list(range(1, len(centres) + 1)):
        raise g.GeometryError(f'tag index dots per square are {counts.tolist()}, expected 1..N')
    return {int(c): (centres[i], raw.tag_squares[i]) for i, c in enumerate(counts)}


def build_board(raw, cfg, dxf_name='', dxf_hash='', dxf_units=None):
    """Pure function: RawBoard (mm) + config dicts -> output dict (m). Raises GeometryError."""
    bc, tc, gc, mc = cfg['board'], cfg['tags'], cfg['gripper'], cfg['motion']
    tol = float(bc['dxf']['tolerance_mm'])
    warnings = []

    # ---- counts -------------------------------------------------------------------------
    n_exp = int(bc['expected']['num_holes'])
    if len(raw.holes) != n_exp:
        raise g.GeometryError(f'{len(raw.holes)} holes in DXF, expected {n_exp}')
    if len(raw.tag_squares) != int(bc['expected']['num_tags']):
        raise g.GeometryError(f'{len(raw.tag_squares)} tag squares, expected '
                              f"{bc['expected']['num_tags']}")
    diam = 2.0 * raw.holes[:, 2]
    if np.ptp(diam) > tol:
        raise g.GeometryError(f'hole diameters vary by {np.ptp(diam):.4f} mm')

    # ---- outline / centre ---------------------------------------------------------------
    centre = raw.outline.mean(axis=0)
    vr = np.linalg.norm(raw.outline - centre, axis=1)
    if len(raw.outline) != 6 or np.ptp(vr) > tol:
        raise g.GeometryError('outline is not a regular hexagon')
    hole_off = np.linalg.norm(raw.holes[:, :2].mean(axis=0) - centre)
    if hole_off > tol:
        raise g.GeometryError(f'hole pattern is off-centre by {hole_off:.4f} mm')

    # ---- board frame: x toward the slot-1 tag -------------------------------------------
    slots = _assign_tag_slots(raw, centre)
    c1 = slots[1][0] - centre
    theta = math.degrees(math.atan2(c1[1], c1[0]))
    R = g.rot2(-theta)

    def to_board(p_mm):
        return (R @ (np.asarray(p_mm) - centre).T).T / 1000.0

    P = to_board(raw.holes[:, :2])                       # metres
    pitch_mm_all, _ = g.nearest_neighbour_distances(raw.holes[:, :2])
    if np.ptp(pitch_mm_all) > tol:
        raise g.GeometryError(f'hole pitch varies by {np.ptp(pitch_mm_all):.4f} mm')
    pitch = float(np.median(pitch_mm_all)) / 1000.0

    # lattice angle (mod 60) from the centre hole's neighbours
    i0 = int(np.argmin(np.linalg.norm(P, axis=1)))
    if np.linalg.norm(P[i0]) * 1000.0 > tol:
        raise g.GeometryError('no hole at the board centre')
    d0 = np.linalg.norm(P - P[i0], axis=1)
    nb = np.where(np.abs(d0 - pitch) < tol / 1000.0)[0]
    angs = sorted(math.fmod(math.degrees(math.atan2(*(P[j] - P[i0])[::-1])) + 360.0, 60.0)
                  for j in nb)
    lat_angle = round(angs[0], 6) % 60.0
    axial, resid_mm = g.fit_lattice(P * 1000.0, pitch * 1000.0, lat_angle, tol)
    got = {(int(q), int(r)) for q, r in axial}
    if got != g.standard_star_axial():
        raise g.GeometryError('holes do not form the standard 121-hole star')

    # ---- hole ids: rows from +y to -y, then +x ------------------------------------------
    order = sorted(range(len(P)), key=lambda i: (-round(P[i, 1], 6), round(P[i, 0], 6)))
    holes, id_of_axial = [], {}
    for hid, i in enumerate(order):
        q, r = int(axial[i, 0]), int(axial[i, 1])
        id_of_axial[(q, r)] = hid
        holes.append({'id': hid, 'x': _f(P[i, 0]), 'y': _f(P[i, 1]), 'q': q, 'r': r})

    # ---- triangles ----------------------------------------------------------------------
    tri_members = {}
    for h in holes:
        key = g.triangle_of(h['q'], h['r'])
        if key is not None:
            tri_members.setdefault(key, []).append(h['id'])
    triangles = []
    for key, ids in tri_members.items():
        if len(ids) != 10:
            raise g.GeometryError(f'triangle {key} has {len(ids)} holes')
        c = np.mean([[holes[i]['x'], holes[i]['y']] for i in ids], axis=0)
        ang = int(round(g.wrap_deg(math.degrees(math.atan2(c[1], c[0])))))
        triangles.append({'name': f'tri_{ang:03d}', 'angle_deg': ang,
                          'opposite': f'tri_{int(g.wrap_deg(ang + 180)):03d}',
                          'tip_hole_id': max(ids, key=lambda i: math.hypot(holes[i]['x'],
                                                                           holes[i]['y'])),
                          'hole_ids': sorted(ids)})
    triangles.sort(key=lambda t: t['angle_deg'])
    if len(triangles) != 6:
        raise g.GeometryError(f'found {len(triangles)} star points, expected 6')

    # ---- outline & tags -----------------------------------------------------------------
    outline_b = to_board(raw.outline)
    mid_angles = []
    for k in range(len(outline_b)):
        m = 0.5 * (outline_b[k] + outline_b[(k + 1) % len(outline_b)])
        mid_angles.append(g.wrap_deg(math.degrees(math.atan2(m[1], m[0]))))

    L = float(tc['marker_length_m'])
    slot_cfg = {int(s['slot']): s for s in tc['slots']}
    tags, tag_angles = [], []
    for slot in sorted(slots):
        c_mm, sq_mm = slots[slot]
        c = to_board(c_mm)
        sq = to_board(sq_mm)
        sides = np.linalg.norm(np.roll(sq, -1, axis=0) - sq, axis=1)
        if np.ptp(sides) * 1000.0 > tol:
            raise g.GeometryError(f'tag slot {slot} engraving is not a square')
        phi = g.wrap_deg(math.degrees(math.atan2(c[1], c[0])))  # radial direction
        tag_angles.append(phi)
        if min(abs(((phi - m) + 180) % 360 - 180) for m in mid_angles) > 1e-3:
            raise g.GeometryError(f'tag slot {slot} is not at an outline edge midpoint')
        e0 = sq[1] - sq[0]
        edge_ang = math.degrees(math.atan2(e0[1], e0[0]))
        if abs(((edge_ang - phi) + 45.0) % 90.0 - 45.0) > 1e-3:
            raise g.GeometryError(f'tag slot {slot} square is not aligned with the radial')
        sc = slot_cfg.get(slot)
        if sc is None:
            raise g.GeometryError(f'tags.yaml has no entry for slot {slot}')
        # Tag frame: z up, +y radially outward, x = y cross z. ArUco corner order
        # TL, TR, BR, BL in the marker's own (x right, y up) frame, rotated by rotation_deg.
        yaw = g.wrap_deg(phi - 90.0 + float(sc.get('rotation_deg', 0.0)))
        Rt = g.rot2(yaw)
        local = np.array([[-L / 2, L / 2], [L / 2, L / 2], [L / 2, -L / 2], [-L / 2, -L / 2]])
        corners = (Rt @ local.T).T + c
        tags.append({'slot': slot, 'id': int(sc['id']), 'x': _f(c[0]), 'y': _f(c[1]),
                     'z': 0.0, 'yaw_deg': _f(yaw, 4),
                     'engraved_square_m': _f(sides.mean()),
                     'corners': [[_f(p[0]), _f(p[1]), 0.0] for p in corners]})
    ta = sorted(tag_angles)
    gaps = [(ta[(i + 1) % 3] - ta[i]) % 360 for i in range(3)]
    if max(abs(x - 120.0) for x in gaps) > 1e-3:
        raise g.GeometryError(f'tags are not 120 deg apart: {gaps}')
    if L > min(t['engraved_square_m'] for t in tags) + 1e-9:
        raise g.GeometryError('marker_length_m is larger than the engraved tag square')

    # ---- insert / ball heights ----------------------------------------------------------
    ins, ball = bc['insert'], bc['ball']
    lip_top = ins['lip_height_in'] * g.INCH
    rest = g.ball_rest_geometry(lip_top, ins['cone_rim_diameter_in'] * g.INCH / 2,
                                ins['cone_depth_in'] * g.INCH, ball['diameter_in'] * g.INCH / 2)
    R_ball = ball['diameter_in'] * g.INCH / 2
    # balls assumed in the 6 holes around the one being picked (worst case); 0 = kept empty
    R_nb = float(ball.get('neighbour_diameter_in', ball['diameter_in'])) * g.INCH / 2
    base_h = ins['base_cylinder_height_in'] * g.INCH
    wood_t = float(bc['wood']['thickness_m'])
    if base_h > wood_t:
        warnings.append(f'insert base cylinder ({base_h * 1000:.2f} mm) is taller than the wood '
                        f'({wood_t * 1000:.2f} mm): inserts protrude below the board')
    fit = ins['base_cylinder_diameter_in'] * g.INCH - diam.mean() / 1000.0
    lip_gap = pitch - ins['lip_diameter_in'] * g.INCH
    if lip_gap <= 0:
        raise g.GeometryError('neighbouring insert lips overlap')

    # ---- grasp corridor -----------------------------------------------------------------
    gr, mg, hc = mc['grasp'], mc['margins'], mc['heights']
    w, t = float(gc['finger_width_m']), float(gc['finger_thickness_m'])
    c_open = float(gr['open_clearance_per_side_m'])
    open_width = 2 * (R_ball + c_open)
    if open_width > float(gc['stroke_m']):
        raise g.GeometryError(f'open width {open_width:.4f} m exceeds gripper stroke')
    # Two families of jaw-axis directions: through a neighbour (on the lattice) or between two
    # neighbours (lattice + 30). Which leaves more room depends on finger width vs thickness.
    families = {}
    for fam, off in (('on_lattice', 0.0), ('between_neighbours', 30.0)):
        families[fam] = g.finger_neighbour_clearance(pitch, R_ball, w, t, c_open,
                                                     lat_angle + off, lat_angle, R_nb)
    jaw_family = max(families, key=families.get)
    off = 0.0 if jaw_family == 'on_lattice' else 30.0
    jaw_axes = sorted(g.wrap_deg(lat_angle + off + 60 * k) % 180 for k in range(3))
    nclr = families[jaw_family]
    margins = (float(mg['corridor_vs_target_ball_m']), float(mg['corridor_vs_neighbours_m']),
               float(mg['corridor_vs_capture_m']))
    r_corr, binding, terms = g.corridor_radius(c_open, nclr, rest['capture_radius'], *margins)
    if r_corr <= 0:
        raise g.GeometryError(f'no lateral corridor left (binding: {binding}, {r_corr:.4f} m)')
    c_best, r_best = g.best_open_clearance(
        pitch, R_ball, w, t, lat_angle + off, rest['capture_radius'], margins,
        float(gc['stroke_m']) / 2 - R_ball, lat_angle, neighbour_radius=R_nb)

    # ---- heights for motion -------------------------------------------------------------
    min_tip = lip_top + float(mg['tip_above_lip_m'])
    grasp_tip = float(gr['grasp_tip_height_m'])
    fw = g.friction_contact_window(R_ball, float(gc['pad_friction_coefficient']))
    if not (min_tip <= grasp_tip <= rest['ball_centre_z'] + fw):
        raise g.GeometryError(f'grasp_tip_height_m {grasp_tip} outside '
                              f"[{min_tip:.4f}, {rest['ball_centre_z'] + fw:.4f}]")
    release_tip = grasp_tip + float(gr['release_drop_m'])
    held_ball_bottom_below_tip = R_ball - (rest['ball_centre_z'] - grasp_tip)
    handoff, safe = float(hc['mpc_handoff_tip_height_m']), float(hc['safe_transit_tip_height_m'])
    for name, h, need in (('mpc_handoff', handoff, mg['handoff_clearance_above_balls_m']),
                          ('safe_transit', safe, mg['transit_clearance_above_balls_m'])):
        clr = h - held_ball_bottom_below_tip - rest['ball_top_z']
        if clr < float(need):
            raise g.GeometryError(f'{name} height leaves only {clr * 1000:.1f} mm between a held '
                                  f'ball and the resting balls (need {need})')
    if not handoff < safe:
        raise g.GeometryError('mpc_handoff_tip_height_m must be below safe_transit_tip_height_m')
    # Gripper body (above the fingers) must clear the neighbouring balls at the grasp height.
    flen = gc.get('finger_free_length_m')
    if flen is None:
        warnings.append('gripper.finger_free_length_m unknown: body-vs-neighbour-ball clearance '
                        'not checked')
        body_clr = None
    else:
        body_clr = grasp_tip + float(flen) - rest['ball_top_z']
        if body_clr < float(mg['body_clearance_above_balls_m']):
            raise g.GeometryError(f'gripper body only {body_clr * 1000:.1f} mm above the '
                                  'neighbouring balls at the grasp height')

    unverified = []
    for key in ('board', 'tags', 'gripper', 'motion'):
        unverified += [f'{key}.{u}' for u in (cfg[key].get('unverified') or [])]

    return {
        'meta': {
            'generator': 'cc_board.generate', 'generator_version': GENERATOR_VERSION,
            'source_dxf': dxf_name, 'source_dxf_sha256': dxf_hash,
            'dxf_insunits': dxf_units, 'units': 'metres, degrees',
            'unverified_inputs': unverified, 'warnings': warnings,
        },
        'frame': {
            'name': 'board',
            'definition': 'origin = board centre; z up, z=0 on the top surface of the wood; '
                          '+x toward the tag in slot 1 (one engraved dot)',
            'dxf_to_board': {'dxf_centre_mm': [_f(centre[0], 4), _f(centre[1], 4)],
                             'rotation_deg': _f(-theta, 6),
                             'formula': 'p_board_m = Rz(rotation_deg) (p_dxf_mm - dxf_centre_mm)'
                                        ' / 1000'},
        },
        'lattice': {'pitch': _f(pitch), 'angle_deg': _f(lat_angle, 6),
                    'hole_diameter': _f(diam.mean() / 1000.0),
                    'fit_residual_max_mm': float(f'{resid_mm:.3g}'),
                    'id_order': 'rows from +y to -y, then increasing x'},
        'center_hole_id': id_of_axial[(0, 0)],
        'holes': holes,
        'triangles': triangles,
        'outline': [[_f(p[0]), _f(p[1])] for p in outline_b],
        'tags': tags,
        'tag_detection': {'aruco_dictionary': tc['aruco_dictionary'], 'marker_length': L},
        'heights': {
            'description': 'z in the board frame (above the top of the wood)',
            'wood_thickness': _f(wood_t), 'lip_top': _f(lip_top),
            'cone_apex': _f(rest['apex_z']),
            'ball_rest_centre': _f(rest['ball_centre_z']), 'ball_top': _f(rest['ball_top_z']),
            'ball_protrusion_above_lip': _f(rest['protrusion_above_lip']),
            'ball_equator_above_lip': _f(rest['equator_above_lip']),
            'min_tip': _f(min_tip), 'grasp_tip': _f(grasp_tip), 'release_tip': _f(release_tip),
            'grasp_tip_max_for_friction': _f(rest['ball_centre_z'] + fw),
            'held_ball_bottom_below_tip': _f(held_ball_bottom_below_tip),
            'mpc_handoff_tip': _f(handoff), 'safe_transit_tip': _f(safe),
        },
        'insert': {'capture_radius': _f(rest['capture_radius']),
                   'cone_half_angle_deg': _f(rest['cone_half_angle_deg'], 3),
                   'contact_circle_radius': _f(rest['contact_circle_radius']),
                   'press_fit_interference': _f(fit),
                   'lip_to_lip_gap': _f(lip_gap),
                   'ball_to_ball_gap': _f(pitch - 2 * R_ball)},
        'grasp': {
            'jaw_axis_family': jaw_family,
            'jaw_axis_angles_deg': [_f(a, 4) for a in jaw_axes],
            'jaw_axis_note': 'any of these directions (mod 180) in the board frame is equivalent',
            'finger_neighbour_clearance_by_family': {k: _f(v) for k, v in families.items()},
            'open_clearance_per_side': _f(c_open), 'open_width': _f(open_width),
            'finger_neighbour_clearance': _f(nclr),
            'r_corridor': _f(r_corr), 'r_corridor_binding': binding,
            'r_corridor_terms': {k: _f(v) for k, v in terms.items()},
            'suggested_open_clearance_per_side': _f(c_best),
            'suggested_r_corridor': _f(r_best),
            'body_clearance_above_neighbour_balls': None if body_clr is None else _f(body_clr),
        },
    }


def dump(data):
    header = ('# GENERATED FILE - do not edit by hand.\n'
              '# Regenerate from the repo root:  python -m cc_board.generate\n'
              '# (inputs: board_single_layer.dxf + src/cc_bringup/config/{board_physical,tags,'
              'gripper,motion}.yaml)\n')
    return header + yaml.dump(_flowify(data), Dumper=_Dumper, sort_keys=False,
                              default_flow_style=False, width=100)


def generate(dxf_path, input_paths):
    from cc_board.dxf_extract import dxf_sha256, read_dxf
    cfg = load_inputs(input_paths)
    raw, units = read_dxf(dxf_path, cfg['board']['dxf']['layers'])
    return build_board(raw, cfg, os.path.basename(dxf_path), dxf_sha256(dxf_path), units)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dxf', default=None, help='default: dxf.path in board_physical.yaml')
    for k, v in DEFAULT_INPUTS.items():
        ap.add_argument(f'--{k}', default=v)
    ap.add_argument('--out', default=DEFAULT_OUTPUT)
    ap.add_argument('--check', action='store_true', help='only verify --out is up to date')
    a = ap.parse_args(argv)
    paths = {k: getattr(a, k) for k in DEFAULT_INPUTS}
    dxf = a.dxf or os.path.join(REPO_ROOT, load_inputs({'b': paths['board']})['b']['dxf']['path'])
    text = dump(generate(dxf, paths))
    if a.check:
        with open(a.out, encoding='utf-8') as f:
            same = f.read() == text
        print('up to date' if same else f'STALE: {a.out}')
        return 0 if same else 1
    with open(a.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(text)
    data = yaml.safe_load(text)
    print(f"wrote {a.out}: {len(data['holes'])} holes, pitch {data['lattice']['pitch']} m, "
          f"r_corridor {data['grasp']['r_corridor'] * 1000:.2f} mm "
          f"({data['grasp']['r_corridor_binding']})")
    for wmsg in data['meta']['warnings']:
        print('WARNING:', wmsg)
    if data['meta']['unverified_inputs']:
        print('unverified (TODO) inputs:', ', '.join(data['meta']['unverified_inputs']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
