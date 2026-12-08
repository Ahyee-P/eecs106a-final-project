"""Board placement check: can the arm reach every hole from where the board is now?

Pure logic (numpy, no ROS). Design: docs/placement_check.md (Matt). Limits:
src/cc_bringup/config/placement.yaml.

1. Annulus rule: every hole must be r_min <= r <= r_max from the base axis (the pan joint
   turns all the way round, so reach only depends on r). The limits come from the sigma_min
   sweep in tools/placement_analysis.
2. IK check: every hole is also solved with the tool pointing down (board normal) at the
   grasp height and at the transit height, so joint limits and the real (tilted) board pose
   are covered too.
3. If anything fails, one instruction tells the user how to move the board:
   rotate (yaw off a valley-facing-robot placement), slide away, or slide toward the base.
"""

import math

import numpy as np

from cc_tools import ur_kin

# A tool-down configuration on the usual branch (shoulder left, elbow up, wrist down),
# taken from the Session 1 scan_full pose. Used to seed the per-hole IK.
SEED_Q = np.array([4.847424, -1.43241, -1.378698, -1.95601, 1.534708, -2.973441])

DEFAULTS = {'r_min_m': 0.25, 'r_max_m': 0.89, 'yaw_tol_deg': 7.0, 'slide_margin_m': 0.01,
            'ik_heights': ['grasp_tip', 'safe_transit_tip']}


def wrap_deg(a, half=180.0):
    return (a + half) % (2 * half) - half


def board_yaw_deg(T_base_board):
    return math.degrees(math.atan2(T_base_board[1, 0], T_base_board[0, 0]))


def hole_points_base(board, T_base_board, z=0.0):
    """(N, 3) hole points at board height z, in base_link."""
    P = np.column_stack([board.xy, np.full(board.num_holes, float(z)), np.ones(board.num_holes)])
    return (T_base_board @ P.T).T[:, :3]


def seed_for(p_base):
    """IK seed for a tool-down pose above p_base: scan_full's configuration panned toward it."""
    T0 = ur_kin.fk(SEED_Q)
    dphi = math.atan2(p_base[1], p_base[0]) - math.atan2(T0[1, 3], T0[0, 3])
    q = SEED_Q.copy()
    q[0] += dphi
    return q


def tool_down_pose(T_base_board, p_board, jaw_yaw_board_rad):
    """TCP pose: z along the board's -normal, x along jaw_yaw in the board plane."""
    T = ur_kin.tool_down(np.asarray(p_board, dtype=float), jaw_yaw_board_rad)
    return T_base_board @ T


def ik_check(board, T_base_board, tip, heights, holes=None):
    """Solve tool-down IK above each hole at each height. Returns a list of failures."""
    fails = []
    holes = range(board.num_holes) if holes is None else holes
    for name in heights:
        z = float(board.heights[name])
        seed = None
        for h in sorted(holes, key=lambda i: math.atan2(*board.xy[i][::-1])):
            p = board.hole_point(h, z)
            p_base = (T_base_board @ np.append(p, 1.0))[:3]
            s0 = seed_for(p_base)
            # jaw yaw: whatever keeps wrist_3 where the seed has it (no full-turn spins)
            Ts = ur_kin.fk(s0, tip)
            Rb = T_base_board[:3, :3].T @ Ts[:3, :3]
            yaw = math.atan2(Rb[1, 0], Rb[0, 0])
            T = tool_down_pose(T_base_board, p, yaw)
            best = None
            for s in ([seed, s0] if seed is not None else [s0]):
                q, ok, pe, _ = ur_kin.ik(T, s, tip, max_iter=100)
                if ok:
                    best = q
                    break
            if best is None:
                fails.append({'hole': int(h), 'height': name, 'pos_err_m': float(pe)})
            else:
                seed = best
    return fails


def check(board, T_base_board, cfg=None, tip=0.16, run_ik=True):
    """Full placement check. Returns a dict with ok, numbers and a user message."""
    c = dict(DEFAULTS)
    c.update(cfg or {})
    P = hole_points_base(board, T_base_board)
    r = np.hypot(P[:, 0], P[:, 1])
    centre = (T_base_board @ np.array([0, 0, 0, 1.0]))[:3]
    yaw_err = wrap_deg(board_yaw_deg(T_base_board) - math.degrees(math.atan2(centre[1],
                                                                             centre[0])), 30.0)
    near = float(c['r_min_m'] - r.min())   # > 0: too close by this much
    far = float(r.max() - c['r_max_m'])    # > 0: too far by this much
    out = {
        'ok': True, 'r_min_hole_m': float(r.min()), 'r_max_hole_m': float(r.max()),
        'closest_hole': int(np.argmin(r)), 'farthest_hole': int(np.argmax(r)),
        'near_margin_m': -near, 'far_margin_m': -far, 'centre_r_m': float(np.hypot(*centre[:2])),
        'yaw_err_deg': float(yaw_err),
        'holes_outside': [int(i) for i in np.where((r < c['r_min_m']) | (r > c['r_max_m']))[0]],
        'ik_failures': [], 'message': ''}
    if run_ik:
        out['ik_failures'] = ik_check(board, T_base_board, tip, c['ik_heights'])
    if near <= 0 and far <= 0 and not out['ik_failures']:
        out['message'] = (f'Board placement OK: holes {r.min():.3f}-{r.max():.3f} m from the base '
                          f'(margins {-near * 100:.1f} cm near, {-far * 100:.1f} cm far), '
                          f'yaw {yaw_err:+.1f} deg from valley-facing.')
        return out
    out['ok'] = False
    out['message'] = advice(near, far, yaw_err, c, out)
    return out


def advice(near, far, yaw_err, c, res):
    """One instruction for the user (docs/placement_check.md wording; first match wins)."""
    m = float(c['slide_margin_m'])
    tail = ' Then re-run the check (press Enter).'
    rotate = (abs(yaw_err) > float(c['yaw_tol_deg'])) or (near > 0 and far > 0)
    if rotate:
        sense = 'clockwise' if yaw_err > 0 else 'counter-clockwise'
        msg = (f'Board is rotated {abs(yaw_err):.0f} deg from having a star valley face the '
               f'robot. Rotate it {abs(yaw_err):.0f} deg {sense} (seen from above).')
        if near > 0 and far > 0:
            msg += ' The board spans more than the reachable band, so sliding alone cannot fix it.'
        return msg + tail
    # Slide by the amount that CENTRES the holes in the reach band (equal near and far margins),
    # not just past the violated limit: that would leave the other side at its limit too
    # (e.g. hole 10 close to the base after a 'too far' fix), where manipulability is poor.
    centre = (float(c['r_min_m']) + float(c['r_max_m'])
              - res['r_min_hole_m'] - res['r_max_hole_m']) / 2.0   # > 0: away from the base
    margin = (float(c['r_max_m']) - float(c['r_min_m'])
              - (res['r_max_hole_m'] - res['r_min_hole_m'])) / 2.0
    if near > 0:
        cm = max(math.ceil((near + min(m, margin)) * 100), round(centre * 100))
        return (f'Board is too close to the robot (hole {res["closest_hole"]} is '
                f'{res["r_min_hole_m"]:.2f} m from the base, minimum {c["r_min_m"]:.2f} m). '
                f'Slide it {cm:.0f} cm straight away from the base (centres it in the reach '
                f'band: about {margin * 100:.0f} cm margin each side).' + tail)
    if far > 0:
        cm = max(math.ceil((far + min(m, margin)) * 100), round(-centre * 100))
        return (f'Board is too far from the robot (hole {res["farthest_hole"]} is '
                f'{res["r_max_hole_m"]:.2f} m from the base, maximum {c["r_max_m"]:.2f} m). '
                f'Slide it {cm:.0f} cm straight toward the base (centres it in the reach '
                f'band: about {margin * 100:.0f} cm margin each side).' + tail)
    f = res['ik_failures']
    holes = sorted({x['hole'] for x in f})
    return (f'No arm solution for {len(holes)} hole(s) {holes[:8]} although they are inside the '
            'reach band (board tilted or too high/low?). Check that the board lies flat on the '
            'table, then re-register.' + tail)
