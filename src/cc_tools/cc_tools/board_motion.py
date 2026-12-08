"""Board-relative arm targets, joint-move timing and a path check (pure numpy, no ROS).

Named poses are stored as the tool0 pose IN THE BOARD FRAME (T_board_tool0), so they follow
the board when it is moved. At replay time:

    T_base_tool0 = T_base_board(now) * T_board_tool0

and IK is solved relative to the configuration the pose was captured in (`ur_kin.ik_relative`),
which cancels the kinematic model's error at that pose. Hole targets (hover above hole N) are
built from board_geometry.yaml in the same way.
"""

import math

import numpy as np

from cc_tools import reach, ur_kin
from cc_tools import transforms as tf


def tcp_offset(tip):
    """T_tool0_tcp: the fingertip point is `tip` m along tool0 +z."""
    return tf.make_T(None, [0.0, 0.0, float(tip)])


def to_board(T_base_board, T_base_x):
    return tf.inv(T_base_board) @ T_base_x


def from_board(T_base_board, T_board_x):
    return T_base_board @ T_board_x


def solve_named(entry, T_base_board, q_now, adaptive=None):
    """Joint target for a named pose entry (from named_poses.yaml).

    Returns (q_target, info). info['ok'] is False with a reason when there is no solution.
    """
    q_ref = np.array(entry['joints_rad'], dtype=float)
    if entry.get('frame', 'base') != 'board':
        return q_ref, {'ok': True, 'frame': 'base', 'board_shift_m': 0.0}
    rel = entry['board_rel']
    T_board_tool0 = tf.T_from_xyz_quat(rel['xyz_m'], rel['quat_xyzw'])
    T_target = from_board(T_base_board, T_board_tool0)
    view = None
    if entry.get('adaptive', False) if adaptive is None else adaptive:
        T_target, view = adaptive_scan_target(T_base_board, T_board_tool0)
    T_ref = tf.T_from_xyz_quat(entry['tool0_xyz_m'], entry['tool0_quat_xyzw'])
    shift = float(np.linalg.norm(T_target[:3, 3] - T_ref[:3, 3]))
    best = None
    for seed_kind in ('ref', 'now'):
        if seed_kind == 'now' and q_now is None:
            continue
        if seed_kind == 'ref':
            q, ok, pe, re = ur_kin.ik_relative(T_target, q_ref, T_ref)
        else:  # same model correction, different starting branch
            T_model = ur_kin.fk(q_ref) @ tf.inv(T_ref) @ T_target
            q, ok, pe, re = ur_kin.ik(T_model, q_now)
        if ok and (best is None or (q_now is not None and np.abs(q - q_now).max()
                                    < np.abs(best - q_now).max())):
            best = q
    info = {'ok': best is not None, 'frame': 'board', 'board_shift_m': shift,
            'T_base_tool0': T_target}
    if view is not None:
        info['view'] = view
    if best is None:
        info['reason'] = ('no IK solution for this pose with the board where it is now '
                          f'(target moved {shift * 100:.1f} cm from where it was captured)')
        return q_ref, info
    return best, info


def adaptive_scan_target(T_base_board, T_board_tool0_ref):
    """tool0 target (base frame) for an adaptive scan pose: the camera keeps the captured
    orientation and is placed so all three tags and every hole are in the image (scan_pose.py).

    The view is solved against the RAW camera registration (the touch correction removed):
    that pose was measured through the same camera-mount calibration that is used to place the
    camera, so a mount error cancels instead of shifting the view by it.
    """
    from cc_tools import board_pose, paths, scan_pose
    board = paths.load_board()
    ce = paths.load_yaml('camera_extrinsics.yaml')
    T_tool0_cam = tf.T_from_xyz_quat(ce['translation_m'], ce['quaternion_xyzw'])
    cfg = (paths.load_yaml('motion.yaml').get('scan_pose') or {})
    Tc, _ = board_pose.correction()
    T_view = T_base_board @ tf.inv(Tc) if Tc is not None else T_base_board
    T_board_tool0, view = scan_pose.tool0_in_board(board, T_board_tool0_ref, T_tool0_cam, cfg)
    view = {k: v for k, v in view.items() if k != 'T_board_cam'}
    return from_board(T_view, T_board_tool0), view


def hole_target(board, T_base_board, hole, height, tip, q_now, T_now_measured,
                jaw_axis_in_tool0_deg=0.0):
    """Joint target with the fingertips `height` m above hole `hole`, tool down.

    The jaw axis is put on one of the board's allowed jaw directions, whichever needs the
    least wrist rotation from the current pose. T_now_measured is the measured (TF) tool0
    pose at q_now; it is used to cancel the model error.
    """
    p = board.hole_point(hole, height)
    # current tool x direction in the board frame -> current jaw yaw
    R_bt = T_base_board[:3, :3].T @ T_now_measured[:3, :3]
    tool_yaw = math.degrees(math.atan2(R_bt[1, 0], R_bt[0, 0]))
    jaw_now = tool_yaw + jaw_axis_in_tool0_deg
    jaw = board.jaw_yaw_for_hole(hole, jaw_now)
    # pick the representative (mod 180) closest to the current jaw yaw
    jaw = jaw + 180.0 * round((jaw_now - jaw) / 180.0)
    tool_yaw_target = math.radians(jaw - jaw_axis_in_tool0_deg)
    T_tcp = reach.tool_down_pose(T_base_board, p, tool_yaw_target)
    T_tool0 = T_tcp @ tf.inv(tcp_offset(tip))
    q, ok, pe, _ = ur_kin.ik_relative(T_tool0, q_now, T_now_measured)
    info = {'ok': ok, 'jaw_yaw_board_deg': jaw, 'T_base_tool0': T_tool0, 'pos_err_m': pe}
    if not ok:
        info['reason'] = f'no IK solution above hole {hole} (residual {pe * 1000:.1f} mm)'
    return q, info


def joint_move_duration(q0, q1, vmax, amax, tmin):
    """Duration of a rest-to-rest quintic joint move within speed and acceleration limits.

    The trajectory controller interpolates a single waypoint with zero end velocity and
    acceleration as a quintic: peak speed 1.875 d/T, peak acceleration 5.774 d/T^2.
    """
    d = float(np.max(np.abs(np.asarray(q1) - np.asarray(q0))))
    return max(float(tmin), 1.875 * d / float(vmax), math.sqrt(5.774 * d / float(amax)))


def path_check(q0, q1, T_base_board, tip, tip_floor_m, arm_floor_m, samples=60):
    """Check the straight joint-space path q0 -> q1 against the board/table plane.

    The fingertip must stay >= tip_floor_m above the board plane and the elbow, wrist joints
    and tool0 >= arm_floor_m. Returns (ok, min_tip_z, min_arm_z, worst_fraction).
    The plane is the board's top surface extended over the whole table (the table is ~the
    same height). Self-collisions and obstacles are NOT checked.
    """
    Tinv = tf.inv(T_base_board)
    min_tip, min_arm, worst = math.inf, math.inf, 0.0
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    for s in np.linspace(0.0, 1.0, samples + 1):
        q = q0 + (q1 - q0) * s
        pts = ur_kin.chain_points(q, tip)
        z = (Tinv[:3, :3] @ pts.T).T[:, 2] + Tinv[2, 3]
        arm_z = float(z[1:-1].min())   # elbow, wrist_1..3, tool0
        tip_z = float(z[-1])
        if tip_z < min_tip:
            min_tip, worst = tip_z, float(s)
        min_arm = min(min_arm, arm_z)
    return (min_tip >= tip_floor_m and min_arm >= arm_floor_m), min_tip, min_arm, worst


def _lifted(q, T_base_board, tip, z_tip):
    """Same tool orientation as q, moved along the board normal so the tip is at z_tip."""
    T = ur_kin.fk(q)
    z_now = tip_height(q, T_base_board, tip)
    T[:3, 3] += T_base_board[:3, 2] * (z_tip - z_now)
    q2, ok, _, _ = ur_kin.ik(T, q)
    return q2, ok


def plan_path(q0, q1, T_base_board, tip, pcfg, via_tip_z):
    """Waypoints from q0 to q1 that pass the path check.

    Tries the straight joint path first. If it dips too low (e.g. hole to hole at hover
    height: a joint-space line sags), goes up / across / down instead: lift along the board
    normal to via_tip_z, move across at that height, descend onto q1.
    Returns (waypoints or None, list of per-segment check strings).
    """
    tip_floor_cfg = float(pcfg.get('tip_floor_m', 0.04))
    slack = float(pcfg.get('endpoint_slack_m', 0.01))
    arm_floor = float(pcfg.get('arm_floor_m', 0.08))
    n = int(pcfg.get('samples', 60))

    def seg_ok(a, b):
        za, zb = tip_height(a, T_base_board, tip), tip_height(b, T_base_board, tip)
        floor = min(tip_floor_cfg, min(za, zb) - slack)
        ok, mt, ma, _ = path_check(a, b, T_base_board, tip, floor, arm_floor, n)
        return ok, (f'tips {za * 100:.1f} -> {zb * 100:.1f} cm, lowest {mt * 100:.1f} cm '
                    f'(floor {floor * 100:.1f}), arm lowest {ma * 100:.1f} cm')

    ok, txt = seg_ok(q0, q1)
    if ok:
        return [np.asarray(q1, float)], [txt]
    pts = []
    z0, z1 = tip_height(q0, T_base_board, tip), tip_height(q1, T_base_board, tip)
    q_up, q_over = np.asarray(q0, float), np.asarray(q1, float)
    if z0 < via_tip_z:
        q_up, ok_up = _lifted(q0, T_base_board, tip, via_tip_z)
        if not ok_up:
            return None, [txt, 'no IK for the lift point']
        pts.append(q_up)
    if z1 < via_tip_z:
        q_over, ok_ov = _lifted(q1, T_base_board, tip, via_tip_z)
        if not ok_ov:
            return None, [txt, 'no IK for the point above the target']
        pts.append(q_over)
    pts.append(np.asarray(q1, float))
    if len(pts) == 1:
        return None, [txt]
    texts, prev = [], np.asarray(q0, float)
    for q in pts:
        ok, t = seg_ok(prev, q)
        texts.append(t)
        if not ok:
            return None, texts
        prev = q
    return pts, texts


def tip_height(q, T_base_board, tip):
    p = ur_kin.fk(q, tip)[:3, 3]
    return float((tf.inv(T_base_board) @ np.append(p, 1.0))[2])


def make_entry(q, T_base_tool0, note, T_base_board=None, board_src=None, captured=None):
    xyz, quat = tf.T_to_xyz_quat(T_base_tool0)
    e = {'frame': 'board' if T_base_board is not None else 'base',
         'joints_rad': [round(float(v), 6) for v in q],
         'tool0_xyz_m': [round(float(v), 5) for v in xyz],
         'tool0_quat_xyzw': [round(float(v), 6) for v in quat]}
    if T_base_board is not None:
        bx, bq = tf.T_to_xyz_quat(to_board(T_base_board, T_base_tool0))
        e['board_rel'] = {'xyz_m': [round(float(v), 5) for v in bx],
                          'quat_xyzw': [round(float(v), 6) for v in bq]}
        e['board_source'] = board_src
    e['captured'] = captured or _timestamp()
    e['note'] = note
    return e


def _timestamp():
    import datetime
    return datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
