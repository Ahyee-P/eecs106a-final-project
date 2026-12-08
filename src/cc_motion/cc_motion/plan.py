"""MoveBall motion plan: every joint target of a pick-and-place, solved before moving (no ROS).

Everything is board-relative: targets come from board_geometry.yaml and the live
base_link -> board pose. IK is our own (`ur_kin`, damped least squares). A constant model
correction C (real = C * model, from the measured tool0 pose at the start) cancels most of the
kinematic model's ~1 mm error.

Sequence (heights are fingertip z above the wood, board_geometry.yaml `heights`):

    TRANSIT_TO_PICK     joint move(s) to safe_transit above A, Cartesian down to mpc_handoff
    DESCEND_TO_GRASP    Cartesian line on the hole axis: mpc_handoff -> grasp_tip   (or MPC)
    (close gripper)
    LIFT_OUT            grasp_tip -> mpc_handoff                                     (or MPC)
    TRANSIT_TO_PLACE    up to safe_transit, joint move above B, down to mpc_handoff
    DESCEND_TO_RELEASE  mpc_handoff -> release_tip                                   (or MPC)
    (open gripper: the cone centres the ball)
    RETREAT             release_tip -> mpc_handoff                                   (or MPC)
    RETURN              up to safe_transit, then the return pose (scan_full)

A Trajectory is a list of (t, q, qd) points for the joint trajectory controller. Cartesian
segments are dense IK waypoints (2.5 mm apart) timed with a trapezoidal speed profile and
given velocities, so the controller's spline stays on the line. Joint moves are single
rest-to-rest quintic segments, checked against the board plane (board_motion.plan_path).
"""

import math
from dataclasses import dataclass, field

import numpy as np

from cc_tools import board_motion, ur_kin
from cc_tools import transforms as tf

PRECISION = ('DESCEND_TO_GRASP', 'LIFT_OUT', 'DESCEND_TO_RELEASE', 'RETREAT')

DEFAULTS = {
    'transit_speed_rad_s': 0.6, 'transit_accel_rad_s2': 1.2, 'transit_min_duration_s': 1.0,
    'vertical_speed_m_s': 0.05,          # handoff <-> transit (above the balls)
    'descend_speed_m_s': 0.025,          # precision segments
    'cartesian_accel_m_s2': 0.10,
    'cartesian_step_m': 0.0025,
    'max_joint_delta_deg': 200.0,
}


class PlanError(RuntimeError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code            # MoveBall error code name, e.g. 'IK_FAILED'


@dataclass
class Trajectory:
    """Joint-space trajectory starting at rest at q0; points (t, q, qd) after the start."""
    q0: np.ndarray
    points: list = field(default_factory=list)
    name: str = ''

    @property
    def duration(self):
        return self.points[-1][0] if self.points else 0.0

    @property
    def q_end(self):
        return self.points[-1][1] if self.points else self.q0

    def append(self, other):
        """Concatenate (other must start where self ends, at rest)."""
        t0 = self.duration
        for t, q, v in other.points:
            self.points.append((t0 + t, q, v))
        return self


@dataclass
class Plan:
    a: int
    b: int
    jaw_yaw_board_deg: float
    tool_yaw_board_rad: float
    C: np.ndarray
    q: dict                     # named joint configurations
    segments: dict              # name -> Trajectory
    notes: list


# ------------------------------------------------------------------------------ timing
def trapezoid_times(s, vmax, amax):
    """Times at arc lengths s (increasing, s[0] = 0) for a rest-to-rest trapezoidal profile.

    Returns (t, sdot) arrays.
    """
    s = np.asarray(s, float)
    L = float(s[-1])
    if L <= 0:
        return np.zeros_like(s), np.zeros_like(s)
    ta = vmax / amax
    da = 0.5 * amax * ta ** 2
    if 2 * da > L:               # triangular profile
        ta = math.sqrt(L / amax)
        vmax = amax * ta
        da = L / 2
    tc = (L - 2 * da) / vmax
    T = 2 * ta + tc
    t = np.empty_like(s)
    v = np.empty_like(s)
    for i, si in enumerate(s):
        if si <= da:
            t[i] = math.sqrt(2 * si / amax)
            v[i] = amax * t[i]
        elif si <= L - da:
            t[i] = ta + (si - da) / vmax
            v[i] = vmax
        else:
            rem = max(L - si, 0.0)
            tr = math.sqrt(2 * rem / amax)
            t[i] = T - tr
            v[i] = amax * tr
    return t, v


# ------------------------------------------------------------------------------ planner
class Planner:
    def __init__(self, board, motion_cfg, gripper_cfg):
        self.board = board
        self.cfg = dict(DEFAULTS)
        self.cfg.update(motion_cfg.get('move_ball') or {})
        self.go_cfg = dict(motion_cfg.get('go_to_pose') or {})
        self.tip = float(gripper_cfg['flange_to_tip_m'])
        self.jaw_off = float(gripper_cfg.get('jaw_axis_in_tool0_deg', 0.0))
        h = board.heights
        self.z = {'transit': float(h['safe_transit_tip']), 'handoff': float(h['mpc_handoff_tip']),
                  'grasp': float(h['grasp_tip']), 'release': float(h['release_tip']),
                  'min': float(h['min_tip'])}
        self.r_corridor = float(board.grasp['r_corridor'])

    # ---- poses -----------------------------------------------------------------------------
    @staticmethod
    def correction(q_now, T_now_measured):
        """C with real = C * model, from one measured tool0 pose (identity if unknown)."""
        if T_now_measured is None:
            return np.eye(4)
        return T_now_measured @ tf.inv(ur_kin.fk(q_now))

    def tool_yaw_for(self, T_base_board, q_now, C):
        """Board-frame tool yaw (rad) that puts the jaws on an allowed lattice direction,
        with the least wrist rotation from the current pose."""
        T_now = C @ ur_kin.fk(q_now)
        R_bt = T_base_board[:3, :3].T @ T_now[:3, :3]
        tool_yaw = math.degrees(math.atan2(R_bt[1, 0], R_bt[0, 0]))
        jaw_now = tool_yaw + self.jaw_off
        jaw = self.board.jaw_yaw_for_hole(self.board.center_hole_id, jaw_now)
        jaw = jaw + 180.0 * round((jaw_now - jaw) / 180.0)
        return jaw, math.radians(jaw - self.jaw_off)

    def tool0_target(self, T_base_board, hole, z_tip, tool_yaw):
        """Real (measured-frame) tool0 pose with the fingertips z_tip above hole, tool down."""
        p = self.board.hole_point(hole, z_tip)
        T_tcp = T_base_board @ ur_kin.tool_down(p, tool_yaw)
        return T_tcp @ tf.inv(board_motion.tcp_offset(self.tip))

    def solve(self, T_base_board, hole, z_tip, tool_yaw, seed, C, what=''):
        T = tf.inv(C) @ self.tool0_target(T_base_board, hole, z_tip, tool_yaw)
        q, ok, pe, re = ur_kin.ik(T, seed)
        if not ok:
            raise PlanError('IK_FAILED', f'no IK solution {what} (hole {hole}, tip '
                                         f'{z_tip * 1000:.0f} mm; residual {pe * 1000:.1f} mm)')
        if np.degrees(np.max(np.abs(q - seed))) > self.cfg['max_joint_delta_deg']:
            raise PlanError('IK_FAILED', f'IK {what} jumped to another arm configuration')
        return q

    def tip_z(self, q, T_base_board, C):
        p = (C @ ur_kin.fk(q, self.tip))[:, 3]
        return float((tf.inv(T_base_board) @ p)[2])

    # ---- segments --------------------------------------------------------------------------
    def vertical(self, T_base_board, hole, z0, z1, tool_yaw, q_start, C, speed, name=''):
        """Cartesian straight line on the hole axis from tip height z0 to z1."""
        step = float(self.cfg['cartesian_step_m'])
        n = max(1, int(math.ceil(abs(z1 - z0) / step)))
        zs = np.linspace(z0, z1, n + 1)
        qs = [np.asarray(q_start, float)]
        for z in zs[1:]:
            qs.append(self.solve(T_base_board, hole, z, tool_yaw, qs[-1], C,
                                 f'on the {name} line'))
        s = np.abs(zs - z0)
        t, sdot = trapezoid_times(s, float(speed), float(self.cfg['cartesian_accel_m_s2']))
        qs = np.array(qs)
        dqds = np.gradient(qs, s, axis=0) if n > 1 else (qs[1:] - qs[:1]) / max(s[-1], 1e-9)
        if n == 1:
            dqds = np.vstack([dqds, dqds])
        traj = Trajectory(qs[0], name=name)
        for i in range(1, n + 1):
            v = dqds[i] * sdot[i]
            if i == n:
                v = np.zeros(6)
            traj.points.append((float(t[i]), qs[i], v))
        return traj

    def joint_move(self, q0, q1, T_base_board, name='', via=None):
        """Rest-to-rest joint move(s), routed up/across/down if the straight path dips."""
        via = self.z['transit'] if via is None else via
        pcfg = self.go_cfg.get('path_check') or {}
        wps, texts = board_motion.plan_path(q0, q1, T_base_board, self.tip, pcfg, via)
        if wps is None:
            raise PlanError('PLAN_FAILED', f'{name}: joint path dips too close to the board ('
                                           + '; '.join(texts) + ')')
        d = float(np.degrees(np.max(np.abs(np.asarray(q1) - np.asarray(q0)))))
        if d > self.cfg['max_joint_delta_deg']:
            raise PlanError('PLAN_FAILED', f'{name}: joint move of {d:.0f} deg is too large')
        traj = Trajectory(np.asarray(q0, float), name=name)
        t, prev = 0.0, np.asarray(q0, float)
        for q in wps:
            t += board_motion.joint_move_duration(prev, q, self.cfg['transit_speed_rad_s'],
                                                  self.cfg['transit_accel_rad_s2'],
                                                  self.cfg['transit_min_duration_s'])
            traj.points.append((t, np.asarray(q, float), np.zeros(6)))
            prev = np.asarray(q, float)
        return traj

    # ---- whole move ------------------------------------------------------------------------
    def plan_move(self, a, b, T_base_board, q_now, T_now_measured=None, q_return=None,
                  grasp_dz=0.0):
        """Plan a full MoveBall a -> b. Raises PlanError (code, message) before any motion."""
        for h in (a, b):
            try:
                self.board.check_id(h)
            except ValueError as e:
                raise PlanError('INVALID_HOLE', str(e)) from None
        if a == b:
            raise PlanError('INVALID_HOLE', 'from_hole and to_hole are the same')
        q_now = np.asarray(q_now, float)
        C = self.correction(q_now, T_now_measured)
        jaw, yaw = self.tool_yaw_for(T_base_board, q_now, C)
        z = self.z
        zg = z['grasp'] + float(grasp_dz)
        if zg < z['min']:
            raise PlanError('PLAN_FAILED', f'grasp height {zg * 1000:.1f} mm is below the floor')
        Q = {}
        # seed the first IK from the current configuration panned toward hole A (same branch)
        Q['transit_a'] = self.solve(T_base_board, a, z['transit'], yaw,
                                    self._panned_seed(q_now, T_base_board, a, C), C,
                                    'above the pick hole')
        Q['transit_b'] = self.solve(T_base_board, b, z['transit'], yaw,
                                    self._panned_seed(Q['transit_a'], T_base_board, b, C), C,
                                    'above the place hole')
        S = {}
        vs, ds = self.cfg['vertical_speed_m_s'], self.cfg['descend_speed_m_s']
        approach_a = self.vertical(T_base_board, a, z['transit'], z['handoff'], yaw,
                                   Q['transit_a'], C, vs, 'pick approach')
        approach_b = self.vertical(T_base_board, b, z['transit'], z['handoff'], yaw,
                                   Q['transit_b'], C, vs, 'place approach')
        Q['handoff_a'], Q['handoff_b'] = approach_a.q_end, approach_b.q_end
        S['TRANSIT_TO_PICK'] = self.joint_move(q_now, Q['transit_a'], T_base_board,
                                               'transit to pick')
        S['TRANSIT_TO_PICK'].append(approach_a)
        S['DESCEND_TO_GRASP'] = self.vertical(T_base_board, a, z['handoff'], zg, yaw,
                                              Q['handoff_a'], C, ds, 'DESCEND_TO_GRASP')
        Q['grasp'] = S['DESCEND_TO_GRASP'].q_end
        S['LIFT_OUT'] = self.vertical(T_base_board, a, zg, z['handoff'], yaw, Q['grasp'], C, ds,
                                      'LIFT_OUT')
        tp = self.vertical(T_base_board, a, z['handoff'], z['transit'], yaw,
                           S['LIFT_OUT'].q_end, C, vs, 'pick exit')
        tp.append(self.joint_move(tp.q_end, Q['transit_b'], T_base_board, 'transit to place'))
        tp.append(approach_b)
        S['TRANSIT_TO_PLACE'] = tp
        S['DESCEND_TO_RELEASE'] = self.vertical(T_base_board, b, z['handoff'], z['release'], yaw,
                                                Q['handoff_b'], C, ds, 'DESCEND_TO_RELEASE')
        Q['release'] = S['DESCEND_TO_RELEASE'].q_end
        S['RETREAT'] = self.vertical(T_base_board, b, z['release'], z['handoff'], yaw,
                                     Q['release'], C, ds, 'RETREAT')
        ret = self.vertical(T_base_board, b, z['handoff'], z['transit'], yaw,
                            S['RETREAT'].q_end, C, vs, 'place exit')
        if q_return is not None:
            ret.append(self.joint_move(ret.q_end, q_return, T_base_board, 'return'))
        S['RETURN'] = ret
        notes = [f'jaw axis {jaw:.0f} deg (board frame), grasp tip {zg * 1000:.1f} mm']
        return Plan(a, b, jaw, yaw, C, Q, S, notes)

    def _panned_seed(self, q, T_base_board, hole, C):
        """q with the base joint turned toward the hole (keeps shoulder/elbow/wrist branch)."""
        p = (T_base_board @ np.append(self.board.hole_point(hole, 0.0), 1.0))[:3]
        T = C @ ur_kin.fk(q)
        out = np.array(q, float)
        out[0] += math.atan2(p[1], p[0]) - math.atan2(T[1, 3], T[0, 3])
        out[0] += 2 * math.pi * round((q[0] - out[0]) / (2 * math.pi))
        return out

    def retry_grasp(self, plan, T_base_board, dz):
        """Segments for another grasp attempt dz lower/higher: back up to handoff, down again."""
        a, yaw, C = plan.a, plan.tool_yaw_board_rad, plan.C
        zg = self.z['grasp'] + dz
        if zg < self.z['min']:
            raise PlanError('PLAN_FAILED', 'retry grasp height below the floor')
        down = self.vertical(T_base_board, a, self.z['handoff'], zg, yaw, plan.q['handoff_a'],
                             C, self.cfg['descend_speed_m_s'], 'DESCEND_TO_GRASP')
        lift = self.vertical(T_base_board, a, zg, self.z['handoff'], yaw, down.q_end, C,
                             self.cfg['descend_speed_m_s'], 'LIFT_OUT')
        return down, lift

    def hover(self, T_base_board, hole, z_tip, q_now, T_now_measured=None):
        """Joint target for 'fingertips z_tip above hole' (go_to_pose-style, for the CLI)."""
        C = self.correction(np.asarray(q_now, float), T_now_measured)
        _, yaw = self.tool_yaw_for(T_base_board, q_now, C)
        return self.solve(T_base_board, hole, z_tip, yaw,
                          self._panned_seed(q_now, T_base_board, hole, C), C, 'hover')
