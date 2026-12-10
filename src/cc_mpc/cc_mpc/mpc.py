"""Linear time-varying MPC for one precision segment above a hole (pure numpy).

Model    x = [q, qd] (6 + 6), u = qdd (6): exact double integrator over dt,
             q_{k+1} = q_k + dt qd_k + dt^2/2 u_k,   qd_{k+1} = qd_k + dt u_k
Task     fingertip position p and tool orientation in the BOARD frame, linearised at the
         current joint state every control step (the "time-varying" part):
             p(q) ~ p(q0) + Jp (q - q0),   e_R(q) ~ e_R(q0) - Jw (q - q0)
         (over the 0.4 s horizon the arm moves < 1 cm: linearisation error < 0.3 mm, checked
         in the simulation)
Cost     sum_k |p_k - p_ref,k|^2_Wp + |e_R,k|^2_Wr + |qd_k|^2_Wv + |u_k|^2_Ru + |u_k - u_k-1|^2_Rd
         + terminal |p_N - p_ref,N|^2_Wpf + |qd_N|^2_Wvf          (zero velocity at the goal)
         + slack penalties rho1 * s + rho2 * s^2
Hard     |qd_k| <= qd_max, |u_k| <= qdd_max                      (conservative joint limits)
Soft     corridor: TCP xy within r_corridor of the hole axis    (inscribed octagon, 8 rows/step)
(slack)  FUNNEL above z_engage (fingertips reach the ball tops + a margin): the allowed radius
         grows with the ACTUAL height, r(z) = r_corridor + slope (z - z_engage). This couples
         lateral error to descent: a bumped arm must re-centre before it may go lower, which a
         trajectory follower cannot express. Applied to the steps whose predicted height
         (previous solution) is above z_engage, so the constraint stays linear and convex.
         floor:    TCP z >= z_floor (lip top + margin)
         The slacks keep the QP feasible when a disturbance has already pushed the TCP outside;
         any step with slack > 0 is reported, and the safety layer aborts past a tolerance.
Reference: a point on the hole axis moving from the start height to the goal height with a
         trapezoidal speed profile; it holds at the goal, so the terminal cost brings the arm
         to rest there.
Move blocking: the input is held constant over blocks of steps (`blocks`, e.g. [1, 1, 2, 2, 2,
         4, 4, 4] for N = 20: fine near now, coarse at the end of the horizon). The corridor,
         floor and velocity constraints are imposed at the block ends. For the velocity limit
         this is exact (piecewise-constant acceleration -> velocity is linear within a block);
         for the corridor and floor the fine early blocks are where it matters, since only
         u_0 is applied. blocks = [1] * N is the unblocked problem.
Condensed QP in the blocked inputs (6 x blocks) plus 2 slacks per block end, solved by
qp.DenseADMM (warm-started, time-budgeted). The cost and constraint matrices are assembled
from Kronecker products of small constant matrices with the 3x6 Jacobians, so a step costs
about 1 ms (Session 2: the unblocked 160-variable / 460-row QP rebuilt densely took 4-5 ms in
simulation and ~16 ms on the lab PC under load, and missed its deadlines).
"""

import math
import time

import numpy as np

from cc_mpc.qp import INF, DenseADMM
from cc_tools import ur_kin

DEFAULTS = {
    'dt': 0.02, 'horizon': 20,
    'weights': {'pos_xy': 4.0e5, 'pos_z': 1.0e5, 'orient': 2.0e2, 'qd': 0.05, 'u': 2.0e-3,
                'du': 2.0e-2, 'terminal_pos': 2.0e6, 'terminal_qd': 20.0},
    'limits': {'qd_max': 0.5, 'qdd_max': 2.0},
    'slack': {'linear_per_mm': 1.0, 'quadratic_per_mm2': 10.0},
    'funnel': {'slope': 0.3, 'engage_above_ball_top_m': 0.010},
    'reference': {'speed_m_s': 0.025, 'accel_m_s2': 0.10},
    'blocks': [1, 1, 2, 2, 2, 4, 4, 4],
    'solver': {'max_iter': 150, 'eps_abs': 1.0e-4, 'eps_rel': 1.0e-4, 'rho': 0.1,
               'time_budget_ms': 6.0},
}


def make_blocks(spec, N):
    """Validated block lengths (sum N). spec: list, or None / [] for no blocking."""
    if not spec:
        return [1] * N
    b = [int(x) for x in spec]
    if any(x < 1 for x in b) or sum(b) != N:
        raise ValueError(f'mpc.blocks {b} must be positive and sum to the horizon {N}')
    return b


OCTAGON = np.array([[math.cos(a), math.sin(a)] for a in np.arange(8) * math.pi / 4])


def merged(cfg):
    out = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
    if 'blocks' not in (cfg or {}) and int(out['horizon']) != DEFAULTS['horizon']:
        out['blocks'] = None             # the default blocks are for N = 20: other N unblocked
    return out


class ZProfile:
    """Trapezoidal z(t) from z0 to z1 (holds z1 afterwards)."""

    def __init__(self, z0, z1, v, a):
        self.z0, self.z1 = float(z0), float(z1)
        L = abs(z1 - z0)
        self.sign = 1.0 if z1 >= z0 else -1.0
        ta = v / a
        if a * ta * ta > L:          # triangular
            ta = math.sqrt(L / a)
            v = a * ta
        self.v, self.a, self.ta = v, a, ta
        self.tc = (L - a * ta * ta) / v if v > 0 else 0.0
        self.T = 2 * ta + self.tc

    def __call__(self, t):
        t = min(max(t, 0.0), self.T)
        a, v, ta = self.a, self.v, self.ta
        if t < ta:
            s = 0.5 * a * t * t
        elif t < ta + self.tc:
            s = 0.5 * a * ta * ta + v * (t - ta)
        else:
            r = self.T - t
            s = abs(self.z1 - self.z0) - 0.5 * a * r * r
        return self.z0 + self.sign * s


class SegmentMPC:
    """MPC for one vertical segment on a hole axis.

    T_base_board: board pose; C: model correction (real = C * model); hole_xy: axis (board);
    tool_yaw: board-frame tool yaw (tool z points down); z_floor: fingertip floor (board z).
    """

    def __init__(self, cfg, tip, T_base_board, C, hole_xy, r_corridor, z_floor, tool_yaw,
                 z_engage=None):
        self.cfg = merged(cfg)
        c = self.cfg
        self.dt, self.N = float(c['dt']), int(c['horizon'])
        self.tip = float(tip)
        self.Tbb = np.asarray(T_base_board, float)
        self.Tbb_inv = np.linalg.inv(self.Tbb)
        self.C = np.asarray(C, float)
        self.M_board = self.Tbb_inv @ self.C                  # model base -> board
        self.h = np.asarray(hole_xy, float)
        self.r = float(r_corridor)
        self.r_eff = self.r * math.cos(math.pi / 8)
        self.z_floor = float(z_floor)
        self.z_engage = z_engage          # None: plain cylinder corridor
        self.slope = float(self.cfg['funnel']['slope'])
        self.z_pred = None
        self.R_ref = ur_kin.tool_down(np.zeros(3), tool_yaw)[:3, :3]
        self.R_bc = self.Tbb[:3, :3].T @ self.C[:3, :3]       # model base -> board rotation
        sv = c['solver']
        budget = sv.get('time_budget_ms')
        self.solver = DenseADMM(rho=sv['rho'], eps_abs=sv['eps_abs'], eps_rel=sv['eps_rel'],
                                max_iter=sv['max_iter'],
                                time_budget_s=float(budget) / 1e3 if budget else None)
        self._build_constant()
        self.U_prev = None
        self.y_prev = None
        self.shift_next = True
        self.u_last = np.zeros(6)
        self.profile = None

    # ---- constant structure ----------------------------------------------------------------
    def _build_constant(self):
        N, dt = self.N, self.dt
        self.blocks = make_blocks(self.cfg.get('blocks'), N)
        nb = self.nb = len(self.blocks)
        Tq = np.zeros((N, N))
        Tv = np.zeros((N, N))
        for k in range(1, N + 1):
            for j in range(k):
                Tq[k - 1, j] = dt * dt * (k - j - 0.5)
                Tv[k - 1, j] = dt
        Bm = np.zeros((N, nb))                    # step input k <- block blk[k]
        starts = np.concatenate([[0], np.cumsum(self.blocks)[:-1]]).astype(int)
        ends = np.cumsum(self.blocks).astype(int)          # 1-based step of each block end
        for j, (a, b) in enumerate(zip(starts, ends)):
            Bm[a:b, j] = 1.0
        self.starts, self.ends = starts, ends
        Tqb, Tvb = Tq @ Bm, Tv @ Bm               # (N, nb): blocked input -> step k+1
        self.Tqb, self.Tvb = Tqb, Tvb
        self.Tqe, self.Tve = Tqb[ends - 1], Tvb[ends - 1]  # at the block ends (constraints)
        self.kvec = np.arange(1, N + 1) * dt
        w = self.cfg['weights']
        self.w = w
        # cost blocks (nb x nb), to be Kronecker-multiplied with 6x6 Jacobian products
        self.Mq = Tqb[:-1].T @ Tqb[:-1]
        self.MqT = np.outer(Tqb[-1], Tqb[-1])
        self.Mr = Tqb.T @ Tqb
        I6 = np.eye(6)
        Mv = Tvb[:-1].T @ Tvb[:-1] * float(w['qd']) + np.outer(Tvb[-1], Tvb[-1]) * float(
            w['terminal_qd'])
        Dm = np.eye(nb) - np.eye(nb, k=-1)
        self.P_const = (np.kron(Mv, I6) + float(w['u']) * np.kron(np.diag(self.blocks), I6)
                        + float(w['du']) * np.kron(Dm.T @ Dm, I6))
        self.wv_vec = np.full(N, float(w['qd']))
        self.wv_vec[-1] = float(w['terminal_qd'])
        self.vlin = Tvb.T @ self.wv_vec           # (nb,): velocity cost linear term factor
        self.W_pos = np.tile([w['pos_xy'], w['pos_xy'], w['pos_z']], (N, 1)).astype(float)
        self.W_pos[-1] = float(w['terminal_pos'])
        self.Wxy = np.diag([w['pos_xy'], w['pos_xy'], w['pos_z']]).astype(float)
        self.Wt = np.eye(3) * float(w['terminal_pos'])
        lim = self.cfg['limits']
        self.qd_max = np.broadcast_to(np.asarray(lim['qd_max'], float), (6,)).copy()
        self.qdd_max = np.broadcast_to(np.asarray(lim['qdd_max'], float), (6,)).copy()
        # constraint matrix layout (rows): corridor 8nb | floor nb | velocity 6nb | accel 6nb
        # | slacks 2nb;  columns: U (6nb) | corridor slacks (nb) | floor slacks (nb)
        nu, nv = 6 * nb, 8 * nb
        self.nu, self.nv = nu, nv
        m = 8 * nb + nb + 6 * nb + 6 * nb + 2 * nb
        self.o = np.cumsum([0, 8 * nb, nb, 6 * nb, 6 * nb, 2 * nb])
        A = np.zeros((m, nv))
        o = self.o
        for j in range(nb):
            A[o[0] + 8 * j:o[0] + 8 * j + 8, nu + j] = -1e-3
        A[o[1] + np.arange(nb), nu + nb + np.arange(nb)] = 1e-3
        A[o[2]:o[3], :nu] = np.kron(self.Tve, I6)
        A[o[3]:o[4], :nu] = np.eye(nu)
        A[o[4]:o[5], nu:] = np.eye(2 * nb)
        self.A0 = A
        self.lo0 = np.concatenate([np.full(8 * nb, -INF), np.zeros(nb), np.zeros(6 * nb),
                                   -np.tile(self.qdd_max, nb), np.zeros(2 * nb)])
        self.hi0 = np.concatenate([np.zeros(8 * nb), np.full(nb, INF), np.zeros(6 * nb),
                                   np.tile(self.qdd_max, nb), np.full(2 * nb, INF)])
        self.vm = np.tile(self.qd_max, nb)
        sl = self.cfg['slack']             # slack variables are in mm (keeps the QP well scaled)
        self.P_slack = np.eye(2 * nb) * float(sl['quadratic_per_mm2'])
        self.q_slack = np.full(2 * nb, float(sl['linear_per_mm']))
        # warm-start shift: block j of the new problem starts one step later in time than
        # block j of the previous one -> take the old block containing step starts[j] + 1
        blk_of_step = np.repeat(np.arange(nb), self.blocks)
        self.shift_u = blk_of_step[np.minimum(starts + 1, N - 1)]
        self.shift_e = np.searchsorted(ends, np.minimum(ends + 1, N))   # old block-end index

    def set_reference(self, z0, z1, speed=None, accel=None):
        r = self.cfg['reference']
        self.profile = ZProfile(z0, z1, float(speed or r['speed_m_s']),
                                float(accel or r['accel_m_s2']))
        return self.profile.T

    # ---- kinematics in the board frame -----------------------------------------------------
    def tcp_board(self, q):
        """(p (3,), R (3x3)) of the fingertip in the board frame."""
        T = self.M_board @ ur_kin.fk(q, self.tip)
        return T[:3, 3], T[:3, :3]

    def lateral(self, p):
        return float(np.hypot(p[0] - self.h[0], p[1] - self.h[1]))

    def allowed_radius(self, z):
        """Corridor radius at fingertip height z (funnel above z_engage)."""
        if self.z_engage is None or z <= self.z_engage:
            return self.r
        return self.r + self.slope * (z - self.z_engage)

    def prime(self, q):
        """One solve at rest at the segment start, before any motion: the first real step
        then starts warm (Session 2: the cold first solve was the slowest). Not shifted."""
        self.step(0.0, q, np.zeros(6))
        self.u_last = np.zeros(6)
        self.shift_next = False

    # ---- one control step ------------------------------------------------------------------
    def step(self, t, q, qd):
        """Solve at time t (s since segment start) from (q, qd). Returns (u0, info)."""
        t0 = time.perf_counter()
        N, dt, nb, nu = self.N, self.dt, self.nb, self.nu
        q, qd = np.asarray(q, float), np.asarray(qd, float)
        Tm, J = ur_kin.fk_jacobian(q, self.tip)
        T = self.M_board @ Tm
        p0, R0 = T[:3, 3], T[:3, :3]
        Jp = self.R_bc @ J[:3]
        Jw = self.R_bc @ J[3:]
        e0 = ur_kin.rot_log(self.R_ref @ R0.T)
        w = self.w
        # free response (no input) at steps 1..N
        c = p0 + np.outer(self.kvec, Jp @ qd)                 # (N, 3)
        d = e0 - np.outer(self.kvec, Jw @ qd)
        z_ref = np.array([self.profile(t + k * dt) for k in range(1, N + 1)])
        p_ref = np.column_stack([np.full(N, self.h[0]), np.full(N, self.h[1]), z_ref])
        # cost: P = sum_k Tqb_k' Tqb_k (x) Jp' W_k Jp + ... (Kronecker structure)
        P = np.zeros((self.nv, self.nv))
        P[:nu, :nu] = (np.kron(self.Mq, Jp.T @ self.Wxy @ Jp)
                       + np.kron(self.MqT, Jp.T @ self.Wt @ Jp)
                       + float(w['orient']) * np.kron(self.Mr, Jw.T @ Jw) + self.P_const)
        P[nu:, nu:] = self.P_slack
        qv = np.empty(self.nv)
        r_pos = self.W_pos * (c - p_ref)
        qv[:nu] = ((self.Tqb.T @ r_pos) @ Jp - float(w['orient']) * (self.Tqb.T @ d) @ Jw
                   + np.outer(self.vlin, qd)).ravel()
        qv[:6] -= float(w['du']) * self.u_last
        qv[nu:] = self.q_slack
        # constraints at the block ends
        A = self.A0.copy()
        lo, hi = self.lo0.copy(), self.hi0.copy()
        o = self.o
        ce = c[self.ends - 1]                                  # (nb, 3)
        A_cor = np.kron(self.Tqe, OCTAGON @ Jp[:2])            # (8nb, 6nb)
        b_cor = (self.r_eff - (ce[:, :2] - self.h) @ OCTAGON.T).ravel()
        if self.z_engage is not None:
            z_hat = (self.z_pred if self.z_pred is not None else z_ref)[self.ends - 1]
            act = (z_hat > self.z_engage + 0.002).astype(float)
            if act.any():
                # n.(p_xy - h) - slope (p_z - z_engage) <= r   (p_z = c_z + G_z U)
                sl_eff = self.slope * math.cos(math.pi / 8)
                A_cor -= np.repeat(np.kron(self.Tqe * act[:, None], Jp[2:3]), 8, axis=0) * sl_eff
                b_cor += np.repeat(act * sl_eff * (ce[:, 2] - self.z_engage), 8)
        A[o[0]:o[1], :nu] = A_cor
        hi[o[0]:o[1]] = b_cor
        A[o[1]:o[2], :nu] = np.kron(self.Tqe, Jp[2:3])
        lo[o[1]:o[2]] = self.z_floor - ce[:, 2]
        v_free = np.tile(qd, nb)
        lo[o[2]:o[3]] = -self.vm - v_free
        hi[o[2]:o[3]] = self.vm - v_free
        t_build = time.perf_counter() - t0
        warm = None
        if self.U_prev is not None:
            if self.shift_next:     # shift the previous solution (primal and dual) one step
                Ub = self.U_prev[:nu].reshape(nb, 6)[self.shift_u].ravel()
                sc = self.U_prev[nu:nu + nb][self.shift_e]
                sf = self.U_prev[nu + nb:][self.shift_e]
                yp = self.y_prev
                se = self.shift_e
                yw = np.concatenate([
                    yp[o[0]:o[1]].reshape(nb, 8)[se].ravel(), yp[o[1]:o[2]][se],
                    yp[o[2]:o[3]].reshape(nb, 6)[se].ravel(),
                    yp[o[3]:o[4]].reshape(nb, 6)[self.shift_u].ravel(),
                    yp[o[4]:o[4] + nb][se], yp[o[4] + nb:o[5]][se]])
                warm = (np.concatenate([Ub, sc, sf]), yw)
            else:
                warm = (self.U_prev, self.y_prev)
        self.shift_next = True
        res = self.solver.solve(P, qv, A, lo, hi, warm)
        x = res.x
        self.y_prev = res.y
        U = x[:nu]
        u0 = np.clip(U[:6], -self.qdd_max, self.qdd_max)
        self.U_prev = x
        self.u_last = u0
        slack = x[nu:] * 1e-3
        pred = c + self.Tqb @ U.reshape(nb, 6) @ Jp.T          # (N, 3) predicted TCP
        self.z_pred = np.concatenate([pred[1:, 2], pred[-1:, 2]])
        info = {
            'solve_ms': (time.perf_counter() - t0) * 1e3, 'build_ms': t_build * 1e3,
            'iters': res.iters, 'converged': res.converged, 'r_prim': res.r_prim,
            'r_dual': res.r_dual, 'slack_max': float(max(slack.max(), 0.0)),
            'slack_active': bool(slack.max() > 1e-5), 'p': p0, 'p_ref': p_ref[0],
            'z_ref_now': float(self.profile(t)), 'lateral': self.lateral(p0),
            'tilt_deg': float(np.degrees(np.arccos(np.clip(-R0[2, 2], -1, 1)))),
            'pred_lateral_max': float(np.max(np.hypot(pred[:, 0] - self.h[0],
                                                      pred[:, 1] - self.h[1]))),
            'pred_z_min': float(pred[:, 2].min()),
        }
        return u0, info

    def done(self, t, q, qd, pos_tol=0.0008, vel_tol=0.01):
        """Reference finished and the TCP is at the goal, nearly at rest."""
        if t < self.profile.T:
            return False
        p, _ = self.tcp_board(q)
        goal = np.array([self.h[0], self.h[1], self.profile.z1])
        return bool(np.linalg.norm(p - goal) < pos_tol and np.max(np.abs(qd)) < vel_tol)
