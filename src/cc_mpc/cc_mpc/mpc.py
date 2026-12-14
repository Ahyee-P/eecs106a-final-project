"""Linear time-varying MPC for one precision segment above a hole (pure numpy).

Model    x = [q, qd] (6 + 6), u = qdd (6): exact double integrator over dt,
             q_{k+1} = q_k + dt qd_k + dt^2/2 u_k,   qd_{k+1} = qd_k + dt u_k
Task     fingertip position p and tool orientation in the BOARD frame, linearised at the
         current joint state every control step (the "time-varying" part):
             p(q) ~ p(q0) + Jp (q - q0),   e_R(q) ~ e_R(q0) - Jw (q - q0)
         (over the ~0.4 s horizon the arm moves < 1 cm: linearisation error < 0.3 mm, checked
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
Condensed QP in U = [u_0..u_N-1] (6N) plus 2N slacks, solved by qp.DenseADMM (warm-started).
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
    'solver': {'max_iter': 150, 'eps_abs': 1.0e-4, 'eps_rel': 1.0e-4, 'rho': 0.1},
}
OCTAGON = np.array([[math.cos(a), math.sin(a)] for a in np.arange(8) * math.pi / 4])


def merged(cfg):
    out = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULTS.items()}
    for k, v in (cfg or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k].update(v)
        else:
            out[k] = v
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
        self.h = np.asarray(hole_xy, float)
        self.r = float(r_corridor)
        self.r_eff = self.r * math.cos(math.pi / 8)
        self.z_floor = float(z_floor)
        self.z_engage = z_engage          # None: plain cylinder corridor
        self.slope = float(self.cfg['funnel']['slope'])
        self.z_pred = None
        self.R_ref = ur_kin.tool_down(np.zeros(3), tool_yaw)[:3, :3]
        self.R_bc = self.Tbb[:3, :3].T @ self.C[:3, :3]       # model base -> board rotation
        self.solver = DenseADMM(rho=c['solver']['rho'], eps_abs=c['solver']['eps_abs'],
                                eps_rel=c['solver']['eps_rel'],
                                max_iter=c['solver']['max_iter'])
        self._build_constant()
        self.U_prev = None
        self.y_prev = None
        self.u_last = np.zeros(6)
        self.profile = None

    # ---- constant structure ----------------------------------------------------------------
    def _build_constant(self):
        N, dt = self.N, self.dt
        Tq = np.zeros((N, N))
        Tv = np.zeros((N, N))
        for k in range(1, N + 1):
            for j in range(k):
                Tq[k - 1, j] = dt * dt * (k - j - 0.5)
                Tv[k - 1, j] = dt
        self.Tq, self.Tv = Tq, Tv
        self.Sv = np.kron(Tv, np.eye(6))
        Dm = np.eye(N) - np.eye(N, k=-1)
        self.D = np.kron(Dm, np.eye(6))
        self.kvec = np.arange(1, N + 1) * dt
        w = self.cfg['weights']
        wp = np.tile([w['pos_xy'], w['pos_xy'], w['pos_z']], N).astype(float)
        wp[-3:] = [w['terminal_pos']] * 3
        self.Wp = wp
        self.Wr = np.full(3 * N, float(w['orient']))
        wv = np.full(6 * N, float(w['qd']))
        wv[-6:] = float(w['terminal_qd'])
        self.Wv = wv
        lim = self.cfg['limits']
        self.qd_max = np.broadcast_to(np.asarray(lim['qd_max'], float), (6,)).copy()
        self.qdd_max = np.broadcast_to(np.asarray(lim['qdd_max'], float), (6,)).copy()

    def set_reference(self, z0, z1, speed=None, accel=None):
        r = self.cfg['reference']
        self.profile = ZProfile(z0, z1, float(speed or r['speed_m_s']),
                                float(accel or r['accel_m_s2']))
        return self.profile.T

    # ---- kinematics in the board frame -----------------------------------------------------
    def tcp_board(self, q):
        """(p (3,), R (3x3)) of the fingertip in the board frame."""
        T = self.Tbb_inv @ self.C @ ur_kin.fk(q, self.tip)
        return T[:3, 3], T[:3, :3]

    def lateral(self, p):
        return float(np.hypot(p[0] - self.h[0], p[1] - self.h[1]))

    def allowed_radius(self, z):
        """Corridor radius at fingertip height z (funnel above z_engage)."""
        if self.z_engage is None or z <= self.z_engage:
            return self.r
        return self.r + self.slope * (z - self.z_engage)

    # ---- one control step ------------------------------------------------------------------
    def step(self, t, q, qd):
        """Solve at time t (s since segment start) from (q, qd). Returns (u0, info)."""
        t0 = time.perf_counter()
        N, dt = self.N, self.dt
        q, qd = np.asarray(q, float), np.asarray(qd, float)
        p0, R0 = self.tcp_board(q)
        J = ur_kin.jacobian(q, self.tip)
        Jp = self.R_bc @ J[:3]
        Jw = self.R_bc @ J[3:]
        e0 = ur_kin.rot_log(self.R_ref @ R0.T)
        # free response and input maps
        G = np.kron(self.Tq, Jp)                      # (3N, 6N)
        H = np.kron(self.Tq, Jw)
        c = np.tile(p0, N) + np.kron(self.kvec, Jp @ qd)
        d = np.tile(e0, N) - np.kron(self.kvec, Jw @ qd)
        v_free = np.tile(qd, N)
        z_ref = np.array([self.profile(t + k * dt) for k in range(1, N + 1)])
        p_ref = np.column_stack([np.full(N, self.h[0]), np.full(N, self.h[1]), z_ref]).ravel()
        w = self.cfg['weights']
        nu = 6 * N
        nv = nu + 2 * N
        P = np.zeros((nv, nv))
        qv = np.zeros(nv)
        GW = G.T * self.Wp
        HW = H.T * self.Wr
        SW = self.Sv.T * self.Wv
        P[:nu, :nu] = (GW @ G + HW @ H + SW @ self.Sv + w['u'] * np.eye(nu)
                       + w['du'] * (self.D.T @ self.D))
        qv[:nu] = GW @ (c - p_ref) - HW @ d + SW @ v_free
        qv[:6] -= w['du'] * self.u_last
        sl = self.cfg['slack']             # slack variables are in mm (keeps the QP well scaled)
        P[nu:, nu:] = np.eye(2 * N) * float(sl['quadratic_per_mm2'])
        qv[nu:] = float(sl['linear_per_mm'])
        # constraints
        rows, lo, hi = [], [], []
        Gxy = G.reshape(N, 3, nu)
        cxy = c.reshape(N, 3)
        A_cor = np.zeros((8 * N, nv))
        b_cor = np.zeros(8 * N)
        z_hat = self.z_pred if self.z_pred is not None else z_ref
        sl_eff = self.slope * math.cos(math.pi / 8)
        for k in range(N):
            A_cor[8 * k:8 * k + 8, :nu] = OCTAGON @ Gxy[k, :2]
            A_cor[8 * k:8 * k + 8, nu + k] = -1e-3
            b_cor[8 * k:8 * k + 8] = self.r_eff - OCTAGON @ (cxy[k, :2] - self.h)
            if self.z_engage is not None and z_hat[k] > self.z_engage + 0.002:
                # n.(p_xy - h) - slope (p_z - z_engage) <= r   (p_z = c_z + G_z U)
                A_cor[8 * k:8 * k + 8, :nu] -= sl_eff * Gxy[k, 2]
                b_cor[8 * k:8 * k + 8] += sl_eff * (cxy[k, 2] - self.z_engage)
        rows.append(A_cor)
        lo.append(np.full(8 * N, -INF))
        hi.append(b_cor)
        A_fl = np.zeros((N, nv))
        A_fl[:, :nu] = Gxy[:, 2]
        A_fl[np.arange(N), nu + N + np.arange(N)] = 1e-3
        rows.append(A_fl)
        lo.append(self.z_floor - cxy[:, 2])
        hi.append(np.full(N, INF))
        A_v = np.zeros((nu, nv))
        A_v[:, :nu] = self.Sv
        vm = np.tile(self.qd_max, N)
        rows.append(A_v)
        lo.append(-vm - v_free)
        hi.append(vm - v_free)
        A_u = np.zeros((nu, nv))
        A_u[:, :nu] = np.eye(nu)
        am = np.tile(self.qdd_max, N)
        rows.append(A_u)
        lo.append(-am)
        hi.append(am)
        A_s = np.zeros((2 * N, nv))
        A_s[:, nu:] = np.eye(2 * N)
        rows.append(A_s)
        lo.append(np.zeros(2 * N))
        hi.append(np.full(2 * N, INF))
        A = np.vstack(rows)
        lo, hi = np.concatenate(lo), np.concatenate(hi)
        t_build = time.perf_counter() - t0
        warm = None
        if self.U_prev is not None:     # shift the previous solution (primal and dual) one step
            xw = np.concatenate([self.U_prev[6:nu], self.U_prev[nu - 6:nu],
                                 self._shift(self.U_prev[nu:nu + N], 1),
                                 self._shift(self.U_prev[nu + N:], 1)])
            yp = self.y_prev
            o = np.cumsum([0, 8 * N, N, nu, nu, 2 * N])
            yw = np.concatenate([self._shift(yp[o[0]:o[1]], 8), self._shift(yp[o[1]:o[2]], 1),
                                 self._shift(yp[o[2]:o[3]], 6), self._shift(yp[o[3]:o[4]], 6),
                                 self._shift(yp[o[4]:o[4] + N], 1),
                                 self._shift(yp[o[4] + N:o[5]], 1)])
            warm = (xw, yw)
        res = self.solver.solve(P, qv, A, lo, hi, warm)
        x = res.x
        self.y_prev = res.y
        U = x[:nu]
        u0 = np.clip(U[:6], -self.qdd_max, self.qdd_max)
        self.U_prev = x
        self.u_last = u0
        slack = x[nu:] * 1e-3
        pred = (c + G @ U).reshape(N, 3)
        self.z_pred = np.concatenate([pred[1:, 2], pred[-1:, 2]])
        info = {
            'solve_ms': (time.perf_counter() - t0) * 1e3, 'build_ms': t_build * 1e3,
            'iters': res.iters, 'converged': res.converged, 'r_prim': res.r_prim,
            'r_dual': res.r_dual, 'slack_max': float(max(slack.max(), 0.0)),
            'slack_active': bool(slack.max() > 1e-5), 'p': p0, 'p_ref': p_ref[:3],
            'z_ref_now': float(self.profile(t)), 'lateral': self.lateral(p0),
            'tilt_deg': float(np.degrees(np.arccos(np.clip(-R0[2, 2], -1, 1)))),
            'pred_lateral_max': float(np.max(np.hypot(pred[:, 0] - self.h[0],
                                                      pred[:, 1] - self.h[1]))),
            'pred_z_min': float(pred[:, 2].min()),
        }
        return u0, info

    @staticmethod
    def _shift(v, k):
        """Drop the first block of k entries and repeat the last block."""
        return np.concatenate([v[k:], v[len(v) - k:]]) if len(v) > k else v.copy()

    def done(self, t, q, qd, pos_tol=0.0008, vel_tol=0.01):
        """Reference finished and the TCP is at the goal, nearly at rest."""
        if t < self.profile.T:
            return False
        p, _ = self.tcp_board(q)
        goal = np.array([self.h[0], self.h[1], self.profile.z1])
        return bool(np.linalg.norm(p - goal) < pos_tol and np.max(np.abs(qd)) < vel_tol)
