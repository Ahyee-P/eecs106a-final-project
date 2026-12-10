"""Closed-loop simulation: MPC vs the baseline joint-trajectory segment (no ROS).

    ros2 run cc_mpc mpc_sim [--out docs/figures] [--hole 60]
    # without ROS, from the repo root:
    PYTHONPATH="src/cc_mpc:src/cc_motion:src/cc_tools:src/cc_board" python3 -m cc_mpc.sim

Plant (both controllers): joint velocity loop = first-order lag (tau 12 ms) + 2 ms delay,
matching Session 1's ~10 ms command-to-motion latency; joint-position noise 2e-5 rad; the
"real" arm is the kinematic model times a correction the controller does not know exactly
(0.4 mm residual). The MPC streams a velocity ramp v_k + (t - t_k) u_k between its 50 Hz
updates, through the safety clamp. The baseline follows the same dense Cartesian waypoints
cc_motion sends to the joint trajectory controller (cubic Hermite interpolation, velocity
feed-forward + position feedback).

Scenarios: nominal descent; start 2.5 mm / 6 mm off the axis; a small 0.15 s joint-velocity
disturbance mid-descent and a large one near the ball tops. The corridor metric uses the same
funnel as the MPC (cc_tools.metrics.corridor_radius): wide up high, r_corridor near the balls.
Writes plots and a summary table.
"""

import argparse
import math
import os
import sys

import numpy as np

from cc_mpc.mpc import SegmentMPC
from cc_mpc.safety import Safety
from cc_tools import metrics, ur_kin
from cc_tools import transforms as tf

SIM_DT = 0.002


class Plant:
    def __init__(self, q0, tau=0.012, delay=0.002, noise=2e-5, seed=0):
        self.q = np.array(q0, float)
        self.v = np.zeros(6)
        self.tau, self.noise = tau, noise
        self.buf = [np.zeros(6)] * max(1, int(round(delay / SIM_DT)))
        self.rng = np.random.default_rng(seed)
        self.dist = None        # (t0, t1, vector)

    def step(self, v_cmd, t):
        self.buf.append(np.asarray(v_cmd, float))
        vc = self.buf.pop(0)
        self.v += (vc - self.v) * (SIM_DT / self.tau)
        v = self.v.copy()
        if self.dist and self.dist[0] <= t < self.dist[1]:
            v = v + self.dist[2]
        self.q = self.q + v * SIM_DT

    def measured(self):
        return self.q + self.rng.normal(0, self.noise, 6)


def setup(hole=60, seg='DESCEND_TO_GRASP'):
    """Start configuration, board, correction etc. from the repo config (Session 1 placement)."""
    from cc_motion.plan import Planner
    from cc_tools import paths
    from cc_tools.gripper import load_cfg
    board = paths.load_board()
    planner = Planner(board, paths.load_yaml('motion.yaml'), load_cfg())
    pl = paths.load_yaml('board_placement.yaml')
    T_board = tf.T_from_xyz_quat(pl['translation_m'], pl['quaternion_xyzw'])
    e = paths.load_yaml('named_poses.yaml')['poses']['scan_full']
    q_scan = np.array(e['joints_rad'])
    T_scan = tf.T_from_xyz_quat(e['tool0_xyz_m'], e['tool0_quat_xyzw'])
    C = planner.correction(q_scan, T_scan)
    _, yaw = planner.tool_yaw_for(T_board, q_scan, C)
    z = planner.z
    z0, z1 = {'DESCEND_TO_GRASP': (z['handoff'], z['grasp']),
              'LIFT_OUT': (z['grasp'], z['handoff']),
              'DESCEND_TO_RELEASE': (z['handoff'], z['release']),
              'RETREAT': (z['release'], z['handoff'])}[seg]
    seed = planner._panned_seed(q_scan, T_board, hole, C)
    q_hi = planner.solve(T_board, hole, z['transit'], yaw, seed, C)
    line = planner.vertical(T_board, hole, z['transit'], z0, yaw, q_hi, C, 0.05)
    q0 = line.q_end
    base = planner.vertical(T_board, hole, z0, z1, yaw, q0, C,
                            planner.cfg['descend_speed_m_s'], seg)
    mpc_cfg = paths.load_yaml('mpc.yaml', default={})
    fun = dict((mpc_cfg.get('mpc') or {}).get('funnel') or {})
    z_engage = float(board.heights['ball_top']) + float(fun.get('engage_above_ball_top_m', 0.010))
    return {'z_engage': z_engage, 'funnel_slope': float(fun.get('slope', 0.3)), 'board': board,
            'planner': planner, 'T_board': T_board, 'C': C, 'yaw': yaw,
            'z0': z0, 'z1': z1, 'q0': q0, 'baseline': base, 'hole': hole, 'seg': seg,
            'mpc_cfg': mpc_cfg}


def _hermite(traj, t):
    pts = [(0.0, traj.q0, np.zeros(6))] + list(traj.points)
    if t >= pts[-1][0]:
        return pts[-1][1], np.zeros(6)
    for (t0, q0, v0), (t1, q1, v1) in zip(pts, pts[1:]):
        if t0 <= t < t1:
            h = t1 - t0
            s = (t - t0) / h
            q = ((2 * s**3 - 3 * s**2 + 1) * q0 + (s**3 - 2 * s**2 + s) * h * v0
                 + (-2 * s**3 + 3 * s**2) * q1 + (s**3 - s**2) * h * v1)
            v = ((6 * s**2 - 6 * s) * q0 / h + (3 * s**2 - 4 * s + 1) * v0
                 + (-6 * s**2 + 6 * s) * q1 / h + (3 * s**2 - 2 * s) * v1)
            return q, v
    return pts[-1][1], np.zeros(6)


def true_C(S, err_m=0.0004):
    """The 'real' arm: the controller's correction is off by err_m (unknown to it)."""
    return tf.make_T(None, [err_m, -err_m * 0.5, 0.0]) @ S['C']


def run_mpc(S, start_offset=(0.0, 0.0), disturbance=None, cfg_over=None, t_max=6.0):
    cfg = dict(S['mpc_cfg'].get('mpc') or {})
    cfg.update(cfg_over or {})
    pl = S['planner']
    Ct = true_C(S)
    q0 = S['q0']
    if any(start_offset):
        q0 = _offset_start(S, q0, start_offset, Ct)
    m = SegmentMPC(cfg, pl.tip, S['T_board'], S['C'], S['board'].hole_xy(S['hole']),
                   pl.r_corridor, pl.z['min'], S['yaw'], z_engage=S['z_engage'])
    m.set_reference(S['z0'], S['z1'])
    safety = Safety(S['mpc_cfg'].get('safety'))
    plant = Plant(q0)
    plant.dist = disturbance
    m.prime(plant.measured())          # as the node does, before the controller switch
    dt = m.dt
    v_k, u_k, t_k = np.zeros(6), np.zeros(6), 0.0
    v_cmd = np.zeros(6)
    log = {'t': [], 'q': [], 'solve_ms': [], 'iters': [], 'slack': [], 'v_cmd': []}
    t, next_ctrl, aborted = 0.0, 0.0, None
    while t < t_max:
        if t >= next_ctrl - 1e-9:
            qm = plant.measured()
            u, info = m.step(t, qm, v_cmd)
            ok, code, why = safety.check(info, t, 0.002, m.allowed_radius(info['p'][2]),
                                         pl.z['min'], False)
            log['solve_ms'].append(info['solve_ms'])
            log['iters'].append(info['iters'])
            log['slack'].append(info['slack_active'])
            if not ok:
                aborted = (code, why)
                break
            v_k, u_k, t_k = v_cmd.copy(), u, t
            next_ctrl += dt
            if m.done(t, qm, v_cmd):
                break
        v_cmd = safety.clamp(v_k + (t - t_k + SIM_DT) * u_k, v_cmd, SIM_DT)
        plant.step(v_cmd, t)
        t += SIM_DT
        log['t'].append(t)
        log['q'].append(plant.q.copy())
        log['v_cmd'].append(v_cmd.copy())
    return _finish(S, log, Ct, 'mpc', aborted)


def run_baseline(S, start_offset=(0.0, 0.0), disturbance=None, kp=20.0, t_max=6.0):
    Ct = true_C(S)
    q0 = S['q0']
    if any(start_offset):
        q0 = _offset_start(S, q0, start_offset, Ct)
    traj = S['baseline']
    plant = Plant(q0)
    plant.dist = disturbance
    log = {'t': [], 'q': [], 'solve_ms': [], 'iters': [], 'slack': [], 'v_cmd': []}
    t = 0.0
    goal = np.append(S['board'].hole_xy(S['hole']), S['z1'])
    Tinv = np.linalg.inv(S['T_board'])
    while t < t_max:
        q_ref, v_ff = _hermite(traj, t)
        qm = plant.measured()
        if t >= traj.duration:      # same 'done' test as the MPC: at the goal, nearly at rest
            p = (Tinv @ S['C'] @ ur_kin.fk(qm, S['planner'].tip))[:3, 3]
            if np.linalg.norm(p - goal) < 0.0008 and np.max(np.abs(plant.v)) < 0.01:
                break
        v_cmd = v_ff + kp * (q_ref - qm)
        plant.step(v_cmd, t)
        t += SIM_DT
        log['t'].append(t)
        log['q'].append(plant.q.copy())
        log['v_cmd'].append(v_cmd)
    return _finish(S, log, Ct, 'baseline', None)


def _offset_start(S, q0, off, Ct):
    """Joint configuration whose real TCP is `off` (board xy, m) away from the axis."""
    T = Ct @ ur_kin.fk(q0)
    d = S['T_board'][:3, :3] @ np.array([off[0], off[1], 0.0])
    T[:3, 3] += d
    q, ok, _, _ = ur_kin.ik(np.linalg.inv(Ct) @ T, q0)
    return q


def _finish(S, log, Ct, name, aborted):
    pl = S['planner']
    ts, qs = np.array(log['t']), np.array(log['q'])
    m = metrics.segment_metrics(ts, qs, S['T_board'], S['board'].hole_xy(S['hole']), pl.tip,
                                pl.r_corridor, S['z1'], Ct, S['seg'], name, S['hole'],
                                {'solve_times_ms': log['solve_ms'],
                                 'slack_active_steps': int(np.sum(log['slack']))},
                                z_engage=S['z_engage'], funnel_slope=S['funnel_slope'])
    m['aborted'] = aborted
    m['t'] = ts
    m['iters'] = log['iters']
    m['solve_ms'] = log['solve_ms']
    m['v_cmd'] = np.array(log['v_cmd'])
    return m


SCENARIOS = {
    'nominal': {},
    'start_offset_2.5mm': {'start_offset': (0.0025 / math.sqrt(2), 0.0025 / math.sqrt(2))},
    'bump_mid_descent': {'disturbance': (0.8, 0.95, np.array([0.03, 0, 0, 0, 0, 0]))},
    'big_bump_near_ball': {'disturbance': (1.0, 1.15, np.array([0.12, 0, 0, 0, 0, 0]))},
    'start_offset_6mm': {'start_offset': (0.006, 0.0)},
}


def run_all(S):
    out = {}
    for name, kw in SCENARIOS.items():
        out[name] = {'mpc': run_mpc(S, **kw), 'baseline': run_baseline(S, **kw)}
    return out


def plots(res, S, out_dir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    os.makedirs(out_dir, exist_ok=True)
    r_mm = S['planner'].r_corridor * 1000
    files = []
    fig, axes = plt.subplots(2, len(res), figsize=(4.2 * len(res), 6.4), sharex='col')
    for j, (name, rr) in enumerate(res.items()):
        for ctrl, style in (('baseline', '--'), ('mpc', '-')):
            m = rr[ctrl]
            axes[0, j].plot(m['t'], m['lateral_series_m'] * 1000, style, label=ctrl)
            axes[1, j].plot(m['t'], m['tip_z_series_m'] * 1000, style, label=ctrl)
        m = rr['mpc']          # allowed radius along the MPC's own height profile (funnel)
        r_allowed = metrics.corridor_radius(m['tip_z_series_m'], S['planner'].r_corridor,
                                            S['z_engage'], S['funnel_slope']) * 1000
        axes[0, j].plot(m['t'], r_allowed, 'k', lw=0.8, label='allowed (funnel)')
        axes[0, j].set_ylim(0, max(r_mm * 2.2, 1.1 * max(rr['baseline']['lateral_series_m'].max(),
                                                         m['lateral_series_m'].max()) * 1000))
        axes[1, j].axhline(S['planner'].z['min'] * 1000, color='k', lw=0.8)
        axes[1, j].axhline(S['z_engage'] * 1000, color='0.6', lw=0.8, ls=':')
        axes[0, j].set_title(name)
        axes[1, j].set_xlabel('time (s)')
    axes[0, 0].set_ylabel('lateral deviation from hole axis (mm)')
    axes[1, 0].set_ylabel('fingertip height above wood (mm)\n(dotted: funnel narrows below)')
    axes[0, 0].legend()
    fig.tight_layout()
    p = os.path.join(out_dir, 'mpc_vs_baseline_sim.png')
    fig.savefig(p, dpi=130)
    files.append(p)
    plt.close(fig)
    st = np.concatenate([rr['mpc']['solve_ms'] for rr in res.values()])
    fig, ax = plt.subplots(1, 2, figsize=(9, 3.2))
    ax[0].hist(st, bins=40)
    ax[0].axvline(20, color='r', lw=0.8)
    ax[0].set_xlabel('MPC step time (ms): build + solve')
    ax[0].set_title(f'mean {st.mean():.1f} ms, p99 {np.percentile(st, 99):.1f}, max {st.max():.1f}')
    m = res['nominal']['mpc']
    ax[1].plot(m['t'], m['v_cmd'])
    ax[1].set_xlabel('time (s)')
    ax[1].set_ylabel('joint velocity command (rad/s)')
    fig.tight_layout()
    p = os.path.join(out_dir, 'mpc_solve_times_sim.png')
    fig.savefig(p, dpi=130)
    files.append(p)
    plt.close(fig)
    return files


def table(res):
    lines = ['| scenario | controller | max lateral (mm) | max lateral near the ball (mm) | '
             'corridor violations | final error (mm) | time (s) | peak accel (m/s^2) | '
             'solve mean / max (ms) | slack steps |',
             '|---|---|---|---|---|---|---|---|---|---|']
    for name, rr in res.items():
        for ctrl in ('baseline', 'mpc'):
            m = rr[ctrl]
            solve = (f"{m['solve_time_mean_ms']:.1f} / {m['solve_time_max_ms']:.1f}"
                     if ctrl == 'mpc' else '-')
            lines.append(
                f"| {name} | {ctrl}{' (ABORTED)' if m['aborted'] else ''} | "
                f"{m['max_lateral_deviation_m'] * 1e3:.2f} | "
                f"{m['max_lateral_below_engage_m'] * 1e3:.2f} | {m['corridor_violations']} | "
                f"{m['final_position_error_m'] * 1e3:.2f} | "
                f"{m['duration_s']:.2f} | {m['peak_tcp_accel_mps2']:.2f} | {solve} | "
                f"{m['slack_active_steps'] if ctrl == 'mpc' else '-'} |")
    return '\n'.join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hole', type=int, default=60)
    ap.add_argument('--segment', default='DESCEND_TO_GRASP')
    ap.add_argument('--out', default=None, help='plot directory (default docs/figures)')
    args = ap.parse_args(argv)
    from cc_tools import paths
    S = setup(args.hole, args.segment)
    res = run_all(S)
    print(table(res))
    out = args.out or os.path.join(paths.repo_root(), 'docs', 'figures')
    for f in plots(res, S, out):
        print('wrote', f)
    return 0


if __name__ == '__main__':
    sys.exit(main())
