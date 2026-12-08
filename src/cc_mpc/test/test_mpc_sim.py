"""MPC + safety + runner closed loop on the simulated plant (repo config, Session 1 board)."""

import numpy as np
import pytest

from cc_mpc import runner as R
from cc_mpc import safety as S
from cc_mpc import sim
from cc_mpc.mpc import SegmentMPC


@pytest.fixture(scope='module')
def setup():
    return sim.setup(hole=60, seg='DESCEND_TO_GRASP')


def test_mpc_reaches_the_goal_inside_the_corridor(setup):
    r = sim.run_mpc(setup)
    assert r['aborted'] is None
    m = r
    assert m['corridor_violations'] == 0
    assert m['final_position_error_m'] < 0.0015      # model residual is 0.4 mm
    assert m['max_lateral_deviation_m'] < 0.002
    assert m['solve_time_max_ms'] < 60.0             # loose: CI machines are slow


def test_mpc_recentres_from_a_start_offset_before_the_ball(setup):
    r = sim.run_mpc(setup, start_offset=(0.0025, 0.0))
    assert r['aborted'] is None
    m = r
    assert m['corridor_violations'] == 0             # funnel: allowed wide only up high
    assert m['max_lateral_below_engage_m'] < 0.0015


class SimIO:
    """Runner I/O on the simulated plant (simulated clock)."""

    def __init__(self, plant, stale_after=None, cancel_after=None):
        self.p, self.t = plant, 0.0
        self.stale_after, self.cancel_after = stale_after, cancel_after
        self.sent = []

    def now(self):
        return self.t

    def sleep_until(self, t):
        while self.t < t - 1e-12:
            self.p.step(self.sent[-1] if self.sent else np.zeros(6), self.t)
            self.t += sim.SIM_DT

    def state(self):
        age = 0.002
        if self.stale_after is not None and self.t > self.stale_after:
            age = 1.0
        return self.p.measured(), age

    def publish(self, v):
        self.sent.append(np.asarray(v, float).copy())

    def cancelled(self):
        return self.cancel_after is not None and self.t > self.cancel_after


def _runner(S_, **io_kw):
    pl = S_['planner']
    m = SegmentMPC(S_['mpc_cfg'].get('mpc'), pl.tip, S_['T_board'], S_['C'],
                   S_['board'].hole_xy(S_['hole']), pl.r_corridor, pl.z['min'], S_['yaw'],
                   z_engage=S_['z_engage'])
    m.set_reference(S_['z0'], S_['z1'])
    io = SimIO(sim.Plant(S_['q0']), **io_kw)
    return R.SegmentRunner(m, S.Safety(S_['mpc_cfg'].get('safety')), io), io


def test_runner_completes_and_stops_at_zero(setup):
    run, io = _runner(setup)
    assert run.check_start(setup['z0'])[0]
    code, msg, log = run.run()
    assert code == R.OK, msg
    assert np.allclose(io.sent[-1], 0.0)
    assert log['deadline_misses'] == 0               # simulated clock: solve takes no time
    assert len(log['solve_ms']) > 50


def test_runner_rejects_a_start_off_the_axis(setup):
    S2 = dict(setup)
    S2['q0'] = sim._offset_start(setup, setup['q0'], (0.006, 0.0), setup['C'])
    run, _ = _runner(S2)
    ok, why = run.check_start(setup['z0'])
    assert not ok and 'off the hole axis' in why


def test_runner_stops_on_stale_joint_states(setup):
    run, io = _runner(setup, stale_after=0.5)
    code, _, _ = run.run()
    assert code == S.STALE_JOINT_STATES
    assert np.allclose(io.sent[-1], 0.0)


def test_runner_aborts_on_io_fault(setup):
    run, io = _runner(setup)
    io.fault = lambda: (S.TRACKING_ERROR, 'speed scaling dropped') if io.t > 0.5 else None
    code, msg, _ = run.run()
    assert code == S.TRACKING_ERROR and 'speed scaling' in msg
    assert np.allclose(io.sent[-1], 0.0)


def test_runner_cancel_ramps_down(setup):
    run, io = _runner(setup, cancel_after=0.8)
    code, _, _ = run.run()
    assert code == R.CANCELLED
    assert np.allclose(io.sent[-1], 0.0)
    steps = np.diff(np.array(io.sent), axis=0)       # no velocity jump beyond the limit
    assert np.max(np.abs(steps)) <= 2.5 * (1 / 250) * 1.01
