"""Real-time changes after Session 2: move blocking, the benchmark, the real-time section."""

import gc
import sys

import numpy as np
import pytest

from cc_mpc import runner as R
from cc_mpc import sim
from cc_mpc.mpc import SegmentMPC, make_blocks


@pytest.fixture(scope='module')
def setup():
    return sim.setup(hole=60, seg='DESCEND_TO_GRASP')


def make_mpc(S_, **over):
    pl = S_['planner']
    cfg = dict(S_['mpc_cfg'].get('mpc') or {})
    cfg.update(over)
    m = SegmentMPC(cfg, pl.tip, S_['T_board'], S_['C'], S_['board'].hole_xy(S_['hole']),
                   pl.r_corridor, pl.z['min'], S_['yaw'], z_engage=S_['z_engage'])
    m.set_reference(S_['z0'], S_['z1'])
    return m


def test_make_blocks():
    assert make_blocks(None, 5) == [1] * 5 and make_blocks([], 3) == [1, 1, 1]
    assert make_blocks([1, 1, 2, 2, 2, 4, 4, 4], 20) == [1, 1, 2, 2, 2, 4, 4, 4]
    with pytest.raises(ValueError):
        make_blocks([1, 2], 20)
    with pytest.raises(ValueError):
        make_blocks([0, 20], 20)


def test_config_uses_blocking(setup):
    m = make_mpc(setup)
    assert m.nb == 8 and m.nu == 48                   # 64 variables instead of 160


def test_velocity_limit_holds_at_every_step_not_only_block_ends(setup):
    m = make_mpc(setup, limits={'qd_max': 0.05, 'qdd_max': 2.0})   # tight: the limit binds
    q = sim._offset_start(setup, setup['q0'], (0.004, 0.0), setup['C'])   # wants to move
    qd = np.full(6, 0.03)
    m.prime(q)
    m.step(0.0, q, qd)
    U = m.U_prev[:m.nu].reshape(m.nb, 6)
    u_steps = np.repeat(U, m.blocks, axis=0)                     # (N, 6)
    v = qd + np.cumsum(u_steps, axis=0) * m.dt
    assert np.max(np.abs(v)) <= 0.05 + 2e-3


def test_blocked_step_is_faster_than_unblocked(setup):
    def mean_ms(m):
        q = setup['q0']
        m.prime(q)
        ts = [m.step(0.02 * k, q, np.zeros(6))[1]['solve_ms'] for k in range(40)]
        return float(np.median(ts))
    blocked = mean_ms(make_mpc(setup))
    unblocked = mean_ms(make_mpc(setup, blocks=[1] * 20))
    assert blocked < 0.7 * unblocked


def test_prime_warm_starts_the_first_step(setup):
    m = make_mpc(setup)
    q = setup['q0']
    m.prime(q)
    assert m.shift_next is False and m.U_prev is not None
    _, info = m.step(0.0, q, np.zeros(6))
    assert info['iters'] <= 20 and m.shift_next is True


class StillIO:
    """Simulated clock, arm still; records what is published."""

    def __init__(self, q, step_cost=0.0):
        self.q, self.t, self.cost, self.sent = q, 0.0, step_cost, []

    def now(self):
        return self.t

    def sleep_until(self, t):
        self.t = max(self.t, t)

    def state(self):
        self.t += self.cost            # a slow "solve": the clock advances while computing
        return self.q, 0.002

    def publish(self, v):
        self.sent.append(np.asarray(v).copy())


def test_benchmark_on_time(setup):
    io = StillIO(setup['q0'])
    stats = R.benchmark(make_mpc(setup), io, duration_s=1.0)
    assert stats['steps'] == 50 and stats['deadline_misses'] == 0
    assert all(not np.any(v) for v in io.sent)                  # only zeros published
    ok, msg = R.benchmark_verdict(stats)
    assert ok and msg.startswith('OK')


def test_benchmark_flags_a_slow_loop(setup):
    io = StillIO(setup['q0'], step_cost=0.035)                   # every step 35 ms "late"
    stats = R.benchmark(make_mpc(setup), io, duration_s=1.0)
    assert stats['deadline_misses'] > 0
    ok, msg = R.benchmark_verdict(stats)
    assert not ok and msg.startswith('TOO SLOW')


def test_realtime_section_restores_state():
    si, gc_on = sys.getswitchinterval(), gc.isenabled()
    with R.realtime_section(0.02):
        assert not gc.isenabled() and abs(sys.getswitchinterval() - 0.02) < 1e-9
    assert gc.isenabled() == gc_on and sys.getswitchinterval() == si
