import numpy as np

from cc_mpc import safety as S


def info(**kw):
    d = {'converged': True, 'r_prim': 0.0, 'r_dual': 0.0, 'lateral': 0.0,
         'p': np.array([0.0, 0.0, 0.03]), 'p_ref': np.array([0.0, 0.0, 0.03]), 'tilt_deg': 0.0}
    d.update(kw)
    return d


def test_clamp_limits_speed_and_acceleration():
    s = S.Safety({'qd_max': 0.6, 'qdd_max': 2.5})
    v = s.clamp(np.full(6, 5.0), np.zeros(6), 0.004)
    assert np.allclose(v, 2.5 * 0.004)
    v = np.full(6, 0.59)
    for _ in range(100):
        v = s.clamp(np.full(6, 5.0), v, 0.004)
    assert np.allclose(v, 0.6)


def test_ramp_to_zero_reaches_zero_without_sign_flip():
    s = S.Safety()
    v = np.array([0.3, -0.3, 0.0, 0.001, -0.001, 0.1])
    for _ in range(200):
        nv = s.ramp_to_zero(v, 0.004)
        assert np.all(np.sign(nv) * np.sign(v) >= 0)
        v = nv
    assert np.allclose(v, 0.0)


def test_check_codes():
    s = S.Safety()
    assert s.check(info(), 0.1, 0.002, 0.003, 0.005, False)[0]
    assert s.check(info(), 0.1, 0.5, 0.003, 0.005, False)[1] == S.STALE_JOINT_STATES
    assert s.check(info(), 99.0, 0.002, 0.003, 0.005, False)[1] == S.TIMEOUT
    assert s.check(info(lateral=0.0050), 0.1, 0.002, 0.003, 0.005, False)[1] == \
        S.CONSTRAINT_VIOLATION
    assert s.check(info(lateral=0.0040), 0.1, 0.002, 0.003, 0.005, False)[0]   # within tol
    assert s.check(info(p=np.array([0, 0, 0.003]), p_ref=np.array([0, 0, 0.003])), 0.1, 0.002,
                   0.003, 0.005, False)[1] == S.CONSTRAINT_VIOLATION
    assert s.check(info(tilt_deg=5.0), 0.1, 0.002, 0.003, 0.005, False)[1] == \
        S.CONSTRAINT_VIOLATION
    assert s.check(info(p_ref=np.array([0, 0, 0.05])), 0.1, 0.002, 0.003, 0.005, False)[1] == \
        S.TRACKING_ERROR


def test_repeated_misses_and_failures_abort():
    s = S.Safety({'max_deadline_misses': 2, 'max_solver_failures': 2})
    codes = [s.check(info(), 0.1, 0.002, 0.003, 0.005, True)[1] for _ in range(3)]
    assert codes == [0, 0, S.DEADLINE_MISSED]
    s = S.Safety({'max_solver_failures': 1})
    bad = info(converged=False, r_prim=1.0)
    codes = [s.check(bad, 0.1, 0.002, 0.003, 0.005, False)[1] for _ in range(2)]
    assert codes == [0, S.SOLVER_FAILED]


def test_isolated_misses_are_tolerated_repeated_ones_are_not():
    s = S.Safety()                     # defaults: 6 in total, 2 in a row
    pattern = [True, False, True, False, True, False, True, False, True, False, True]
    codes = [s.check(info(), 0.1, 0.002, 0.003, 0.005, late)[1] for late in pattern]
    assert codes == [0] * len(pattern)                     # 6 isolated misses: ok
    assert s.check(info(), 0.1, 0.002, 0.003, 0.005, True)[1] == S.DEADLINE_MISSED   # 7th
    s = S.Safety()
    codes = [s.check(info(), 0.1, 0.002, 0.003, 0.005, True)[1] for _ in range(3)]
    assert codes == [0, 0, S.DEADLINE_MISSED]              # 3 in a row


def test_one_very_late_step_aborts():
    s = S.Safety()
    assert s.check(info(), 0.1, 0.002, 0.003, 0.005, True, lateness_periods=2.0)[0]
    ok, code, why = s.check(info(), 0.1, 0.002, 0.003, 0.005, True, lateness_periods=3.5)
    assert not ok and code == S.DEADLINE_MISSED and 'periods late' in why
