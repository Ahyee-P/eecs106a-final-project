import numpy as np

from cc_tools import latency


def simulate(delay=0.04, gain=1.0, rate=50.0, js_rate=500.0):
    v, T, _ = latency.trapezoid_profile(0.05, 0.5, 1.0)
    ct = np.arange(0, T + 0.5, 1.0 / rate)
    cv = np.array([v(t) for t in ct])
    mt = np.arange(0, T + 0.5, 1.0 / js_rate)
    # zero-order hold of the command, delayed and scaled
    mv = gain * np.array([cv[max(0, np.searchsorted(ct, t - delay, side='right') - 1)]
                          if t - delay >= 0 else 0.0 for t in mt])
    mq = np.concatenate([[0.0], np.cumsum(mv[1:] * np.diff(mt))])
    return ct, cv, mt, mv, mq


def test_latency_recovered():
    ct, cv, mt, mv, mq = simulate(delay=0.04)
    th = latency.threshold_latency(ct, cv, mt, mv)
    assert 30 <= th['50pct_ms'] <= 65
    assert abs(latency.xcorr_latency(ct, cv, mt, mv) - 40) < 15


def test_gain():
    ct, cv, mt, mv, mq = simulate(gain=0.3)
    assert abs(latency.plateau_gain(ct, cv, mt, mv) - 0.3) < 0.02


def test_gain_out_and_back():
    # full velocity_test profile: +plateau, pause, -plateau (gain used to come out as ~0)
    v, T, _ = latency.trapezoid_profile(0.05, 0.5, 1.0)
    ct = np.arange(0, 2 * T + 1.0, 0.02)
    cv = np.array([v(t) if t < T else (0.0 if t < T + 1.0 else -v(t - T - 1.0)) for t in ct])
    mt = np.arange(0, ct[-1], 0.002)
    mv = 0.8 * np.array([cv[np.searchsorted(ct, t, side='right') - 1] for t in mt])
    assert abs(latency.plateau_gain(ct, cv, mt, mv) - 0.8) < 0.02


def test_rate_stats():
    s = latency.rate_stats(np.arange(0, 1, 0.002))
    assert abs(s['hz'] - 500) < 1


def test_analyse_displacement():
    ct, cv, mt, mv, mq = simulate()
    r = latency.analyse(ct, cv, mt, mv, mq)
    assert abs(r['commanded_displacement_rad'] - 0.075) < 0.002
    assert abs(r['measured_displacement_rad'] - 0.075) < 0.003
