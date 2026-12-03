"""Analysis of the single-joint velocity test (pure numpy).

Everything takes plain arrays, so the same code runs live and on a saved CSV.
"""

import numpy as np


def trapezoid_profile(v_max, t_ramp, t_hold):
    """Velocity profile v(t) for one trapezoid (ramp up, hold, ramp down)."""
    T = 2 * t_ramp + t_hold

    def v(t):
        if t <= 0 or t >= T:
            return 0.0
        if t < t_ramp:
            return v_max * t / t_ramp
        if t < t_ramp + t_hold:
            return v_max
        return v_max * (T - t) / t_ramp

    return v, T, v_max * (t_ramp + t_hold)


def rate_stats(stamps):
    t = np.sort(np.asarray(stamps, dtype=float))
    if len(t) < 3:
        return {'n': int(len(t)), 'hz': float('nan'), 'dt_std_ms': float('nan'),
                'dt_max_ms': float('nan')}
    dt = np.diff(t)
    return {
        'n': int(len(t)),
        'hz': float((len(t) - 1) / (t[-1] - t[0])),
        'dt_std_ms': float(dt.std() * 1000.0),
        'dt_max_ms': float(dt.max() * 1000.0),
    }


def _first_crossing(t, v, thr, sign):
    idx = np.nonzero(sign * np.asarray(v) >= thr)[0]
    return float(t[idx[0]]) if len(idx) else None


def threshold_latency(cmd_t, cmd_v, meas_t, meas_v, fractions=(0.1, 0.5)):
    """Delay between the command and the response crossing the same fraction of the peak."""
    cmd_t, cmd_v = np.asarray(cmd_t, float), np.asarray(cmd_v, float)
    meas_t, meas_v = np.asarray(meas_t, float), np.asarray(meas_v, float)
    peak = cmd_v[np.argmax(np.abs(cmd_v))]
    if abs(peak) < 1e-9:
        return {}
    s = np.sign(peak)
    out = {}
    for f in fractions:
        tc = _first_crossing(cmd_t, cmd_v, f * abs(peak), s)
        tm = _first_crossing(meas_t[meas_t >= (tc or 0.0)], meas_v[meas_t >= (tc or 0.0)],
                             f * abs(peak), s) if tc is not None else None
        out[f'{int(f * 100)}pct_ms'] = None if tm is None else (tm - tc) * 1000.0
    return out


def xcorr_latency(cmd_t, cmd_v, meas_t, meas_v, max_lag=0.5, dt=0.001):
    """Lag (ms) that best aligns measured velocity with the command (cross-correlation)."""
    cmd_t, cmd_v = np.asarray(cmd_t, float), np.asarray(cmd_v, float)
    meas_t, meas_v = np.asarray(meas_t, float), np.asarray(meas_v, float)
    t0, t1 = max(cmd_t[0], meas_t[0]), min(cmd_t[-1], meas_t[-1])
    if t1 - t0 < 2 * max_lag:
        return None
    grid = np.arange(t0, t1, dt)
    c = np.interp(grid, cmd_t, cmd_v)
    m = np.interp(grid, meas_t, meas_v)
    best, best_lag = -np.inf, 0
    for k in range(int(max_lag / dt) + 1):
        a, b = c[:len(c) - k], m[k:]
        a, b = a - a.mean(), b - b.mean()
        den = np.sqrt(np.dot(a, a) * np.dot(b, b))
        score = float(np.dot(a, b) / den) if den > 0 else -np.inf
        if score > best:
            best, best_lag = score, k
    return best_lag * dt * 1000.0


def plateau_gain(cmd_t, cmd_v, meas_t, meas_v, settle=0.2):
    """Measured / commanded velocity on the flat part of the trapezoid.

    ~1.0 means the velocity controller is not scaled by the pendant speed slider.
    """
    cmd_t, cmd_v = np.asarray(cmd_t, float), np.asarray(cmd_v, float)
    meas_t, meas_v = np.asarray(meas_t, float), np.asarray(meas_v, float)
    peak = np.max(np.abs(cmd_v))
    if peak < 1e-9:
        return None
    idx = np.flatnonzero(np.abs(np.abs(cmd_v) - peak) < 1e-6 * max(peak, 1.0))
    if len(idx) < 2:
        return None
    # Only the FIRST plateau: an out-and-back run has a +peak and a -peak plateau, and taking
    # the median over both (and the pause between) gives ~0.
    end = np.flatnonzero(np.diff(idx) > 1)
    idx = idx[:end[0] + 1] if len(end) else idx
    a, b = cmd_t[idx[0]] + settle, cmd_t[idx[-1]]
    sel = (meas_t >= a) & (meas_t <= b)
    if sel.sum() < 3:
        return None
    sign = np.sign(cmd_v[idx[0]])
    return float(np.median(meas_v[sel]) * sign / peak)


def _integrate(t, v):
    t, v = np.asarray(t, float), np.asarray(v, float)
    if len(t) < 2:
        return 0.0
    return float(np.sum(np.diff(t) * (v[1:] + v[:-1]) / 2.0))


def analyse(cmd_t, cmd_v, meas_t, meas_v, meas_q, js_stamps=None, js_recv=None):
    """Summary dict for the velocity test report."""
    res = {
        'threshold_latency': threshold_latency(cmd_t, cmd_v, meas_t, meas_v),
        'xcorr_latency_ms': xcorr_latency(cmd_t, cmd_v, meas_t, meas_v),
        'plateau_gain': plateau_gain(cmd_t, cmd_v, meas_t, meas_v),
        'commanded_displacement_rad': _integrate(cmd_t, cmd_v),
        'measured_displacement_rad': float(meas_q[-1] - meas_q[0]) if len(meas_q) > 1 else 0.0,
        'command_rate': rate_stats(cmd_t),
    }
    if js_stamps is not None:
        res['joint_states_rate'] = rate_stats(js_stamps)
    if js_stamps is not None and js_recv is not None and len(js_stamps):
        lag = (np.asarray(js_recv, float) - np.asarray(js_stamps, float)) * 1000.0
        res['joint_states_age_ms'] = {'mean': float(lag.mean()), 'max': float(lag.max()),
                                      'p95': float(np.percentile(lag, 95))}
    return res
