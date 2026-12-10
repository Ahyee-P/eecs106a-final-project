"""The real-time loop for one MPC segment, independent of ROS (the node injects the I/O).

    runner = SegmentRunner(mpc, safety, io, node_cfg)
    code, message, log = runner.run()

io must provide:
    now()            monotonic time, s
    sleep_until(t)   wait until now() >= t
    state()          (q (6,), age_s): latest measured joint positions and their age
    publish(v)       send a joint velocity command (6,)
    cancelled()      True to stop (action cancel / safety stop)
    fault()          optional: None, or (code, message) to abort (e.g. speed scaling dropped)
    feedback(info)   optional, called after every MPC update

Timing: the MPC is solved every dt (50 Hz). Between solves the command is the ramp
v_k + (t - t_k) u_k (u = joint acceleration from the MPC), published at stream_rate_hz
(250 Hz), always through Safety.clamp. The solve runs in the same thread: while it runs
(~5 ms) the velocity controller holds the last command, which is the ramp value from <= 1
stream period ago. A solve that ends more than deadline_factor x dt after its scheduled time
counts as a deadline miss. Every exit (done, abort, cancel, exception) ramps the command to
zero at the acceleration limit and ends by publishing zeros.
The MPC state uses the COMMANDED velocity (smooth, what the plant tracks with ~10 ms lag)
and the measured joint positions.

While a segment runs, Python's garbage collector is paused (no collection pauses inside the
50 Hz loop) and the GIL switch interval is raised to `gil_switch_interval_s` (20 ms), so the
loop, the only CPU-bound thread in the node, is not forced to hand the GIL to the 500 Hz
joint-state / TF callback threads in the middle of a solve; they run while it sleeps. Both are
restored on exit.

benchmark(): the same timing loop without moving the arm (no controller switch, zero
velocities on a separate topic), to measure solve times and deadline misses on the lab PC with
the whole stack running before trusting the MPC with the arm (`/cc/mpc_benchmark`).
"""

import gc
import sys

import numpy as np

from cc_mpc import safety as S

OK, NOT_AT_START, CANCELLED = 0, 1, 9
NODE_DEFAULTS = {'stream_rate_hz': 250.0, 'start_tolerance_m': 0.003, 'done_pos_tol_m': 0.0008,
                 'done_vel_tol_rad_s': 0.01, 'settle_s': 0.1, 'gil_switch_interval_s': 0.02}


class realtime_section:
    """Context manager: GC paused, GIL switch interval raised (restored on exit)."""

    def __init__(self, switch_interval_s=0.02):
        self.si = switch_interval_s

    def __enter__(self):
        self.gc_was = gc.isenabled()
        self.si_was = sys.getswitchinterval()
        gc.collect()
        gc.disable()
        if self.si:
            sys.setswitchinterval(float(self.si))
        return self

    def __exit__(self, *exc):
        sys.setswitchinterval(self.si_was)
        if self.gc_was:
            gc.enable()
        return False


class SegmentRunner:
    def __init__(self, mpc, safety, io, node_cfg=None):
        self.mpc, self.safety, self.io = mpc, safety, io
        c = dict(NODE_DEFAULTS)
        c.update(node_cfg or {})
        self.c = c
        self.period = 1.0 / float(c['stream_rate_hz'])
        self.v_cmd = np.zeros(6)
        self.log = {'t': [], 'q': [], 'v_cmd': [], 'solve_ms': [], 'iters': [], 'lateral': [],
                    'z': [], 'slack': [], 'deadline_misses': 0, 'slack_active_steps': 0}

    # ------------------------------------------------------------------------------------
    def check_start(self, z0):
        """(ok, message): the TCP must be on the hole axis at the segment start height."""
        q, age = self.io.state()
        if q is None:
            return False, 'no joint states'
        p, _ = self.mpc.tcp_board(q)
        lat = self.mpc.lateral(p)
        dz = abs(p[2] - z0)
        tol = float(self.c['start_tolerance_m'])
        if lat > tol or dz > tol:
            return False, (f'TCP not at the segment start: {lat * 1000:.1f} mm off the hole '
                           f'axis, {dz * 1000:.1f} mm from the start height (tol '
                           f'{tol * 1000:.1f} mm)')
        return True, ''

    def run(self):
        """Run the segment. Returns (code, message, log). Never leaves a non-zero command."""
        with realtime_section(self.c.get('gil_switch_interval_s')):
            try:
                code, msg = self._loop()
            except Exception as e:  # noqa: BLE001 - always stop, then report
                code, msg = S.SOLVER_FAILED, f'exception in the MPC loop: {type(e).__name__}: {e}'
            self._stop()
        return code, msg, self.log

    # ------------------------------------------------------------------------------------
    def _loop(self):
        io, mpc, saf, dt = self.io, self.mpc, self.safety, self.mpc.dt
        t0 = io.now()
        t_last_pub = t0
        v_k, u_k, t_k = np.zeros(6), np.zeros(6), 0.0
        next_ctrl = 0.0
        tick = t0
        while True:
            if io.cancelled():
                return CANCELLED, 'cancelled'
            f = io.fault() if hasattr(io, 'fault') else None
            if f:
                return f
            q, age = io.state()
            t = io.now() - t0
            if age > saf.c['stale_joint_s']:
                return S.STALE_JOINT_STATES, f'joint states {age * 1000:.0f} ms old'
            self._record(t, q)
            if t >= next_ctrl - 1e-9:
                u, info = mpc.step(t, q, self.v_cmd)
                t_after = io.now() - t0
                lateness = (t_after - next_ctrl) / dt
                late = lateness > saf.c['deadline_factor']
                if late:
                    self.log['deadline_misses'] += 1
                self.log['solve_ms'].append(info['solve_ms'])
                self.log['iters'].append(info['iters'])
                self.log['lateral'].append(info['lateral'])
                self.log['z'].append(float(info['p'][2]))
                self.log['slack'].append(info['slack_max'])
                if info['slack_active']:
                    self.log['slack_active_steps'] += 1
                ok, code, why = saf.check(info, t, age, mpc.allowed_radius(info['p'][2]),
                                          mpc.z_floor, late, lateness)
                if getattr(io, 'feedback', None):
                    io.feedback(info)
                if not ok:
                    return code, why
                v_k, u_k, t_k = self.v_cmd.copy(), np.asarray(u, float), t
                next_ctrl += dt
                if next_ctrl < t_after:            # fell behind: resynchronise, don't burst
                    next_ctrl = t_after
                if mpc.done(t, q, self.v_cmd, self.c['done_pos_tol_m'],
                            self.c['done_vel_tol_rad_s']):
                    return OK, 'ok'
            now = io.now()
            t = now - t0
            step = max(now - t_last_pub, 1e-4)
            self.v_cmd = saf.clamp(v_k + (t - t_k) * u_k, self.v_cmd, step)
            io.publish(self.v_cmd)
            t_last_pub = now
            tick += self.period
            if tick < now:
                tick = now
            io.sleep_until(tick)

    def _record(self, t, q):
        self.log['t'].append(t)
        self.log['q'].append(np.asarray(q, float).copy())
        self.log['v_cmd'].append(self.v_cmd.copy())

    def _stop(self):
        """Ramp to zero at the acceleration limit, then publish zeros (twice)."""
        io = self.io
        try:
            t = io.now()
            for _ in range(int(2.0 / self.period)):        # at most 2 s of ramp
                if not np.any(self.v_cmd):
                    break
                self.v_cmd = self.safety.ramp_to_zero(self.v_cmd, self.period)
                io.publish(self.v_cmd)
                t += self.period
                io.sleep_until(t)
        finally:
            self.v_cmd = np.zeros(6)
            io.publish(self.v_cmd)
            io.publish(self.v_cmd)


def benchmark(mpc, io, duration_s=5.0, stream_rate_hz=250.0, deadline_factor=1.5,
              switch_interval_s=0.02):
    """Time the control loop without moving the arm. Returns a stats dict.

    Same schedule as SegmentRunner: an MPC step every dt from the measured joints (velocity 0:
    the arm is still) and io.publish(zeros) at stream_rate_hz in between, so the Python load is
    the real one. io.publish must NOT reach the robot's controller (the node publishes on a
    separate topic). Lateness is measured like the runner's deadline check.
    """
    period = 1.0 / float(stream_rate_hz)
    dt = mpc.dt
    solve, late, lat_max, gaps = [], 0, 0.0, []
    zeros = np.zeros(6)
    with realtime_section(switch_interval_s):
        q, _ = io.state()
        mpc.prime(q)
        t0 = io.now()
        next_ctrl, tick, last_pub = 0.0, t0, t0
        while io.now() - t0 < duration_s:
            t = io.now() - t0
            if t >= next_ctrl - 1e-9:
                q, _ = io.state()
                _, info = mpc.step(t, q, zeros)
                t_after = io.now() - t0
                lateness = (t_after - next_ctrl) / dt
                lat_max = max(lat_max, lateness)
                late += lateness > deadline_factor
                solve.append(info['solve_ms'])
                next_ctrl = max(next_ctrl + dt, t_after)
            now = io.now()
            io.publish(zeros)
            gaps.append(now - last_pub)
            last_pub = now
            tick = max(tick + period, now)
            io.sleep_until(tick)
    st = np.array(solve) if solve else np.zeros(1)
    return {'steps': len(solve), 'solve_mean_ms': float(st.mean()),
            'solve_p99_ms': float(np.percentile(st, 99)), 'solve_max_ms': float(st.max()),
            'deadline_misses': int(late), 'max_lateness_periods': float(lat_max),
            'stream_gap_max_ms': float(max(gaps[1:] or [0.0]) * 1e3),
            'deadline_ms': deadline_factor * dt * 1e3}


def benchmark_verdict(stats, safety_cfg=None):
    """(ok, one-line summary) for a benchmark against the safety layer's deadline limits."""
    c = dict(S.DEFAULTS)
    c.update(safety_cfg or {})
    # a segment is ~120 steps and may miss max_deadline_misses (6): ask for < 2 % here
    ok = (stats['deadline_misses'] <= 0.02 * stats['steps']
          and stats['max_lateness_periods'] <= c['max_lateness_periods'])
    msg = (f"{'OK' if ok else 'TOO SLOW'}: {stats['steps']} steps, solve mean "
           f"{stats['solve_mean_ms']:.1f} / p99 {stats['solve_p99_ms']:.1f} / max "
           f"{stats['solve_max_ms']:.1f} ms (deadline {stats['deadline_ms']:.0f} ms), "
           f"{stats['deadline_misses']} missed, worst {stats['max_lateness_periods']:.2f} "
           f"periods late, longest stream gap {stats['stream_gap_max_ms']:.1f} ms")
    return ok, msg
