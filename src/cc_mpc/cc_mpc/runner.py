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

Timing: the MPC is solved every dt (mpc.yaml; 33 Hz). Between solves the command is the ramp
v_k + (t - t_k) u_k (u = joint acceleration from the MPC), published at stream_rate_hz
(250 Hz), always through Safety.clamp. The solve runs in the same thread: while it runs
(~5 ms) the velocity controller holds the last command, which is the ramp value from <= 1
stream period ago. A solve that ends more than deadline_factor x dt after its scheduled time
counts as a deadline miss. Every exit (done, abort, cancel, exception) ramps the command to
zero at the acceleration limit and ends by publishing zeros.
The MPC state uses the COMMANDED velocity (smooth, what the plant tracks with ~10 ms lag)
and the measured joint positions.
"""

import numpy as np

from cc_mpc import safety as S

OK, NOT_AT_START, CANCELLED = 0, 1, 9
NODE_DEFAULTS = {'stream_rate_hz': 250.0, 'start_tolerance_m': 0.003, 'done_pos_tol_m': 0.0008,
                 'done_vel_tol_rad_s': 0.01, 'settle_s': 0.1}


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
                late = (t_after - next_ctrl) > saf.c['deadline_factor'] * dt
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
                                          mpc.z_floor, late)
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
