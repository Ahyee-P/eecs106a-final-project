"""Safety layer for velocity streaming, independent of the optimiser (pure numpy).

  * every command is clamped to the joint speed and acceleration limits (safety.yaml values,
    below the MPC's own limits are NOT assumed: the clamp is the last line);
  * a watchdog: if no new MPC solution arrives within `deadline_factor` x dt, or the joint
    states are older than `stale_joint_s`, the streamed command ramps to zero at the
    acceleration limit (never holds an old non-zero command);
  * abort checks on the MEASURED state each step: corridor exceeded by more than
    `corridor_tol_m`, fingertip below the floor by more than `floor_tol_m`, tool tilt over
    `max_tilt_deg`, tracking error over `max_tracking_m`, too many solver failures, segment
    time over `max_duration_s`;
  * deadlines (a step is late when it finishes more than deadline_factor x dt after it was
    due; meanwhile the velocity controller holds the last, ramped command): abort after
    `max_consecutive_deadline_misses` late steps in a row, after `max_deadline_misses` in one
    segment, or at once if one step is more than `max_lateness_periods` x dt late (that bounds
    the time without a fresh command). Session 2 aborted on the 4th isolated miss (limit 3 in
    total) with solves of ~16 ms; isolated misses are now tolerated, long or repeated ones
    are not.
Codes are the MpcSegment result codes.
"""

import numpy as np

SOLVER_FAILED, DEADLINE_MISSED, STALE_JOINT_STATES = 3, 4, 5
CONSTRAINT_VIOLATION, TRACKING_ERROR, TIMEOUT = 6, 7, 8

DEFAULTS = {'qd_max': 0.6, 'qdd_max': 2.5, 'deadline_factor': 1.5, 'stale_joint_s': 0.04,
            'corridor_tol_m': 0.0015, 'floor_tol_m': 0.001, 'max_tilt_deg': 3.0,
            'max_tracking_m': 0.010, 'max_solver_failures': 3, 'max_deadline_misses': 6,
            'max_consecutive_deadline_misses': 2, 'max_lateness_periods': 3.0,
            'max_duration_s': 8.0, 'max_residual': 1e-3}


class Safety:
    def __init__(self, cfg=None):
        c = dict(DEFAULTS)
        c.update(cfg or {})
        self.c = c
        self.qd_max = np.broadcast_to(np.asarray(c['qd_max'], float), (6,)).copy()
        self.qdd_max = np.broadcast_to(np.asarray(c['qdd_max'], float), (6,)).copy()
        self.solver_failures = 0
        self.deadline_misses = 0
        self.consecutive_misses = 0

    def clamp(self, v_cmd, v_prev, dt):
        """Clamp a velocity command to |v| <= qd_max and |dv/dt| <= qdd_max."""
        v = np.clip(np.asarray(v_cmd, float), -self.qd_max, self.qd_max)
        dv = np.clip(v - v_prev, -self.qdd_max * dt, self.qdd_max * dt)
        return v_prev + dv

    def ramp_to_zero(self, v_prev, dt):
        """One step of the stop profile (decelerate at qdd_max)."""
        step = self.qdd_max * dt
        return np.sign(v_prev) * np.maximum(np.abs(v_prev) - step, 0.0)

    def check(self, info, t_seg, joint_age_s, r_corridor, z_floor, solve_late,
              lateness_periods=0.0):
        """(ok, code, reason) for one control step. info: SegmentMPC.step info.

        r_corridor: the allowed radius at the current height (funnel included).
        lateness_periods: how late this step finished, in control periods (0 = on time)."""
        c = self.c
        if joint_age_s > c['stale_joint_s']:
            return False, STALE_JOINT_STATES, f'joint states {joint_age_s * 1000:.0f} ms old'
        if t_seg > c['max_duration_s']:
            return False, TIMEOUT, f'segment took more than {c["max_duration_s"]} s'
        if lateness_periods > c['max_lateness_periods']:
            return False, DEADLINE_MISSED, (f'one step finished {lateness_periods:.1f} control '
                                            f'periods late (limit {c["max_lateness_periods"]})')
        if solve_late:
            self.deadline_misses += 1
            self.consecutive_misses += 1
            if self.consecutive_misses > c['max_consecutive_deadline_misses']:
                return False, DEADLINE_MISSED, (f'{self.consecutive_misses} missed deadlines in '
                                                'a row')
            if self.deadline_misses > c['max_deadline_misses']:
                return False, DEADLINE_MISSED, f'{self.deadline_misses} missed deadlines'
        else:
            self.consecutive_misses = 0
        if not info['converged'] and max(info['r_prim'], info['r_dual']) > c['max_residual']:
            self.solver_failures += 1
            if self.solver_failures > c['max_solver_failures']:
                return False, SOLVER_FAILED, (f'QP not converged {self.solver_failures} times '
                                              f'(residual {info["r_prim"]:.1e})')
        if info['lateral'] > r_corridor + c['corridor_tol_m']:
            return False, CONSTRAINT_VIOLATION, (f'TCP {info["lateral"] * 1000:.1f} mm off the '
                                                 f'hole axis (corridor {r_corridor * 1000:.1f})')
        if info['p'][2] < z_floor - c['floor_tol_m']:
            return False, CONSTRAINT_VIOLATION, (f'fingertips {info["p"][2] * 1000:.1f} mm, '
                                                 f'below the floor {z_floor * 1000:.1f}')
        if info['tilt_deg'] > c['max_tilt_deg']:
            return False, CONSTRAINT_VIOLATION, f'tool tilted {info["tilt_deg"]:.1f} deg'
        err = float(np.linalg.norm(np.asarray(info['p']) - np.asarray(info['p_ref'])))
        if err > c['max_tracking_m']:
            return False, TRACKING_ERROR, f'tracking error {err * 1000:.1f} mm'
        return True, 0, ''
