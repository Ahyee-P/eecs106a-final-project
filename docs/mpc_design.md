# MPC for the precision segments

Package `cc_mpc`. Config: [mpc.yaml](../src/cc_bringup/config/mpc.yaml). Action:
`/cc/mpc_segment` (`cc_interfaces/action/MpcSegment`), called by `move_ball` when
`motion.yaml` → `move_ball.controller.<SEGMENT>` is `mpc` or a MoveBall goal sets `controller: 2`.

## What it controls

The MPC runs only the four short vertical segments above a hole, where the fingers are
between balls and millimetres matter:

| segment | from → to (fingertip height above the wood) |
|---|---|
| `DESCEND_TO_GRASP` | handoff 60 mm → grasp 7 mm, gripper open |
| `LIFT_OUT` | grasp → handoff, ball held |
| `DESCEND_TO_RELEASE` | handoff → release 9 mm, ball held |
| `RETREAT` | release → handoff, gripper open |

Everything else (transit, gripper, return) stays on the joint trajectory controller. If the
MPC refuses before the arm moves (not at the start, controller switch failed, board not
registered, speed slider below 100 %), `move_ball` runs that segment with the baseline
instead (`mpc_fallback_before_motion`). An abort mid-motion fails the move.

## Formulation ([mpc.py](../src/cc_mpc/cc_mpc/mpc.py))

* **Model:** joint double integrator. The state is x = [q, q̇] and the input is u = q̈, with
  dt = 30 ms and N = 13 steps (a 0.39 s horizon; until the 2026-12-13 retune 20 ms and 20 steps,
  see [Offline retune](#offline-retune-2026-12-13-on-the-lab-pc)). The discretisation is exact.
* **Task:** the fingertip position and the tool orientation in the **board frame**. They
  are linearised around the measured joints at every step: linear time-varying (LTV) MPC
  with the UR7e POE kinematics (`cc_tools.ur_kin`). The model correction C (real = C·model,
  from the measured tool0 pose at the segment start) is included.
* **Cost:**
  * fingertip tracking of a reference on the hole axis, which moves on a trapezoid at
    25 mm/s, the same speed as the baseline (lateral error weighted 4× more than vertical);
  * keeping the tool vertical and the jaw yaw fixed;
  * joint velocity, acceleration and acceleration-rate (smoothness) terms;
  * a terminal cost that brings the arm to rest at the goal.
* **Hard constraints:** |q̇| ≤ 0.5 rad/s and |q̈| ≤ 2 rad/s² on every joint.
* **Soft constraints (slacks, in mm):**
  * **Corridor:** the fingertip's xy must stay within r = 3 mm of the hole axis. The circle
    is approximated by an inscribed octagon (8 rows per step).
  * **Funnel:** above z_engage (ball top + 10 mm = 32 mm), the allowed radius grows by
    0.3 mm per mm of height. This links lateral error to height: a displaced arm has to
    re-centre before it is allowed lower. A trajectory follower cannot express this.
  * **Floor:** the fingertip must stay above min_tip (5.6 mm).
  * Slacks keep the QP feasible after a disturbance has already pushed the arm outside.
    Every step where a slack is active is counted and reported.
* **QP:** the condensed problem has 6N inputs plus 2N slacks. It is solved by our own dense
  ADMM solver ([qp.py](../src/cc_mpc/cc_mpc/qp.py)), which uses OSQP's algorithm with:
  * a Cholesky factorisation, row equilibration and adaptive ρ;
  * primal and dual warm starts shifted from the previous solution.

  The tests cross-check it against OSQP (relative error < 2e-3). We wrote our own because
  the lab container may not have OSQP, and the problem is small and dense.

## Real-time loop ([runner.py](../src/cc_mpc/cc_mpc/runner.py)) and safety ([safety.py](../src/cc_mpc/cc_mpc/safety.py))

* The MPC is solved every dt (33 Hz; 50 Hz before the retune). Between solves the node streams the ramp v_k + (t − t_k)·u_k
  at 250 Hz on `/forward_velocity_controller/commands`.
* Every command passes the safety clamp first: |q̇| ≤ 0.6 rad/s and |q̈| ≤ 2.5 rad/s².
* **Abort conditions**, checked on the measured state at every step:
  * joint states older than 40 ms;
  * fingertip more than 1.5 mm outside the funnel or more than 1 mm below the floor;
  * tool tilt over 3°;
  * tracking error over 10 mm;
  * more than 3 failed solves or more than 3 missed deadlines (a deadline is 1.5·dt);
  * segment time over 8 s.
* **Every exit** (done, abort, cancel or exception) does the same three things:
  1. ramps the command to zero at the acceleration limit;
  2. publishes zeros;
  3. switches back to `scaled_joint_trajectory_controller`. If the switch back fails, the
     node retries 3 times, then logs the exact `ros2 control` command to run.
* **Before switching controllers**, the node checks two things: the TCP is within 3 mm of
  the segment start, and the pendant speed slider is at 100 %. Velocity commands are
  scaled by the slider, so at a lower setting the arm would not follow the plan.
* **Logs:** each segment writes `bags/mpc/<time>_<segment>_h<hole>.csv` (time, joints,
  commanded velocities). It is scored with `cc_tools.metrics`, the same scoring the
  baseline segments get.

## Simulation results (`ros2 run cc_mpc mpc_sim --out docs/figures`)

These are the original results, with the pre-retune setting (dt 20 ms, N 20), solves taking no
simulated time, and the first five scenarios. The retune section below has the current setting,
the solve-latency model (`--load`) and the two push scenarios.

* **Plant model:** a 12 ms first-order velocity lag, a 2 ms delay and 2e-5 rad of joint
  noise. The "real" arm's kinematics are off by 0.4 mm from what the controllers believe.
* **Board:** Session 1 placement, hole 60, segment `DESCEND_TO_GRASP`.
* **Baseline:** the same Cartesian waypoints `cc_motion` sends to the JTC, using cubic
  Hermite interpolation with velocity feed-forward and position feedback.

| scenario | controller | max lateral (mm) | max lateral near the ball (mm) | funnel violations | final error (mm) | time (s) | solve mean / max (ms) |
|---|---|---|---|---|---|---|---|
| nominal | baseline | 0.46 | 0.46 | 0 | 0.46 | 2.37 | – |
| nominal | MPC | 0.47 | 0.46 | 0 | 0.44 | 2.38 | 6.5 / 12.1 |
| start 2.5 mm off | baseline | 2.08 | 0.46 | 0 | 0.46 | 2.37 | – |
| start 2.5 mm off | MPC | 2.08 | 0.46 | 0 | 0.44 | 2.38 | 5.1 / 8.3 |
| small bump | baseline | 0.46 | 0.46 | 0 | 0.46 | 2.37 | – |
| small bump | MPC | 0.59 | 0.46 | 0 | 0.44 | 2.38 | 5.2 / 9.7 |
| large bump at 36 mm | baseline | 2.64 | 0.46 | 0 | 0.46 | 2.37 | – |
| large bump at 36 mm | MPC | 3.01 | 1.05 | 0 | 0.44 | 2.38 | 6.8 / 17.3 |
| start 6 mm off | baseline | 5.81 | 0.46 | 0 | 0.46 | 2.37 | – |
| start 6 mm off | MPC | 5.81 | 0.46 | 0 | 0.44 | 2.38 | 6.3 / 21.2 |

![MPC vs baseline](figures/mpc_vs_baseline_sim.png)
![solve times](figures/mpc_solve_times_sim.png)

**Reading it:**

* **Accuracy:** in simulation the two controllers track equally well. The ~0.45 mm floor is
  the unknown model error, which neither controller can see; only the camera-based placement
  check corrects it. The MPC's final error is slightly smaller.
* **Funnel and slacks:** no scenario pushes the arm outside the funnel, so the slacks never
  activate. The value the MPC adds here is guarantees and reporting:
  * explicit limits;
  * the height-coupled funnel;
  * slack and constraint reporting;
  * an independent safety layer.

  It does not reduce the typical error.
* **Ringing:** after a large disturbance or start offset, the MPC overshoots and rings once
  (up to ~1 mm, inside the corridor). The baseline's stiff position loop does not. The
  cause is the unmodelled ~12 ms velocity-loop lag: the double integrator assumes the
  commanded velocity takes effect at once. Raising the smoothness weights did not help:
  du = 1 is too sluggish and aborts on the large bump. The fix is to add the lag as a
  first-order state (q̇_actual) to the model. That is not done; it would need the real lag
  identified on the robot first (Session 1 measured ~10 ms from command to motion).
* **Solve time:** about 5–7 ms on average on a laptop. Single steps reach 21 ms, over the
  20 ms period, because of OS jitter. The deadline is 1.5·dt (30 ms) and 3 misses are
  tolerated, so this is not an abort. On the lab PC, check `solve_time_max_ms` and
  `deadline_misses` in the results.

## The robot comparison

[session2_checklist.md](sessions/session2_checklist.md) step M runs the same out-and-back moves with
`--controller baseline` and `--controller mpc`; the MoveBall results in
`bags/moves/moves_<date>.jsonl` give the comparison per segment (lateral deviation and funnel
violations, final error, peak acceleration and jerk, solve times, deadline misses, slack steps),
scored the same way for both. Session 2 produced only the baseline half; Session 3 (2026-12-13)
ran both, see [Robot results (Session 3)](#robot-results-session-3-2026-12-13) below.

## Robot results (Session 2, 2026-12-09)

No MPC segment completed on the robot. All three attempts (`cc move 64 60 --controller mpc`)
aborted in `DESCEND_TO_GRASP`, safely: velocity ramped to zero and the arm went back to
`scaled_joint_trajectory_controller`.

| Set-up | Solve mean / max | Deadline misses | Abort reason |
|---|---|---|---|
| default threading | 531.5 / 733.9 ms | 2 | speed scaling dropped to 0 % (robot stopped) |
| one BLAS thread | 15.7 / 32.2 ms | 4 | 4 missed deadlines (limit 3) |
| one BLAS thread, RViz off | (not copied) | 4 | 4 missed deadlines |

The same code in `mpc_sim` on the lab PC: 33–65 / 175–288 ms with default threading,
**4.0–4.5 / 7–10 ms** single-threaded. Multi-threaded BLAS fought the other nodes for cores, so
`game.launch.py` now starts `mpc_controller` with `OPENBLAS_NUM_THREADS=1` (and the OpenMP / MKL
equivalents). The remaining factor of ~4 between simulation and robot is CPU contention from
the rest of the stack (camera, MoveIt, board_scan) and the node's own 500 Hz joint-state and
250 Hz command threads under the Python GIL.

Logs: [session2_t2_log.md](sessions/session2_t2_log.md), `bags/mpc/20261209_*.csv`.

## Offline retune (2026-12-13, on the lab PC)

**Latency model.** `mpc_sim --load F` makes each solve block the loop for F × its measured
time, as `runner.py` does (one thread: the last command is held while solving), and counts
deadline misses towards the safety abort. With the old setting (`dt` 0.02, N 20), `--load 4`
reproduces Session 2: 16–19 ms mean / 28–51 ms max, and "4 missed deadlines" aborts on a
nominal descent. So ×4 is the robot check.

**Sweep at `--load 4`:**

| setting | deadline | result |
|---|---|---|
| `dt` 0.02, N 20 (old) | 30 ms | 56 misses; most scenarios abort on deadlines |
| `solver.max_iter` 60 or 40 | 30 ms | still misses, plus "QP not converged" aborts: the solver usually needs ~20 iterations and the cap only cuts the hard steps it needs |
| `dt` 0.02, N 12 | 30 ms | 6 misses in 14 runs (worst step 39 ms): not enough margin |
| **`dt` 0.03, N 13 (now in mpc.yaml)** | 45 ms | **0 misses, 0 aborts at ×4 and ×6** (15 runs each); one tolerated miss in LIFT_OUT |
| `dt` 0.04, N 10 | 60 ms | the most timing margin, but the large bump near the balls leaves the corridor (4.4 mm, 35 violations) |

Where the time goes (one thread, no load): 4.6 ms per step, of which 1.85 ms is building the QP
(Jacobians, condensed matrices) and the rest ADMM. Cutting the horizon is what scales.

**Cost of `dt` 0.03 / N 13** (vs. the old setting at no load): the same nominal tracking on all four
segments (max lateral 0.47 mm, final error 0.43–0.46 mm). Under the large bump, the peak lateral error grows from
3.0 to 3.5 mm; near the balls in the descents it stays inside the corridor (1.15 mm), but
LIFT_OUT has 41 violation samples (was 5) and RETREAT 21 (was 0).

**Pushes among the balls** (new scenarios `push_into_corridor` / `push_past_abort`: 0.15 /
0.20 rad/s on the base joint for 0.1 s, fingertips ~10 mm below z_engage):

* The MPC deviates more than the baseline (4.0 vs 3.2 mm for the same push). Its prediction
  starts from the commanded joint velocity, not the measured one, so it cannot see the push's
  velocity, and its feedback is softer than the baseline's position loop.
* For the same reason the slacks stay at 0 while the measured TCP is outside the corridor: the
  QP always predicts it can get back inside. **Slack steps are not a measure of corridor
  violations**; use `corridor_violations` from `cc_tools.metrics` (scored on the measured joints).
* The MPC stops (safety abort, ~5 mm off the axis) where the baseline carries on at up to 4.4
  mm (7.3 mm for 0.3 rad/s). With the retuned `dt` both pushes abort; with the old one, the
  0.15 rad/s push did not.

## Robot results (Session 3, 2026-12-13)

Full record: [session3_results.md](sessions/session3_results.md). With the retuned `dt` 0.03 /
N 13 and 40 mm ping pong balls (config adapted for them):

* **40 of 40 MPC segments completed, no aborts**; all 27 moves of the day ok, every grasp held at
  the first attempt.
* **Real-time:** solve 12.3 ms mean, worst 46.8 ms against the 45 ms deadline; 3 missed deadlines
  in 40 segments (at most 1 per segment; 4 abort). Slack steps 0. About 5× the offline figure.
* **Against the baseline** (68 segments): no corridor violations for either, the same segment
  durations, and much smoother motion: peak jerk ~80 vs ~500–650 m/s³ on the descents and ~35 vs
  ~450–590 m/s³ on the lifts; peak acceleration on the lifts 0.5 vs 2 m/s².
* **Not a fair accuracy comparison yet:** `move_ball` corrects the kinematic model with the tool0
  pose at the move start and plans and scores the baseline with it; the MPC re-measures it above
  the hole. The two hole axes differ by 2–3 mm, so each MPC descent starts 2–3 mm off (as it
  measures it) and re-centres, ending 0.06–0.08 mm from its target, while the baseline reports
  0.1–0.2 mm against its own plan. Which one is right was not measured.
* **Fallbacks:** 20 of the 60 segments the MPC was asked to run went to the baseline: the start
  check found the arm 3.0–3.8 mm off the axis (once 5.2–8.2 mm; tolerance 3.0 mm), the same
  disagreement.

**What it shows:** on the robot the MPC delivers the planned descent with the same speed and
corridor compliance as the baseline and about an order of magnitude less jerk, inside its
real-time budget, with the safety layer never needing to act. It does not show better placement
accuracy. Open items (per-segment model correction, start tolerance, ball squeeze, timing
margin): [session3_results.md](sessions/session3_results.md#problems-and-open-items).

