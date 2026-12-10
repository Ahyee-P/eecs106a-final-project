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
  dt = 20 ms and N = 20 steps (a 0.4 s horizon). The discretisation is exact.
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
    is approximated by an inscribed octagon (8 rows per constrained step).
  * **Funnel:** above z_engage (ball top + 10 mm = 32 mm), the allowed radius grows by
    0.3 mm per mm of height. This links lateral error to height: a displaced arm has to
    re-centre before it is allowed lower. A trajectory follower cannot express this.
  * **Floor:** the fingertip must stay above min_tip (5.6 mm).
  * Slacks keep the QP feasible after a disturbance has already pushed the arm outside.
    Every step where a slack is active is counted and reported.
* **Move blocking** (since 2026-12-09, see [Making it fit](#making-it-fit-the-lab-pc-after-session-2)):
  the input is held constant over blocks of steps, `blocks: [1, 1, 2, 2, 2, 4, 4, 4]` (fine
  now, coarse at the end of the horizon; the horizon stays 20 steps / 0.4 s). The corridor,
  funnel, floor and velocity constraints are imposed at the 8 block ends (steps 1, 2, 4, 6, 8,
  12, 16, 20). For the velocity limit that is exact: with a piecewise-constant acceleration
  the velocity is linear within a block, so its extremes are at block ends. For the corridor
  the early, fine blocks are the ones that matter, since only u₀ is applied before the next
  solve. `blocks: []` gives the original unblocked problem.
* **QP:** the condensed problem has 6 × 8 = 48 inputs plus 2 × 8 slacks and 184 rows (was 120
  + 40 variables and 460 rows unblocked). Its matrices are assembled from Kronecker products
  of small constant matrices with the 3×6 Jacobians. It is solved by our own dense ADMM solver
  ([qp.py](../src/cc_mpc/cc_mpc/qp.py)), which uses OSQP's algorithm with:
  * row equilibration and adaptive ρ; the small reduced KKT matrix is inverted once per
    factorisation, so an iteration is a few matrix-vector products;
  * primal and dual warm starts shifted from the previous solution (one step, mapped onto
    the blocks), and a warm-up solve at the start state before the arm moves;
  * a wall-clock budget per solve (`solver.time_budget_ms`, 8 ms).

  The tests cross-check it against OSQP (relative error < 2e-3). We wrote our own because
  the lab container may not have OSQP, and the problem is small and dense.

## Real-time loop ([runner.py](../src/cc_mpc/cc_mpc/runner.py)) and safety ([safety.py](../src/cc_mpc/cc_mpc/safety.py))

* The MPC is solved at 50 Hz. Between solves the node streams the ramp v_k + (t − t_k)·u_k
  at 250 Hz on `/forward_velocity_controller/commands`.
* Every command passes the safety clamp first: |q̇| ≤ 0.6 rad/s and |q̈| ≤ 2.5 rad/s².
* **Abort conditions**, checked on the measured state at every step:
  * joint states older than 40 ms;
  * fingertip more than 1.5 mm outside the funnel or more than 1 mm below the floor;
  * tool tilt over 3°;
  * tracking error over 10 mm;
  * more than 3 failed solves;
  * missed deadlines (a step is late when it ends more than 1.5·dt after it was due): 3 in
    a row, more than 6 in one segment, or any single step more than 3·dt (60 ms) late;
  * segment time over 8 s.
* **Every exit** (done, abort, cancel or exception) does the same three things:
  1. ramps the command to zero at the acceleration limit;
  2. publishes zeros;
  3. switches back to `scaled_joint_trajectory_controller`. If the switch back fails, the
     node retries 3 times, then logs the exact `ros2 control` command to run.
* **Before switching controllers**, the node checks two things: the TCP is within 3 mm of
  the segment start, and the pendant speed slider is at 100 %. Velocity commands are
  scaled by the slider, so at a lower setting the arm would not follow the plan.
* **While a segment runs**, Python's garbage collector is paused and the GIL switch
  interval is raised to 20 ms (`node.gil_switch_interval_s`), so the loop is not forced off
  the GIL by the node's 500 Hz callback threads in the middle of a solve. This is a
  precaution: offline it made no measurable difference (below).
* **`/cc/mpc_benchmark`** (`std_srvs/Trigger`) runs the same timing loop for 5 s at the
  current pose **without moving the arm**: no controller switch, zero commands on
  `/cc/mpc_benchmark_cmd`. It reports solve mean / p99 / max, deadline misses and the worst
  lateness, and says `OK` or `TOO SLOW`. Run it before the first MPC move of a session.
* **Logs:** each segment writes `bags/mpc/<time>_<segment>_h<hole>.csv` (time, joints,
  commanded velocities). It is scored with `cc_tools.metrics`, the same scoring the
  baseline segments get.

## Simulation results (`ros2 run cc_mpc mpc_sim --out docs/figures`)

* **Plant model:** a 12 ms first-order velocity lag, a 2 ms delay and 2e-5 rad of joint
  noise. The "real" arm's kinematics are off by 0.4 mm from what the controllers believe.
* **Board:** Session 1 placement, hole 60, segment `DESCEND_TO_GRASP`.
* **Baseline:** the same Cartesian waypoints `cc_motion` sends to the JTC, using cubic
  Hermite interpolation with velocity feed-forward and position feedback.

| scenario | controller | max lateral (mm) | max lateral near the ball (mm) | funnel violations | final error (mm) | time (s) | solve mean / max (ms) |
|---|---|---|---|---|---|---|---|
| nominal | baseline | 0.46 | 0.46 | 0 | 0.46 | 2.37 | – |
| nominal | MPC | 0.46 | 0.46 | 0 | 0.44 | 2.38 | 1.1 / 2.7 |
| start 2.5 mm off | baseline | 2.08 | 0.46 | 0 | 0.46 | 2.37 | – |
| start 2.5 mm off | MPC | 2.08 | 0.46 | 0 | 0.44 | 2.38 | 0.9 / 2.0 |
| small bump | baseline | 0.46 | 0.46 | 0 | 0.46 | 2.37 | – |
| small bump | MPC | 0.59 | 0.46 | 0 | 0.44 | 2.38 | 1.0 / 2.5 |
| large bump at 36 mm | baseline | 2.64 | 0.46 | 0 | 0.46 | 2.37 | – |
| large bump at 36 mm | MPC | 3.02 | 1.01 | 0 | 0.44 | 2.38 | 1.2 / 4.2 |
| start 6 mm off | baseline | 5.81 | 0.46 | 0 | 0.46 | 2.37 | – |
| start 6 mm off | MPC | 5.81 | 0.46 | 0 | 0.44 | 2.38 | 1.6 / 3.6 |

With the move-blocked QP (2026-12-09), one BLAS thread. The unblocked QP gave the same
tracking (max lateral near the ball 1.05 mm instead of 1.01 on the large bump) at 5–7 / up to
21 ms per step.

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
* **Solve time:** about 1–1.6 ms on average, 4.2 ms at most (blocked QP, one BLAS thread;
  this laptop gives the same numbers as the lab PC did for the unblocked QP). See the next
  section for why that matters.

## The planned robot comparison (not yet run)

[session2_checklist.md](sessions/session2_checklist.md) step M runs the same out-and-back moves with
`--controller baseline` and `--controller mpc`. The MoveBall results and
`bags/moves/moves_<date>.jsonl` give the real comparison per segment:

* max lateral deviation and funnel violations;
* final error;
* peak acceleration and jerk;
* solve times, deadline misses and slack steps.

Only that data supports a claim about the MPC on the robot. The baseline half exists (Session 2,
47 moves); the MPC half does not, because no MPC segment completed (below).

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

The per-segment CSVs (`bags/mpc/20261209_*.csv`, in the session data zip) show the same
thing from the stream side: the 250 Hz command stream (4 ms) had median gaps of 4–10 ms and
gaps up to 33–46 ms, because the solve runs in the streaming thread.
Logs: [session2_t2_log.md](sessions/session2_t2_log.md).

## Making it fit the lab PC (after Session 2)

Done offline on 2026-12-09 (branch `feature/multiplayer-legality-mpc`); **not yet run on the
robot.** This laptop reproduces the lab PC's `mpc_sim` timing of the old code (4.5 / 7.6 ms
vs 4.0–4.5 / 7–10 ms single-threaded), so it serves as a proxy.

**Where the time went.** ADMM needed only ~20 iterations per step on average. The cost was
the fixed overhead of the numpy and scipy calls in each iteration (~30 µs, mostly argument
checks in `cho_solve`), the dense rebuild of a 160×160 cost and a 460×160 constraint matrix
every step, and ~0.8 ms of kinematics. Under load, every one of those Python-level calls has
to win the GIL from the node's callback threads.

**What changed:**

| change | effect |
|---|---|
| move blocking, 8 blocks (QP 64 × 184 instead of 160 × 460) | the main reduction; same tracking in all five scenarios. 6 blocks `[2,2,4,4,4,4]` was rejected: 12 funnel violations on the large bump |
| Kronecker-structured assembly | no dense rebuild; `blocks: [1]*20` reproduces the old controller to 1.5e-10 rad/s² over a closed-loop descent |
| explicit KKT inverse, leaner iteration, time budget | per-iteration overhead roughly halved; a solve cannot run away |
| `ur_kin.fk_jacobian` (one pass) | 0.10 ms instead of 0.74 ms |
| warm-up solve before the controller switch | the first, cold solve was the slowest one in every robot attempt |
| deadline policy | isolated late steps no longer add up to an abort; repeated or long ones still abort |
| GC paused, GIL switch interval 20 ms during a segment | precaution; no measurable effect offline |

**Step time (build + solve), mean / max:**

| set-up | old QP | new QP |
|---|---|---|
| `mpc_sim`, 5 scenarios, one BLAS thread | 4.4 / 16.7 ms | 1.2 / 5.7 ms |
| closed loop at 50 Hz with two Python threads doing 150 µs of work at 500 Hz (like the node's joint-state and TF callbacks), two runs | 6.8–8.2 / 15–25 ms | 2.2–3.4 / 6.4–7.6 ms |
| robot, Session 2 | 15.7 / 32.2 ms | not measured yet |

If the robot keeps the same ~3.5× slow-down relative to `mpc_sim`, the new step comes to
about 4 / 20 ms, inside the 30 ms deadline. That is an extrapolation, and the benchmark below
is there to check it.

**On the robot, in order:**

1. `ros2 launch cc_bringup game.launch.py` as usual (it already sets one BLAS thread).
2. `ros2 service call /cc/mpc_benchmark std_srvs/srv/Trigger {}` with the arm parked over the
   board: no motion. Expect `OK`, with a max solve well under 30 ms and no step 3 periods
   late. Repeat it once while a `cc scan` runs, to see the worst case.
3. Only then `cc move 64 60 --controller mpc` with the slider at 100 %. Watch the
   `solve x/y ms, n misses` line in T2.
4. If the benchmark says `TOO SLOW`, do not run the MPC on the arm. 25 Hz (`dt: 0.04`,
   `horizon: 10`, `blocks: [1, 1, 2, 2, 4]`, 60 ms deadline) was checked in `mpc_sim`: it is
   faster still (0.8 ms mean) and fine in four scenarios, but on the large bump it leaves the
   funnel at 32 steps (1.2 mm near the ball), so it would need retuning first. The next
   option is moving the loop into its own process (no shared GIL).

