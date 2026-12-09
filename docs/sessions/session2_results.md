# Robot Session 2 results (2026-12-08 and 2026-12-09)

What the final robot session produced ([checklist](session2_checklist.md)), what went wrong
and what is still open. Raw data is in `bags/` (git-ignored). Pack it with
`python3 tools/export_session_data.py` to share it (see the [user guide](../user_guide.md#7-sharing-the-session-data)).
T2 log excerpts: [session2_t2_log.md](session2_t2_log.md).

## Headline

* **A full game was played on the robot (2026-12-09, 13:17–14:00).** 88 turns. The robot (blue)
  completed its 10 balls on turn 87; the human (red) on turn 88. All **44 robot moves succeeded
  on the first attempt**, 16 of them multi-hop jumps. Every human move was read by the camera
  (0 typed in). Once, after robot turn 65 (40 → 42), the check scan disagreed with the expected
  board in 2 holes and the operator fixed the board by hand.
  Log: `bags/games/game_20261209_131645.jsonl`.
* **Baseline pick-and-place is reliable.** 2026-12-09: 47 of 47 baseline moves ok (game and
  single moves), no grasp retries, every grasp held. 2026-12-08: the B5 trial sequence went
  **16 / 16**.
* **The MPC did not complete a segment on the robot.** Three attempts, all aborted safely
  before the grasp: first a 531 ms solve time (fixed: BLAS threading), then 15.7 / 32 ms
  solves with 4 missed deadlines (CPU load). See [MPC on the robot](#mpc-on-the-robot).

## Results by checklist block

| Block | Result |
|---|---|
| A1 build / tests | Builds clean (`cc_interfaces` included). `colcon test` failed before running any test: a pytest 9 in `~/.local` is incompatible with Humble's `launch_testing` plugin. Workaround: `PYTEST_ADDOPTS="-p no:launch_testing"` (or `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`). |
| A2 bring-up | All `check_system` checks PASS once T2 was sourced correctly (see Problems, 1). |
| A3 gripper | Socket control works. Live calibration `gripper_calibration.yaml` (2026-12-08 12:30): register 3 = 52 mm, 134 = 25 mm. |
| A4 registration | 2026-12-08 15:11 (old robot): 7 holes, **1.14 mm RMS** after correction. 2026-12-09 13:00: 7 holes, 4.26 mm RMS after correction (max 7.9 mm). Saved above the tool's 3 mm limit; the hole-hover check afterwards looked centred and the game ran on it. |
| B1–B3 single moves | Done on 2026-12-08 and 2026-12-09. Two grasp failures at hole 10 on 2026-12-08 (`no ball held after 2 grasp attempts`), none on 2026-12-09. |
| B5 trials | 16 / 16 ok (`bags/moves/sequence_20261208_141803.jsonl`). |
| C game | Full game, see Headline. A 3-robot-turn game on 2026-12-08 as well. |
| M MPC | 0 / 3 segments completed; see below. No MPC vs baseline trial data on the robot. |

Baseline segment metrics on 2026-12-09 (47 moves): max lateral deviation 0.11–0.22 mm and mean
final error about 0.1 mm per precision segment, about 4 s each. These come from the joint
states against the planned path, so they measure **tracking**, not where the ball really ends
up. A whole move takes about 42 s at the speeds used.

## MPC on the robot

| Time | Set-up | Solve mean / max | Misses | Outcome |
|---|---|---|---|---|
| 12-09 14:05 | default threading | 531.5 / 733.9 ms | 2 | robot speed scaling → 0 %, abort |
| 12-09 14:20 | `OPENBLAS_NUM_THREADS=1` (launch file) | 15.7 / 32.2 ms | 4 | abort: 4 missed deadlines (limit 3) |
| 12-09 14:27 | same, RViz off | not copied | 4 | abort: 4 missed deadlines |

The same code on the same PC in simulation (`ros2 run cc_mpc mpc_sim`): 33–65 / 175–288 ms with
default threading, **4.0–4.5 / 7–10 ms** with one thread. The difference between 4 ms in
simulation and 16 ms on the robot is CPU contention: the RealSense at 30 fps, MoveIt,
board_scan and the MPC node's own 500 Hz joint-state and 250 Hz command threads share the
cores (and the Python GIL inside the node).

Every abort behaved as designed: velocity ramped to zero, the arm went back to
`scaled_joint_trajectory_controller`, nothing was held, no collision. In the first attempt the
only command streamed was −0.60 rad/s on the base joint (the safety clamp), after one ~0.5 s
solve; the arm moved about 0.0001 rad before the stop.

To make it fit (offline first, in simulation): `solver.max_iter` 150 → ~60, a shorter horizon,
or a 25 Hz loop (`dt` 0.04), then retest the deadline on the lab PC with the full stack running.

## Problems found, and the fixes

1. **T2 nodes died with `PackageNotFoundError: No package metadata was found for cc-tools`**
   (and cc-motion, cc-mpc, ...). T2 had been sourced before the rebuild. Fix: source
   `install/setup.bash` in T2 again and relaunch. Symptom in `check_system`:
   `TF tool0 -> camera_link FAIL`.
2. **MPC solve time 531 ms** from multi-threaded BLAS. Fixed in `game.launch.py`
   (`mpc_controller` gets `OPENBLAS_NUM_THREADS=OMP_NUM_THREADS=MKL_NUM_THREADS=1`).
3. **A second robot (2026-12-08 evening) measured the board 3.5 % short.** Touching holes 0 and
   120 (647 mm apart) gave 625 mm three times, with the driver reporting `Calibration checked
   successfully`. On the original robot the same touches gave 645 mm. The fingertip was checked
   to be on the tool axis (0.7 mm after a 169° wrist turn), and the height above the wood was
   normal. Cause not found. The touch correction cannot absorb it (6.9 mm RMS left), so moves
   were not run on that robot. Data: `bags/session2/check_registration_20261208_19*.yaml`,
   `..._200636.yaml`.
4. **A hand-eye recalibration (2026-12-09 12:20) was rejected and reverted:** 10.8 px
   reprojection, 7.2 mm tag position spread, 2.2° rotation spread (Session 1: 1.65 px, 1.4 mm,
   1.5°), and an 18 mm shift of the camera. Likely the board or tag moved during capture, or
   the robot problem above. Samples kept in `bags/session1/handeye_samples_20261209_121445.yaml`.
5. **Touch correction runs were spoiled by the board moving.** Re-touching the same holes three
   minutes apart moved them 5–6 mm in one direction. Clamp or tape the board before
   `check_registration`. Also, a 3-hole run on holes 60, 64 and 56 (a straight line) once
   overwrote the correction with a fit that looked like 0.47 mm but was 5–9 mm off elsewhere;
   always use holes spread over the board.
6. **Gripper socket timed out** (`TimeoutError` in `gripper.py` `_cmd`) and the jaws stayed closed
   at the end of 2026-12-08. Recovery: the Robotiq toolbar on the pendant (Reset, Activate,
   Open), or `/reset_gripper` then `/toggle_gripper`. Never force the jaws by hand.
7. `ros2 run ... check_registration` gave "No executable found" when run under `cc_tools`; it is
   in `cc_registration`.
8. `check_system` writes to `bags/session1/` unless given `--session session2`.

## Still open

* MPC on the robot: retune for the lab PC's CPU budget (above), then run M1 / M2.
* The second robot's 3.5 % distance error (ask the lab staff; don't run moves there until it is
  explained).
* The live touch correction has a 4.26 mm RMS residual. Redo `check_registration --save` on a
  clamped board before the next session if moves near the board edges matter.
* `gripper.yaml` still lists `jaw_axis_in_tool0_deg` as unverified. The game ran without finger
  collisions at 0°, but A4b was not recorded; confirm it and clear the entry.
