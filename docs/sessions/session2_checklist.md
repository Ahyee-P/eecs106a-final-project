# Robot Session 2 (the last one): from first build to a played game

> **Done 2026-12-08 / 09.** Results, problems and what is still open:
> [session2_results.md](session2_results.md); T2 log excerpts:
> [session2_t2_log.md](session2_t2_log.md). A full game was played (44 / 44 robot moves);
> the MPC did not complete a segment on the robot (solve time over budget).

Goal, in priority order. If time runs out, stop at the end of a block. Everything after it
is optional.

1. **A1–A4:** the stack builds and runs. The gripper is set up. The board pose is correct to
   about 1 mm (registration plus touch correction).
2. **B1–B3:** single `move_ball` moves work on the baseline controller.
3. **C:** a game (or part of one) is played against a human, with video.
4. **M:** MPC versus baseline trials on the robot, for the report.
5. **D:** data is copied off and config is committed.

Commands, terminals and directories: see [user_guide.md](../user_guide.md). Every new terminal
needs the two-line prefix (distrobox, `cd` to WS, `source install/setup.bash`).

**Safety:**

* One person holds the **pendant e-stop** whenever the arm can move.
* Set the speed slider to **30 %** for the first run of anything. Use 100 % only where a step
  says so.
* `ros2 run cc_motion cc stop` cancels everything in software. It does not replace the e-stop.

**Bring:** the board with inserts, about 25 balls (10 per colour plus spares), calipers, the
printed hole map ([board_hole_map.svg](../board_hole_map.svg)), tape or clamps for the board, and
a phone for video. No USB drive needed: `tools/export_session_data.py` makes a zip for email or
Google Drive (step D).

## A. Setup (target: 45 min)

| # | Step | Commands | Pass / record |
|---|---|---|---|
| A1 | **Build and test** | `git fetch && git checkout feature/final-session-prep && git pull && colcon build --symlink-install && source install/setup.bash`, then `colcon test --packages-select cc_board cc_tools cc_game cc_motion cc_mpc cc_perception cc_registration && colcon test-result --verbose` | Builds. This is the first build of `cc_interfaces` with the MoveBall, MpcSegment and ScanBoard interfaces, so note any build errors **exactly**. Tests pass. If `scipy` is missing for cc_mpc: `pip3 install --user scipy`. |
| A2 | **Bring-up** | T1: `ros2 run ur7e_utils enable_comms`. T2: `ros2 launch cc_bringup game.launch.py`. T3: `ros2 run cc_tools check_system` | All checks PASS. `ros2 control list_controllers` lists `forward_velocity_controller` (inactive is fine). If it is missing: `ros2 control load_controller --set-state inactive forward_velocity_controller`. T2 logs `move_ball ready. gripper: socket ...` (or `toggle`) and `mpc_controller ready`. |
| A3 | **Gripper** | `ros2 run cc_tools gripper status`. With the jaws EMPTY: `gripper calibrate`. Then `gripper open`, `gripper close` with a ball between the fingers, then `gripper width 30`. | `status` reports `activated`. Calibrate writes `gripper_calibration.yaml`. `close` on a ball reports `OBJ 2 (held)`. With calipers, check that the open width is 33.4 mm ± 0.5. **If the socket fails**, the toggle fallback works but there is no grasp check: start move_ball with `gripper:=toggle` (see [Troubleshooting](#if-something-goes-wrong)). |
| A4a | **Registration** | `ros2 run cc_tools go_to_pose scan_full` (add `--board-source placement` if there is no board TF yet), then `ros2 run cc_tools check_placement --lock` | Gets to PASS. Follow its "slide / rotate" instructions. |
| A4b | **Jaw direction** | `ros2 run cc_tools go_to_pose --hole 60` (hovers at 6 cm), then look from above | The jaws should open along a line of holes: 0°, 60° or 120° on the hex lattice. If they are 90° off that, set `jaw_axis_in_tool0_deg: 90` in `gripper.yaml` and restart T2. Remove the item from `unverified`. |
| A4c | **Touch correction** | Remove the balls from holes 60 64 56 0 120 10 110 (the board can stay otherwise empty). Close the gripper (`gripper close`). Then `ros2 run cc_registration check_registration --save` | For each hole: freedrive the closed fingertips into the divot, tool vertical, let go, Enter. Record the raw error (Session 1: 3–8 mm) and the **error after correction** (target rms < 1.5 mm). The command writes `registration_correction.yaml`. |
| A4d | **Verify** | `gripper open`, then `go_to_pose --hole 60 --height 0.020` (the lowest it allows, `min_hole_height_m` in motion.yaml; below 0.032 it warns: jaws open and along a row of holes), and the same for 0, 120, 10 and 110 | Look at the fingertips from two sides. The hole should be centred between them (within about 1 mm). If one direction is consistently off, redo A4c with more holes. |

**If the board is bumped later:** run `check_placement --lock` again. The touch correction
moves with the board, but after a big move, recheck one hole (A4d).

## B. Single moves, baseline (target: 40 min)

Put **one** ball in hole 60. Hole 64 must be empty. Set the slider to 30 %.

| # | Step | Commands | Pass / record |
|---|---|---|---|
| B1 | **Plan only** | `ros2 run cc_motion cc plan 60 64` | All segments planned. Note the printed duration. |
| B2 | **First move** | `ros2 run cc_motion cc move 60 64 --controller baseline`. Watch the descent, ready to stop. | The ball ends in 64 and the arm returns to `scan_full`. Record whether the grasp needed a retry, whether a finger touched a neighbour, and the result segments (max lateral, final error). Video it. |
| B3 | **Hard cases** | Fill all six neighbours of 60 and of 64 (layout `hard_cases`). Run `cc move 64 60` and `cc move 60 64` again at 30 %, then at 100 %. | No neighbour disturbed. If the fingers clip a neighbour, the A4c correction is not good enough; redo it before going on. |
| B4 | **Scan** | `ros2 run cc_motion cc scan` with a mixed layout | The printed board matches reality. Lighting differs from Session 1, so if more than one or two holes are wrong, use `play --no-perception` in C. Save the overlay from `bags/scans/`. |
| B5 | **Trials** | Balls in the `a` holes of [trials.yaml](../../src/cc_bringup/config/trials.yaml). `ros2 run cc_motion cc sequence src/cc_bringup/config/trials.yaml --controller baseline` | 16 moves. Record successes and failures. The results are in `bags/moves/`. |

## C. Game demo (target: 45 min, can overlap with M)

1. Set up the start layout: robot = blue in `tri_150` (near the robot), human = red in
   `tri_330` (far side). Use `ros2 run cc_tools layouts --show start --ids` for the holes.
2. Run `ros2 run cc_game play` (if the scan is unreliable: `play --no-perception`, and type
   human moves as `from to`).
3. Play at least 10 robot turns and video them. `q` stops safely. `play --resume` continues
   later from a fresh scan.
4. A full 2-player game is about 58 robot moves × about 30 s. To speed up once moves are
   reliable, raise `motion.yaml` → `move_ball.transit_speed_rad_s` to 1.0 and
   `vertical_speed_m_s` to 0.08, then restart T2.

## M. MPC on the robot (target: 30 min; slider at 100 %, the MPC refuses otherwise)

| # | Step | Commands | Pass / record |
|---|---|---|---|
| M1 | **One segment** | Ball in 60, hole 64 empty. `cc move 60 64 --controller mpc`. **E-stop in hand**: the first velocity streaming on a precision segment | The MPC segments report OK. In the T2 log: solve time mean and max (≤ 15 ms?), deadline misses (0?), slack steps. On any abort, the log has the reason. The arm always ends back on the trajectory controller (`ros2 control list_controllers`). |
| M2 | **Comparison** | `cc sequence src/cc_bringup/config/trials.yaml --controller mpc`, then the same with `--controller baseline` (if B5 was not run) | Per-segment metrics for both controllers, from `bags/moves/moves_<date>.jsonl`. This is the report's real comparison (see [mpc_design.md](../mpc_design.md)). |
| M3 | **Optional** | If M1 and M2 are clean, set `move_ball.controller` to `mpc` for all four segments and play part of the game on it | Video. |

Session 2: the solve time did not fit the 20 ms period on the lab PC (531 ms with default
threading, 16 / 32 ms after the launch file's one-thread fix; 4 missed deadlines → abort).
Before the next try, check the budget with `ros2 run cc_mpc mpc_sim` and retune offline (see
[session2_results.md](session2_results.md#mpc-on-the-robot)).

If the MPC misbehaves, do **not** debug it on the robot for more than 10 minutes. The
baseline is the demo controller. Record what happened: the CSVs in `bags/mpc/` and the T2 log.

## D. Wrap-up (last 15 min, do not skip)

1. Ctrl+C T2 and T1. Run `ros2 run ur7e_utils tuck` if needed.
2. Pack the data: `python3 tools/export_session_data.py` (in the ros2 container, so the scan
   overlays are shrunk). It writes `bags/exports/session_data_<time>.zip` with the moves,
   games, MPC logs, scans, check reports and a config snapshot, but not the raw `*.db3` bags.
   Email it (if under 25 MB) or upload it to the shared Google Drive. See
   [user_guide.md section 7](../user_guide.md#7-sharing-the-session-data).
3. Commit the config that changed: `git add src/cc_bringup/config && git commit -m "Session 2
   calibration: gripper, touch correction" && git push`. This includes
   `gripper_calibration.yaml`, `registration_correction.yaml` and `gripper.yaml`.

## If something goes wrong

| Symptom | Do |
|---|---|
| `move_ball` says "gripper unavailable" | `ros2 launch cc_bringup game.launch.py gripper:=toggle`. Check that the jaws are **open** before the first move: the toggle back-end assumes it. |
| A move fails mid-way holding a ball | The result says `robot_holding_ball`. Put the ball back by hand (`gripper open`), then run `cc stop` to clear the state. |
| A finger lands on a ball or a neighbour | Stop. Repeat A4c (more holes, tool exactly vertical), then A4d. |
| `NOT_REGISTERED`, or the board TF is old | Is `board_registration` running (it is in the launch)? Run `go_to_pose scan_full` then `check_placement --lock`. |
| MPC: `NOT_AT_START` / `speed scaling` | Set the slider to 100 %. move_ball has already run that segment on the baseline (fallback). |
| Arm stuck on `forward_velocity_controller` | `ros2 control switch_controllers --deactivate forward_velocity_controller --activate scaled_joint_trajectory_controller` |
| Perception wrong | `play --no-perception`. Save the scan for offline work. |
