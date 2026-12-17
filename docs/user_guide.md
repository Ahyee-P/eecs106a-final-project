# User guide: what to run, where, and why

This guide covers the whole stack: calibration tools, board registration, board-relative
motion, the robot nodes (`move_ball`, `board_scan`, `mpc_controller`), the `cc` test CLI and
the game (`play`). **The board is not in a fixed place**: it moves between sessions and may be
bumped during one, so every session starts with section 3a. How the system works:
[architecture.md](architecture.md). The two lab sessions (checklists, results, logs) are in
[sessions/](sessions/); [session2_checklist.md](sessions/session2_checklist.md) is the most
complete minute-by-minute run-through and a good template for a new session.

## 0. Conventions

* **WS** = `~/ros_workspaces/eecs106a-final-project`. The repo root is the colcon workspace.
* All robot-side commands run **inside the `ros2` distrobox** on the lab computer
  (`distrobox enter ros2`).
* **Every new terminal** needs the same two-line prefix before any `ros2` command:

  ```bash
  distrobox enter ros2
  cd ~/ros_workspaces/eecs106a-final-project && source install/setup.bash
  ```

  Run tools **from WS**. Tools that write calibration results write into
  `src/cc_bringup/config/` of this checkout (keeping a `.bak` of the previous file), so the
  results can be committed.
* "**Own terminal**" means the command keeps running: open a new tab (Ctrl+Shift+T) and leave
  it there. "**Tool terminal**" means it runs, prints and exits; reuse one tab for these.
* Stop things with **Ctrl+C**, never Ctrl+Z (Ctrl+Z leaves the process running).
* Recordings and reports go to `WS/bags/<session>/` (git-ignored, large). At the end of the
  session pack them with `python3 tools/export_session_data.py` (section 7) and put the zip on
  the shared drive.
* Use **`python3`** and **`pip3`**: the lab computer has no `python` command.

### Reference pictures

| File | Shows |
|---|---|
| [board_hole_map.svg](board_hole_map.svg) | Every hole id, viewed from above, with the `touch_board` holes and the tags (by number of dots) |
| [layouts/](layouts/) | One picture per ball layout (`start`, `hard_cases`, `mixed_1..3`), with the moves from the previous layout numbered |

Regenerate them with `python3 docs/make_figures.py` after changing the DXF, the board config or
`session_layouts.yaml`.

## 1. One-time setup (lab computer)

| Where | Command | Purpose |
|---|---|---|
| host terminal | `distrobox enter ros2` | Enter the course ROS 2 Humble container |
| container, `~/ros_workspaces` | `git clone git@github.com:Ahyee-P/eecs106a-final-project.git` | Get the repo (WS) |
| WS | `git fetch && git checkout main && git pull` | The latest code: `main` has everything (all feature branches are merged into it) |
| WS | `colcon build --symlink-install` | Build all packages (`prevLabs/` is ignored) |
| WS | `source install/setup.bash` | Make the packages visible in this shell |
| WS | `PYTEST_ADDOPTS="-p no:launch_testing" colcon test --packages-select cc_board cc_tools cc_registration cc_game cc_motion cc_mpc cc_perception && colcon test-result --verbose` | Unit tests (no robot needed). The `PYTEST_ADDOPTS` part works around a pytest 9 in `~/.local` that breaks Humble's `launch_testing` plugin (every package "fails" with `PluginValidationError` before running a test). |

Rebuild (`colcon build --symlink-install`) after adding or renaming files, or after changing
`setup.py` or `package.xml`. Edits to existing Python or YAML files need no rebuild thanks to
`--symlink-install`. Restart the affected node instead.

## 2. Offline work (any computer, no ROS needed)

Run from the **repo root**.

| Command | Purpose |
|---|---|
| `pip3 install --user ezdxf numpy pyyaml scipy pytest` | Python deps for the generator and tests (`ezdxf` is not in the lab container by default) |
| `cd src/cc_board && python3 -m cc_board.generate` | Regenerate `board_geometry.yaml` after editing the DXF or `tags.yaml`/`gripper.yaml`/`motion.yaml`/`board_physical.yaml` |
| `cd src/cc_board && python3 -m cc_board.generate --check` | Fail if `board_geometry.yaml` is stale |
| `python3 -m pytest src/<package>/test` | Pure-logic unit tests, one package per run (the `conftest.py` files clash in one run). No ROS needed: the ROS nodes' logic is tested with stand-ins. |
| `PYTHONPATH=src/cc_board:src/cc_tools:src/cc_game python3 -m cc_game.play --sim` | Play against the greedy robot in the terminal |
| `PYTHONPATH=src/cc_board:src/cc_tools:src/cc_game python3 -m cc_game.sim --games 200` | Robot-vs-robot games: termination and move statistics |
| `PYTHONPATH=src/cc_mpc:src/cc_motion:src/cc_tools:src/cc_board python3 -m cc_mpc.sim --out docs/figures` | MPC vs baseline closed-loop simulation; figures and table ([mpc_design.md](mpc_design.md)). `--load 4` models the solve latency seen on the robot (deadline check), `--set dt=0.03` overrides mpc.yaml, `--no-plots` skips matplotlib |
| `PYTHONPATH=src/cc_perception:src/cc_registration:src/cc_tools:src/cc_board python3 -m cc_perception.offline evaluate bags/session1_frames` | Perception accuracy on labelled frames (`calibrate` refits `perception_model.yaml`) |
| `PYTHONPATH=src/cc_registration:src/cc_tools:src/cc_board python3 -m cc_registration.evaluate bags/session1_frames` | Register the board in the frames from `extract_frames` and compare with the touch-off; writes `registration_eval/report.md` and overlays |
| `python3 docs/make_figures.py` | Regenerate the hole map and layout pictures |
| `PYTHONPATH=src/cc_tools:src/cc_board python3 -m cc_tools.layouts --show mixed_1 --ids` | Print a ball layout (Windows: use `;` instead of `:` in PYTHONPATH) |
| `PYTHONPATH=... python3 -m cc_tools.handeye --from-samples bags/session1/handeye_samples_<t>.yaml` | Recompute the hand-eye calibration from saved samples |

## 3. Robot session: terminals

| Terminal | Command | Kind | Purpose |
|---|---|---|---|
| T1 | `ros2 run ur7e_utils enable_comms` | own terminal, start first | Connects ROS to the UR7e (driver, controllers, `/joint_states`). Must stay running the whole session. |
| T2 | `ros2 launch cc_bringup game.launch.py` | own terminal | Everything: RealSense (depth aligned to colour), camera-mount TF, `board_registration`, MoveIt/RViz, and the robot nodes `board_scan`, `move_ball` and `mpc_controller`. Options: `gripper:=toggle`, `launch_mpc:=false`, `launch_rviz:=false`. `bringup.launch.py` is the same without the robot nodes (calibration work). **Restart it after the hand-eye calibration** so the new mount is published. |
| T3 | tools in section 4 | tool terminal | One-shot scripts |
| T4 | `ros2 run ur7e_utils freedrive` | own terminal, only while needed | Hand-guide the arm. **Ctrl+C it before** `velocity_test`, `go_to_pose` or any commanded motion. |
| T3 | `ros2 run cc_tools gripper open` / `close` / `status` | tool terminal, needs T1 | **Gripper with custom widths** (see the note below and section 4). Fallback if the Robotiq socket is not reachable: `ros2 service call /toggle_gripper std_srvs/srv/Trigger {}` (each call flips full open ↔ full closed; the state is not reported). |

Other lab utilities: `ros2 run ur7e_utils tuck` (safe tucked pose).

**Gripper (`cc_tools gripper`):** talks to the Robotiq URCap server on the UR controller
(TCP 63352), not to `/toggle_gripper`, so it can command a width, speed and force and read
the jaw position back. `open` goes to `states.open_width_m` in `gripper.yaml` (default: the
33.4 mm the grasp geometry assumes, not the full 50 mm). `close` aims at 18 mm, so on a ball
the jaws stop on the ball and squeeze with the low `force` setting (~37 N), and it prints
`BALL HELD` when the gripper detects an object. The robot IP comes from `/robot_description`
(or `--robot-ip`, `$CC_ROBOT_IP`). Run `gripper calibrate` once, with empty jaws and calipers.

**Toggle fallback tips:** check that the service exists with `ros2 service list | grep gripper`.
Keep fingers and balls clear of the jaws before every call: it is a toggle, so the gripper may
**close** when you expect it to open. `/reset_gripper` **also flips** the jaws (tested in
Session 1), so it is not a way to reach a known state. There is no width/force command and no
position feedback.

**Speed slider:** the pendant speed slider (times any safety scaling) **multiplies velocity
commands too**. Check it before `velocity_test` or anything that streams velocities:
`ros2 topic echo /speed_scaling_state_broadcaster/speed_scaling --once` should print `100.0`.
If the pendant slider is locked in remote control, set it with
`ros2 service call /io_and_status_controller/set_speed_slider ur_msgs/srv/SetSpeedSliderFraction "{speed_slider_fraction: 1.0}"`.

## 3a. Start of every session: where is the board?

1. Put the board on the table with a **star valley facing the robot**, centre about 0.5 m from
   the base (the taped Session 1 outline is a good start, but it does not have to match).
2. T1 and T2 running (`board_registration` is part of the launch).
3. Check the gripper: `ros2 run cc_tools gripper status` (should say `activated`).
4. `ros2 run cc_tools go_to_pose scan_full`: board-relative, so it uses the last board pose. If
   there is no board TF yet, freedrive to a view of all three tags first, or add
   `--board-source placement` (uses `board_placement.yaml`, the Session 1 touch-off).
5. `ros2 run cc_tools check_placement --lock`: re-registers and checks that every hole is
   reachable. If not, do what it says ("Slide it 4 cm straight away from the base", "Rotate it
   12 deg clockwise"), keep the arm still and press Enter, until it says PASS.
   Optional, to watch it: `ros2 run cc_tools placement_view` in another terminal and add
   `/cc/placement_view` (MarkerArray) in RViz. It re-checks twice a second, so you can see the
   holes turn green while you slide the board (registration must not be locked yet).
6. Once per session (or after a new hand-eye calibration):
   `ros2 run cc_registration check_registration --save`. **Clamp or tape the board first**
   (an unclamped board moved 5–6 mm during touching in Session 2). Touch 7 empty holes spread
   over the board (the default set; never only holes on one line) with the closed fingertips; it fits the camera-to-robot error (Session 1: 3–8 mm) and writes
   `registration_correction.yaml`, which every motion tool applies on top of the live
   registration. Check it with `go_to_pose --hole 60 --height 0.035`: the hole should sit
   centred between the open fingertips.
7. Now `go_to_pose <name>` / `--hole N`, `cc move` and the game work relative to the board.
   `move_ball` (so `cc move` and the game) re-registers at the start of **every move**, so a
   board bumped between moves is followed; it must not move *during* a move. Before
   `go_to_pose` after a bump, repeat step 5. The touch correction is in the board frame, so it
   moves with the board.

## 4. Tools (`cc_tools`; run in T3 from WS)

| Command | Moves robot? | Purpose / output |
|---|---|---|
| `ros2 run cc_tools check_system` | no | PASS/WARN/FAIL for topic rates, TF chain, controllers, colour intrinsics, aligned depth and gripper services. Saves `bags/session1/check_system_<t>.yaml`. Run after every (re)launch. |
| `ros2 run cc_tools velocity_test --dry-run` | no | Checks that the velocity controller is loaded and the arm is still, and prints the motion plan |
| `ros2 run cc_tools velocity_test --joint wrist_3_joint --vel 0.05 --label slider=100` | **yes**, one joint about 4° and back | Switches to `forward_velocity_controller`, streams a velocity trapezoid at 50 Hz, then switches back. Reports switch time, `/joint_states` rate and age, command→motion latency, and measured/commanded gain (≈ speed scaling / 100). Saves `.csv` and `.yaml`. Asks you to type `go`. |
| `ros2 run cc_tools identify_tags` | no | Finds the tags' ArUco dictionary and ids, and estimates their side length from depth. Copy the values into `tags.yaml` by hand. |
| `ros2 run cc_tools handeye_calibrate` | no (you freedrive) | Eye-in-hand calibration on the slot-1 board tag. Enter = capture, `u` = undo, `c` = compute, `q` = quit. Saves samples continuously, and writes `camera_extrinsics.yaml` only when you confirm. |
| `ros2 run cc_tools check_placement [--lock]` | no | **Run at the start of every session and whenever the board moves** (from `scan_full`, with `board_registration` running). Re-registers the board, then checks that every hole is reachable: inside the 0.25–0.89 m band from the base, and an IK solution with the tool down at grasp and transit height. If not, it prints one instruction ("Slide it 4 cm straight away from the base", "Rotate it 12 deg clockwise", …) and checks again when you press Enter. Design: [placement_check.md](placement_check.md). |
| `ros2 run cc_tools placement_view [--board-source placement] [--center-band] [--no-ik]` | no | RViz view of the same check, live (2 Hz): the 0.25–0.89 m reach ring at wood height, every hole green (OK) / red (outside the ring) / orange (no IK solution), and check_placement's message over the board. Add `/cc/placement_view` (MarkerArray) in RViz; also publishes `/cc/placement_ok` (Bool). Uses `reach.check`, so the words match check_placement; the IK part re-runs only when the board moved > 2 mm / 0.5°. Follows a moved board only while the registration is not locked. Never moves the robot. |
| `ros2 run cc_tools capture_pose <name> --note "..."` | no | Saves the pose **relative to the board** (tool0 in the board frame, from the live registration TF) to `named_poses.yaml`. Use `--frame base` for a pose that should ignore the board (e.g. a stow pose). |
| `ros2 run cc_tools go_to_pose <name>` / `--hole N [--height 0.06]` / `--list` | **yes**, joint move | Moves to a saved pose **wherever the board is now**, or hovers the fingertips over hole N (tool down, jaws on a lattice direction). Defaults: 0.8 rad/s peak, 1.5 rad/s², about 1–2 s per move (`motion.yaml` `go_to_pose`; `--speed` up to 1.5). Before moving it checks the placement (refuses `--hole` if that fails), that the straight joint path keeps the fingertips ≥ 4 cm and the wrist ≥ 8 cm above the board plane, and that no joint turns more than 150°. Press Enter to go (`--yes` skips the prompt, `--dry-run` only plans). Uses the board TF from `board_registration`; `--board-source placement` uses `board_placement.yaml` instead (only valid if the board has not moved). **Nothing else is collision-checked.** |
| `ros2 run cc_tools gripper open` / `close` / `width 30` / `status` / `calibrate` | gripper only | Custom open/closed widths, speed and force (see the gripper note in section 3). `close` reports whether a ball is held. |
| `ros2 run cc_tools touch_board [--holes 60 64 56 0 120]` | no (you freedrive) | Touch the closed fingertips onto each (empty) hole to measure the board placement; where the holes are: [board_hole_map.svg](board_hole_map.svg). Letting the tips settle into the divot is fine: the cone centres them (x/y exact), and z comes out ~1 mm low. Keep the tool vertical (it prints the tilt). Writes `board_placement.yaml` and prints the reach range. Measure `flange_to_tip_m` first. |
| `ros2 run cc_registration board_registration` | no | Publishes TF `base_link -> board` (10 Hz) and `/cc/registration_status`. Registers only while the arm is still. The board tilt is not taken from the tags (~2° off at 0.8 m) but from a measured normal: `registration.yaml` → `level_reference: table` (the touched board plane, Session 2) or `depth` (the aligned-depth plane, needs aligned depth on). Lock a pose with `ros2 service call /cc/register_board cc_interfaces/srv/RegisterBoard "{num_frames: 20, lock: true}"` from `scan_full`. |
| `ros2 run cc_registration check_registration [--holes ...] [--save]` | no (you freedrive) | After locking: touch holes with the closed fingertips; prints the horizontal error vs the capture radius and the height error, and (≥ 3 holes) the board-frame correction and the error left after it. `--save` writes `registration_correction.yaml` (applied by all motion tools; `enabled: false` turns it off). Writes `check_registration_<t>.yaml`. |
| `ros2 run cc_tools layouts --list` / `--show NAME [--ids]` / `--moves NAME` | no | Ball layouts for labelled recordings, and the moves to get from one layout to the next. Pictures: [layouts/](layouts/) |
| `ros2 run cc_tools record_bag --layout NAME --pose POSE [--duration 3] [--notes "..."]` | no | Short bag (colour, aligned depth, camera_info, TF, joint_states) plus `<name>.meta.yaml` with per-hole ground-truth labels. Hold the arm still. The labels come from the layout **name**, so the board must match it exactly; `--notes` does not change the labels. Restart T2 after a new hand-eye calibration **before** recording, because the camera mount in the bag comes from T2. |

## 4a. Robot nodes and the game (need `game.launch.py` in T2)

| Command | Moves robot? | Purpose / output |
|---|---|---|
| `ros2 run cc_motion cc plan 60 64` | no | Plans a ball move from hole 60 to 64 against the live board pose and prints the segments and duration |
| `ros2 run cc_motion cc move 60 64 [--controller baseline\|mpc] [--verify]` | **yes** | One pick-and-place (MoveBall). Prints stages and per-segment metrics. Logged to `bags/moves/moves_<date>.jsonl`. |
| `ros2 run cc_motion cc sequence src/cc_bringup/config/trials.yaml [--controller ...] [--repeat N]` | **yes** | Repeated trials (out-and-back pairs: the board ends as it started). `trials_pingpong.yaml`: the 6-pair set for 40 mm ping pong balls with empty neighbours (needs the ping pong config, see [session3_results.md](sessions/session3_results.md#set-up)) |
| `ros2 run cc_motion cc pose scan_full` / `cc scan` / `cc stop` | yes / no / stops | Named pose via move_ball; scan the board and print it; safety stop (cancels everything and clears the "holding" state) |
| `ros2 run cc_game play [--players N] [--humans red green\|none] [--no-perception] [--resume]` | **yes** | The game. At start it asks for the **total number of players (2, 3, 4 or 6)**, lists the colours in that game and asks **which colours are human-controlled** (one or more, or `none` = the robot plays every colour; the rest are robot-controlled). It then prints the number of players and the human- and robot-controlled colours, and starts only when you type **`go`** (`back` = choose again). The flags skip the questions, not the `go`. Each colour starts in its own star point; black only with 6 players. On a human turn, either move a ball by hand and press Enter (the robot scans and works out the move), or type `from to` and **the robot makes the move**. An **illegal move** is reported with the reason; then put the ball back and move again, type **`undo`** (the robot puts the ball back), type a legal `from to` (the robot puts the ball back and makes it), or type `force` to let it stand (logged as forced). **Other violations** are caught too: another player's ball moved (out of turn), a fixed obstacle moved, more than one ball moved, a ball added or taken off, the board touched during the robot's move. Put the board right, or type `undo` (the robot moves balls back; you add or remove balls when it asks). In the browser UI these are buttons (*Robot puts it back*). Balls of colours nobody plays are fixed obstacles: the robot never lands on them, single-scan flicker on them is ignored, and a move of one (seen in two scans) is a violation; `ignore` dismisses it as a camera error. `--no-perception`: type every move, then say whether the robot makes it. `q` stops safely. Logged to `bags/games/`. Rules and seating: [architecture §7b](architecture.md#7b-the-game-cc_game). |
| `ros2 run cc_game play --ui [--port 8080] [--host 0.0.0.0] [--no-perception] [--controller ...]` | **yes** | The same game in a **browser page**: open `http://localhost:8080` on the lab PC. Set-up by buttons (number of players, robot / human per colour, Start game). A **live colour map of the board** shows every ball, the last move (orange arrow), the robot's move in progress (purple) and holes where the last scan could not read the ball (dashed) or disagrees with the game (red ring; a dot shows the colour the camera sees). On a human turn: move a ball by hand and press **I moved a ball: scan**, or click one of your balls (green dots = its legal holes) and then a hole, and the robot makes the move. Illegal moves show the reason and three choices: **I fixed it: scan again**, **Robot puts it back** (the robot undoes the move) and **Force this move**. Other violations (another player's ball or a fixed obstacle moved, several balls moved, a ball added or taken off, the board touched during the robot's move) are shown the same way with **Robot puts it back**; for an obstacle also **Camera is wrong: ignore**. Robot failures and board mismatches get buttons (Retry, Robot puts it back, Accept the scan, ...). **Hint** draws the greedy player's best move. **Stop game** = `q` (at the next question or turn; a running move finishes, the pendant stays the emergency stop); then **Resume this game** (fresh scan) or **New game**. The terminal keeps the log. `--host 0.0.0.0` lets a laptop on the same network open it (no login: only on a trusted network). Try it without the robot: `ros2 run cc_game play --sim --ui`. |
| `python tools/play_sim.py [--port 8081] [--sim-delay 0.2] [--terminal]` | no | **A full simulated game on any computer** (Windows, macOS, Linux): no ROS 2, no robot, no build. Needs Python 3.8+ with numpy and PyYAML (`pip install numpy pyyaml`). Opens the browser UI with a simulated robot and camera; there is no physical board, so every human move is clicked on the map. `--terminal` plays in the terminal instead. |
| `ros2 run cc_mpc mpc_controller` | via move_ball | The MPC action server (started by `game.launch.py`). Needs the speed slider at 100 %. Per-segment CSVs in `bags/mpc/`. Design and limits: [mpc_design.md](mpc_design.md). |

Which controller runs the precision segments (the last 6 cm above a hole) is set per segment
in `motion.yaml` → `move_ball.controller` (`baseline` or `mpc`); `--controller` overrides it
for one command. If the MPC cannot start (slider, start pose, controller switch), move_ball
runs that segment on the baseline instead.

## 5. After calibrating: config files to commit

| File | Written by | Then |
|---|---|---|
| `tags.yaml` | you (from `identify_tags` + ruler) | Clear its `unverified:` entries, then `python3 -m cc_board.generate` |
| `gripper.yaml` | you (calipers/ruler) | Same as above; `r_corridor` and heights are recomputed. The `states:` block (open/closed width, speed, force) and `jaw_axis_in_tool0_deg` need no regeneration |
| `motion.yaml` `go_to_pose:` | you | Speed, acceleration and path-check limits for `go_to_pose`; no regeneration |
| `placement.yaml` | you (from `tools/placement_analysis`) | Reach band for the placement check |
| `board_physical.yaml` | you (wood thickness, insert) | Same as above |
| `camera_extrinsics.yaml` | `handeye_calibrate` | Restart T2 |
| `named_poses.yaml` | `capture_pose` | none (poses are board-relative, so moving the board does not invalidate them) |
| `gripper_calibration.yaml` | `gripper calibrate` | none |
| `board_placement.yaml` | `touch_board` | Tape the board outline on the table |
| `registration_correction.yaml` | `check_registration --save` | none (applied from the next motion command) |
| `perception_model.yaml` | `perception_offline calibrate` | Restart `board_scan` |

```bash
cd ~/ros_workspaces/eecs106a-final-project
git add src/cc_bringup/config && git commit -m "Session calibration results" && git push
```

## 6. Troubleshooting

* **No `/joint_states` / controllers FAIL**: T1 (`enable_comms`) is not running, or the
  pendant program is not in remote control. Restart T1.
* **`TF tool0 -> camera_link` FAIL**: T2's `camera_tf` is still waiting for the RealSense
  TF, or it crashed. Look in the T2 log for `published static tool0 -> camera_link`. If the
  camera is not plugged in: `rs-enumerate-devices`. If the log has `process has died`, see the
  next item.
* **T2: `PackageNotFoundError: No package metadata was found for cc-tools`** (or cc-motion,
  cc-mpc, cc-registration, cc-perception), and those nodes die at start-up: T2's shell was
  sourced before the last build. Ctrl+C, `source install/setup.bash` (from WS) and relaunch.
  `echo $PYTHONPATH | tr ':' '\n' | grep /build/` should list the `build/cc_*` folders.
* **`ros2 run`: "No executable found"**: wrong package. `check_registration` and
  `board_registration` are in `cc_registration`, not `cc_tools`. Tab-complete
  `ros2 run <package> ` to see what a package has.
* **`check_system` saved to `bags/session1/`**: that is its default; add `--session session2`.
* **`velocity_test` says the arm is moving**: Ctrl+C freedrive (T4) and wait for the arm to
  settle.
* **`velocity_test` printed `FAILED TO SWITCH BACK`**: run the printed
  `ros2 control switch_controllers ...` command before doing anything else.
* **A tool can't find the repo**: `cd` into WS, or `export CC_WS=~/ros_workspaces/eecs106a-final-project`.
* **`velocity_test` aborts with `tracking error -0.05 rad`** and the gain is well below 1: the
  speed scaling is not 100 % (see "Speed slider" in section 3).
* **A bag folder has a `.db3` but no `metadata.yaml`** (recorder stopped uncleanly):
  `ros2 bag reindex bags/<session>/<bag folder>`, then check it with `ros2 bag info`.
* **`ModuleNotFoundError: ezdxf`** when regenerating: `pip3 install --user ezdxf`.
* **`check_placement` keeps failing after moving the board**: the registration is locked or
  stale. It re-registers every round, so make sure all three tags are in view and the arm is
  still; `registration FAILED: ... tilted` means the fit is bad (glare, a tag covered).
* **`go_to_pose`: `no TF base_link->board`**: `board_registration` is not running, or has not
  seen the tags yet. Freedrive to a view of the tags, or use `--board-source placement`.
* **`go_to_pose`: `refusing: joint move of N deg`**: the target is a wrist (or other) turn of more
  than 150° away, typically `scan_23` / `scan_2` (captured with wrist_3 rotated). Go through
  `scan_full` first, or raise `max_joint_delta_deg` in `motion.yaml`.
* **`go_to_pose`: `the joint path dips too close`** even via 12 cm: go to `scan_full` first.
* **`go_to_pose` stops `N mm from target`** with N > 5: the model correction assumes the robot
  near the captured pose; recapture the pose, or check that the registration is right.
* **`gripper`: `cannot reach the Robotiq URCap server`**: the URCap is not running on the
  pendant, the IP is wrong (`--robot-ip`), or the port is blocked. Use `gripper toggle`
  (full open/close) meanwhile. **`not activated`**: activate from the pendant, or
  `gripper activate` with clear jaws (it opens and closes fully).
* **`move_ball`: `gripper unavailable`**: restart T2 with `gripper:=toggle` (open the jaws
  first: the toggle back-end assumes they start open, `move_ball.toggle_initial_state`).
* **A move failed holding a ball** (`robot_holding_ball: true`): take the ball by hand
  (`gripper open`), then `cc stop` to clear the state.
* **MPC: `NOT_AT_START` / speed scaling**: slider to 100 %; that segment already ran on the
  baseline. `TCP not at the segment start: 3.1 mm off the hole axis`: the planner's and the MPC's
  model corrections disagree by 2–3 mm (Session 3); `mpc.yaml` `node.start_tolerance_m` 0.005
  stops most of the fallbacks (Session 3 also saw 8.2 mm once). `enable_comms` sets the slider to 20 % every time T1 starts.
* **MPC: `N missed deadlines`, or `solve` in the hundreds of ms in the T2 log**: the solve does
  not fit in the control period. `game.launch.py` already gives `mpc_controller` one BLAS thread
  (without it: 531 ms on the lab PC). Check the budget offline with `ros2 run cc_mpc mpc_sim`
  (single-threaded it should print ~4–5 ms; `--load 4` emulates the robot). The period is now
  30 ms (deadline 45 ms): 12.3 ms mean, 3 misses in 40 segments in Session 3. If misses grow,
  try `dt: 0.04`, `horizon: 10`; see [session3_results.md](sessions/session3_results.md).
* **`gripper`: `TimeoutError` in `_cmd`**: the URCap server accepted the connection but does not
  answer. Use the pendant's Robotiq toolbar (Reset, Activate), or
  `ros2 service call /reset_gripper std_srvs/srv/Trigger {}`; then retry. Never force the jaws
  open by hand. **Arm left on `forward_velocity_controller`**: `ros2 control switch_controllers
  --deactivate forward_velocity_controller --activate scaled_joint_trajectory_controller`.
* **Fingers land off-centre over a hole**: redo `check_registration --save` (section 3a step 6).
* **`check_registration`: every hole says BAD**: normal. Each hole is compared with the raw
  camera registration (Session 2: 10–30 mm). What counts is the last line, `horizontal error
  after it: rms ...` (aim for < 1.5 mm).
* **`check_registration`: the RMS after the correction stays at 4–8 mm**: usually the board
  moves while you touch (clamp it; re-touching a hole should repeat within ~1 mm). Use all 7
  holes; never fit only holes on one line (60, 64, 56). If it still fails on a robot other than
  the usual one, compare the base-frame tip positions of holes 0 and 120 in the saved yaml: they
  should be ~645 mm apart (the board says 647). Session 2's second robot gave 625 mm.
* **Python acts oddly in the container** (wrong packages, import errors from a venv): a
  `lab6/.venv` may still be active; run `deactivate`. `~/.local` must keep **numpy 1.26.x**:
  numpy 2.x breaks `cv2` / `cv_bridge`.
* **`colcon test` fails every package with `PluginValidationError`** before running a test:
  the pytest 9 in `~/.local` clashes with Humble's `launch_testing` plugin. Prefix the command
  with `PYTEST_ADDOPTS="-p no:launch_testing"` (or `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`).
* **`git push` asks for a password**: the lab checkout's `origin` is HTTPS with no
  credentials. Push over SSH:
  `git remote set-url origin git@github.com:Ahyee-P/eecs106a-final-project.git`.
* **Distances look wrong on a different UR7e**: Session 2's
  second robot measured holes 0 ↔ 120 at 625 mm (the board says 647) with its calibration
  check passing; the cause was not found. Check that distance (see the `check_registration`
  item above) before running moves on a robot other than the usual one, and ask the lab staff.
* `<file>.bak` files next to the config are the tools' automatic backups of the previous
  version. They are git-ignored; delete them once the new values are committed.
* **The game reports a violation nobody made** (a ball "moved", "added" or "taken off"): a
  camera misread. A change that is not a single move is already confirmed by a second scan, so
  the misread is persistent: check the lighting and that the ball sits in its hole, then
  **I fixed it: scan again**. Do not press *Robot puts it back* on a misread: the robot would
  try to move a ball that is not there (its grasp fails and it asks what to do). A fixed
  obstacle the camera keeps seeing in the wrong hole: **Camera is wrong: ignore** (that change
  is then ignored for the rest of the game), or `game.yaml` →
  `orchestrator.detect_obstacle_moves: false` (every change on obstacles ignored, as before).
* **Robot undo asks you to add or remove balls**: it cannot take a ball off the board or bring
  one. Do what the message lists and press Enter / **Done**; it rescans and finishes the rest
  (up to three rounds, then it asks you to put the board back by hand).

## 7. Sharing the session data

`bags/` is git-ignored and the raw bags are large (Session 1: ~1.7 GB). Pack the useful part:

```bash
python3 tools/export_session_data.py                  # -> bags/exports/session_data_<time>.zip
python3 tools/export_session_data.py --since 20261208 --out ~/session2_data.zip
python3 tools/export_session_data.py --images none     # text only, well under 1 MB
```

It takes every result file (`*.yaml`, `*.jsonl`, `*.csv`, ...: moves, games, MPC segment logs,
check reports, hand-eye samples, scan results, bag labels), the scan overlays (shrunk to 960 px
wide when OpenCV or Pillow is available: run it in the ros2 container), a snapshot of
`src/cc_bringup/config/` and `docs/sessions/session2_*.md`, plus a `MANIFEST.txt`. Raw `*.db3` bags, zips
and the full colour/depth PNGs stay out (`--images all` adds the PNGs). It warns when the zip is
over 25 MB, the usual email limit; put it on Google Drive then.
