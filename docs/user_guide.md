# User guide: what to run, where, and why

This guide covers everything that exists so far (Phases 0–2). It will grow as later phases add
nodes. For the robot-session timeline, see [session1_checklist.md](session1_checklist.md).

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
* Recordings and reports go to `WS/bags/<session>/` (git-ignored, large). Copy them to the
  shared drive at the end of the session.

## 1. One-time setup (lab computer)

| Where | Command | Purpose |
|---|---|---|
| host terminal | `distrobox enter ros2` | Enter the course ROS 2 Humble container |
| container, `~/ros_workspaces` | `git clone git@github.com:Ahyee-P/eecs106a-final-project.git` | Get the repo (WS) |
| WS | `git checkout feature/phase2-session1-tools` | Branch with the Session 1 tools (until merged) |
| WS | `colcon build --symlink-install` | Build all packages (`prevLabs/` is ignored) |
| WS | `source install/setup.bash` | Make the packages visible in this shell |
| WS | `colcon test --packages-select cc_board cc_tools && colcon test-result --verbose` | Unit tests (no robot needed) |

Rebuild (`colcon build --symlink-install`) after adding or renaming files, or after changing
`setup.py` or `package.xml`. Edits to existing Python or YAML files need no rebuild thanks to
`--symlink-install`. Restart the affected node instead.

## 2. Offline work (any computer, no ROS needed)

Run from the **repo root**.

| Command | Purpose |
|---|---|
| `pip install ezdxf numpy pyyaml scipy pytest` | Python deps for the generator and tests |
| `cd src/cc_board && python -m cc_board.generate` | Regenerate `board_geometry.yaml` after editing the DXF or `tags.yaml`/`gripper.yaml`/`motion.yaml`/`board_physical.yaml` |
| `cd src/cc_board && python -m cc_board.generate --check` | Fail if `board_geometry.yaml` is stale |
| `python -m pytest src/cc_board/test src/cc_tools/test` | All pure-logic unit tests |
| `PYTHONPATH=src/cc_tools:src/cc_board python -m cc_tools.layouts --show mixed_1 --ids` | Print a ball layout (Windows: use `;` instead of `:` in PYTHONPATH) |
| `PYTHONPATH=... python -m cc_tools.handeye --from-samples bags/session1/handeye_samples_<t>.yaml` | Recompute the hand-eye calibration from saved samples |

## 3. Robot session: terminals

| Terminal | Command | Kind | Purpose |
|---|---|---|---|
| T1 | `ros2 run ur7e_utils enable_comms` | own terminal, start first | Connects ROS to the UR7e (driver, controllers, `/joint_states`). Must stay running the whole session. |
| T2 | `ros2 launch cc_bringup bringup.launch.py` | own terminal | RealSense with depth aligned to colour, the camera-mount TF (`camera_tf`), MoveIt and RViz. Add `launch_moveit:=false` for camera only. **Restart it after the hand-eye calibration** so the new mount is published. |
| T3 | tools in section 4 | tool terminal | One-shot scripts |
| T4 | `ros2 run ur7e_utils freedrive` | own terminal, only while needed | Hand-guide the arm. **Ctrl+C it before** `velocity_test`, `go_to_pose` or any commanded motion. |

Other lab utilities: `ros2 run ur7e_utils tuck` (safe tucked pose) and
`ros2 service call /toggle_gripper std_srvs/srv/Trigger {}` (open/close the Hand-E; state is
not reported, so look at the gripper).

## 4. Tools (`cc_tools`; run in T3 from WS)

| Command | Moves robot? | Purpose / output |
|---|---|---|
| `ros2 run cc_tools check_system` | no | PASS/WARN/FAIL for topic rates, TF chain, controllers, colour intrinsics, aligned depth and gripper services. Saves `bags/session1/check_system_<t>.yaml`. Run after every (re)launch. |
| `ros2 run cc_tools velocity_test --dry-run` | no | Checks that the velocity controller is loaded and the arm is still, and prints the motion plan |
| `ros2 run cc_tools velocity_test --joint wrist_3_joint --vel 0.05 --label slider=100` | **yes**, one joint about 4° and back | Switches to `forward_velocity_controller`, streams a velocity trapezoid at 50 Hz, then switches back. Reports switch time, `/joint_states` rate and age, command→motion latency, and measured/commanded gain. Saves `.csv` and `.yaml`. Asks you to type `go`. |
| `ros2 run cc_tools identify_tags` | no | Finds the tags' ArUco dictionary and ids, and estimates their side length from depth. Copy the values into `tags.yaml` by hand. |
| `ros2 run cc_tools handeye_calibrate` | no (you freedrive) | Eye-in-hand calibration on the slot-1 board tag. Enter = capture, `u` = undo, `c` = compute, `q` = quit. Saves samples continuously, and writes `camera_extrinsics.yaml` only when you confirm. |
| `ros2 run cc_tools capture_pose <name> --note "..."` | no | Saves the current joints and tool pose to `named_poses.yaml` (e.g. `scan_high`, `scan_a`) |
| `ros2 run cc_tools go_to_pose <name>` | **yes**, slow joint move | Replays a saved pose through the scaled trajectory controller. **No collision checking**: use it only between poses well above the board. Refuses moves over 90°. |
| `ros2 run cc_tools touch_board [--holes 60 64 56 0 120]` | no (you freedrive) | Touch the closed fingertips to hole lips to measure the board placement. Writes `board_placement.yaml` and prints the reach range. Measure `flange_to_tip_m` first. |
| `ros2 run cc_tools layouts --list` / `--show NAME [--ids]` / `--moves NAME` | no | Ball layouts for labelled recordings, and the moves to get from one layout to the next |
| `ros2 run cc_tools record_bag --layout NAME --pose POSE [--duration 3] [--notes "..."]` | no | Short bag (colour, aligned depth, camera_info, TF, joint_states) plus `<name>.meta.yaml` with per-hole ground-truth labels. Hold the arm still. |

## 5. After calibrating: config files to commit

| File | Written by | Then |
|---|---|---|
| `tags.yaml` | you (from `identify_tags` + ruler) | Clear its `unverified:` entries, then `python -m cc_board.generate` |
| `gripper.yaml` | you (calipers/ruler) | Same as above; `r_corridor` and heights are recomputed |
| `camera_extrinsics.yaml` | `handeye_calibrate` | Restart T2 |
| `named_poses.yaml` | `capture_pose` | none |
| `board_placement.yaml` | `touch_board` | Tape the board outline on the table |

```bash
cd ~/ros_workspaces/eecs106a-final-project
git add src/cc_bringup/config && git commit -m "Session 1 calibration results" && git push
```

## 6. Troubleshooting

* **No `/joint_states` / controllers FAIL**: T1 (`enable_comms`) is not running, or the
  pendant program is not in remote control. Restart T1.
* **`TF tool0 -> camera_link` FAIL**: T2's `camera_tf` is still waiting for the RealSense
  TF. Check that the camera is plugged in (`rs-enumerate-devices`).
* **`velocity_test` says the arm is moving**: Ctrl+C freedrive (T4) and wait for the arm to
  settle.
* **`velocity_test` printed `FAILED TO SWITCH BACK`**: run the printed
  `ros2 control switch_controllers ...` command before doing anything else.
* **A tool can't find the repo**: `cd` into WS, or `export CC_WS=~/ros_workspaces/eecs106a-final-project`.
