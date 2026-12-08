# User guide: what to run, where, and why

This guide covers everything that exists so far (Phases 0–2). It will grow as later phases add
nodes. For the robot-session timeline, see [session1_checklist.md](session1_checklist.md); for
what Session 1 measured and what is still open, see [session1_results.md](session1_results.md).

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
| `pip3 install --user ezdxf numpy pyyaml scipy pytest` | Python deps for the generator and tests (`ezdxf` is not in the lab container by default) |
| `cd src/cc_board && python3 -m cc_board.generate` | Regenerate `board_geometry.yaml` after editing the DXF or `tags.yaml`/`gripper.yaml`/`motion.yaml`/`board_physical.yaml` |
| `cd src/cc_board && python3 -m cc_board.generate --check` | Fail if `board_geometry.yaml` is stale |
| `python3 -m pytest src/cc_board/test` then `python3 -m pytest src/cc_tools/test` | Pure-logic unit tests. Run the two packages **separately**: their `conftest.py` files clash in one run. |
| `python3 -m pytest src/cc_registration/test` | Registration tests (also separately) |
| `PYTHONPATH=src/cc_registration:src/cc_tools:src/cc_board python3 -m cc_registration.evaluate bags/session1_frames` | Register the board in the frames from `extract_frames` and compare with the touch-off; writes `registration_eval/report.md` and overlays |
| `python3 docs/make_figures.py` | Regenerate the hole map and layout pictures |
| `PYTHONPATH=src/cc_tools:src/cc_board python3 -m cc_tools.layouts --show mixed_1 --ids` | Print a ball layout (Windows: use `;` instead of `:` in PYTHONPATH) |
| `PYTHONPATH=... python3 -m cc_tools.handeye --from-samples bags/session1/handeye_samples_<t>.yaml` | Recompute the hand-eye calibration from saved samples |

## 3. Robot session: terminals

| Terminal | Command | Kind | Purpose |
|---|---|---|---|
| T1 | `ros2 run ur7e_utils enable_comms` | own terminal, start first | Connects ROS to the UR7e (driver, controllers, `/joint_states`). Must stay running the whole session. |
| T2 | `ros2 launch cc_bringup bringup.launch.py` | own terminal | RealSense with depth aligned to colour, the camera-mount TF (`camera_tf`), MoveIt and RViz. Add `launch_moveit:=false` for camera only. **Restart it after the hand-eye calibration** so the new mount is published. |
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

## 4. Tools (`cc_tools`; run in T3 from WS)

| Command | Moves robot? | Purpose / output |
|---|---|---|
| `ros2 run cc_tools check_system` | no | PASS/WARN/FAIL for topic rates, TF chain, controllers, colour intrinsics, aligned depth and gripper services. Saves `bags/session1/check_system_<t>.yaml`. Run after every (re)launch. |
| `ros2 run cc_tools velocity_test --dry-run` | no | Checks that the velocity controller is loaded and the arm is still, and prints the motion plan |
| `ros2 run cc_tools velocity_test --joint wrist_3_joint --vel 0.05 --label slider=100` | **yes**, one joint about 4° and back | Switches to `forward_velocity_controller`, streams a velocity trapezoid at 50 Hz, then switches back. Reports switch time, `/joint_states` rate and age, command→motion latency, and measured/commanded gain (≈ speed scaling / 100). Saves `.csv` and `.yaml`. Asks you to type `go`. |
| `ros2 run cc_tools identify_tags` | no | Finds the tags' ArUco dictionary and ids, and estimates their side length from depth. Copy the values into `tags.yaml` by hand. |
| `ros2 run cc_tools handeye_calibrate` | no (you freedrive) | Eye-in-hand calibration on the slot-1 board tag. Enter = capture, `u` = undo, `c` = compute, `q` = quit. Saves samples continuously, and writes `camera_extrinsics.yaml` only when you confirm. |
| `ros2 run cc_tools check_placement [--lock]` | no | **Run at the start of every session and whenever the board moves** (from `scan_full`, with `board_registration` running). Re-registers the board, then checks that every hole is reachable: inside the 0.25–0.87 m band from the base, and an IK solution with the tool down at grasp and transit height. If not, it prints one instruction ("Slide it 4 cm straight away from the base", "Rotate it 12 deg clockwise", …) and checks again when you press Enter. Design: [placement_check.md](placement_check.md). |
| `ros2 run cc_tools capture_pose <name> --note "..."` | no | Saves the pose **relative to the board** (tool0 in the board frame, from the live registration TF) to `named_poses.yaml`. Use `--frame base` for a pose that should ignore the board (e.g. a stow pose). |
| `ros2 run cc_tools go_to_pose <name>` / `--hole N [--height 0.06]` / `--list` | **yes**, joint move | Moves to a saved pose **wherever the board is now**, or hovers the fingertips over hole N (tool down, jaws on a lattice direction). Defaults: 0.8 rad/s peak, 1.5 rad/s², about 1–2 s per move (`motion.yaml` `go_to_pose`; `--speed` up to 1.5). Before moving it checks the placement (refuses `--hole` if that fails), that the straight joint path keeps the fingertips ≥ 4 cm and the wrist ≥ 8 cm above the board plane, and that no joint turns more than 150°. Press Enter to go (`--yes` skips the prompt, `--dry-run` only plans). Uses the board TF from `board_registration`; `--board-source placement` uses `board_placement.yaml` instead (only valid if the board has not moved). **Nothing else is collision-checked.** |
| `ros2 run cc_tools gripper open` / `close` / `width 30` / `status` / `calibrate` | gripper only | Custom open/closed widths, speed and force (see the gripper note in section 3). `close` reports whether a ball is held. |
| `ros2 run cc_tools touch_board [--holes 60 64 56 0 120]` | no (you freedrive) | Touch the closed fingertips onto each (empty) hole to measure the board placement; where the holes are: [board_hole_map.svg](board_hole_map.svg). Letting the tips settle into the divot is fine: the cone centres them (x/y exact), and z comes out ~1 mm low. Keep the tool vertical (it prints the tilt). Writes `board_placement.yaml` and prints the reach range. Measure `flange_to_tip_m` first. |
| `ros2 run cc_registration board_registration` | no | Publishes TF `base_link -> board` (10 Hz) and `/cc/registration_status`. Registers only while the arm is still. The board tilt comes from the aligned depth (the tag fit's tilt was ~2° off in Session 1), so aligned depth must be on. Lock a pose with `ros2 service call /cc/register_board cc_interfaces/srv/RegisterBoard "{num_frames: 20, lock: true}"` from `scan_full`. |
| `ros2 run cc_registration check_registration [--holes ...]` | no (you freedrive) | After locking: touch holes with the closed fingertips; prints the horizontal error vs the capture radius and the height error. Writes `check_registration_<t>.yaml`. |
| `ros2 run cc_tools layouts --list` / `--show NAME [--ids]` / `--moves NAME` | no | Ball layouts for labelled recordings, and the moves to get from one layout to the next. Pictures: [layouts/](layouts/) |
| `ros2 run cc_tools record_bag --layout NAME --pose POSE [--duration 3] [--notes "..."]` | no | Short bag (colour, aligned depth, camera_info, TF, joint_states) plus `<name>.meta.yaml` with per-hole ground-truth labels. Hold the arm still. The labels come from the layout **name**, so the board must match it exactly; `--notes` does not change the labels. Restart T2 after a new hand-eye calibration **before** recording, because the camera mount in the bag comes from T2. |

## 5. After calibrating: config files to commit

| File | Written by | Then |
|---|---|---|
| `tags.yaml` | you (from `identify_tags` + ruler) | Clear its `unverified:` entries, then `python3 -m cc_board.generate` |
| `gripper.yaml` | you (calipers/ruler) | Same as above; `r_corridor` and heights are recomputed |
| `board_physical.yaml` | you (wood thickness, insert) | Same as above |
| `camera_extrinsics.yaml` | `handeye_calibrate` | Restart T2 |
| `named_poses.yaml` | `capture_pose` | none (poses are board-relative, so moving the board does not invalidate them) |
| `gripper_calibration.yaml` | `gripper calibrate` | none |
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
* **`velocity_test` aborts with `tracking error -0.05 rad`** and the gain is well below 1: the
  speed scaling is not 100 % (see "Speed slider" in section 3).
* **A bag folder has a `.db3` but no `metadata.yaml`** (recorder stopped uncleanly):
  `ros2 bag reindex bags/<session>/<bag folder>`, then check it with `ros2 bag info`.
* **`ModuleNotFoundError: ezdxf`** when regenerating: `pip3 install --user ezdxf`.
* `<file>.bak` files next to the config are the tools' automatic backups of the previous
  version. They are git-ignored; delete them once the new values are committed.
