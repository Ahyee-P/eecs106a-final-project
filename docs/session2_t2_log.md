# Session 2: T2 (`game.launch.py`) log excerpts

The T2 output that mattered in Session 2 (2026-12-08 and 2026-12-09), copied from the
terminal during the session. These are **excerpts, not the full log**: the parts that showed
a fault, with the matching T3 output where it helps. `[...]` marks lines left out (MoveIt,
RViz and RealSense start-up messages). ROS timestamps are converted to Pacific time in the
headings. What each excerpt means is in [session2_results.md](session2_results.md).

## 1. 2026-12-08 19:14: robot nodes crash at start-up (`PackageNotFoundError`)

T2 was launched from a terminal whose environment did not have the workspace's build folders
on `PYTHONPATH` (sourced before the rebuild). Every `cc_*` Python node died at start-up. The
camera, MoveIt and RViz started normally, so `check_system` showed only
`TF tool0 -> camera_link FAIL: ConnectivityException` (camera_tf was dead).
**Fix:** `source install/setup.bash` again in T2 and relaunch.

```text
[move_ball-8] Traceback (most recent call last):
[move_ball-8]   File "/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_motion/lib/cc_motion/move_ball", line 33, in <module>
[move_ball-8]     sys.exit(load_entry_point('cc-motion', 'console_scripts', 'move_ball')())
[move_ball-8]   File "/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_motion/lib/cc_motion/move_ball", line 22, in importlib_load_entry_point
[move_ball-8]     for entry_point in distribution(dist_name).entry_points
[move_ball-8]   File "/usr/lib/python3.10/importlib/metadata/__init__.py", line 969, in distribution
[...]
[camera_tf-2]     raise PackageNotFoundError(name)
[camera_tf-2] importlib.metadata.PackageNotFoundError: No package metadata was found for cc-tools
[board_registration-3]     raise PackageNotFoundError(name)
[board_registration-3] importlib.metadata.PackageNotFoundError: No package metadata was found for cc-registration
[move_ball-8]     raise PackageNotFoundError(name)
[move_ball-8] importlib.metadata.PackageNotFoundError: No package metadata was found for cc-motion
[board_scan-7]     raise PackageNotFoundError(name)
[board_scan-7] importlib.metadata.PackageNotFoundError: No package metadata was found for cc-perception
[ERROR] [camera_tf-2]: process has died [pid 167959, exit code 1, cmd '/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_tools/lib/cc_tools/camera_tf --ros-args -r __node:=camera_tf'].
[ERROR] [board_registration-3]: process has died [pid 167961, exit code 1, cmd '/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_registration/lib/cc_registration/board_registration --ros-args -r __node:=board_registration'].
[ERROR] [move_ball-8]: process has died [pid 167973, exit code 1, cmd '/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_motion/lib/cc_motion/move_ball --ros-args -r __node:=move_ball --params-file /tmp/launch_params_tpthibny'].
[ERROR] [board_scan-7]: process has died [pid 167969, exit code 1, cmd '/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_perception/lib/cc_perception/board_scan --ros-args -r __node:=board_scan'].
[mpc_controller-9] Traceback (most recent call last):
[mpc_controller-9]   File "/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_mpc/lib/cc_mpc/mpc_controller", line 33, in <module>
[mpc_controller-9]     sys.exit(load_entry_point('cc-mpc', 'console_scripts', 'mpc_controller')())
[mpc_controller-9]   File "/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_mpc/lib/cc_mpc/mpc_controller", line 22, in importlib_load_entry_point
[mpc_controller-9]     for entry_point in distribution(dist_name).entry_points
[mpc_controller-9]   File "/usr/lib/python3.10/importlib/metadata/__init__.py", line 969, in distribution
[mpc_controller-9]     return Distribution.from_name(distribution_name)
[mpc_controller-9]   File "/usr/lib/python3.10/importlib/metadata/__init__.py", line 548, in from_name
[mpc_controller-9]     raise PackageNotFoundError(name)
[mpc_controller-9] importlib.metadata.PackageNotFoundError: No package metadata was found for cc-mpc
[ERROR] [mpc_controller-9]: process has died [pid 167975, exit code 1, cmd '/home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/install/cc_mpc/lib/cc_mpc/mpc_controller --ros-args -r __node:=mpc_controller'].
[...]
[move_group-4] [WARN] [1796786066.890377854] [moveit_ros.planning_scene_monitor.planning_scene_monitor]: Unable to transform object from frame 'camera_link' to planning frame'world' (Could not find a connection between 'world' and 'camera_link' because they are not part of the same tree.Tf has two or more unconnected trees.)
```

## 2. 2026-12-09 14:05: first MPC move, default threading (aborted)

`cc move 64 60 --controller mpc`, slider at 100 %, T2 launched normally (RViz on). The MPC
solve took 531.5 ms on average (733.9 ms max) against a 20 ms control period. The robot's
speed scaling then dropped to 0 % (the robot stopped) and the MPC aborted.

T2:

```text
[mpc_controller-9] [INFO] [1796853950.823920429] [mpc_controller]: DESCEND_TO_GRASP h64: 0.33 s, max lateral 2.08 mm, final error 51.73 mm, solve 531.5/733.9 ms, 2 misses, 1 slack steps
[mpc_controller-9] [ERROR] [1796853950.824552910] [mpc_controller]: mpc_segment -> 7: speed scaling dropped to 0% while streaming
[move_ball-8] [ERROR] [1796853950.836096951] [move_ball]: MoveBall 64->60: MPC DESCEND_TO_GRASP aborted: speed scaling dropped to 0% while streaming
```

T3:

```text
ros2 [539] ~/ros_workspaces/eecs106a-final-project # ros2 run cc_motion cc move 64 60 --controller mpc
  [CHECKS]
  [OPEN_GRIPPER]
  [TRANSIT_TO_PICK]
  [DESCEND_TO_GRASP]
FAILED code 12: MPC DESCEND_TO_GRASP aborted: speed scaling dropped to 0% while streaming  (6.6 s)
[ros2run]: Process exited with failure 1
```

Afterwards `ros2 control list_controllers` showed `scaled_joint_trajectory_controller active`
and `forward_velocity_controller inactive`: the arm was handed back as designed.

**Diagnosis (T3, no robot motion):** `ros2 run cc_mpc mpc_sim` on the lab PC gave solve
mean/max 33–65 / 175–288 ms with default threading, and 4.0–4.5 / 7–10 ms with
`OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` (scipy 1.15.3 installed). Multi-threaded BLAS was
fighting the other nodes for CPU cores. `game.launch.py` now starts `mpc_controller` with one
BLAS/OpenMP thread.

## 3. 2026-12-09 14:20: MPC with one BLAS thread (aborted)

Same move after rebuilding `cc_bringup` with the launch-file fix and relaunching T2. The
solve time fell to 15.7 ms mean (32.2 ms max), still above the 4.3 ms seen in simulation on
the same PC. Four steps finished more than 30 ms (1.5 × dt) late; the limit is 3, so the
segment aborted.

T2:

```text
[move_ball-8] [INFO] [1796854827.310688091] [move_ball]: [DESCEND_TO_GRASP]
[mpc_controller-9] [INFO] [1796854828.234620408] [mpc_controller]: DESCEND_TO_GRASP h64: 0.63 s, max lateral 1.98 mm, final error 40.41 mm, solve 15.7/32.2 ms, 4 misses, 0 slack steps
[mpc_controller-9] [ERROR] [1796854828.238476258] [mpc_controller]: mpc_segment -> 4: 4 missed deadlines
[move_ball-8] [ERROR] [1796854828.242379167] [move_ball]: MoveBall 64->60: MPC DESCEND_TO_GRASP aborted: 4 missed deadlines
```

T3:

```text
ros2 [555] ~/ros_workspaces/eecs106a-final-project # ros2 run cc_motion cc move 64 60 --controller mpc
  [CHECKS]
  [OPEN_GRIPPER]
  [TRANSIT_TO_PICK]
  [DESCEND_TO_GRASP]
FAILED code 12: MPC DESCEND_TO_GRASP aborted: 4 missed deadlines  (6.4 s)
[ros2run]: Process exited with failure 1
```

## 4. 2026-12-09 14:27: MPC with RViz off (aborted)

T2 relaunched with `launch_rviz:=false`. The T2 lines were not copied; the result is from
`bags/moves/moves_20261209.jsonl` (move started 14:26:57):

```text
64 -> 60  error_code 12  "MPC DESCEND_TO_GRASP aborted: 4 missed deadlines"  (6.0 s)
```

The MPC was not run on the robot again in Session 2. The per-segment CSVs of all three
attempts are in `bags/mpc/` (`20261209_140550_*`, `20261209_142028_*`, `20261209_142703_*`).
