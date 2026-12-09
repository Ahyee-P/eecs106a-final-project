# eecs106a-final-project

A UR7e with a Robotiq Hand-E gripper and a wrist-mounted RealSense D435i plays Chinese checkers
against a human on a laser-cut board. A constrained MPC handles the precision phases of each
move. The project plan is in
[ME_206A_Final_Project_Workflow.md](ME_206A_Final_Project_Workflow.md).

* **How to run things: [docs/user_guide.md](docs/user_guide.md)**
* **The final robot session: [docs/session2_checklist.md](docs/session2_checklist.md),
  [results](docs/session2_results.md)** (a full game played; MPC not yet within its time budget
  on the robot), [T2 log excerpts](docs/session2_t2_log.md)
* Sharing robot data: `python3 tools/export_session_data.py` (zip of `bags/` without the raw bags)
* Design: [docs/architecture.md](docs/architecture.md), MPC: [docs/mpc_design.md](docs/mpc_design.md)
* Session 1: [docs/session1_checklist.md](docs/session1_checklist.md),
  [results](docs/session1_results.md). Recon: [docs/phase0_recon.md](docs/phase0_recon.md),
  placement: [docs/placement_check.md](docs/placement_check.md)
* All physical constants and tuning: [src/cc_bringup/config/](src/cc_bringup/config/)

## What runs where

```text
ros2 launch cc_bringup game.launch.py
  realsense2_camera ─ camera_tf ─ board_registration      TF base_link -> board (tags + depth)
  board_scan        /cc/scan_board                        per-hole empty / colour
  move_ball         /cc/move_ball, /cc/go_to_named_pose   pick-and-place, board-relative
  mpc_controller    /cc/mpc_segment                       precision segments (optional)
ros2 run cc_game play                                     the game (human vs robot)
ros2 run cc_motion cc move 60 64                          one move, for testing
```

## Layout

```text
board_single_layer.dxf     board geometry source of truth (mm)
src/cc_board/              geometry library + DXF -> YAML generator (pure Python)
src/cc_bringup/            config (YAML) and launch files
src/cc_interfaces/         msgs / srvs / actions
src/cc_tools/              session tools (checks, calibration, poses, gripper, recording) and
                           shared libraries (UR7e kinematics, reach, board pose, metrics)
src/cc_registration/       board registration from the ArUco tags + touch check / correction
src/cc_perception/         board scan: which hole holds which colour
src/cc_motion/             MoveBall action server, planner, gripper back-ends, `cc` CLI
src/cc_mpc/                constrained MPC, QP solver, safety layer, simulation
src/cc_game/               rules, players, greedy AI, orchestrator, `play`
tools/                     offline scripts (placement study, export_session_data.py)
prevLabs/                  previous lab code (reference only; not built)
docs/                      design notes, guides, figures
```

## Build and test

In the lab container (the repo root is the colcon workspace):

```bash
colcon build --symlink-install && source install/setup.bash
colcon test --packages-select cc_board cc_tools cc_registration cc_perception cc_motion cc_mpc cc_game
colcon test-result --verbose
```

Without ROS, from the repo root (one package per run; on Windows, separate PYTHONPATH
entries with `;`):

```bash
pip3 install --user numpy scipy pyyaml pytest opencv-python-headless ezdxf matplotlib
python3 -m pytest src/cc_game/test        # likewise for the other packages
PYTHONPATH=src/cc_board:src/cc_tools:src/cc_game python3 -m cc_game.play --sim
```

## Board geometry

`src/cc_bringup/config/board_geometry.yaml` is generated, so do not edit it. After changing the
DXF or any input YAML:

```bash
cd src/cc_board
python3 -m cc_board.generate            # rewrite board_geometry.yaml
python3 -m cc_board.generate --check    # staleness check
```
