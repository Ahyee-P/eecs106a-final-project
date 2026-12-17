# eecs106a-final-project

A UR7e with a Robotiq Hand-E gripper and a wrist-mounted RealSense D435i plays Chinese checkers
against a human on a laser-cut board. The camera registers the board from three ArUco tags and
reads which hole holds which colour; the arm moves balls hole to hole, relative to wherever the
board is. A constrained MPC was built for the precision segments of each move (the last 6 cm
above a hole); the baseline trajectory controller is the one used on the robot.

EECS/ME C106A/206A, UC Berkeley, Fall 2026.

## Status (2026-12-17)

* **A full game was played on the robot:** 88 turns, all 44 robot moves succeeded on the first
  attempt (16 of them multi-hop jumps), every human move was read by the camera.
* **Baseline pick-and-place is reliable:** 47 / 47 moves on 2026-12-09, 16 / 16 trial moves on
  2026-12-08; precision-segment tracking 0.11–0.22 mm max lateral, about 42 s per move.
* **The MPC runs on the robot (2026-12-13):** after an offline retune (`dt` 0.03 s, horizon
  13; Session 2's 20 ms period missed its deadlines), 40 / 40 MPC segments completed with no
  aborts, 12.3 ms mean solves. Against the baseline: no corridor violations for either, the same
  durations, about 7–15× lower peak jerk. Placement accuracy is not compared yet: the two
  controllers' hole axes differ by 2–3 mm (different model-correction poses), which also made
  20 of 60 MPC segments fall back to the baseline. Tested with 40 mm ping pong balls.
  Details: [docs/mpc_design.md](docs/mpc_design.md#robot-results-session-3-2026-12-13).

Full results: [docs/sessions/session2_results.md](docs/sessions/session2_results.md) (game,
baseline) and [docs/sessions/session3_results.md](docs/sessions/session3_results.md) (MPC).

## Since the demo (2026-12-10/11)

The demo showed a 2-player game (one human, one robot) driven from the terminal, with an
illegal human move only reported as an error. The course staff's feedback: the 40 mm balls made
the precision less impressive than it is, the terminal play loop is not exciting, and the most
valuable next steps are robustness, in particular **cheat detection where the robot undoes the
cheat** instead of just erroring, and robustness on the vision side. Since then:

| What | Where | Tested |
|---|---|---|
| **MPC on the robot** (Session 3, 2026-12-13): 33 Hz retune, 40 / 40 MPC segments with no aborts, 12.3 ms mean solves, 7–15× lower peak jerk than the baseline (see Status) | `cc_mpc`, [mpc_design.md](docs/mpc_design.md#robot-results-session-3-2026-12-13) | robot |
| **Multiplayer**: 2, 3, 4 or 6 players in the standard seatings, any colours human- or robot-controlled (`none` = the robot plays every colour), a summary and `go` before the start; black only with 6. Balls of colours nobody plays stay on the board as fixed obstacles | `play`, `players.py`, [architecture §7b](docs/architecture.md#7b-the-game-cc_game) | simulation |
| **Typed moves made by the robot**: a human can type `from to` (or click it in the UI) and the robot moves the ball; a scan tells whether it was already made by hand | `orchestrator.py` | simulation |
| **Legality check**: every human move is checked against the rules and an illegal one is reported with the reason. The human then puts it right, has **the robot put the ball back** (`undo`), types a legal move (the robot puts the ball back and makes it), or `force`s it (logged as forced) | `orchestrator.py` | simulation |
| **Cheat detection and the robot's undo**: another player's ball moved (out of turn), a fixed obstacle moved, more than one ball moved, a ball added or taken off, the board touched during the robot's move. A change that is not a single move is confirmed by a second scan before anybody is accused. `undo` plans the moves that restore the position (each into an empty hole; swapped balls go through a free hole), makes them, asks the human only to add or remove balls, and checks with a scan. Every violation is logged with the turn (`cheats`: kinds, detail, how it was resolved) | `cheats.py`, `orchestrator.py`, [architecture §7b](docs/architecture.md#7b-the-game-cc_game) | simulation: unit tests and a fuzz run of ~800 random cheats in 40 games, all restored |
| **Vision robustness in the game**: single-scan flicker on obstacle balls ignored (Session 2), an obstacle counts as moved only when two scans in a row agree; a misread obstacle can be dismissed as a camera error (`ignore`) | `orchestrator.py`, `game.yaml` → `detect_obstacle_moves` | simulation |
| **Browser UI** (`play --ui`): set-up by buttons, a live colour map of the board (last move, the robot's move in progress, unreadable holes and scan disagreements), moves by clicking a ball and a hole, every operator question as buttons (including *Robot puts it back*), hints (the greedy player's best move), stop and resume | `ui.py`, `web/index.html`, [user guide §4a](docs/user_guide.md#4a-robot-nodes-and-the-game-need-gamelaunchpy-in-t2) | simulation |
| **A simulated game on any computer**: the browser UI with a simulated robot and camera, no ROS, no robot (`python tools/play_sim.py`) | `tools/play_sim.py` | runs offline |

Everything after Session 3 is tested offline only (`python3 -m pytest src/cc_game/test`, 101
tests); the next lab session should run a game with the UI, a 3- or 4-player game, and each
kind of cheat with the robot undoing it (open item 4).

## Decisions worth knowing

* **Every move re-registers the board** (`motion.yaml` → `move_ball.reregister_each_move`), so
  a board moved *between* moves is followed. It must not move *during* a move or a touch
  correction. `scan_full` is solved per board pose (`adaptive: true`).
* **Board tilt comes from the touched board plane**, not from the tags (~2° off) or depth
  (1.3° off in Session 2): `registration.yaml` → `level_reference: table`.
* **`mpc_controller` runs with one BLAS / OpenMP thread** (`game.launch.py`). With default
  threading the solve took 531 ms on the lab PC.
* **The Session 1 hand-eye calibration is kept.** A 2026-12-09 recalibration (10.8 px, 18 mm
  shift) was rejected and reverted.
* **The committed touch correction** (`registration_correction.yaml`) is the one the game ran
  on: 2026-12-09 13:00, 7 holes, 4.26 mm RMS left (saved above the tool's 3 mm default; hole
  hovers looked centred). The best one measured was 1.14 mm (2026-12-08 15:11, on the original robot
  with the board elsewhere; `git show 6c626f3`). Redo it (`check_registration --save`, board
  clamped) at the start of any new session.

## Open items

1. **MPC vs baseline accuracy:** `move_ball` and `mpc_controller` correct the kinematic model
   with tool0 poses taken at different places, so their hole axes differ by 2–3 mm (once 5–8 mm).
   Refresh the correction above each hole in `move_ball` and replan the vertical segment, then
   rerun the trials; this also removes the MPC's start-check fallbacks. Details:
   [session3_results.md](docs/sessions/session3_results.md#problems-and-open-items).
2. The **second UR7e** (used 2026-12-08 evening) measured holes 0 ↔ 120 at 625 mm (real 647)
   with its calibration check passing. Ask the lab staff before running moves on it.
3. `gripper.yaml`: confirm the jaw direction (checklist A4b) and remove `jaw_axis_in_tool0_deg`
   from `unverified`. The game ran at 0° with no finger collisions.
4. **Multiplayer, the legality check, cheat detection and the robot undo on the robot:**
   tested in simulation only.

## Tried, didn't work

* **MPC at 50 Hz on the robot (Session 2):** one BLAS thread and RViz off still left ~16 ms mean
  solves and 4 missed 30 ms deadlines per segment. Fixed by the 33 Hz retune (Session 3).
* **Hand-eye 2026-12-09:** inconsistent samples (the board or tag likely moved during capture).
* **Touch correction on an unclamped board:** the same holes moved 5–6 mm between runs. A
  3-hole fit on holes 60 / 64 / 56 (one line) looked like 0.47 mm and was 5–9 mm off elsewhere.
* **TF listener on its own thread:** no help; fixed with an "arm still since the TF stamp"
  fallback.

## Documentation

| Doc | What it is |
|---|---|
| [docs/user_guide.md](docs/user_guide.md) | **How to run everything**: setup, terminals, start-of-session routine, every tool, troubleshooting, sharing data |
| [docs/architecture.md](docs/architecture.md) | How the system works: packages, frames, interfaces, MoveBall sequence, controller switching, camera, placement, config reference |
| [docs/mpc_design.md](docs/mpc_design.md) | The MPC: formulation, real-time loop, safety layer, simulation and robot results |
| [docs/placement_check.md](docs/placement_check.md) | Where the board may go: reach limits and the placement check |
| [docs/sessions/](docs/sessions/) | History: Phase 0 recon, the two lab sessions' checklists, results and logs |
| [docs/project_plan.md](docs/project_plan.md) | The original phase-by-phase project plan |
| [src/cc_bringup/config/](src/cc_bringup/config/) | All physical constants, calibration results and tuning |

## What runs where

```text
ros2 launch cc_bringup game.launch.py
  realsense2_camera ─ camera_tf ─ board_registration      TF base_link -> board (tags + touched normal)
  board_scan        /cc/scan_board                        per-hole empty / colour
  move_ball         /cc/move_ball, /cc/go_to_named_pose   pick-and-place, board-relative
  mpc_controller    /cc/mpc_segment                       precision segments (optional)
ros2 run cc_game play                                     the game (asks: 2/3/4/6 players)
ros2 run cc_game play --ui                                the game in a browser: http://localhost:8080
python tools/play_sim.py                                  simulated game in the browser, any computer, no ROS
ros2 run cc_motion cc move 60 64                          one move, for testing
python3 tools/export_session_data.py                      zip of bags/ results (no raw bags)
```

## Layout

```text
board_single_layer.dxf     board geometry source of truth (mm)
src/cc_board/              geometry library + DXF -> YAML generator (pure Python)
src/cc_bringup/            config (YAML) and launch files
src/cc_interfaces/         msgs / srvs / actions
src/cc_tools/              session tools (checks, calibration, poses, gripper, recording) and
                           shared libraries (UR7e kinematics, reach, board pose, scan pose, metrics)
src/cc_registration/       board registration from the ArUco tags + touch check / correction
src/cc_perception/         board scan: which hole holds which colour
src/cc_motion/             MoveBall action server, planner, gripper back-ends, `cc` CLI
src/cc_mpc/                constrained MPC, QP solver, safety layer, simulation
src/cc_game/               rules, players, greedy AI, orchestrator, `play`
tools/                     offline scripts (placement study, export_session_data.py)
prevLabs/                  previous lab code (reference only; not built)
docs/                      design notes, guides, figures; docs/sessions/ = lab-session history
```

## Build and test

In the lab container (the repo root is the colcon workspace; full setup in the
[user guide](docs/user_guide.md#1-one-time-setup-lab-computer)):

```bash
colcon build --symlink-install && source install/setup.bash
PYTEST_ADDOPTS="-p no:launch_testing" OPENBLAS_NUM_THREADS=1 colcon test \
  --packages-select cc_board cc_tools cc_registration cc_perception cc_motion cc_mpc cc_game
colcon test-result --verbose
```

`PYTEST_ADDOPTS` works around the pytest 9 in the lab container's `~/.local`, which breaks
Humble's `launch_testing` plugin. After a rebuild, re-source `install/setup.bash` in **every**
open terminal.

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
