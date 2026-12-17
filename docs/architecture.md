# Architecture

Scope: the whole system. The hardware stack registers the board, reports which hole holds
which colour, and moves a ball from hole A to hole B, with an MPC for the precision segments.
The game layer on top only calls `ScanBoard`, `MoveBall` and `GoToNamedPose`. The design was
fixed in Phase 1 ([project plan](project_plan.md)); this document describes what is implemented
as of the end of Session 2 (2026-12-09).

## 1. Packages

| Package | Type | Contents |
|---|---|---|
| `cc_board` | ament_python | Pure-Python board geometry, DXF→YAML generator, runtime loader `BoardGeometry` |
| `cc_bringup` | ament_python | All YAML config (§8); `bringup.launch.py` (camera, camera TF, registration, MoveIt/RViz) and `game.launch.py` (adds the robot nodes) |
| `cc_interfaces` | ament_cmake | msgs / srvs / actions (§3) |
| `cc_tools` | ament_python | Session tools (check_system, velocity_test, identify_tags, handeye_calibrate, capture/go_to_pose, check_placement, placement_view, gripper, touch_board, record_bag, extract_frames, layouts); pure-logic libraries: `ur_kin` (UR7e FK/Jacobian/IK), `reach` (placement check), `board_motion` (path check), `scan_pose` (adaptive scan pose), `board_pose` (live board pose + touch correction), `metrics` (segment scoring) |
| `cc_registration` | ament_python | `board_registration` node (joint PnP on all tags, tilt from a measured board normal), `evaluate_registration` (offline), `check_registration` (touch-off check and correction) |
| `cc_perception` | ament_python | `board_scan` node (`/cc/scan_board`): per-hole empty / colour from the scan image; `perception_offline` (calibrate / evaluate on labelled frames) |
| `cc_motion` | ament_python | `move_ball` node (MoveBall, GoToNamedPose, safety stop), board-relative planner, gripper back-ends (URCap socket / toggle), `cc` test CLI |
| `cc_mpc` | ament_python | `mpc_controller` node (`/cc/mpc_segment`), LTV-MPC, own ADMM QP solver, safety layer, `mpc_sim` (offline comparison with the baseline). Design: [mpc_design.md](mpc_design.md) |
| `cc_game` | ament_python | Rules, players (human / robot / greedy AI), orchestrator, cheat detection and the robot's undo (`cheats.py`), `play` (robot, terminal or browser UI), `simulate` |

Tests: every package has pure-logic unit tests that run without ROS (`python3 -m pytest
src/<package>/test`); the ROS nodes' sequencing is tested with stand-ins for rclpy.

Lab code is reused by porting it into these packages (conflict markers resolved to the HEAD
side), not by depending on `prevLabs/`.

## 2. Frames and TF tree

```text
world
 └─ base_link                                   (UR driver / robot_state_publisher)
     ├─ base ── tool0_controller                (UR driver, 500 Hz, controller's own FK)
     ├─ ... shoulder_link ... wrist_3_link ── flange ── tool0
     │                                                 ├─ gripper_tip        [not published: code uses gripper.yaml flange_to_tip_m]
     │                                                 └─ camera_link        [static, cc_bringup: camera_extrinsics.yaml]
     │                                                     ├─ camera_color_frame ── camera_color_optical_frame   (realsense2_camera)
     │                                                     └─ camera_depth_frame ── camera_depth_optical_frame   (realsense2_camera)
     └─ board                                   [cc_registration: board_registration, 10 Hz]
         ├─ board_tag_1 / _2 / _3               [static, expected tag poses from board_geometry.yaml (RViz/debug)]
         └─ (holes are NOT TF frames: 121 frames would flood TF; use BoardGeometry + base_link→board)
```

* **board** — origin at the board centre, z up with z = 0 on the top surface of the wood,
  +x toward the tag in slot 1 (the one with one engraved dot). Hole ids run row by row from the
  +y star point (id 0) to the −y star point (id 120); the centre hole is 60. Star points are
  named by direction: `tri_030 … tri_330`, opposite = +180°.
* **gripper_tip** — on the tool axis, in the plane of the fingertips, same orientation as
  `tool0` (z out of the flange). All heights in config are fingertip heights in the board frame.
* **camera_link** — hand-eye calibration estimates `tool0 → camera_color_optical_frame`; the
  node composes it with the RealSense factory `camera_color_optical_frame → camera_link` and
  publishes `tool0 → camera_link`. This fixes the lab bug where an optical frame was given a
  second parent (`wrist_3_link`) while the RealSense driver also published it.
* Planning frame is `base_link` (as in the lab IK code). The MPC does **not** use TF for
  feedback: `robot_state_publisher` publishes arm TF at only ~20 Hz, so the MPC computes FK and
  the Jacobian itself from `/joint_states` (lab7 POE kinematics, unit-tested against TF).

## 3. Interfaces (`cc_interfaces`)

| Name | Kind | Server | Callers | Purpose |
|---|---|---|---|---|
| `/cc/registration_status` (`RegistrationStatus`) | topic | board_registration | MoveBall, scan, RViz | pose, RMS reprojection error, tags used, confidence, locked, `placement_ok` + `placement_message` (can the arm reach every hole; if not, how to move the board) |
| `/cc/register_board` (`RegisterBoard`) | srv | board_registration | orchestrator, CLI | re-estimate (N frames) and optionally lock |
| `/cc/scan_board` (`ScanBoard`) | srv | board_scan | orchestrator, MoveBall verify, CLI | per-hole `HoleState` (EMPTY / colour / UNKNOWN + confidence + depth height) |
| `/cc/move_ball` (`MoveBall`) | action | move_ball | orchestrator, CLI | from_hole → to_hole; stage feedback; error code; per-segment metrics |
| `/cc/mpc_segment` (`MpcSegment`) | action | mpc_controller | MoveBall only | one precision segment: DESCEND_TO_GRASP, LIFT_OUT, DESCEND_TO_RELEASE, RETREAT |
| `/cc/go_to_named_pose` (`GoToNamedPose`) | action | move_ball | orchestrator, CLI | home, scan poses |
| `/cc/safety_stop` (`std_srvs/Trigger`) | srv | move_ball | anyone (`cc stop`) | cancel all goals (including a running MPC segment), hold; clears the "holding" state |
| `/cc/mpc_stop` (`std_srvs/Trigger`) | srv | mpc_controller | anyone | stop the running MPC segment: ramp to zero, switch back |

The gripper is driven inside `move_ball` (`cc_motion/grippers.py`), not through a separate
action: `SocketGripper` wraps `cc_tools.gripper.Gripper`, which talks to the Robotiq URCap
server on the controller (TCP 63352: position, speed, force, position feedback, object
detection); `ToggleGripper` uses the lab `/toggle_gripper` (full open/close, no feedback).

One generic `MpcSegment` action replaces three separate actions: the four segments share the
same model, constraints, safety layer and metrics; only the start/goal heights and gripper state
differ. Gripper commands stay in MoveBall, so the MPC never touches the gripper.

`SegmentMetrics` is filled identically by the MPC and the baseline, so the MPC-vs-baseline
comparison (max lateral deviation, corridor violations, placement error, time, peak accel/jerk,
solve-time stats, slack usage) falls out of normal operation logs.

## 4. MoveBall sequence

Heights from `board_geometry.yaml` (fingertip z above the wood):
`safe_transit_tip` 120 mm, `mpc_handoff_tip` 60 mm, `release_tip` 9 mm, `grasp_tip` 7 mm,
`min_tip` (floor) 5.6 mm.

```text
CHECKS             re-register the board (locked, 10 frames, from scan_full), then: ids valid,
                   from != to, board pose fresh, placement OK, gripper available
OPEN_GRIPPER       to open_width (33.4 mm, gripper.yaml states; not the full 50 mm)
TRANSIT_TO_PICK    joint move (scaled JTC) to above from_hole at safe_transit_tip, jaws on a
                   lattice direction, then straight down to mpc_handoff_tip
DESCEND_TO_GRASP   precision segment (baseline or MPC) → grasp_tip           ┐ precision
CLOSE_GRIPPER      to 18 mm at low force: stops on the ball, OBJ=2 = held    │ segments:
LIFT_OUT           precision segment → mpc_handoff_tip (socket: still held?)  │ corridor
TRANSIT_TO_PLACE   up, joint move above to_hole, down to mpc_handoff_tip      │ r_corridor
DESCEND_TO_RELEASE precision segment → release_tip                            │ (funnel above
OPEN_TO_RELEASE    open; the cone centres the ball                            │ the balls)
RETREAT            precision segment → mpc_handoff_tip                        ┘ and floor
RETURN             joint move to return_pose (scan_full)
VERIFY             optional ScanBoard: from empty, to holds the colour
```

* **Planning** (`cc_motion/plan.py`) is done once per move, before anything moves, against
  the live board pose: own IK (`ur_kin`), board-relative targets, path check
  (`board_motion`), and a refusal if anything fails. MoveIt is not used: the moves are short,
  vertical lines plus joint moves whose only obstacle is the board plane, which the path check
  covers.
* **Baseline precision segment:** dense Cartesian waypoints on the hole axis (2.5 mm apart,
  trapezoid at 25 mm/s), each solved by IK and sent as one trajectory with velocities (cubic
  interpolation in the controller); the interpolated path stays within 0.3 mm of the axis.
* **Controller per segment:** `motion.yaml` → `move_ball.controller` (`baseline | mpc`); the
  MoveBall goal can override it. If the MPC refuses **before moving** (not at the start,
  speed slider, controller switch, board), that segment runs on the baseline
  (`mpc_fallback_before_motion`). An MPC abort mid-segment fails the move.
* **Grasp retries** (socket gripper only: needs the held/not-held feedback): reopen, go
  1 mm lower (`grasp_retry_z_offsets_m`), close again. A ball lost after the lift fails the
  move with `robot_holding_ball: false`.
* Every precision segment is scored by `cc_tools.metrics` (same code for both controllers)
  and every move is appended to `bags/moves/moves_<date>.jsonl`.

## 5. Controller-switching strategy

* Two controllers, never active together: `scaled_joint_trajectory_controller` (resting
  default; transit joint moves and the baseline) and `forward_velocity_controller` (MPC streaming,
  `/forward_velocity_controller/commands`, `Float64MultiArray` in joint order
  shoulder_pan … wrist_3).
* **Ownership:** `mpc_controller` switches *into* velocity mode when an `MpcSegment` goal starts
  and *always* back out before its result is returned. MoveBall calls segments sequentially and
  only sends trajectories after a segment result, so the two never race.
* **Switch-in:** require |q̇| < ε (robot at rest after the trajectory) → `SwitchController`
  service (`activate: forward_velocity_controller`, `deactivate: scaled_joint_trajectory_controller`,
  STRICT, activate_asap, 2 s timeout) → confirm with `list_controllers` → stream.
  The lab7 approach of shelling out to `ros2 control switch_controllers` is replaced by the
  typed service call (lab5/lab3 pattern).
* **Switch-out (every exit path, including exceptions and cancel):** ramp the command to zero
  at the acceleration limit, publish zeros, switch back (3 tries). If switching back fails,
  the result is `CONTROLLER_SWITCH_FAILED` and the node logs the exact `ros2 control` command.
* **Rates:** UR driver runs at 500 Hz; the MPC at 50 Hz (dt = 20 ms, N = 20; about 5–7 ms per
  step on a laptop, but ~16 ms on the lab PC with the whole stack running, which missed
  deadlines; see [mpc_design.md](mpc_design.md)), with the velocity ramp between
  updates streamed at 250 Hz. A solve later than 1.5 dt counts as a deadline miss (more than
  3 abort); `/joint_states` older than 2 dt aborts.
* **Session 1 results** ([session1_results.md](sessions/session1_results.md)): switching takes ~20 ms,
  `/joint_states` runs at 500 Hz with ~1 ms age, and command → motion latency is ~10 ms (50 %
  response). **Velocity commands are scaled by the robot's speed scaling** (pendant slider ×
  safety): gain 0.20 at 20 %, 1.00 at 100 %. `mpc_controller` checks
  `/speed_scaling_state_broadcaster/speed_scaling` == 100 before switching in, and aborts if it
  drops while streaming.

## 6. Camera

Wrist mount (the same mount as in the labs).

* **Registration and scanning from a fixed scan pose**, never while moving. Fitting the whole
  board and all three tags in one image needs the colour camera ~0.76 m above the board
  (69°×42° FOV), which may not be reachable with the tool pointing down. Fallback: three scan
  poses ~0.45 m above the board (each covering two star points + centre), fused using FK +
  hand-eye calibration. Hole classification projects known 3-D hole positions, so multiple views
  combine trivially.
* **The board moves between sessions, and may be bumped during one.** Nothing stores a
  base-frame board position: every target is built from the live `base_link -> board` TF
  (named poses are stored as tool0 in the board frame, holes come from `board_geometry.yaml`).
  `move_ball` re-registers at the start of **every move** (`motion.yaml` →
  `move_ball.reregister_each_move`), so a board moved *between* moves is followed. It must not
  move *during* a move. The touch correction is stored in the board frame, so it moves with
  the board.
* **Board tilt** comes from a measured normal, not from the tag fit (the tag fit's tilt was
  ~2° off at 0.8 m). `registration.yaml` → `level_reference: table` uses the board normal
  fitted from 7 touched holes (Session 2); `depth` (the aligned-depth plane per frame) was
  1.3° off the touched board in Session 2, giving ±7 mm height error at the board edges.
* **Perception** (`cc_perception`): each hole is projected into the scan image (registration
  from the tags in that image). Black balls vs the black inserts cannot rely on colour, and
  D435i depth on glass is weak, so occupancy uses the **specular highlight** of the glass ball
  (99th-percentile lightness in the hole region) together with brightness spread and the local
  depth step (ball cap vs ring), combined by a linear discriminant; the colour of an occupied
  hole is the nearest class (Mahalanobis distance in Lab). Several frames are fused per scan.
  On the Session 1 frames: 100 % leave-one-bag-out (2178 hole observations, 6 layouts, one
  lighting condition). The model (`perception_model.yaml`) was retrained in Session 2 with the
  game scans added (more black balls, the lab's lighting that day); the played game read every
  human move correctly.
* **One scan pose:** `scan_full` (camera ~0.8 m from the board) sees all 3 tags and all 121
  holes, so the three-pose fallback was never needed. It is **adaptive** (`named_poses.yaml`
  `adaptive: true`, `cc_tools/scan_pose.py`): the camera keeps the captured orientation and its
  position is re-solved for the current board pose so every tag corner and ball cap projects
  inside the image with `motion.yaml` → `scan_pose.margin_px` to spare.

## 7. Board placement and reach (implemented: `cc_tools/reach.py`)

Design and numbers: [placement_check.md](placement_check.md). The pan joint turns all the way
round, so reach depends only on a hole's distance r from the base axis. With the tool pointing
down, the singularity sweep gives **0.25 m <= r <= 0.89 m** for every hole (`placement.yaml`).
Put a **star valley toward the robot**, board centre 0.48–0.57 m from the base axis; the yaw
tolerance is about ±7°.

The check also solves tool-down IK above every hole at grasp and transit height. If it fails it
prints one instruction (rotate N°, or slide N cm away from / toward the base). It runs in
`check_placement` (start of every session), in `board_registration` (status topic, every
pose) and in `go_to_pose` (refuses hole targets). The registration's sanity prior no longer
rejects a board that moved in x/y/yaw (`registration.yaml prior.position_fixed: false`);
height and tilt are still enforced.

**Session 1 placement** (the original, `board_placement.yaml`, from `touch_board`, 3.6 mm RMS): centre at
(0.009, 0.512) m in `base_link`, yaw 88.9°, wood top at z = −0.208 m. Holes at
r ∈ [0.283, 0.809] m: passes with 3.3 cm near and 6.1 cm far margin.

**Touch correction:** Session 1 found 3–8 mm horizontal and 3–5 mm vertical error between
the camera registration and touched holes (mostly hand-eye error), against a 3 mm grasp
corridor. `check_registration --save` fits a board-frame correction (dx, dy, dyaw, dz) from
touched holes; `cc_tools.board_pose` applies it to the live TF for every motion tool. Best
fit: 1.14 mm RMS left after correction (7 holes, 2026-12-08); the played game ran on a
4.26 mm one (2026-12-09). It only works on a clamped board, with holes spread over the board.

## 7a. Commanded arm moves (`go_to_pose`)

* Target: `T_base_tool0 = T_base_board(now) · T_board_tool0` (named pose) or tool-down above a
  hole. IK (`ur_kin`, damped least squares, POE model within ~1.2 mm of the robot's TF) is
  solved relative to the captured configuration, which cancels the model error there.
* Timing: one quintic segment per waypoint, peak 0.8 rad/s and 1.5 rad/s² (`motion.yaml`).
* Path check: the straight joint path must keep the fingertips >= 4 cm and the elbow/wrists/
  flange >= 8 cm above the board plane (extended over the table). If it sags, the move goes up
  along the board normal to 12 cm, across, and down. Joint moves over 150° are refused.
  Nothing else (self-collision, camera, cables, obstacles) is checked.

## 7b. The game (`cc_game`)

* **Players.** `play` asks for the total number of players (2, 3, 4 or 6; 5 has no standard
  seating), then which of that game's colours are human-controlled (or `none`: the robot plays
  every colour); every other colour is robot-controlled. It prints a summary and waits for
  `go`. Players are named by colour (`green (human)`). Turn order is counter-clockwise from
  `first_triangle` (`tri_150`, near the robot) in the standard seatings: 2 = opposite points,
  3 = alternate points, 4 = two opposite pairs, 6 = all. Each seat plays the colour that starts
  in its star point on the real board (`session_layouts.yaml` → `start_colours`): 2 players
  blue / red, 3 blue / yellow / white, 4 blue / green / red / white, 6 all including black.
  Black (black ball in a black insert, the hardest case for the camera) is used only with 6
  players. `--config` with an explicit `players` list skips the prompt.
* **Balls nobody plays.** At start-up, balls of colours no player plays (for example the
  four unused star points' balls in a 2-player game) are taken from the scan as fixed
  obstacles: the rules see those holes as occupied (no move lands there, balls may jump over
  them). A change on one of them seen in a single scan (one vanishes, or one appears) is
  ignored as a misread (Session 2 flicker). An obstacle ball that left one hole and appeared
  in another, in two scans in a row, counts as moved: a violation (below).
  `game.yaml` → `orchestrator.detect_obstacle_moves: false` ignores every change on them, as
  before. With 6 players every colour is in play and every change counts.
* **Human turns.** The human either moves a ball by hand and presses Enter (scan, then the
  one ball that moved is found from the difference), or types `from to` and the robot makes
  the move (MoveBall and a check scan). If a scan shows the typed move was already made by
  hand, it is only recorded.
* **Legality.** Every human move is checked against the rules (step, or a chain of jumps
  over single balls; a piece in its goal triangle stays there). An illegal move is reported
  with the reason. The human then puts the ball back and moves again, types `undo` (**the
  robot puts the ball back**, then the human moves again), types a legal move (the robot puts
  the ball back and makes the typed move), or types `force` to let the illegal move stand;
  the game continues from it and the turn log marks it `forced` with the reason. A forced
  move must still be physically possible (a ball on the start hole, the end hole empty).
* **Cheat detection** (`cc_game/cheats.py`). Every scan on a human turn is explained as ball
  moves (same colour left one hole, appeared in another; nearest pairs), balls added and
  balls taken off, and checked for these violations: an illegal move of the player's own
  ball; another player's ball moved (out of turn); a fixed obstacle moved; more than one
  ball moved; a ball added or taken off; and, in the check scan after a robot move, changes
  away from the robot's own two holes (the board touched during the robot's move; a robot
  misplacement is not counted). A change that is not a single move is confirmed by a second
  scan before anybody is accused (scans that disagree ask for a fix or a typed move). On a
  violation the human puts the board right, or types `undo`: the robot works out the moves
  that restore the position (`plan_restore`: each lands in an empty hole; two swapped balls
  go via a free hole), makes them, asks the human to take off added balls and put back
  missing ones (it cannot), then checks with a scan (up to three rounds). Only an illegal
  move of a single ball can be forced. A moved obstacle can be called a camera error
  (`ignore`: that change is ignored for the rest of the game). Each turn's violations are
  logged in its record as `cheats: [{kinds, detail, resolution}]` (resolution: undone by the
  robot, put back / right by hand, forced, ignored, accepted, unresolved).
* **Robot turns.** Greedy move, MoveBall, check scan; failures retry once or ask the
  operator. A check scan that does not match: fix it by hand, `undo` (the robot puts the
  board right), or accept the scan (details in `cc_game/orchestrator.py`).
* **Browser UI** (`play --ui`, `cc_game/ui.py` + `cc_game/web/index.html`, Python standard
  library only). The orchestrator is unchanged: every operator question carries a `kind`
  (`ui.KINDS`: which buttons, whether a move can be clicked on the map); `UiBackend` wraps the
  Sim / ROS backend and sends the questions to the page instead of the terminal, and records
  scans, MoveBall stages (`RosBackend.on_stage`) and messages; `UiOrchestrator` publishes the
  position, legal moves and scan flags after every step. The page long-polls `/api/state`.
  POSTs must be JSON from the same origin (another web site cannot press the buttons).

## 8. Configuration reference (`src/cc_bringup/config/`)

| File | Contents |
|---|---|
| `board_physical.yaml` | DXF path/layers/tolerances, wood, insert, ball |
| `tags.yaml` | ArUco dictionary, marker length, id per slot, rotation (measured in Session 1) |
| `gripper.yaml` | Hand-E stroke, finger width/thickness/length, flange-to-tip, friction, commanded `states` (open/closed width, speed, force), URCap `socket`, jaw axis, interface |
| `gripper_calibration.yaml` | **written by `gripper calibrate`**: position register <-> fingertip gap |
| `motion.yaml` | grasp clearance and heights, safety margins, handoff/transit heights, `go_to_pose` limits, `move_ball` (gripper back-end, controller per segment, speeds, retries, return pose) |
| `mpc.yaml` | MPC weights, limits, funnel, solver; safety-layer limits; node rates and checks |
| `trials.yaml` | out-and-back move pairs for `cc sequence` |
| `game.yaml` | `first_triangle`, rules options, orchestrator settings; a `players` list used only with `play --config` (by default `play` asks, §7b) |
| `perception.yaml` | camera topics, hole-feature settings, calibration options, label corrections |
| `perception_model.yaml` | **written by `perception_offline calibrate`**: occupancy discriminant and colour classes |
| `placement.yaml` | reach band (r_min/r_max), yaw tolerance (Matt's placement-check design) |
| `registration.yaml` | camera topics, fit, filter, prior (sanity check), node rate |
| `registration_correction.yaml` | **written by `check_registration --save`**: touch correction of the registration |
| `named_poses.yaml` | **written by `capture_pose`**: poses relative to the board (`frame: board`) or fixed joints (`frame: base`) |
| `camera_extrinsics.yaml`, `board_placement.yaml` | **written by** `handeye_calibrate`, `touch_board` |
| `board_geometry.yaml` | **generated** — never edit; `python3 -m cc_board.generate` |

Placeholders are listed in each file's `unverified:` key and copied into
`board_geometry.yaml → meta.unverified_inputs`, so nothing silently depends on a guessed value.
