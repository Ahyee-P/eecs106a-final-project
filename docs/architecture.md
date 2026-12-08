# Hardware-stack architecture (Phase 1)

Scope: everything needed for the hardware-complete milestone — register the board, report which
hole holds which colour, and reliably move a ball from hole A to hole B. The game layer (Part B)
is deliberately absent; it will only call `ScanBoard`, `RegisterBoard` and `MoveBall`.

## 1. Packages

| Package | Type | Status | Contents |
|---|---|---|---|
| `cc_board` | ament_python | **done** | Pure-Python board geometry, DXF→YAML generator, runtime loader `BoardGeometry`, tests |
| `cc_bringup` | ament_python | **config + bringup launch** | All YAML config (physical constants); `bringup.launch.py` |
| `cc_tools` | ament_python | **Phase 2** | `camera_tf`, check_system, velocity_test, identify_tags, handeye_calibrate, capture/go_to_pose, touch_board, record_bag, layouts |
| `cc_interfaces` | ament_cmake | **defined, not yet built** | msgs / srvs / actions below |
| `cc_registration` | ament_python | **Phase 3: written, tested offline; node not yet run** | `board_registration` node (joint PnP on all tags, tilt from the aligned-depth plane), `evaluate_registration` (offline, on `extract_frames` output), `check_registration` (touch-off check) |
| `cc_perception` | ament_python | Phase 6 | `board_scan` node |
| `cc_motion` | ament_python | Phase 4 | `move_ball` action server, `gripper` wrapper, named poses, planning scene |
| `cc_mpc` | ament_python | Phase 5 | `mpc_controller` node + offline closed-loop simulator |

Lab code is reused by porting it into these packages (conflict markers resolved to the HEAD
side), not by depending on `prevLabs/`.

## 2. Frames and TF tree

```
world
 └─ base_link                                   (UR driver / robot_state_publisher)
     ├─ base ── tool0_controller                (UR driver, 500 Hz, controller's own FK)
     ├─ ... shoulder_link ... wrist_3_link ── flange ── tool0
     │                                                 ├─ gripper_tip        [static, cc_motion: gripper.yaml flange_to_tip_m]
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
| `/cc/registration_status` (`RegistrationStatus`) | topic | board_registration | MoveBall, scan, RViz | pose, RMS reprojection error, tags used, confidence, locked |
| `/cc/register_board` (`RegisterBoard`) | srv | board_registration | orchestrator, CLI | re-estimate (N frames) and optionally lock |
| `/cc/scan_board` (`ScanBoard`) | srv | board_scan | orchestrator, MoveBall verify, CLI | per-hole `HoleState` (EMPTY / colour / UNKNOWN + confidence + depth height) |
| `/cc/move_ball` (`MoveBall`) | action | move_ball | orchestrator, CLI | from_hole → to_hole; stage feedback; error code; per-segment metrics |
| `/cc/mpc_segment` (`MpcSegment`) | action | mpc_controller | MoveBall only | one precision segment: DESCEND_TO_GRASP, LIFT_OUT, DESCEND_TO_RELEASE, RETREAT |
| `/cc/go_to_named_pose` (`GoToNamedPose`) | action | move_ball | orchestrator, CLI | home, scan poses |
| `/cc/safety_stop` (`std_srvs/Trigger`) | srv | move_ball (+ mpc_controller) | anyone | cancel all goals, zero velocity, switch to trajectory controller, hold |
| `/cc/gripper` (`control_msgs/GripperCommand`) | action | gripper | MoveBall | open/close (wraps `/toggle_gripper`; Session 1 confirmed toggle-only, no width/force and no feedback, so the wrapper tracks the state itself; the requested width is ignored) |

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

```
CHECKS            ids valid, from != to, registration valid; optional pre-scan of both holes
OPEN_GRIPPER      to open_width (33.4 mm)
TRANSIT_TO_PICK   MoveIt (scaled JTC): above from_hole at safe_transit_tip, jaw yaw from config,
                  then straight down to mpc_handoff_tip
DESCEND_TO_GRASP  MPC segment (or baseline Cartesian) → grasp_tip           ┐ precision
CLOSE_GRIPPER     close (no width feedback: grasp is confirmed by VERIFY)  │ phases,
LIFT_OUT          MPC segment → mpc_handoff_tip                              │ corridor
TRANSIT_TO_PLACE  MoveIt: safe_transit_tip above to_hole → mpc_handoff_tip   │ r_corridor
DESCEND_TO_RELEASE MPC segment → release_tip                                 │ and floor
OPEN_TO_RELEASE   open; the cone centres the ball                            │ enforced
RETREAT           MPC segment → mpc_handoff_tip                              ┘
RETURN            MoveIt to the scan/home pose
VERIFY            optional ScanBoard of from/to holes
```

A per-segment config flag (`controller: mpc | baseline`) selects the implementation; the MoveBall
goal can override it. If an MPC segment aborts, MoveBall stops (no automatic mid-segment
fallback — the arm is in an unknown state near the balls); the orchestrator decides on retry.

## 5. Controller-switching strategy

* Two controllers, never active together: `scaled_joint_trajectory_controller` (resting
  default; MoveIt transit and the baseline) and `forward_velocity_controller` (MPC streaming,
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
* **Switch-out (every exit path, including exceptions and cancel):** publish zero velocity until
  |q̇| < ε (bounded time) → switch back. If switching back fails, the node raises a latched
  safety fault and MoveBall returns `SAFETY_STOP`.
* **Rates:** UR driver runs at 500 Hz; the MPC at 50 Hz (dt = 20 ms, N = 20 — Phase 0 benchmark:
  1.2 ms mean / 4.8 ms worst solve on a laptop). The forward velocity controller holds the last
  command between MPC ticks, so the watchdog zeroes the command if a tick is late
  (> 1.5 dt) or `/joint_states` is older than 2 dt.
* **Session 1 results** ([session1_results.md](session1_results.md)): switching takes ~20 ms,
  `/joint_states` runs at 500 Hz with ~1 ms age, and command → motion latency is ~10 ms (50 %
  response). **Velocity commands are scaled by the robot's speed scaling** (pendant slider ×
  safety): gain 0.20 at 20 %, 1.00 at 100 %. `mpc_controller` must check
  `/speed_scaling_state_broadcaster/speed_scaling` == 100 before switching in, and abort if it
  drops while streaming.

## 6. Camera

Wrist mount (decided; same lab mount). Recommended use:
* **Registration and scanning from fixed scan pose(s)**, never while moving. Fitting the whole
  board and all three tags in one image needs the colour camera ~0.76 m above the board
  (69°×42° FOV), which may not be reachable with the tool pointing down. Fallback: three scan
  poses ~0.45 m above the board (each covering two star points + centre), fused using FK +
  hand-eye calibration. Hole classification projects known 3-D hole positions, so multiple views
  combine trivially.
* Board is assumed static during a game: register at the scan pose, lock, and refresh only
  before a scan or (stretch goal) just before final descent.
* Black inserts: black balls vs empty divots cannot rely on colour; depth (ball top 18.5 mm above
  the lip) is the primary occupancy cue — characterise D435i depth on glass in Session 1 data.
* **Session 1:** the single high pose `scan_full` (tool0 ~0.8 m above the wood) sees all 3 tags
  and all 121 holes, so the three-pose fallback is not needed. All labelled bags use it.

## 7. Board placement (to confirm with MoveIt in Phase 4)

Kinematic reach with the tool pointing down is about ρ ∈ [0.15, 0.90] m from the base axis.
Put a **star valley toward the robot**: e.g. board +x (slot-1 tag) pointing directly away from
the base, board centre ≈ 0.49 m from the base axis. All holes are then at ρ ∈ [0.263, 0.787] m
(~11 cm margin each side). With a star point toward the robot the margin drops to ~5 cm.

**Session 1 placement** (`board_placement.yaml`, from `touch_board`, 3.6 mm RMS): centre at
(0.009, 0.512) m in `base_link`, yaw 88.9° (slot-1 tag pointing away from the robot), wood top
at z = −0.208 m. Holes are at ρ ∈ [0.283, 0.809] m: ~2 cm farther out than planned, still
~9 cm inside the reach limit. The outline is taped on the table.


## 8. Configuration reference (`src/cc_bringup/config/`)

| File | Contents |
|---|---|
| `board_physical.yaml` | DXF path/layers/tolerances, wood, insert, ball |
| `tags.yaml` | ArUco dictionary, marker length, id per slot, rotation (**all placeholders**) |
| `gripper.yaml` | Hand-E stroke, finger width/thickness/length, flange-to-tip, friction, interface |
| `motion.yaml` | grasp clearance and heights, safety margins, handoff/transit heights |
| `board_geometry.yaml` | **generated** — never edit; `python3 -m cc_board.generate` |

Placeholders are listed in each file's `unverified:` key and copied into
`board_geometry.yaml → meta.unverified_inputs`, so nothing silently depends on a guessed value.
Later phases add `controllers.yaml`, `mpc.yaml`, `named_poses.yaml`, `camera_extrinsics.yaml`,
`perception.yaml`.
