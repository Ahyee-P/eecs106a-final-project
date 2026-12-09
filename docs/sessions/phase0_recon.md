# Phase 0 — reconnaissance (2026-12-01)

> Historical: written before Session 1. Several values were later measured and differ (finger
> thickness 8 mm, not 10; the gripper is driven through the Robotiq URCap socket, not only the
> toggle). The current values are in `src/cc_bringup/config/`.

## Lab repo inventory
* ROS 2 Humble in the course `ros2` distrobox. Provided by the course (not in this repo):
  `ur_robot_driver`, `ur_moveit_config`, `realsense2_camera`, `ur7e_utils` (`enable_comms`,
  `freedrive`, `/toggle_gripper`).
* Motion: lab5 `ik.py` (MoveIt `/compute_ik`, `/plan_kinematic_path`, executes on
  `scaled_joint_trajectory_controller`); lab3 `straight_line_server.py` (`MoveStraight` action via
  `/compute_cartesian_path`).
* Velocity: lab7 streams `/forward_velocity_controller/commands`; controllers switched by CLI
  (lab7) or the `SwitchController` service (lab3/lab5). MoveIt Servo not set up.
* Kinematics: lab7 POE FK / spatial Jacobian / adjoint / Jacobian IK; `UR7E_TWISTS` agree with
  the flattened URDF (home FK = (0.817, 0.233, 0.0628)).
* TF (recorded): `world → base_link → … → wrist_3_link → flange → tool0`; camera tree separate;
  no gripper frames; arm TF only ~20 Hz.
* Gripper: Robotiq Hand-E, only a `std_srvs/Trigger` toggle in the lab code.
* Issues: unresolved merge-conflict markers in 13 lab3/lab5 files; camera static TF gives an
  optical frame two parents and uses a hand-measured identity rotation; `aruco_node` uses the
  pre-4.7 OpenCV ArUco API and a hard-coded id→size map; lab7 controller uses stale TF feedback
  and has no watchdog.

## DXF (mm)
121 holes Ø30.000, pitch 46.700 (std 2e-14), exact standard star, 60°/120°/180° and mirror
symmetric to 2e-13 mm. Hexagon side 351.547 (703.1 × 608.9). Three 60 mm tag squares at
r = 263.70 mm on alternating edge midpoints, 120° apart, with 1/2/3 engraved index dots.

## Insert / ball (z = 0 on top of the wood)
| Quantity | Value |
|---|---|
| Lip top | 3.556 mm |
| Cone half-angle / apex | 59.74° / −5.334 mm (bottom face of the insert, intentional) |
| Ball centre at rest | 9.369 mm (5.81 mm above the lip) |
| Ball top | 22.07 mm (18.51 mm protrudes above the lip) |
| Capture radius (geometric) | 15.24 mm |
| Ball–ball / lip–lip gap | 21.3 / 14.7 mm |
| Press fit | 0.23 mm interference (Ø30.226 insert in Ø30.0 hole) |

## Grasp (Hand-E, 21 mm wide fingers; thickness still a placeholder)
With 10 mm-thick fingers, pointing the jaw axis **at** a neighbour leaves 7.3 mm to the
neighbour balls, between two neighbours only 6.1 mm (the generator picks the better family
automatically). Corridor r_corridor = min(c − m, neighbour clearance − m, capture − m) ≈ 3.0 mm
at c = 4 mm (4.6 mm at the suggested c = 5.6 mm). Fingertip floor = lip + 2 mm = 5.6 mm; with
μ = 0.3 the pad's lower edge must be between 5.6 and 13.0 mm.

## Reach and solver
* Tool-down reach ρ ≈ [0.15, 0.90] m. Valley toward the robot, centre at 0.49 m → holes at
  ρ ∈ [0.263, 0.787] m.
* OSQP, sparse LTV-MPC QP, warm-started (synthetic data, laptop): N=15/20 ms → 0.8 ms mean,
  1.6 ms max; N=20/20 ms → 1.2 / 4.8 ms; N=30/10 ms → 5.7 / 11.9 ms (misses a 10 ms deadline).

## Ranked risks
1. Finger dimensions unknown → corridor of only ~3–4 mm; custom fingertips would need ESG approval.
2. Hand-eye calibration and registration error vs that corridor.
3. Reachability of the full board (needs valley-toward-robot placement; collisions near the base unchecked).
4. Toggle-only gripper interface (no state; risk of closed fingers stabbing a ball).
5. Black balls vs black empty inserts (depth must carry occupancy); glass depth noise.
6. Specular highlights on glass.
7. Single-view scan needs ~0.76 m camera height → possibly multi-view.
8. Mock hardware / URSim availability in the container.
9. MPC timing in Python (solver is fine; matrix assembly overhead unmeasured).
10. Lab-code hygiene issues listed above.
