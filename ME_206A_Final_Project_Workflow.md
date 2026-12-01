PROJECT CONTEXT  
I'm on a team doing the EECS/ME C106A/206A (UC Berkeley, Fall 2026\) final project, Classic track, graded at the graduate (206A) level. The robot is a UR7e arm that plays Chinese checkers on real hardware. The course requires SENSING, PLANNING, ACTUATION and HARDWARE. The graded demo must run on the real robot; simulation is fine for development. Grading weighs scope, design and understanding, and implementation and robustness (reliability, testing, evaluation). Projects that only chain together off-the-shelf modules score poorly, so the core logic must be our own work.

CONTROL REQUIREMENT  
The project must use Model Predictive Control (MPC) in a real, defensible role, not as decoration. The plan below uses MPC as the motion controller for the precision phases of each ball move: approach, descent, grasp, lift and place. It has to enforce constraints that a standard trajectory follower doesn't handle explicitly. The MPC design is a graded "design and understanding" piece: the model, the cost, the constraints, the solver choice, and a quantitative comparison against a baseline.

Key dates:  
\- Check-In 2: week 14, the week before demos. We need evidence of progress since Check-In 1\.  
\- Demo/presentation: 12/10–12/11, a 13-minute slot.  
\- Report website: 12/18.  
\- Robot booking: max 3 future hours per team at any time. Robot time is the scarcest resource.

STRATEGY (important)  
Front-load everything that needs the physical robot, camera and board: bring-up, calibration, board registration, grasping, pick-and-place, perception on the real board, and recording data. The game itself (rules, multiplayer turn handling, AI) is pure software. We can build and test it remotely with no robot, so it comes LAST. The first major milestone is a hardware-complete system, with no game logic, that can:  
  (1) register the board,  
  (2) report which hole holds which color, and  
  (3) reliably move a ball from hole A to hole B on command.  
Every robot session should also record data (bags/images) so perception can keep being improved off the robot.

HARDWARE  
\- UR7e arm (class hardware, ROS 2 driver, motion stack as set up in our labs).  
\- End effector: the stock parallel-jaw gripper used in the labs. Identify the exact model and interface from the lab repo. Any gripper modification, including custom fingertips, requires ESG approval, so flag that need early.  
\- Camera: Intel RealSense D435i (RGB \+ aligned depth \+ IMU). Mounting: wrist-mounted.  
\- Board: a HEXAGONAL laser-cut wooden board with 121 laser-cut holes in the standard 6-point Chinese checkers star pattern. Each hole holds a 3D-printed [CONICAL divot insert](https://drive.google.com/open?id=1wSYhm3Npes41ZMo_MJT1wyqppr6zUgKn) with a LIP that rests on the top surface of the wood. The cone self-centers the ball.  
\- Fiducials: three ArUco tags at the midpoints of three equidistant (alternating) edges of the hexagon. Each sits on an edge between two star points, 120° apart around the board center.  
\- Balls: 60 solid glass balls, 1" (25.4 mm) diameter, 10 each of black, red, yellow, green, blue and white. They are smooth, hard and reflective: they may slip in a gripper and show specular highlights in images. Black and white are the hardest colors to tell from an empty divot.

ATTACHED MATERIALS  
1\. A repository of our previous EECS 106A lab code (ROS 2). It is the existing codebase. Reuse its conventions, package/launch structure, TF setup, motion/IK code, MoveIt config, RealSense and ArUco/AR-tag code, calibration tools and gripper interface rather than writing parallel versions.  
2\. A DXF file with the exact board geometry. It is the source of truth for hole positions, the board outline and the tag locations. Don't assume "standard" Chinese checkers dimensions anywhere.  
3\. Divot insert: A 1.19 inch diameter cylinder that extends upward 0.21 inches. Then a 1.26 diameter inch cylinder that extends upward 0.14 inches. The conical divot is a cone cut into this object that has an outer diameter of 1.2 inches and descends 0.35 inches vertically to its center point.   
4\. Ball geometry: 1 inch diameter sphere  
If anything needed is missing, ask me. Don't guess.

HOW I WANT YOU TO WORK  
\- Go phase by phase, in order. At the end of each phase, stop, summarize, list open questions and wait for my go-ahead.  
\- Never invent hardware details. Ask, or leave a clearly marked TODO config parameter.  
\- Put all physical constants in YAML config files, not code: dimensions, offsets, heights, tag IDs/sizes, color thresholds, speeds, gripper widths.  
\- Keep the system modular. Each module runs and is testable on its own, with no robot where possible.  
\- Use git with small, descriptive commits on feature branches.  
\- Write unit tests for the pure-logic parts: geometry, transforms, rules, move generation.  
\- Python preferred (match the lab repo). Follow the repo's ROS 2 build system and naming conventions.  
\- Reliability beats speed: conservative motion and generous safe heights.  
\- For each robot session, give me a minute-by-minute checklist with copy-paste commands, what to measure, and what to record.

\======================================================================  
PART A — PHYSICAL SYSTEM (robot-dependent, do first)  
\======================================================================

PHASE 0 — RECONNAISSANCE (read only, change nothing)  
a) Inventory the lab repo:  
   \- ROS 2 distro; workspace and package layout.  
   \- How the UR7e is brought up (driver, controllers) and how motion is commanded (MoveIt 2 move\_group, a custom IK service, the joint trajectory controller).  
   \- Which ros2\_control controllers the UR7e driver exposes (e.g. scaled\_joint\_trajectory\_controller, forward\_velocity\_controller, forward\_position\_controller), how to switch between them, the supported command rate, and whether MoveIt Servo or any streaming/velocity interface is already set up.  
   \- Whether URSim (the UR simulator in Docker) or ros2\_control fake hardware can run in our container, so velocity streaming can be tested without booking the robot.  
   \- The TF tree and the kinematics source (URDF/xacro, any FK/Jacobian code).  
   \- RealSense launch and topics; ArUco/AR-tag detection code; camera/hand-eye calibration tools.  
   \- The gripper model, its control interface and its open/close/width commands.  
   \- Reusable helpers. Also flag anything hardcoded, lab-specific or broken.  
b) Parse the DXF (e.g. with ezdxf) and report its units, layers and entity types. Extract the 121 hole centers and diameters, the hexagon outline, the tag locations/outlines and any other features. Validate: exactly 121 holes; consistent center-to-center pitch; star symmetry; the three tag positions 120° apart around the board center at the midpoints of alternating edges. Report the pitch and every anomaly.  
c) From the insert/ball geometry, compute:  
   \- the height of a resting ball's center above the wood's top surface (from the lip thickness, cone geometry and ball radius);  
   \- how much of the ball protrudes above the lip (the graspable height);  
   \- the capture radius: how far off-center a released ball can be and still roll into the cone;  
   \- the gap between neighboring resting balls at the DXF pitch.  
d) Using the gripper model, compare finger thickness and width, max opening and a top-down grasp against the neighbor gap and the protruding height. Can the stock fingers grasp a ball surrounded by six occupied neighbors without hitting them? Can they grip a smooth glass sphere reliably? Derive the allowable lateral TCP deviation during descent and lift (r\_corridor) and the minimum fingertip height above the lip; the MPC will enforce both. If a grasp isn't feasible, propose options in order of preference: different grasp approach angles; a jaw opening/closing strategy; custom fingertips (V-groove or concave pads, which need ESG approval and dimensions); or, as a last resort, game rules that keep it feasible.  
e) Deliverables: summary; a dimension table citing the source of each value; a reuse-vs-new component list; a ranked risk list. Expect: grasp clearance, glass slipping, registration error versus capture radius, reflections, black/white-vs-empty classification, reachability over the whole board, availability of velocity control and MPC solve-time feasibility.

PHASE 1 — HARDWARE-FIRST ARCHITECTURE AND GEOMETRY CONFIG  
\- Write a DXF → YAML generator script: board\_geometry.yaml containing hole IDs, hole (x, y) in the board frame, the six star-point triangles (each with its 10 hole IDs), tag IDs/poses in the board frame, the outline, the ball-rest height, the safe approach height, r\_corridor and the minimum fingertip height. Choose and document the board frame: origin at the board center, z up from the wood's top surface, x toward a chosen tag.  
\- Commit the generated YAML. Add tests checking the generator's output against the DXF.  
\- Define the ROS 2 interfaces for the hardware stack:  
  \- a BoardRegistration node publishing TF base\_link → board;  
  \- a BoardScan service returning a per-hole state (empty / color, plus confidence);  
  \- a MoveBall action (from\_hole, to\_hole) with feedback stages and a result/error code;  
  \- MPC segment actions (e.g. ApproachAndGrasp, LiftOut, DescendAndRelease) used internally by MoveBall;  
  \- safety stop / home services.  
\- Describe the TF tree, including the camera frames, the TCP frame and the board frame.  
\- Describe the controller-switching strategy (trajectory controller for transit, velocity controller for the MPC segments).  
\- Recommend the camera mount if it isn't decided.  
\- Don't design the game modules yet; just leave a clean interface for them (they will only call BoardScan and MoveBall).

PHASE 2 — ROBOT SESSION 1: BRING-UP AND CALIBRATION  
Prepare everything offline first, then give me the session checklist.  
\- Bring up the UR7e, gripper and RealSense D435i using the lab launch files. Verify topics, the TF tree and aligned depth.  
\- Verify that switching to the velocity controller works and that a tiny, slow, single-joint velocity command behaves as expected (teach-pendant e-stop in hand, low speed scaling). Measure the actual command latency and rate.  
\- Camera calibration: check the intrinsics (the factory RealSense ones are usually fine) and do extrinsic or hand-eye calibration for the chosen mount (reuse the lab tools).  
\- Choose and record a board placement relative to the robot base, and a scan pose if wrist-mounted.  
\- Record bags (RGB, aligned depth, TF, camera\_info, joint\_states) of the board empty, full, and in several mixed states with all six colors, under the actual lab lighting.

PHASE 3 — BOARD REGISTRATION (offline dev on recorded bags, then a short robot session)  
\- Detect the three ArUco tags with OpenCV. Estimate the board pose by solving for the single rigid transform that best fits all detected tag corners together, using the known tag poses from board\_geometry.yaml. This is more accurate than averaging three individual tag poses. Optionally refine it with the depth plane fit of the board surface.  
\- Handle one tag being occluded (by the arm or a hand) with a degraded-confidence fallback.  
\- Temporal filtering/averaging while the board is static.  
\- Report the reprojection error. Then on the robot: a touch-off test that moves the tool tip to N known holes across the board and measures the error with a ruler or visual check. Compare the error against the divot capture radius; the error must be comfortably smaller.

PHASE 4 — BASELINE PICK-AND-PLACE PRIMITIVE (validate in RViz/fake hardware first, then on the robot)  
This is the reliable non-MPC baseline. It stays as the fallback and as the comparison point for the MPC.  
\- Add the board (a box/mesh at the registered pose) and a ball layer to the MoveIt planning scene.  
\- Reachability report: IK for pick and place at all 121 holes, at the grasp and approach heights, with the chosen tool orientation. Suggest a better board placement if any holes are marginal.  
\- The MoveBall execution sequence:  
  open gripper → move to safe height above from\_hole → straight-line (Cartesian) descent → close to the configured width/force → lift straight up → transit at safe height → straight-line descent above to\_hole → release slightly above the rest height and let the cone center the ball → retreat up → home/scan pose.  
  Use conservative velocity and acceleration scaling.  
\- Grasp verification: gripper position after closing (if the interface reports it), and/or re-scan from\_hole/to\_hole after the move.  
\- Failure handling: missed grasp (retry with a small offset), dropped ball (stop and report), IK/plan failure (report and don't move).  
\- Robot session: repeated trials (e.g. 30+ moves) covering center holes, edge holes, star tips, and holes with all six neighbors occupied. Log the success rate and failure modes, then tune the grasp height, close width, approach and release height. Log the TCP trajectories for the later MPC comparison. Record video.

PHASE 5 — MPC MOTION CONTROLLER (offline first, then robot)  
Purpose: replace the baseline Cartesian descend/lift segments with a constrained MPC that streams joint velocity commands.

Scope of MPC versus MoveIt:  
\- MoveIt (or the existing lab planner) still does collision-free gross transit between "above hole A" and "above hole B".  
\- The MPC takes over within a configurable radius/height of the target hole: final alignment, descent, grasp, lift out, then the same for the place.

Model and formulation (propose, then implement; justify each choice in a design note we can reuse for the website):  
\- State x \= \[q, q̇\] (6 joint positions and velocities). Input u \= q̈ (joint accelerations), integrated to the velocity commands sent to the forward\_velocity\_controller. A double-integrator joint model gives smooth, acceleration-limited motion.  
\- Task-space objective, linearized at each control step with the manipulator Jacobian J(q) from the robot's kinematics (a linear time-varying MPC solved as a QP). Track the end-effector reference pose (position plus a vertical tool axis) over the horizon. Penalize the input, input rate, and joint velocity. Add a terminal cost/constraint of zero velocity at the grasp/release pose.  
\- Hard constraints:  
  \- joint position, velocity and acceleration limits (from config, set conservatively below the UR limits);  
  \- a vertical corridor: during descent and lift, the TCP xy position must stay within r\_corridor of the hole axis (from Phase 0). This is the key reason for MPC here;  
  \- a floor constraint: TCP z ≥ the minimum fingertip height above the divot lip;  
  \- a tool-orientation tolerance (tool axis within a small cone of vertical).  
  Use slack variables with heavy penalties where needed to keep the QP feasible, and report whenever slack is used.  
\- Solver: OSQP (via CasADi or directly) or acados. Pick one that installs cleanly in our container and solves the QP well within the control period. Starting point: dt \= 10–20 ms, horizon N \= 15–30. Benchmark the solve times, and report the worst case as well as the mean. Use warm starting.  
\- The reference comes from board registration (Phase 3). Stretch goal: refresh the target from a new registration just before final descent (camera-in-the-loop correction).

Implementation:  
\- A ROS 2 node, mpc\_controller, that implements the MPC segment actions. It reads joint states, streams velocity commands, and coordinates controller switching with MoveBall.  
\- Safety layer, independent of the optimizer:  
  \- clamp every command;  
  \- a watchdog that sends zero velocity if the solver misses a deadline or joint states go stale;  
  \- abort if a constraint is violated beyond a tolerance, or the tracking error is too large;  
  \- always fall back to a stop, never to an unverified command.  
  All limits go in config.  
\- A config flag in MoveBall selects MPC or baseline per segment.  
\- Offline development order:  
  (1) a pure-Python closed-loop simulation using the kinematic model, with plots of the TCP path, the corridor boundary, joint velocities and solve times;  
  (2) ros2\_control fake hardware / RViz;  
  (3) URSim if available.  
  Unit-test the Jacobian/FK against the lab kinematics.  
\- Robot session (prepare the checklist): start at very low speed with the board empty and the teach-pendant e-stop in hand; then single moves; then full MoveBall with MPC on the hardest holes (all six neighbors occupied).

Evaluation (for the presentation and website):  
\- MPC vs. baseline on the same holes: maximum lateral deviation from the hole axis during descent/lift, the number of corridor violations, final placement error, grasp success rate, segment time, peak acceleration/jerk, and solver timing statistics.  
\- Plots: TCP trajectories with the corridor overlaid, tracking error over time, and a solve-time histogram.

PHASE 6 — BOARD STATE PERCEPTION (mostly offline on recorded bags)  
\- For each hole, project its known 3D position (board frame → camera) into the RGB image and classify a small ROI as empty or one of the 6 colors. Don't do free-form blob detection.  
\- Use depth: an occupied divot has a ball surface about \[computed in Phase 0\] mm above the lip, and an empty one doesn't. Depth occupancy plus RGB color is the main way to separate black/white balls from empty divots. Note that D435i depth on glossy glass may be noisy or have holes; characterize this on the recorded data.  
\- Color: HSV/Lab features with specular-highlight masking (ignore saturated pixels). Use simple per-color thresholds, or a nearest-centroid classifier calibrated from labeled recordings (a calibration script: place known colors, capture, store centroids in YAML).  
\- Output per-hole labels with confidence, plus a debug overlay image and RViz markers.  
\- Evaluate on labeled recorded states: a per-color confusion matrix and overall accuracy. Iterate offline; only book the robot to collect more data if accuracy is lacking or lighting changed.

PHASE 7 — HARDWARE-COMPLETE MILESTONE (target before Check-In 2\)  
\- One launch file brings up the robot, gripper, camera, registration, scan service, MPC controller and MoveBall action.  
\- MoveBall uses the MPC for the approach/descent/lift phases by default, with a config flag to switch back to the baseline.  
\- A manual test CLI: "scan" prints the board, "move \<from\> \<to\>" executes, and a scripted sequence executes a list of moves with a scan after each.  
\- Robot session: run a long scripted sequence of moves (e.g. a full pre-written game) and log success rate, cycle time per move, perception accuracy, and MPC vs. baseline metrics. Record demo-quality video.  
\- Record a large final dataset of bags so all remaining work can happen remotely.  
\- After this phase the hardware stack should be frozen except for bug fixes and MPC tuning.

\======================================================================  
PART B — GAME SOFTWARE (pure software, done remotely, robot not required)  
\======================================================================

PHASE 8 — BOARD MODEL AND RULES (pure Python, no ROS dependency in the core)  
\- Build the board graph from board\_geometry.yaml: an axial/cube hex coordinate for each hole ID, a neighbor table (6 directions), and the six star-point triangles.  
\- Rules: single-step moves to adjacent empty holes; jump chains (hop over any single adjacent occupied hole into the empty hole directly beyond, possibly multiple hops in one turn, no revisiting a hole within a chain). A move is a list of hole IDs; physically, only the start and end holes matter for MoveBall.  
\- Win detection: a player wins when all 10 of their pieces occupy the opposite triangle. Handle the standard rule that an opponent's piece parked in your goal still lets you win if all the remaining goal holes are yours.  
\- Thorough unit tests: hole count, neighbor counts, jump generation on hand-built positions, chain-loop prevention, win detection.

PHASE 9 — CONFIGURABLE PLAYERS (build the general structure, test 1v1 first)  
\- A game config YAML lists the players. Each player has a color, a starting triangle, a goal triangle (the opposite one), and a controller type ("robot" or "human").  
\- Support 2–6 players with standard seatings (2: opposite triangles; 3: alternating triangles; 4: two opposite pairs; 6: all), plus validation of invalid configs.  
\- The robot can control ANY number of seats, from 0 to all 6\. Turn order goes around the board.  
\- The first target is robot vs. 1 human (2 players, opposite triangles). Get that working end to end before testing more players.

PHASE 10 — GREEDY ROBOT PLAYER (deliberately simple)  
\- For the robot's seat, generate all legal moves (including every reachable jump-chain endpoint). Score each move by how much it reduces the moved piece's distance to its goal, e.g. hex distance from the piece to the farthest unfilled goal hole, or to the goal triangle's tip. Pick the highest-scoring move.  
\- Tie-breaks: prefer moving the rearmost piece (keeps the group together); then a deterministic or seeded-random choice.  
\- Minimal anti-stall rule: never pick a move with negative progress unless no forward or neutral move exists; in the endgame, prefer moves that fill empty goal holes.  
\- NO lookahead, minimax or search. Keep it a one-ply greedy evaluation; it is intentionally simple. Document the scoring function clearly for the presentation.  
\- Tests: on hand-built positions, check that the expected greedy move is chosen. Simulate robot-vs-robot games headlessly (2, 3, 4 and 6 players) to check that games terminate and to measure average game length.

PHASE 11 — TERMINAL/OFFLINE PLAY  
\- A CLI or simple matplotlib visualizer to play human vs. greedy robot with no hardware, using the same game engine and config.  
\- Allow it to read board states from recorded bags (running perception offline) to test human-move inference.

\======================================================================  
PART C — INTEGRATION AND DEMO  
\======================================================================

PHASE 12 — GAME ORCHESTRATOR  
\- A state machine: INIT (register board, scan, verify the starting layout matches the config) → for each turn in order:  
  \- human seat: wait for "done" (button/keypress/service) → SCAN → infer the move by diffing the previous and new states → check it is legal (if illegal or ambiguous: report it and ask for a correction or re-scan);  
  \- robot seat: greedy picks a move → MoveBall(start, end) (MPC precision phases) → SCAN → verify the expected state (on mismatch: retry or pause for a human fix).  
  → repeat until a win.  
\- Fallback modes: the human types their move by hole ID if perception fails; MoveBall switches to the baseline controller if the MPC aborts repeatedly.  
\- Safe stop at any time; resume from a fresh scan.  
\- Log every turn (state, move, timings, confidence, MPC metrics) to files, for plots on the website.

PHASE 13 — ROBOT SESSIONS: FULL GAMES AND DEMO PREP  
\- Session checklists: full 1v1 games; then a multi-seat config (e.g. the robot plays 2 seats vs. 1 human) if time allows.  
\- Metrics: move success rate, perception accuracy, turn time, games completed without intervention, and the MPC vs. baseline comparison (corridor deviation, placement error, solve times).  
\- Demo mode: a known config and a reliable start, with fallback modes ready.  
\- Generate the final plots and tables for the presentation and website from the logs.  
\- A README covering setup, calibration procedure, the DXF → YAML regeneration, MPC design and tuning parameters, running each mode, and the config reference.

If at any point the schedule looks too tight, propose the minimal viable demo: a reliable robot-vs-1-human game with the MPC on the descent/lift segments. List multiplayer configurations and camera-in-the-loop MPC correction as stretch goals.

Start with Phase 0 now.