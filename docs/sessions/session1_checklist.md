# Robot Session 1 (3 h): bring-up, velocity control, calibration, data

**Session 1 was run on 2026-12-03. Results and open items: [session1_results.md](session1_results.md).**

Goal: leave with (1) a verified bring-up, (2) measured velocity-control latency and rate,
(3) a hand-eye calibration, (4) measured tag and gripper constants, (5) the board placement
and scan poses, and (6) labelled bags of 6 board states. Commands, directories and terminal
roles: [user_guide.md](../user_guide.md). One person holds the **pendant e-stop** whenever the
arm can move. Set the pendant speed slider to **30 %** unless a step says otherwise.

**Bring:** board with inserts, 60 balls, 3 tags attached, calipers, steel ruler, tape, a
USB drive or shared-drive access (~20 GB), and the printed layout pictures
(`layouts --show start/hard_cases/mixed_1..3 --ids`).

| Time | Step | Commands (T = terminal) | Measure / record |
|---|---|---|---|
| 0:00–0:15 | **Setup** | T3: `git pull && colcon build --symlink-install && source install/setup.bash`, then `colcon test --packages-select cc_board cc_tools` | Tests pass. This is the first colcon build of `cc_interfaces`; note any build errors. |
| 0:15–0:25 | **Bring-up** | T1: `ros2 run ur7e_utils enable_comms`. T2: `ros2 launch cc_bringup bringup.launch.py`. T3: `ros2 run cc_tools check_system` | All PASS (camera_tf warns "not calibrated", expected). Record `/joint_states` Hz and age, colour intrinsics, controller list, gripper service names. |
| 0:25–0:35 | **Gripper** | `ros2 service list \| grep -i grip`, `ros2 interface show <type>` for each; toggle with `ros2 service call /toggle_gripper std_srvs/srv/Trigger {}` | Is there a width/force or position interface? Calipers: **finger thickness** along the jaw axis at the tip, **free finger length** (tip to gripper body), **open width**. Ruler: **tool0 flange face to fingertip plane** (`flange_to_tip_m`). Photo of the fingertips. |
| 0:35–0:55 | **Velocity control** | Arm high above the table, freedrive off. `velocity_test --dry-run`, then `velocity_test --label slider=30`, then the same with slider 100 % (`--label slider=100`), then `velocity_test --joint wrist_1_joint --label slider=30` | Switch-in/out ms, joint_states Hz and age, latency (50 % and xcorr), plateau gain at both slider settings (does the slider scale velocity?), any aborts. Video one run. |
| 0:55–1:05 | **Tags** | Place the board roughly per [architecture §7](../architecture.md) (star valley toward the robot, slot-1 tag pointing away, centre about 0.49 m from the base). Freedrive so all 3 tags are in view, then `identify_tags` | Dictionary, id at 1/2/3 dots; ruler: **black-border side** of each tag; photo of each tag. Edit `tags.yaml`, clear `unverified`, edit `gripper.yaml`, then `cd src/cc_board && python3 -m cc_board.generate`. |
| 1:05–1:35 | **Hand-eye calibration** | `handeye_calibrate` (uses the slot-1 tag from `tags.yaml`). 15–20 captures: camera 0.25–0.5 m from the tag, tilt 20–30° in different directions, rotate wrist_3 ±45° | Targets: reprojection ≤ 0.6 px, tag position spread ≤ 2 mm, rotation spread ≤ 0.3°, axis spread ≥ 0.1. If any target is BAD, add captures with more tilt variety and press `c` again. Save, then **restart T2** and rerun `check_system`. |
| 1:35–1:40 | **Calibration check** | RViz: add TF and Image displays. Move the arm; the projected tag frame should stay put | If it drifts by more than a few mm, redo calibration with more varied poses. |
| 1:40–1:55 | **Board placement** | Tape the board outline on the table. Close the gripper, then `touch_board` (holes 60, 64, 56, 0, 120) | Fit RMS (expect < 3 mm), tip z spread (board level?), hole reach range vs planned 0.263–0.787 m. Write `board_placement.yaml`. |
| 1:55–2:10 | **Scan poses** | Freedrive to camera about 0.75 m above the centre (whole board and tags in view?), then `capture_pose scan_high`. If it isn't reachable or the image is too small, capture 3 poses about 0.45 m up, each covering two star points and the centre: `scan_a`, `scan_b`, `scan_c`. Test with `go_to_pose scan_high` | Which poses see all 3 tags; tag size in px; reachable at all? Screenshot of each view. |
| 2:10–2:50 | **Labelled recordings** | For each layout, place the balls (`layouts --show NAME --ids`, `--moves NAME`), then at each scan pose: `go_to_pose <pose>`, then `record_bag --layout NAME --pose <pose>`. Order: `empty`, `hard_cases`, `start`, `mixed_1`, `mixed_2`, `mixed_3` (the last three are move lists from the previous layout) | Note lighting (lights on/off, window), any misplaced balls (`--notes`). Also one bag of `start` with the room lights changed, and one with a hand occluding a tag. |
| 2:50–3:00 | **Wrap-up** | Ctrl+C T2, T1. `ros2 run ur7e_utils tuck` first if needed. Copy `bags/session1/` to the shared drive. `git add src/cc_bringup/config && git commit -m "Session 1 calibration" && git push` | Fill in the open-questions list below |

## Answer before leaving
1. Velocity control: latency (ms), joint_states rate, and whether the pendant slider scales it.
2. Gripper: explicit width/position interface? Finger thickness, free length, flange_to_tip.
3. Tags: dictionary, ids per slot, black-border size.
4. Hand-eye quality numbers.
5. Board placement: reach margins; any hole that felt hard to reach in freedrive.
6. Single scan pose or three?
7. Depth on glass: in RViz, are there holes in the depth image over the balls? (Phase 6 risk)

## If behind schedule
Drop, in this order: the wrist_1 velocity run, the slider-100 % run, `mixed_3`, and the
extra lighting bags. Do not drop hand-eye calibration, gripper measurements or tag measurements:
Phases 3–5 depend on them.
