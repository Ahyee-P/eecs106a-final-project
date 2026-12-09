# Robot Session 1 results (2026-12-03)

What we measured in Session 1 ([checklist](session1_checklist.md)), what it means for later
phases, and what is still open. Raw data is in `bags/session1/`: it is git-ignored, so copy it
from the shared drive. The calibrated values are in `src/cc_bringup/config/`.

## Answers to the checklist questions

| # | Question | Answer |
|---|---|---|
| 1 | Velocity control | Switching controllers takes **~20 ms** each way. `/joint_states` runs at **500 Hz**, with messages ~1 ms old on average (95th percentile 3–6 ms). Command → motion latency is **~10 ms** to 50 % response (14 ms by cross-correlation). **The speed scaling multiplies velocity commands** (pendant slider × safety scaling): measured gain 0.20 at 20 % and 1.00 at 100 %. |
| 2 | Gripper | **Toggle only.** `/toggle_gripper` and `/reset_gripper` are both `std_srvs/Trigger` and **both flip** the jaws (open ↔ closed). There is no width or force command, no position feedback and no gripper topic. Measured: finger thickness 8 mm, free finger length 45 mm, flange-to-fingertip 160 mm. |
| 3 | Tags | `DICT_ARUCO_ORIGINAL`, ids 1/2/3 in slots 1/2/3 (id = number of dots), 60 mm black border. |
| 4 | Hand-eye | 35 samples: reprojection error 1.65 px (target ≤ 0.6), tag position spread 1.4 mm (≤ 2 ✓), tag rotation spread 1.5° (≤ 0.3). **Usable, but misses two targets.** |
| 5 | Board placement / reach | `touch_board` fit **3.6 mm RMS**. Centre at (0.009, 0.512) m, yaw 88.9° (slot-1 tag pointing away from the robot), wood top at z = −0.208 m. Holes are 0.283–0.809 m from the base axis (planned 0.263–0.787; reach limit ~0.90). A reach check at the six star-point tips is **still to do**. |
| 6 | Scan poses | **A single pose works:** `scan_full` (tool0 0.61 m above `base_link`, ~0.8 m above the wood) sees all 3 tags and all 121 holes. Close-up poses were also saved (see below). |
| 7 | Depth on glass | **Not yet checked.** Look at the depth frames in the recorded bags (Phase 6). |

## Details

### Velocity control (`velocity_test_*`)

* At first the robot's speed scaling was **20 %**, which `/speed_scaling_state_broadcaster/speed_scaling` reported as `20.0`.
  Two wrist_3 runs (12:31, 12:35) moved at 0.2× the command, and `velocity_test` aborted
  them with `tracking error -0.051 rad`. That abort is the safety check working as intended.
  The run at 100 % (12:41) tracked the full profile: 0.075 rad out and back, gain 0.998.
* **Consequence for the MPC (Phase 5):** commands are multiplied by the speed scaling. Either
  require 100 % before streaming, or read `/speed_scaling_state_broadcaster/speed_scaling` and
  refuse to stream, or rescale, when it is not 100.
* Fixed after the session: `plateau_gain` used to report 0.0 for complete out-and-back runs,
  because it took the median over both plateaus. It now uses the first plateau only.

### Gripper

> **Update 2026-12-07:** the lab services are still toggle-only, but `cc_tools gripper` now
> commands widths, force and speed through the Robotiq URCap server (TCP 63352) and reads the
> jaw position and object detection back, so the points below apply only to the toggle fallback.
> Verified on the robot in Session 2 (every grasp of the played game was confirmed by the
> gripper's object detection).

* We have to track the jaw state ourselves. Since `/reset_gripper` also toggles, no command
  puts the gripper in a known state. The gripper wrapper must start from a state the
  operator confirms, and toggle only well above the board.
* A grasp can't be confirmed from jaw width. It has to be confirmed by the camera (e.g. the
  source hole is empty after lifting).
* With the measured fingers, the gripper body clears neighbouring balls by ~30 mm at grasp
  height, and fingers clear neighbouring balls by 8.3 mm (from `board_geometry.yaml`).
* **Not tested yet:** an actual grasp and lift of a ball, open/close duration, and the pad
  friction coefficient, which is still the 0.3 placeholder.

### Board

* Measured wood thickness is 7 mm (nominal 6.35). The insert lip stands ~4 mm above the wood
  (ruler), consistent with the 3.6 mm design value, which is kept.
* `touch_board`: the first attempt had a 14 mm RMS fit because of off-centre touches. The
  second gave 3.6 mm. 56 ↔ 64 measured 373.7 mm (DXF 373.6), so the board matches the DXF.
  Most of the remaining error is at holes 0 and 120, the farthest from the base: tip-height
  spread there was 5.4 mm, from slight tool tilt at full reach.
* Closed fingertips settle ~1.2 mm into the divot cone, below the lip top that `touch_board`
  assumes, so the fitted board z is ~1 mm low. x/y are unaffected, since the cone centres
  the tip. The tape outline on the table marks this placement.

### Named poses (`named_poses.yaml`)

| Pose | tool0 z (m, base frame) | Sees |
|---|---|---|
| `home_position` | 0.76 | whole board + 3 tags |
| `scan_full` | 0.61 | whole board + 3 tags (**used for all bags**) |
| `scan_12`, `scan_23`, `scan_13` | 0.21–0.25 | two tags each |
| `scan_1`, `scan_2`, `scan_3` | 0.04–0.12 | one tag each (close-ups) |

The close-up poses are only 0.04–0.12 m above `base_link`, i.e. ~0.25–0.33 m above the
wood. Don't replay them with `go_to_pose` (no collision checking) unless the arm is already
above the board.

### Labelled bags (all at `scan_full`)

| Bag | Layout | Notes |
|---|---|---|
| `20261203_143034_empty_scan_full` | empty | **`metadata.yaml` missing**: run `ros2 bag reindex` on it before use |
| `20261203_143855_hard_cases_scan_full` | hard_cases | 85 colour / 85 depth frames |
| `20261203_144231_start_scan_full` | start | 110 / 110 |
| `20261203_144632_mixed_1_scan_full` | mixed_1 | 91 / 92 |
| `20261203_144959_mixed_2_scan_full` | mixed_2 | 79 / 79 |
| `20261203_145429_mixed_3_scan_full` | mixed_3 | 108 / 108 |

**The bags' `/tf_static` holds the camera mount from the 13:10 hand-eye run, not the final
14:09 one**, because T2 was not restarted. The difference is ~2 mm. For Phase 6 offline
work, take `tool0 → camera` from `camera_extrinsics.yaml`, not from the bag. Board
registration from the tags in the images is unaffected.

The changed-lighting and hand-over-tag bags were not recorded.

## Open items for Session 2

1. `ros2 bag reindex bags/session1/20261203_143034_empty_scan_full`. If that fails, re-record
   `empty` at `scan_full`.
2. Manual grasp test in freedrive: grasp height, lift, shake, neighbour clearance, open/close
   time, black and white balls. This confirms `pad_friction_coefficient`.
3. Reach check plus refit: `touch_board --holes 60 64 56 0 120 10 22 98 110`.
4. Hand-eye: try recomputing offline from the 12:53 and 14:04 sample files. Otherwise
   recalibrate with more tilt variety, then restart T2.
5. Depth on glass: inspect the bags. If a live check is needed, use RViz at `scan_full`.
6. Optional: the lighting / occlusion bags and a `velocity_test` on wrist_1.
