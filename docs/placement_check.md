# Placement check: design

![placement region](figures/placement_region.png)

Reproduce: `python3 tools/placement_analysis/sweep.py && python3 tools/placement_analysis/make_figure.py`. Parameters: `src/cc_bringup/config/placement.yaml`.

## What it decides
After board registration (from `scan_full`), check that the robot can safely reach **every hole** and put the camera over the board centre. If it can't, refuse and tell the user how to move the board.

## How the limits were found
- UR7e product-of-exponentials model from the lab URDF (`prevLabs/lab3/.../ur7e_flattened.urdf`). Checked against all 8 saved poses in `named_poses.yaml`: within ~1 mm.
- The pan joint turns all the way around, so reachability only depends on a hole's **distance r from the base axis**.
- Swept r from 0.05 to 0.95 m. At each r, solved IK with the tool pointing down at grasp height (tip 7 mm above the wood), transit height (120 mm) and scan height (tool0 z = 0.606 m). Then took σ_min of the fingertip Jacobian.
- σ_min peaks at about r = 0.55 m. It falls to zero near the base (shoulder singularity) and near full extension (elbow singularity).
- **Threshold: σ_min ≥ 35 % of peak → every hole must have 0.25 m ≤ r ≤ 0.89 m.** (r_max was 0.87 m, σ_min ≈ 45 %, until Session 2; 0.89 m is where the sweep actually crosses 35 %.) The scan pose works for centres 0.18–0.69 m out, so it never limits.

## Resulting rule of thumb
- A star valley must face the robot. With the valley facing it, the centre must be **0.476–0.574 m** from the base axis.
- Yaw tolerance is tight: about **±7°** at the Session 1 distance, and **±15°** at best (see the figure).
- Session 1 placement passes. Holes run 0.283–0.809 m, the centre is at 0.513 m, and the yaw error is −0.1°. Margins are 3.3 cm on the near side and 6.1 cm on the far side (8.1 cm with r_max 0.89 m).

## Algorithm
1. `T = base_link → board` from registration.
2. For all 121 holes: `p_i = T · (x_i, y_i, 0)` and `r_i = hypot(p_i.x, p_i.y)`.
3. `near = R_IN − min r_i` and `far = max r_i − R_OUT`.
4. `yaw_err = wrap_to(−30°, 30°)(board_yaw − atan2(c_y, c_x))`, where `c` is the board centre. A yaw error of 0 means a valley faces the robot.
5. Pass if `near ≤ 0` and `far ≤ 0`. Then go to the scan pose: tool down, camera over `c`, at the scan height.
6. Otherwise, refuse and print one of these messages (first match wins):
   - `|yaw_err| > YAW_TOL`: **"Board is rotated N° from facing a valley at the robot. Rotate it N° clockwise/counter-clockwise, then press Enter to re-check."** A positive yaw error means turn it clockwise, viewed from above.
   - `near > 0`: **"Board is too close to the robot. Slide it N cm straight away from the base, then press Enter to re-check."**
   - `far > 0`: **"Board is too far from the robot. Slide it N cm straight toward the base, then press Enter to re-check."**
   - If both `near > 0` and `far > 0`, sliding can't fix it, so use the rotate message.

## Config (`src/cc_bringup/config/placement.yaml`)
```yaml
placement_check:
  r_min_m: 0.25           # every hole at least this far from the base axis
  r_max_m: 0.89           # ...and no farther than this
  yaw_tol_deg: 7.0        # rotate-message trigger
  scan_tool0_z_m: 0.606   # camera height for the over-centre scan pose
  sigma_frac: 0.35        # how r_min/r_max were derived (documentation only)
```

## RViz (media #16, #17)
- Two flat rings at wood height, r = 0.25 m and r = 0.89 m. The allowed annulus is shaded green.
- Hole markers are green when inside the annulus and red when outside, so a bad placement shows which holes fail.
- A text marker over the board shows PASS, or the instruction message.
- Implemented in `ros2 run cc_tools placement_view` (`src/cc_tools/cc_tools/placement_view.py`): topic `/cc/placement_view`, live at 2 Hz from the board TF, using `reach.check` so the message is the same as `check_placement`'s. Holes with no IK solution (inside the band) are orange. The IK re-runs only when the board moved more than 2 mm / 0.5°. Tests: `src/cc_tools/test/test_placement_view.py`.

## Caveats to state in the talk
- 35 % of peak σ_min is a design choice. Tightening it narrows the band.
- This is singularity-based reachability. It does not check collisions between the forearm and the base for very close holes.
- The scan pose treats the camera as being at tool0. The real camera offset is a few cm.

## Implementation (2026-12-07)
- `src/cc_tools/cc_tools/reach.py`: the annulus rule and messages above, plus an **IK check**: every hole is solved with the tool pointing down the board normal, at grasp and at transit height (`cc_tools/ur_kin.py`, the same POE model), so joint limits and a tilted board are covered too. The slide amount includes a 1 cm margin and is rounded up to whole cm.
- Used by `ros2 run cc_tools check_placement` (re-register, check, "press Enter to re-check" loop), by `go_to_pose` (refuses `--hole` targets when it fails, warns for named poses), and by `board_registration`, which publishes `placement_ok` / `placement_message` in `/cc/registration_status` for every pose (annulus only, cached per pose).
- `registration.yaml prior.position_fixed: false`: a board that moved from the `touch_board` placement is no longer withheld; only height and tilt are still enforced.
- Tests: `src/cc_tools/test/test_motion.py`. Following the printed slide advice makes a too-close or too-far board pass.
