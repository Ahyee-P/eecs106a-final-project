# Robot Session 3 results (2026-12-13): MPC vs baseline

The first session in which the MPC ran on the robot, and the robot comparison against the
baseline. Design and the offline retune that made it possible:
[mpc_design.md](../mpc_design.md). Raw data (git-ignored): `bags/moves/moves_20261213.jsonl`,
`bags/moves/sequence_20261213_154746.jsonl` (MPC run), `bags/moves/sequence_20261213_155343.jsonl`
(baseline run), `bags/mpc/20261213_*.csv` (40 MPC segment logs). T2 log excerpts:
[session3_t2_log.md](session3_t2_log.md).

## Headline

* **The MPC completed 40 of 40 segments it started, with no aborts.** All 27 moves of the day
  succeeded and every grasp held on the first attempt.
* **Same tracking and speed as the baseline, much smoother:** peak fingertip jerk about 7×
  lower on the descents and 13–17× lower on the lifts, with segment durations unchanged.
* **Two limitations:** 20 of the 60 segments the MPC was asked to run fell back to the baseline
  (the arm was 3.0–8.2 mm off the hole axis at the segment start, the tolerance is 3.0 mm), and
  the two controllers disagree by 2–3 mm (once 5–8 mm) about where the hole axis is (see below).

## Set-up

After the session the config was switched back to the glass marbles (the committed defaults); the
ping pong values below are noted in the comments of the config files.

* **Balls:** six 40 mm ping pong balls, not the 25.4 mm glass marbles of Sessions 1–2. The
  config was changed for them (`board_physical.yaml`, `motion.yaml`, `gripper.yaml`):

  | | marbles | ping pong |
  |---|---|---|
  | open width | 33.4 mm | 48 mm (stroke 50 mm) |
  | closing target / force | 18 mm / ~37 N | 30 mm / 20 N (minimum) |
  | jaw speed | 0.5 | 0.3 |
  | grasp fingertip height | 7 mm | 12 mm (ball centre at 17.8 mm) |
  | precision segments start at | 60 mm | 75 mm (ball tops at 37.8 mm) |
  | corridor radius | 3.0 mm | 3.0 mm |

  With 40 mm balls in neighbouring holes the open fingers would overlap them (hole pitch 46.7
  mm), so the generator option `ball.neighbour_diameter_in: 0` declares the holes around a moved
  ball empty. The trials respect that.
* **Trials:** [trials_pingpong.yaml](../../src/cc_bringup/config/trials_pingpong.yaml), 6
  out-and-back pairs (12 moves): 60↔61, 64↔56, 0↔4, 120↔116, 10↔24, 22↔33. Run once with
  `--controller mpc` (15:47–15:53), then with `--controller baseline` (15:53–15:59). Before
  them, single moves on the MPC (checklist M1): 60→64 and 64→60 ran on it; a third, 60→64 at
  15:43, fell back to the baseline in all four segments (5.2–8.2 mm off the axis, see below).
  T2 was restarted before the sequences (15:47).
* **MPC:** `dt` 0.03 s, horizon 13 (the 2026-12-13 retune), one BLAS thread, the full stack running.
* **Registration:** touch correction captured 15:25, 7 holes, 2.32 mm RMS after correction
  (max 3.39 mm). Gripper calibration captured 15:33.

## MPC vs baseline per segment

Scored by the same code (`cc_tools.metrics`) from the joint states. Baseline: 68 segments
(48 from the baseline run and the 20 MPC fallbacks). MPC: 40 segments.

| segment | controller | n | max lateral, mean / max (mm) | corridor violations | final error, mean / max (mm) | peak accel (m/s²) | peak jerk (m/s³) | duration (s) |
|---|---|---|---|---|---|---|---|---|
| DESCEND_TO_GRASP | baseline | 17 | 0.17 / 0.21 | 0 | 0.13 / 0.17 | 2.15 | 654 | 2.81 |
| | MPC | 10 | 2.49 / 3.00 | 0 | 0.06 / 0.12 | 1.87 | 82 | 2.79 |
| LIFT_OUT | baseline | 17 | 0.11 / 0.14 | 0 | 0.07 / 0.14 | 1.95 | 445 | 2.81 |
| | MPC | 10 | 0.18 / 0.21 | 0 | 0.10 / 0.14 | 0.53 | 34 | 2.79 |
| DESCEND_TO_RELEASE | baseline | 17 | 0.17 / 0.21 | 0 | 0.16 / 0.21 | 1.94 | 498 | 2.71 |
| | MPC | 10 | 2.50 / 2.99 | 0 | 0.08 / 0.15 | 1.77 | 81 | 2.71 |
| RETREAT | baseline | 17 | 0.09 / 0.14 | 0 | 0.06 / 0.10 | 2.09 | 586 | 2.71 |
| | MPC | 10 | 0.17 / 0.20 | 0 | 0.10 / 0.13 | 0.50 | 35 | 2.71 |

Peak acceleration and jerk are means over the segments (the baseline's largest single jerk
was 2999 m/s³, the MPC's 112). Lowest fingertip height on the descents: 11.9 mm for both (grasp
target 12 mm, floor 5.6 mm).

**MPC real-time figures (40 segments):** mean solve 8.9–15.6 ms per segment (12.3 ms overall),
segment maximum median 35.8 ms, worst 46.8 ms against the 45 ms deadline. 3 missed deadlines in
total, at most 1 in a segment (an abort needs 4). Slack steps: 0. The robot's solve times are
about 5× the offline single-thread figure; `mpc_sim --load 4` slightly underestimates them.

## Reading it

* **Smoothness is the clear, measured difference.** The baseline follows dense joint waypoints
  through the trajectory controller; the MPC penalises acceleration and its rate. The lift
  segments, which start from rest at the hole, show it most: 0.5 vs 2 m/s² and 35 vs 450–590 m/s³.
* **The MPC's "max lateral" of 2–3 mm on the descents is the start offset, not wandering:** each
  descent starts 2–3 mm off the axis (as the MPC measures it, below) and the MPC re-centres in the
  wide upper part of the funnel, then finishes 0.06–0.08 mm from the target. No corridor
  violations for either controller.
* **The two controllers do not use the same hole axis.** Both use the same board pose (live
  registration + touch correction), but each corrects the kinematic model with a measured tool0
  pose taken at a different place: `move_ball` once per move, at the move's start pose (C from
  the scan/return pose), and plans and scores the baseline with it; `mpc_controller` at the start
  of each segment, above the hole. The model error is not constant over the workspace, so the two
  differ by about 2–3 mm above a hole. The baseline's 0.1–0.2 mm is tracking against its own plan
  and cannot see this; the MPC's correction is taken locally, so it is probably the more accurate
  one, which would put the baseline's grasps 2–3 mm off centre. **Not verified:** the baseline
  segments log no joint traces to re-score, and nothing measured the ball's position. The final
  errors above are therefore not a fair accuracy comparison between the two; the smoothness and
  timing figures are.
* **Fallbacks:** 20 of the 60 segments the MPC was asked to run went to the baseline
  (`mpc_fallback_before_motion`): in the MPC sequence 16 of 48 (all of 0→4, 10→24 and 24→10, and
  two segments each of 61→60 and 56→64), plus all four of the third single move. Every refusal in
  the T2 log is the start check, after a transit or a baseline segment: 3.0–3.8 mm off the axis
  in the sequence, 5.2 mm (pick) and 8.2 mm (place) in the single move, against a 3.0 mm
  tolerance. The same disagreement; the 5–8 mm case shows it is not always small:
  ```
  [mpc_controller]: mpc_segment -> 1: TCP not at the segment start: 3.1 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
  [move_ball]: DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
  ```
  All refusals with times: [session3_t2_log.md](session3_t2_log.md).

## Problems and open items

1. **Model correction per segment.** Refreshing C from the tool0 pose at the handoff, and
   replanning the vertical segment from there, would put both controllers on the same (local)
   axis and remove the fallbacks. Simpler stop-gap: `mpc.yaml` `node.start_tolerance_m` 3 → 5 mm
   (the funnel at the 75 mm start height allows ~11 mm); it covers the sequence's 3.0–3.8 mm, not
   the 8.2 mm of the single move. Neither was done; the baseline numbers
   above would change with the first.
2. **The gripper squeezes the ping pong balls.** It reads 35.8–37.6 mm (mean 36.7) on a 40 mm
   ball, while on the 25.4 mm marbles it read 24.8–25.8 mm, so the width reading is right and the
   balls deform 2.4–4.2 mm at the Hand-E's minimum force (20 N). The grasps all held; check the
   balls for dents. A wider closing target would limit the squeeze but may stop the gripper
   reporting an object.
3. **Timing margin is thin.** One segment's worst solve (46.8 ms) passed the 45 ms deadline. If
   misses grow (more load on the PC), `dt` 0.04 / horizon 10 doubles the margin at the cost of
   weaker rejection of large bumps ([mpc_design.md](../mpc_design.md#offline-retune-2026-12-13-on-the-lab-pc)).
4. Board perception was not used (trained on marbles); moves were run without `--verify`.
