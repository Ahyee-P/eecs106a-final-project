# Session 3: T2 (`game.launch.py`) log excerpts

The MPC-relevant output of the two T2 launches on 2026-12-13, taken from the ROS log files on the
lab PC (`~/.ros/log/`, not in git). **Excerpts, not the full log:** every `mpc_controller` line
(start-up, one summary per completed segment, refusals) and every `move_ball` warning or error.
Times are lab-PC local time. What they mean: [session3_results.md](session3_results.md).

## First launch (15:39): single moves, checklist M1

Files: `python3_1625987_1797205145058.log` (mpc_controller), `python3_1625984_1797205144932.log` (move_ball).

```text
15:39:05.567 [INFO] [mpc_controller] mpc_controller ready: dt 0.03 s, horizon 13, corridor 3.0 mm (funnel above 47.8 mm), logs in /home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/bags/mpc
15:40:59.553 [INFO] [mpc_controller] DESCEND_TO_GRASP h60: 2.80 s, max lateral 2.69 mm, final error 0.08 mm, solve 11.3/37.7 ms, 0 misses, 0 slack steps
15:41:03.125 [INFO] [mpc_controller] LIFT_OUT h60: 2.78 s, max lateral 0.19 mm, final error 0.10 mm, solve 12.3/38.9 ms, 0 misses, 0 slack steps
15:41:10.700 [INFO] [mpc_controller] DESCEND_TO_RELEASE h64: 2.72 s, max lateral 2.08 mm, final error 0.12 mm, solve 14.1/37.7 ms, 0 misses, 0 slack steps
15:41:14.470 [INFO] [mpc_controller] RETREAT h64: 2.72 s, max lateral 0.14 mm, final error 0.10 mm, solve 14.2/33.4 ms, 0 misses, 0 slack steps
15:41:55.277 [INFO] [mpc_controller] DESCEND_TO_GRASP h64: 2.78 s, max lateral 2.47 mm, final error 0.04 mm, solve 13.0/36.0 ms, 0 misses, 0 slack steps
15:41:58.891 [INFO] [mpc_controller] LIFT_OUT h64: 2.79 s, max lateral 0.21 mm, final error 0.12 mm, solve 13.7/41.9 ms, 0 misses, 0 slack steps
15:42:06.441 [INFO] [mpc_controller] DESCEND_TO_RELEASE h60: 2.71 s, max lateral 2.94 mm, final error 0.04 mm, solve 11.7/32.0 ms, 0 misses, 0 slack steps
15:42:10.208 [INFO] [mpc_controller] RETREAT h60: 2.70 s, max lateral 0.20 mm, final error 0.12 mm, solve 11.0/27.5 ms, 0 misses, 0 slack steps
15:43:50.287 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 5.2 mm off the hole axis, 1.2 mm from the start height (tol 3.0 mm)
15:43:50.292 [WARN] [move_ball] MPC DESCEND_TO_GRASP: TCP not at the segment start: 5.2 mm off the hole axis, 1.2 mm from the start height (tol 3.0 mm)
15:43:50.293 [WARN] [move_ball] DESCEND_TO_GRASP: MPC could not start; running the baseline instead
15:43:53.877 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 5.2 mm off the hole axis, 1.4 mm from the start height (tol 3.0 mm)
15:43:53.884 [WARN] [move_ball] MPC LIFT_OUT: TCP not at the segment start: 5.2 mm off the hole axis, 1.4 mm from the start height (tol 3.0 mm)
15:43:53.885 [WARN] [move_ball] LIFT_OUT: MPC could not start; running the baseline instead
15:44:01.509 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 8.2 mm off the hole axis, 1.3 mm from the start height (tol 3.0 mm)
15:44:01.514 [WARN] [move_ball] MPC DESCEND_TO_RELEASE: TCP not at the segment start: 8.2 mm off the hole axis, 1.3 mm from the start height (tol 3.0 mm)
15:44:01.519 [WARN] [move_ball] DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
15:44:05.219 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 8.2 mm off the hole axis, 1.5 mm from the start height (tol 3.0 mm)
15:44:05.230 [WARN] [move_ball] MPC RETREAT: TCP not at the segment start: 8.2 mm off the hole axis, 1.5 mm from the start height (tol 3.0 mm)
15:44:05.230 [WARN] [move_ball] RETREAT: MPC could not start; running the baseline instead
```

## Second launch (15:47): the MPC and baseline trial sequences

Files: `python3_1633383_1797205645068.log` (mpc_controller), `python3_1633381_1797205644905.log` (move_ball).

```text
15:47:25.271 [INFO] [mpc_controller] mpc_controller ready: dt 0.03 s, horizon 13, corridor 3.0 mm (funnel above 47.8 mm), logs in /home/cc/ee106a/fa26/class/ee106a-aek/ros_workspaces/eecs106a-final-project/bags/mpc
15:47:56.788 [INFO] [mpc_controller] DESCEND_TO_GRASP h60: 2.79 s, max lateral 2.76 mm, final error 0.05 mm, solve 14.4/46.8 ms, 1 misses, 0 slack steps
15:48:00.365 [INFO] [mpc_controller] LIFT_OUT h60: 2.78 s, max lateral 0.20 mm, final error 0.14 mm, solve 10.4/37.1 ms, 0 misses, 0 slack steps
15:48:07.145 [INFO] [mpc_controller] DESCEND_TO_RELEASE h61: 2.71 s, max lateral 2.66 mm, final error 0.06 mm, solve 11.6/29.7 ms, 0 misses, 0 slack steps
15:48:11.032 [INFO] [mpc_controller] RETREAT h61: 2.71 s, max lateral 0.20 mm, final error 0.10 mm, solve 10.4/29.6 ms, 0 misses, 0 slack steps
15:48:24.309 [INFO] [mpc_controller] DESCEND_TO_GRASP h61: 2.78 s, max lateral 3.00 mm, final error 0.04 mm, solve 12.3/35.5 ms, 0 misses, 0 slack steps
15:48:27.958 [INFO] [mpc_controller] LIFT_OUT h61: 2.80 s, max lateral 0.20 mm, final error 0.12 mm, solve 10.3/32.5 ms, 0 misses, 0 slack steps
15:48:31.691 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.1 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:48:31.701 [WARN] [move_ball] DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
15:48:31.701 [WARN] [move_ball] MPC DESCEND_TO_RELEASE: TCP not at the segment start: 3.1 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:48:35.397 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.2 mm off the hole axis, 1.0 mm from the start height (tol 3.0 mm)
15:48:35.414 [WARN] [move_ball] MPC RETREAT: TCP not at the segment start: 3.2 mm off the hole axis, 1.0 mm from the start height (tol 3.0 mm)
15:48:35.419 [WARN] [move_ball] RETREAT: MPC could not start; running the baseline instead
15:48:51.507 [INFO] [mpc_controller] DESCEND_TO_GRASP h64: 2.80 s, max lateral 2.24 mm, final error 0.11 mm, solve 12.6/30.6 ms, 0 misses, 0 slack steps
15:48:55.137 [INFO] [mpc_controller] LIFT_OUT h64: 2.79 s, max lateral 0.15 mm, final error 0.10 mm, solve 14.5/36.7 ms, 0 misses, 0 slack steps
15:49:03.342 [INFO] [mpc_controller] DESCEND_TO_RELEASE h56: 2.72 s, max lateral 2.99 mm, final error 0.08 mm, solve 12.7/37.6 ms, 0 misses, 0 slack steps
15:49:07.095 [INFO] [mpc_controller] RETREAT h56: 2.73 s, max lateral 0.16 mm, final error 0.08 mm, solve 13.3/40.9 ms, 0 misses, 0 slack steps
15:49:18.733 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.1 mm off the hole axis, 1.1 mm from the start height (tol 3.0 mm)
15:49:18.739 [WARN] [move_ball] MPC DESCEND_TO_GRASP: TCP not at the segment start: 3.1 mm off the hole axis, 1.1 mm from the start height (tol 3.0 mm)
15:49:18.740 [WARN] [move_ball] DESCEND_TO_GRASP: MPC could not start; running the baseline instead
15:49:22.272 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.2 mm off the hole axis, 1.3 mm from the start height (tol 3.0 mm)
15:49:22.284 [WARN] [move_ball] MPC LIFT_OUT: TCP not at the segment start: 3.2 mm off the hole axis, 1.3 mm from the start height (tol 3.0 mm)
15:49:22.286 [WARN] [move_ball] LIFT_OUT: MPC could not start; running the baseline instead
15:49:33.523 [INFO] [mpc_controller] DESCEND_TO_RELEASE h64: 2.70 s, max lateral 2.36 mm, final error 0.04 mm, solve 15.4/33.3 ms, 0 misses, 0 slack steps
15:49:37.345 [INFO] [mpc_controller] RETREAT h64: 2.71 s, max lateral 0.16 mm, final error 0.09 mm, solve 11.9/31.6 ms, 0 misses, 0 slack steps
15:49:46.884 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.1 mm off the hole axis, 0.5 mm from the start height (tol 3.0 mm)
15:49:46.894 [WARN] [move_ball] MPC DESCEND_TO_GRASP: TCP not at the segment start: 3.1 mm off the hole axis, 0.5 mm from the start height (tol 3.0 mm)
15:49:46.897 [WARN] [move_ball] DESCEND_TO_GRASP: MPC could not start; running the baseline instead
15:49:50.499 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.2 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:49:50.515 [WARN] [move_ball] MPC LIFT_OUT: TCP not at the segment start: 3.2 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:49:50.518 [WARN] [move_ball] LIFT_OUT: MPC could not start; running the baseline instead
15:49:57.377 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.0 mm off the hole axis, 0.6 mm from the start height (tol 3.0 mm)
15:49:57.384 [WARN] [move_ball] MPC DESCEND_TO_RELEASE: TCP not at the segment start: 3.0 mm off the hole axis, 0.6 mm from the start height (tol 3.0 mm)
15:49:57.385 [WARN] [move_ball] DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
15:50:01.078 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.2 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:50:01.094 [WARN] [move_ball] MPC RETREAT: TCP not at the segment start: 3.2 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:50:01.097 [WARN] [move_ball] RETREAT: MPC could not start; running the baseline instead
15:50:17.305 [INFO] [mpc_controller] DESCEND_TO_GRASP h4: 2.79 s, max lateral 2.87 mm, final error 0.08 mm, solve 11.6/29.7 ms, 0 misses, 0 slack steps
15:50:20.781 [INFO] [mpc_controller] LIFT_OUT h4: 2.78 s, max lateral 0.15 mm, final error 0.06 mm, solve 10.9/37.1 ms, 0 misses, 0 slack steps
15:50:27.581 [INFO] [mpc_controller] DESCEND_TO_RELEASE h0: 2.72 s, max lateral 2.87 mm, final error 0.13 mm, solve 12.1/36.6 ms, 0 misses, 0 slack steps
15:50:31.431 [INFO] [mpc_controller] RETREAT h0: 2.69 s, max lateral 0.16 mm, final error 0.08 mm, solve 11.5/38.2 ms, 0 misses, 0 slack steps
15:50:44.405 [INFO] [mpc_controller] DESCEND_TO_GRASP h120: 2.80 s, max lateral 2.18 mm, final error 0.02 mm, solve 10.3/36.0 ms, 0 misses, 0 slack steps
15:50:48.153 [INFO] [mpc_controller] LIFT_OUT h120: 2.80 s, max lateral 0.16 mm, final error 0.08 mm, solve 12.4/32.9 ms, 0 misses, 0 slack steps
15:50:54.959 [INFO] [mpc_controller] DESCEND_TO_RELEASE h116: 2.71 s, max lateral 2.37 mm, final error 0.06 mm, solve 13.9/33.2 ms, 0 misses, 0 slack steps
15:50:58.798 [INFO] [mpc_controller] RETREAT h116: 2.71 s, max lateral 0.13 mm, final error 0.10 mm, solve 11.6/40.4 ms, 0 misses, 0 slack steps
15:51:12.044 [INFO] [mpc_controller] DESCEND_TO_GRASP h116: 2.79 s, max lateral 2.09 mm, final error 0.02 mm, solve 11.2/28.5 ms, 0 misses, 0 slack steps
15:51:15.713 [INFO] [mpc_controller] LIFT_OUT h116: 2.79 s, max lateral 0.18 mm, final error 0.06 mm, solve 12.0/43.4 ms, 1 misses, 0 slack steps
15:51:22.513 [INFO] [mpc_controller] DESCEND_TO_RELEASE h120: 2.70 s, max lateral 1.88 mm, final error 0.06 mm, solve 12.0/29.4 ms, 0 misses, 0 slack steps
15:51:26.417 [INFO] [mpc_controller] RETREAT h120: 2.70 s, max lateral 0.16 mm, final error 0.04 mm, solve 8.9/25.5 ms, 0 misses, 0 slack steps
15:51:37.425 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.7 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:51:37.446 [WARN] [move_ball] MPC DESCEND_TO_GRASP: TCP not at the segment start: 3.7 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:51:37.450 [WARN] [move_ball] DESCEND_TO_GRASP: MPC could not start; running the baseline instead
15:51:41.089 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.8 mm off the hole axis, 0.8 mm from the start height (tol 3.0 mm)
15:51:41.098 [WARN] [move_ball] MPC LIFT_OUT: TCP not at the segment start: 3.8 mm off the hole axis, 0.8 mm from the start height (tol 3.0 mm)
15:51:41.100 [WARN] [move_ball] LIFT_OUT: MPC could not start; running the baseline instead
15:51:48.062 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.5 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:51:48.071 [WARN] [move_ball] MPC DESCEND_TO_RELEASE: TCP not at the segment start: 3.5 mm off the hole axis, 0.7 mm from the start height (tol 3.0 mm)
15:51:48.073 [WARN] [move_ball] DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
15:51:51.877 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.7 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:51:51.893 [WARN] [move_ball] MPC RETREAT: TCP not at the segment start: 3.7 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:51:51.895 [WARN] [move_ball] RETREAT: MPC could not start; running the baseline instead
15:52:06.583 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.3 mm off the hole axis, 0.8 mm from the start height (tol 3.0 mm)
15:52:06.596 [WARN] [move_ball] MPC DESCEND_TO_GRASP: TCP not at the segment start: 3.3 mm off the hole axis, 0.8 mm from the start height (tol 3.0 mm)
15:52:06.602 [WARN] [move_ball] DESCEND_TO_GRASP: MPC could not start; running the baseline instead
15:52:10.160 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.5 mm off the hole axis, 1.0 mm from the start height (tol 3.0 mm)
15:52:10.172 [WARN] [move_ball] MPC LIFT_OUT: TCP not at the segment start: 3.5 mm off the hole axis, 1.0 mm from the start height (tol 3.0 mm)
15:52:10.174 [WARN] [move_ball] LIFT_OUT: MPC could not start; running the baseline instead
15:52:17.197 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.5 mm off the hole axis, 0.6 mm from the start height (tol 3.0 mm)
15:52:17.212 [WARN] [move_ball] MPC DESCEND_TO_RELEASE: TCP not at the segment start: 3.5 mm off the hole axis, 0.6 mm from the start height (tol 3.0 mm)
15:52:17.213 [WARN] [move_ball] DESCEND_TO_RELEASE: MPC could not start; running the baseline instead
15:52:21.045 [ERROR] [mpc_controller] mpc_segment -> 1: TCP not at the segment start: 3.6 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:52:21.059 [WARN] [move_ball] MPC RETREAT: TCP not at the segment start: 3.6 mm off the hole axis, 0.9 mm from the start height (tol 3.0 mm)
15:52:21.064 [WARN] [move_ball] RETREAT: MPC could not start; running the baseline instead
15:52:37.649 [INFO] [mpc_controller] DESCEND_TO_GRASP h22: 2.78 s, max lateral 1.98 mm, final error 0.12 mm, solve 13.3/42.5 ms, 1 misses, 0 slack steps
15:52:41.330 [INFO] [mpc_controller] LIFT_OUT h22: 2.80 s, max lateral 0.17 mm, final error 0.08 mm, solve 12.3/30.2 ms, 0 misses, 0 slack steps
15:52:48.481 [INFO] [mpc_controller] DESCEND_TO_RELEASE h33: 2.71 s, max lateral 2.50 mm, final error 0.05 mm, solve 13.3/33.3 ms, 0 misses, 0 slack steps
15:52:52.303 [INFO] [mpc_controller] RETREAT h33: 2.70 s, max lateral 0.16 mm, final error 0.13 mm, solve 15.6/38.6 ms, 0 misses, 0 slack steps
15:53:04.402 [INFO] [mpc_controller] DESCEND_TO_GRASP h33: 2.77 s, max lateral 2.66 mm, final error 0.05 mm, solve 13.5/33.8 ms, 0 misses, 0 slack steps
15:53:08.117 [INFO] [mpc_controller] LIFT_OUT h33: 2.78 s, max lateral 0.18 mm, final error 0.10 mm, solve 13.4/39.8 ms, 0 misses, 0 slack steps
15:53:15.289 [INFO] [mpc_controller] DESCEND_TO_RELEASE h22: 2.70 s, max lateral 2.32 mm, final error 0.15 mm, solve 11.5/28.9 ms, 0 misses, 0 slack steps
15:53:19.132 [INFO] [mpc_controller] RETREAT h22: 2.70 s, max lateral 0.19 mm, final error 0.13 mm, solve 12.7/43.1 ms, 0 misses, 0 slack steps
```
