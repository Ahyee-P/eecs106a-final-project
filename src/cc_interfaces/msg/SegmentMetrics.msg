# Per-segment metrics, identical for MPC and baseline so they can be compared directly.

string segment                  # DESCEND_TO_GRASP | LIFT_OUT | DESCEND_TO_RELEASE | RETREAT
string controller               # "mpc" or "baseline"
uint8 hole_id
float32 duration_s
float32 max_lateral_deviation_m # max TCP xy distance from the hole axis
uint32 corridor_violations      # samples outside the corridor (r_corridor; funnel-shaped above the balls)
float32 min_tip_height_m        # lowest fingertip z in the board frame
float32 final_position_error_m
float32 peak_tcp_accel_mps2
float32 peak_tcp_jerk_mps3
# MPC only (zeros for the baseline)
uint32 solver_calls
float32 solve_time_mean_ms
float32 solve_time_max_ms
uint32 deadline_misses
uint32 slack_active_steps       # steps where any soft-constraint slack was > 0
