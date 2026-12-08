# Published by board_registration alongside the base_link -> board TF.

std_msgs/Header header
bool valid                           # false until a pose passing all checks exists
int32[] tag_ids_used                 # tags contributing to the current estimate
float32 reprojection_rms_px          # RMS corner reprojection error of the joint fit
float32 confidence                   # 0..1 (degraded when only 2 tags are visible)
bool locked                          # true when frozen (board assumed static)
geometry_msgs/PoseStamped board_pose # base_link -> board
bool placement_ok                    # every hole within the arm's reach band (placement check)
string placement_message             # OK summary, or how to move the board
