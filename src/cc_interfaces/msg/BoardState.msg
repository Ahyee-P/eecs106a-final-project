# Full board snapshot. holes[i].hole_id == i.

std_msgs/Header header               # stamp of the newest image used
cc_interfaces/HoleState[] holes
float32 registration_confidence      # 0..1, from the board registration used for projection
uint32 num_frames                    # images fused for this snapshot
