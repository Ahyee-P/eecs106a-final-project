# State of one board hole as seen by perception.

uint8 EMPTY=0
uint8 BLACK=1
uint8 RED=2
uint8 YELLOW=3
uint8 GREEN=4
uint8 BLUE=5
uint8 WHITE=6
uint8 UNKNOWN=255

uint8 hole_id            # id from board_geometry.yaml (0..120)
uint8 state              # one of the constants above
float32 confidence       # 0..1 for the reported state
float32 occupancy_height # median depth-derived surface height above the lip [m]; NaN if no valid depth
