"""Where is the board right now? (ROS helper shared by the motion tools.)

Sources:
  tf         base_link -> board from board_registration (live; follows the board if it moves)
  placement  board_placement.yaml from touch_board (fixed; only right if the board has not
             moved since it was touched off)
  auto       tf if it is fresh, else fail with instructions (never silently uses a stale pose)
"""

import time

from cc_tools import paths
from cc_tools import transforms as tf


class BoardPoseError(RuntimeError):
    pass


def from_placement_file():
    p = paths.load_yaml('board_placement.yaml')
    T = tf.T_from_xyz_quat(p['translation_m'], p['quaternion_xyzw'])
    return T, f"board_placement.yaml (touch_board {p.get('captured', '?')})"


def from_tf(node, tfr, max_age_s, base='base_link', board='board', wait_s=2.0):
    from rclpy.duration import Duration
    from rclpy.time import Time

    from cc_tools.ros_util import stamp_to_sec, transform_msg_to_T
    t0 = time.monotonic()
    last = None
    while time.monotonic() - t0 < wait_s:
        try:
            msg = tfr.buffer.lookup_transform(base, board, Time(), timeout=Duration(seconds=0.2))
            age = node.get_clock().now().nanoseconds * 1e-9 - stamp_to_sec(msg.header.stamp)
            if age <= max_age_s:
                return transform_msg_to_T(msg.transform), f'TF {base}->{board} ({age:.1f} s old)'
            last = f'TF {base}->{board} is {age:.1f} s old (> {max_age_s} s)'
        except Exception as e:  # noqa: BLE001
            last = f'no TF {base}->{board} ({type(e).__name__})'
        time.sleep(0.1)
    raise BoardPoseError(last or 'no board TF')


def get(node, tfr, source='auto', max_age_s=2.0):
    """(T_base_board, description). Raises BoardPoseError with what to do."""
    if source == 'placement':
        return from_placement_file()
    try:
        return from_tf(node, tfr, max_age_s)
    except BoardPoseError as e:
        raise BoardPoseError(
            f'{e}. Start the registration (`ros2 run cc_registration board_registration`) and '
            'let it see the tags, or pass --board-source placement to use the touch_board '
            'pose (only valid if the board has not moved since it was touched off).') from None
