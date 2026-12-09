"""Everything for the demo: bringup.launch.py (camera, camera TF, registration, MoveIt) plus
the robot nodes: board_scan (/cc/scan_board), move_ball (/cc/move_ball, /cc/go_to_named_pose,
/cc/safety_stop) and mpc_controller (/cc/mpc_segment).

    ros2 launch cc_bringup game.launch.py [gripper:=auto|socket|toggle|none]
        [launch_mpc:=true] [launch_moveit:=true] [launch_rviz:=true]

Then, in another terminal: `ros2 run cc_game play` (or `cc move 60 64` for single moves).
Run `ros2 run ur7e_utils enable_comms` first, as for bringup.launch.py.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('cc_bringup'), 'launch', 'bringup.launch.py')),
        launch_arguments={'launch_moveit': LaunchConfiguration('launch_moveit'),
                          'launch_rviz': LaunchConfiguration('launch_rviz')}.items(),
    )
    scan = Node(package='cc_perception', executable='board_scan', name='board_scan',
                output='screen')
    move_ball = Node(package='cc_motion', executable='move_ball', name='move_ball',
                     output='screen', parameters=[{'gripper': LaunchConfiguration('gripper')}])
    # One BLAS/OpenMP thread: the MPC's QP is small, and a multi-threaded numpy fights the
    # other nodes for cores. Measured on the lab PC (mpc_sim): solve 33-65 / 175-288 ms
    # mean/max by default vs 4-4.5 / 7-10 ms single-threaded; on the robot it reached 531 ms
    # and the segment aborted. The 50 Hz loop needs < 20 ms.
    mpc = Node(package='cc_mpc', executable='mpc_controller', name='mpc_controller',
               output='screen', condition=IfCondition(LaunchConfiguration('launch_mpc')),
               additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1',
                               'MKL_NUM_THREADS': '1'})
    return LaunchDescription([
        DeclareLaunchArgument('gripper', default_value='',
                              description='auto|socket|toggle|none ("" = motion.yaml)'),
        DeclareLaunchArgument('launch_mpc', default_value='true'),
        DeclareLaunchArgument('launch_moveit', default_value='true'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        bringup,
        scan,
        move_ball,
        mpc,
    ])
