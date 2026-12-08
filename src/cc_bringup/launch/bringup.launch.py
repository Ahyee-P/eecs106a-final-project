"""Session bring-up: RealSense (aligned depth) + camera mount TF + board registration +
MoveIt/RViz.

    ros2 launch cc_bringup bringup.launch.py [launch_moveit:=true] [launch_rviz:=true]
                                             [launch_registration:=true]

The robot nodes (move_ball, board_scan, mpc_controller) are in game.launch.py, which
includes this file.

Run `ros2 run ur7e_utils enable_comms` in its own terminal FIRST (robot driver connection);
it is not included here, matching the lab convention.
Unlike the lab launch files, a node exiting does not shut everything down, so a crashed
helper does not take the camera and MoveIt with it.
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
    ur_type = LaunchConfiguration('ur_type')
    launch_moveit = LaunchConfiguration('launch_moveit')
    launch_rviz = LaunchConfiguration('launch_rviz')

    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'align_depth.enable': 'true',
            'pointcloud.enable': 'false',
            'enable_gyro': 'false',
            'enable_accel': 'false',
        }.items(),
    )

    camera_tf = Node(package='cc_tools', executable='camera_tf', name='camera_tf',
                     output='screen')

    registration = Node(package='cc_registration', executable='board_registration',
                        name='board_registration', output='screen',
                        condition=IfCondition(LaunchConfiguration('launch_registration')))

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ur_moveit_config'), 'launch', 'ur_moveit.launch.py')),
        launch_arguments={'ur_type': ur_type, 'launch_rviz': launch_rviz}.items(),
        condition=IfCondition(launch_moveit),
    )

    return LaunchDescription([
        DeclareLaunchArgument('ur_type', default_value='ur7e'),
        DeclareLaunchArgument('launch_moveit', default_value='true'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('launch_registration', default_value='true'),
        realsense,
        camera_tf,
        registration,
        moveit,
    ])
