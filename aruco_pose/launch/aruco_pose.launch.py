"""Start both ArUco nodes: detection (/get_aruco_pose) and select-and-transform
(/select_transform_pose)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    launch_dir = os.path.join(get_package_share_directory('aruco_pose'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    get_aruco_pose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'get_aruco_pose.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    select_transform_pose = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'select_transform_pose.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    return LaunchDescription([
        declare_use_sim_time,
        get_aruco_pose,
        select_transform_pose,
    ])
