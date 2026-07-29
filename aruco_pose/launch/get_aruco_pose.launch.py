import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Change 'aruco_pose' to your actual package name if different.
    default_config = os.path.join(
        get_package_share_directory('aruco_pose'),
        'config',
        'aruco_params.yaml'
    )

    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to the YAML file with node parameters'
    )

    get_pose_node = Node(
        package='aruco_pose',
        executable='get_aruco_pose',
        name='get_aruco_pose',
        output='screen',
        parameters=[LaunchConfiguration('config_file')],
    )

    return LaunchDescription([
        config_arg,
        get_pose_node,
    ])