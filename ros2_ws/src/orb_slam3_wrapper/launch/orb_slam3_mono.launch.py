# MIT License – see LICENSE in repo root
"""Launch ORB-SLAM3 monocular node with project config.

NOTE: the "mono" executable (zang09/ORB_SLAM3_ROS2, package name "orbslam3")
takes the vocabulary and settings file paths as positional CLI arguments,
NOT as ROS 2 parameters — it never calls declare_parameter() for them. The
node subscribes to the topic "camera" (resolved here to /camera/image_raw).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('orb_slam3_wrapper')

    vocabulary_file_arg = DeclareLaunchArgument(
        'vocabulary_file',
        default_value=os.path.expanduser('~/ORB_SLAM3/Vocabulary/ORBvoc.txt'),
        description='Path to the ORB vocabulary file')

    settings_file_arg = DeclareLaunchArgument(
        'settings_file',
        default_value=os.path.join(pkg_share, 'config', 'mono_camera.yaml'),
        description='Path to the ORB-SLAM3 (OpenCV FileStorage) camera settings file')

    orb_slam3_node = Node(
        package='orbslam3',              # upstream package name
        executable='mono',               # monocular executable
        name='orb_slam3_mono_node',
        arguments=[
            LaunchConfiguration('vocabulary_file'),
            LaunchConfiguration('settings_file'),
        ],
        remappings=[
            ('camera', '/camera/image_raw'),
        ],
        output='screen',
    )

    return LaunchDescription([
        vocabulary_file_arg,
        settings_file_arg,
        orb_slam3_node,
    ])
