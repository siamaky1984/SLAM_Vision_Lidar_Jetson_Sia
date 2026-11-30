# MIT License – see LICENSE in repo root
"""Launch ORB-SLAM3 stereo node with project config.

NOTE: the "stereo" executable (zang09/ORB_SLAM3_ROS2, package name
"orbslam3") takes vocabulary path, settings path, and a "do_rectify"
bool as positional CLI arguments — NOT ROS 2 parameters. It subscribes
to "camera/left" and "camera/right" (resolved below to the stereo_camera
topics published by camera_launch/stereo_camera.launch.py).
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
        default_value=os.path.join(pkg_share, 'config', 'stereo_camera.yaml'),
        description='Path to the ORB-SLAM3 (OpenCV FileStorage) stereo settings file')

    do_rectify_arg = DeclareLaunchArgument(
        'do_rectify',
        default_value='false',
        description='Rectify images in-node using LEFT./RIGHT. maps from settings_file')

    orb_slam3_node = Node(
        package='orbslam3',
        executable='stereo',
        name='orb_slam3_stereo_node',
        arguments=[
            LaunchConfiguration('vocabulary_file'),
            LaunchConfiguration('settings_file'),
            LaunchConfiguration('do_rectify'),
        ],
        remappings=[
            ('camera/left', '/camera/left/image_raw'),
            ('camera/right', '/camera/right/image_raw'),
        ],
        output='screen',
    )

    return LaunchDescription([
        vocabulary_file_arg,
        settings_file_arg,
        do_rectify_arg,
        orb_slam3_node,
    ])
