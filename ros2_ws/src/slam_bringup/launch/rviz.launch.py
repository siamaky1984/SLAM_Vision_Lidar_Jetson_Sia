# MIT License – see LICENSE in repo root
"""Launch RViz2 with a mono or stereo display config."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _select_rviz_config(context, *args, **kwargs):
    pkg_share = get_package_share_directory('slam_bringup')
    camera_mode = context.launch_configurations.get('camera_mode', 'mono')
    if camera_mode == 'stereo':
        rviz_config = os.path.join(pkg_share, 'rviz', 'stereo_camera.rviz')
    else:
        rviz_config = os.path.join(pkg_share, 'rviz', 'mono_camera.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
    )
    return [rviz_node]


def generate_launch_description():
    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode',
        default_value='mono',
        description='Camera mode: mono or stereo. Selects the RViz layout.'
    )

    return LaunchDescription([
        camera_mode_arg,
        OpaqueFunction(function=_select_rviz_config),
    ])
