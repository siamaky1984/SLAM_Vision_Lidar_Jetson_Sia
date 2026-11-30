# MIT License – see LICENSE in repo root
"""Launch the GTSAM fusion backend node on its own.

For the full pipeline (camera, lidar, ORB-SLAM3, ICP odometry, and this
node together) see slam_bringup/launch/gtsam_fusion.launch.py.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('gtsam_fusion')
    config_file = os.path.join(pkg_share, 'config', 'gtsam_fusion.yaml')

    gtsam_fusion_node = Node(
        package='gtsam_fusion',
        executable='gtsam_fusion_node',
        name='gtsam_fusion_node',
        parameters=[config_file],
        remappings=[
            ('gtsam/map', '/map'),
            ('gtsam/odom', '/odom_fused'),
            ('gtsam/path', '/path'),
        ],
        output='screen',
    )

    return LaunchDescription([
        gtsam_fusion_node,
    ])
