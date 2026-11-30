# MIT License – see LICENSE in repo root
"""Launch two v4l2_camera nodes (left/right) for a USB stereo rig.

Publishes:
  /camera/left/image_raw,  /camera/left/camera_info
  /camera/right/image_raw, /camera/right/camera_info
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    left_device_arg = DeclareLaunchArgument(
        'left_camera_device',
        default_value='/dev/video0',
        description='V4L2 video device path for the left camera',
    )

    right_device_arg = DeclareLaunchArgument(
        'right_camera_device',
        default_value='/dev/video2',
        description='V4L2 video device path for the right camera',
    )

    common_params = {
        'image_size': [640, 480],
        'time_per_frame': [1, 15],
        'pixel_format': 'YUYV',
    }

    left_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='left',
        namespace='camera',
        parameters=[dict(common_params, video_device=LaunchConfiguration('left_camera_device'))],
        remappings=[
            ('image_raw', '/camera/left/image_raw'),
            ('camera_info', '/camera/left/camera_info'),
        ],
        output='screen',
    )

    right_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='right',
        namespace='camera',
        parameters=[dict(common_params, video_device=LaunchConfiguration('right_camera_device'))],
        remappings=[
            ('image_raw', '/camera/right/image_raw'),
            ('camera_info', '/camera/right/camera_info'),
        ],
        output='screen',
    )

    return LaunchDescription([
        left_device_arg,
        right_device_arg,
        left_node,
        right_node,
    ])
