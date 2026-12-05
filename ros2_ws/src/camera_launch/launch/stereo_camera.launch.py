# MIT License – see LICENSE in repo root
"""Launch a combined-frame dual-lens USB camera and split it into left/right.

Many cheap USB "stereo" modules (incl. the NOVATEK ASJ ZNX_NVT module used in
this project) only expose ONE real v4l2 capture node (check with
`v4l2-ctl --list-devices` — the second /dev/videoN node for these cameras
typically reports no capture formats at all and cannot be opened as a
second camera). The single node streams both eyes concatenated into one
frame, so this launch starts one v4l2_camera_node plus a splitter node that
un-packs it into /camera/left/image_raw and /camera/right/image_raw.

Publishes:
  /camera/left/image_raw, /camera/right/image_raw
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_device_arg = DeclareLaunchArgument(
        'camera_device',
        default_value='/dev/video2',
        description='V4L2 video device path for the combined-frame dual-lens camera',
    )

    split_mode_arg = DeclareLaunchArgument(
        'split_mode',
        default_value='side_by_side',
        description="How the combined frame packs both eyes: 'side_by_side' or 'top_bottom'",
    )

    combined_camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='combined',
        namespace='camera',
        parameters=[{
            'video_device': LaunchConfiguration('camera_device'),
            'image_size': [1280, 1040],
            # 'image_size': [640, 642],
            'time_per_frame': [1, 30],
            'pixel_format': 'YUYV',
        }],
        remappings=[
            ('image_raw', '/camera/combined/image_raw'),
            ('camera_info', '/camera/combined/camera_info'),
        ],
        output='screen',
    )

    splitter_node = Node(
        package='camera_launch',
        executable='stereo_splitter.py',
        name='stereo_splitter',
        namespace='camera',
        parameters=[{'split_mode': LaunchConfiguration('split_mode')}],
        remappings=[
            ('combined/image_raw', '/camera/combined/image_raw'),
            ('left/image_raw', '/camera/left/image_raw'),
            ('right/image_raw', '/camera/right/image_raw'),
        ],
        output='screen',
    )

    return LaunchDescription([
        camera_device_arg,
        split_mode_arg,
        combined_camera_node,
        splitter_node,
    ])
