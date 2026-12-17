# MIT License – see LICENSE in repo root
"""Top-level launch: GTSAM-fused SLAM pipeline (camera + lidar).

Replaces the mutually-exclusive `use_orb_slam3` XOR lidar-ICP design in
slam_fusion.launch.py (RTAB-Map path) with a single pipeline where both
odometry sources run concurrently and are fused by gtsam_fusion_node.

Usage:
    ros2 launch slam_bringup gtsam_fusion.launch.py
    ros2 launch slam_bringup gtsam_fusion.launch.py camera_mode:=stereo
    ros2 launch slam_bringup gtsam_fusion.launch.py use_rviz:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # ── Launch arguments ──
    camera_mode_arg = DeclareLaunchArgument(
        'camera_mode', default_value='mono',
        description="Camera mode: 'mono' or 'stereo'")

    camera_device_arg = DeclareLaunchArgument(
        'camera_device', default_value='/dev/video2',
        description='V4L2 video device path. Default is the mono EMeet C960 webcam (/dev/video2). Use /dev/video0 for the ASJ stereo module.')

    stereo_split_mode_arg = DeclareLaunchArgument(
        'stereo_split_mode', default_value='side_by_side',
        description="How the combined stereo frame packs both eyes: 'side_by_side' or 'top_bottom'")

    vocabulary_file_arg = DeclareLaunchArgument(
        'vocabulary_file', default_value='',
        description='Path to ORB vocabulary file (empty = package default)')

    lidar_serial_arg = DeclareLaunchArgument(
        'lidar_serial', default_value='/dev/ttyUSB0',
        description='RPLIDAR serial port')

    lidar_baudrate_arg = DeclareLaunchArgument(
        'lidar_baudrate', default_value='115200',
        description='RPLIDAR baud rate')

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz', default_value='false',
        description='Launch RViz alongside the pipeline')

    is_mono = PythonExpression(["'", LaunchConfiguration('camera_mode'), "' == 'mono'"])
    is_stereo = PythonExpression(["'", LaunchConfiguration('camera_mode'), "' == 'stereo'"])
    camera_device_value = PythonExpression([
        "( '", LaunchConfiguration('camera_device'), "' if '", LaunchConfiguration('camera_device'), "' != 'auto' else '/dev/video2' if '", LaunchConfiguration('camera_mode'), "' == 'mono' else '/dev/video0' )"
    ])

    # 1. Static TF (base_link → camera_link, base_link → laser)
    static_tf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('tf_broadcasters'), 'launch', 'static_tf.launch.py'
            ])
        ),
    )

    # 2a. Mono camera
    mono_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('camera_launch'), 'launch', 'camera.launch.py'
            ])
        ),
        launch_arguments={
            'camera_device': camera_device_value,
        }.items(),
        condition=IfCondition(is_mono),
    )

    # 2b. Stereo (combined-frame dual-lens camera, split into left/right)
    stereo_camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('camera_launch'), 'launch', 'stereo_camera.launch.py'
            ])
        ),
        launch_arguments={
            'camera_device': camera_device_value,
            'split_mode': LaunchConfiguration('stereo_split_mode'),
        }.items(),
        condition=IfCondition(is_stereo),
    )

    # 3. RPLIDAR
    rplidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('rplidar_launch'), 'launch', 'rplidar.launch.py'
            ])
        ),
        launch_arguments={
            'lidar_serial': LaunchConfiguration('lidar_serial'),
            'lidar_baudrate': LaunchConfiguration('lidar_baudrate'),
        }.items(),
    )

    # 4. Lidar ICP odometry (always on — fused with visual odometry, not a fallback)
    icp_odom_node = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        parameters=[{
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'wait_for_transform': 0.2,
            'Icp/PointToPlane': 'true',
            'Icp/VoxelSize': '0.05',
            'Icp/MaxCorrespondenceDistance': '0.1',
            'Icp/PM': 'true',
            'Icp/PMOutlierRatio': '0.95',
            'Odom/Strategy': '0',
            'Odom/ResetCountdown': '1',
            'Odom/ScanKeyFrameThr': '0.9',
        }],
        remappings=[('scan', '/scan')],
        output='screen',
    )

    # 5a. ORB-SLAM3 mono (publishes /vo)
    orb_slam3_mono_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('orb_slam3_wrapper'), 'launch', 'orb_slam3_mono.launch.py'
            ])
        ),
        condition=IfCondition(is_mono),
    )

    # 5b. ORB-SLAM3 stereo (publishes /vo)
    orb_slam3_stereo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('orb_slam3_wrapper'), 'launch', 'orb_slam3_stereo.launch.py'
            ])
        ),
        condition=IfCondition(is_stereo),
    )

    # 6. GTSAM fusion backend: consumes /odom (lidar ICP) + /vo (ORB-SLAM3),
    #    publishes gtsam/odom, gtsam/map, gtsam/path, and the map->odom TF.
    gtsam_fusion_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('gtsam_fusion'), 'launch', 'gtsam_fusion.launch.py'
            ])
        ),
    )

    # 7. RViz (optional)
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('slam_bringup'), 'launch', 'rviz.launch.py'
            ])
        ),
        launch_arguments={
            'camera_mode': LaunchConfiguration('camera_mode'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        camera_mode_arg,
        camera_device_arg,
        stereo_split_mode_arg,
        vocabulary_file_arg,
        lidar_serial_arg,
        lidar_baudrate_arg,
        use_rviz_arg,
        static_tf_launch,
        mono_camera_launch,
        stereo_camera_launch,
        rplidar_launch,
        icp_odom_node,
        orb_slam3_mono_launch,
        orb_slam3_stereo_launch,
        gtsam_fusion_launch,
        rviz_launch,
    ])
