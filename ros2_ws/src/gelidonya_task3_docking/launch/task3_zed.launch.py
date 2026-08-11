"""Canonical, non-actuating Task 3 ZED2i camera and static TF launch."""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


ZED_PARAMETER_OVERRIDES = ';'.join((
    'general.grab_resolution:=HD720',
    'general.grab_frame_rate:=30',
    'general.pub_frame_rate:=30.0',
    'depth.depth_mode:=NEURAL_LIGHT',
    'depth.depth_stabilization:=0',
    'depth.publish_point_cloud:=false',
    'pos_tracking.pos_tracking_enabled:=false',
    'sensors.publish_imu:=false',
    'sensors.publish_imu_raw:=false',
))


def generate_launch_description():
    zed_launch = PathJoinSubstitution([
        FindPackageShare('zed_wrapper'), 'launch', 'zed_camera.launch.py'
    ])

    return LaunchDescription([
        # This publisher owns only the measured vessel mounting transform.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='task3_zed_mount_tf',
            arguments=[
                '--x', '0.305', '--y', '0.000', '--z', '0.190',
                '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
                '--frame-id', 'base_link',
                '--child-frame-id', 'zed_camera_link',
            ],
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(zed_launch),
            launch_arguments={
                'camera_model': 'zed2i',
                # The official installed xacro/RSP owns the ZED internal chain.
                'publish_urdf': 'true',
                # Keep runtime odometry, map, and IMU TF publishers disabled.
                'publish_tf': 'false',
                'publish_map_tf': 'false',
                'publish_imu_tf': 'false',
                'param_overrides': ZED_PARAMETER_OVERRIDES,
            }.items(),
        ),
    ])
