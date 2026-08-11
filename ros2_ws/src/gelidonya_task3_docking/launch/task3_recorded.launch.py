from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from gelidonya_task3_docking.run_recording import CORE_TOPICS, unique_run_directory


def _launch_setup(context):
    run_directory = unique_run_directory(
        LaunchConfiguration('run_root').perform(context)
    )
    ros_log_directory = run_directory / 'ros'
    bag_directory = run_directory / 'bag'

    task3 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('gelidonya_task3_docking'),
                'launch',
                'task3_docking.launch.py',
            ])
        ),
        launch_arguments={
            'start_zed': LaunchConfiguration('start_zed'),
            'start_mavros': LaunchConfiguration('start_mavros'),
            'actuation_enabled': LaunchConfiguration('actuation_enabled'),
            'task_mode': LaunchConfiguration('task_mode'),
            'fcu_url': LaunchConfiguration('fcu_url'),
        }.items(),
    )

    recorder = ExecuteProcess(
        cmd=[
            'ros2', 'bag', 'record',
            '-o', str(bag_directory),
            *CORE_TOPICS,
        ],
        name='task3_core_recorder',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record_run')),
    )

    return [
        SetEnvironmentVariable('ROS_LOG_DIR', str(ros_log_directory)),
        LogInfo(msg=f'Task3 run directory: {run_directory}'),
        task3,
        recorder,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_zed', default_value='false'),
        DeclareLaunchArgument('start_mavros', default_value='false'),
        DeclareLaunchArgument('actuation_enabled', default_value='false'),
        DeclareLaunchArgument('task_mode', default_value='idle'),
        DeclareLaunchArgument('fcu_url', default_value='serial:///dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0:115200'),
        DeclareLaunchArgument('record_run', default_value='true'),
        DeclareLaunchArgument(
            'run_root',
            default_value='/home/gelidonya_2/task2/logs/task3',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
