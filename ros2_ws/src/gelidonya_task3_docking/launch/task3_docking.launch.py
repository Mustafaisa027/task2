from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource,PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    share=FindPackageShare('gelidonya_task3_docking'); cfg=lambda n:PathJoinSubstitution([share,'config',n])
    common=[cfg('docking.yaml'),cfg('tag_map.yaml'),cfg('topics.yaml'),{'actuation_enabled':LaunchConfiguration('actuation_enabled'),'task_mode':LaunchConfiguration('task_mode')}]
    # Optional includes are off by default to prevent duplicate device nodes.
    return LaunchDescription([
      DeclareLaunchArgument('start_zed',default_value='false'),DeclareLaunchArgument('start_mavros',default_value='false'),
      DeclareLaunchArgument('actuation_enabled',default_value='false'),DeclareLaunchArgument('task_mode',default_value='idle'),
      DeclareLaunchArgument('fcu_url',default_value='serial:///dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0:115200'),
      IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([share,'launch','task3_zed.launch.py'])),condition=IfCondition(LaunchConfiguration('start_zed'))),
      IncludeLaunchDescription(
          AnyLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('mavros'),'launch','apm.launch'])),
          launch_arguments={
              'fcu_url':LaunchConfiguration('fcu_url'),
              # MAVROS 2.14 XML include otherwise inherited the root namespace
              # in the live stack, exposing /state instead of /mavros/state.
              'namespace':'mavros',
          }.items(),
          condition=IfCondition(LaunchConfiguration('start_mavros')),
      ),
      Node(package='gelidonya_task3_docking',executable='perception_node',name='task3_perception',parameters=common,output='screen'),
      Node(package='gelidonya_task3_docking',executable='docking_node',name='task3_docking',parameters=common,output='screen')])
