"""D05: simulated commands -> D03 state bridge -> D04 model/TF/RViz."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('episode_description'))
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('fail_after_ticks', default_value='-1'),
        DeclareLaunchArgument('goal_timeout_s', default_value='30.0'),
        Node(package='episode_driver', executable='motion_server_sim', output='screen',
             namespace=LaunchConfiguration('namespace'), parameters=[{
                 'goal_timeout_s': ParameterValue(LaunchConfiguration('goal_timeout_s'), value_type=float),
                 'fail_after_ticks': ParameterValue(
                     LaunchConfiguration('fail_after_ticks'), value_type=int)}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/sim_display.launch.py')),
            launch_arguments={
                'rviz': LaunchConfiguration('rviz'),
                'namespace': LaunchConfiguration('namespace'),
                'data_source': 'command', 'angle_unit': 'radians',
            }.items()),
    ])
