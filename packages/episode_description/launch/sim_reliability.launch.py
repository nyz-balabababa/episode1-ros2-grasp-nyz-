"""D06 simulation-only reliability experiments; reuses the D05 display chain."""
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
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('goal_timeout_s', default_value='10.0'),
        DeclareLaunchArgument('state_timeout_s', default_value='0.75'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/sim_motion.launch.py')),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'rviz': LaunchConfiguration('rviz'),
                'goal_timeout_s': LaunchConfiguration('goal_timeout_s'),
            }.items()),
        Node(package='episode_driver', executable='state_monitor', output='screen',
             namespace=LaunchConfiguration('namespace'), parameters=[{
                 'hardware_id': 'software_simulation',
                 'state_timeout_s': ParameterValue(
                     LaunchConfiguration('state_timeout_s'), value_type=float)}]),
    ])
