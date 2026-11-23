from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', description='Imported Episode1 MuJoCo scene.xml'),
        DeclareLaunchArgument('policy_url', default_value='ws://127.0.0.1:8765'),
        DeclareLaunchArgument('seed', default_value='1000'),
        DeclareLaunchArgument('instruction', default_value='Pick up the red cube and hold it above the table.'),
        DeclareLaunchArgument('target_color', default_value='auto'),
        DeclareLaunchArgument('feedback_prefix_match', default_value='true'),
        DeclareLaunchArgument('serial_grip_join', default_value='true'),
        DeclareLaunchArgument('python', default_value='', description='Legacy argument; C++ execution needs no Python interpreter'),
        Node(package='episode_vla', executable='vla_simulation', output='screen',
             parameters=[{'scene': LaunchConfiguration('scene'),
                          'policy_url': LaunchConfiguration('policy_url'),
                          'seed': LaunchConfiguration('seed'),
                          'instruction': LaunchConfiguration('instruction'),
                          'target_color': LaunchConfiguration('target_color'),
                          'feedback_prefix_match': ParameterValue(LaunchConfiguration('feedback_prefix_match'), value_type=bool),
                          'serial_grip_join': ParameterValue(LaunchConfiguration('serial_grip_join'), value_type=bool)}]),
    ])
