"""SDK TCP readback -> state bridge -> monitor/model. Writes disabled by default."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('episode_description'))
    driver = Path(get_package_share_directory('episode_driver'))
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sdk_ip', default_value='127.0.0.1'),
        DeclareLaunchArgument('sdk_port', default_value='12345'),
        DeclareLaunchArgument('sdk_config', default_value=str(driver / 'config/sdk_readonly.yaml')),
        DeclareLaunchArgument('urdf_file', default_value=str(share / 'urdf/demo_six_dof.urdf')),
        DeclareLaunchArgument('joint_mapping_file', default_value=str(share / 'config/demo_joint_mapping.yaml')),
        LogInfo(msg='SDK path: default config is READ ONLY. Default model/mapping are teaching examples, not hardware calibration.'),
        Node(package='episode_driver', executable='motion_server', output='screen',
             namespace=LaunchConfiguration('namespace'), parameters=[
                 LaunchConfiguration('sdk_config'), {
                     'sdk_ip': ParameterValue(LaunchConfiguration('sdk_ip'), value_type=str),
                     'sdk_port': ParameterValue(LaunchConfiguration('sdk_port'), value_type=int),
                 }]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/display.launch.py')),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'rviz': LaunchConfiguration('rviz'),
                'data_source': 'command', 'angle_unit': 'radians',
                'command_state_topic': 'sdk_joint_states',
                'urdf_file': LaunchConfiguration('urdf_file'),
                'joint_mapping_file': LaunchConfiguration('joint_mapping_file'),
            }.items()),
        Node(package='episode_driver', executable='state_monitor', output='screen',
             namespace=LaunchConfiguration('namespace'),
             # 同一 SDK 配置可用 state_timeout_s 设置监控阈值，不再在这里硬编码覆盖。
             parameters=[LaunchConfiguration('sdk_config'), {'hardware_id': 'sdk_tcp'}]),
    ])
