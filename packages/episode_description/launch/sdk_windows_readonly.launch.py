"""当前 NAT + Windows 回环上位机的只读入口；不改变 SDK 任务流程，不允许桥接写命令。"""
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    driver_share = Path(get_package_share_directory('episode_driver'))
    description_share = Path(get_package_share_directory('episode_description'))
    bridge = Path(get_package_prefix('episode_driver')) / 'lib/episode_driver/windows_readonly_bridge.py'
    bridge_process = ExecuteProcess(cmd=['/usr/bin/python3', str(bridge),
                            '--windows-python', LaunchConfiguration('windows_python'),
                            '--listen-port', LaunchConfiguration('bridge_port'),
                            '--upstream-port', LaunchConfiguration('windows_port')], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('windows_python', default_value='/mnt/d/anconda3/python.exe',
                              description='Existing Windows Python as a WSL path; override on another machine'),
        DeclareLaunchArgument('windows_port', default_value='12345'),
        DeclareLaunchArgument('bridge_port', default_value='12346'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
        RegisterEventHandler(OnProcessExit(target_action=bridge_process,
            on_exit=[EmitEvent(event=Shutdown(reason='readonly bridge exited'))])),
        bridge_process,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description_share / 'launch/sdk_motion.launch.py')),
            launch_arguments={
                'namespace': LaunchConfiguration('namespace'),
                'rviz': LaunchConfiguration('rviz'),
                'sdk_ip': '127.0.0.1', 'sdk_port': LaunchConfiguration('bridge_port'),
                'sdk_config': str(driver_share / 'config/sdk_episode1_readonly.yaml'),
            }.items()),
    ])
