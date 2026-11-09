"""启动真实 SDK 读回和笛卡尔接口。默认只读；不启动上位机、不回零。"""
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def nodes(context):
    def value(k): return LaunchConfiguration(k).perform(context)
    enabled = value('enable_commands').lower() == 'true'
    options = [value('sdk_config'), {'sdk_ip': '127.0.0.1', 'sdk_port': int(value('sdk_bridge_port')),
                                  'enable_commands': enabled}]
    bridge = ExecuteProcess(cmd=['/usr/bin/python3', '-u', str(Path(get_package_prefix('episode_vision')) /
        'lib/episode_vision/windows_sdk_bridge.py'), '--windows-python', value('windows_python'),
        '--port', value('sdk_bridge_port'), '--upstream-port', value('windows_port')]
        + (['--enable-commands'] if enabled else []), output='screen')
    robot = Node(package='episode_vision', executable='sdk_robot_node.py', namespace=value('namespace'),
                 parameters=options, output='screen')
    handlers = [RegisterEventHandler(OnProcessExit(target_action=p,
        on_exit=[EmitEvent(event=Shutdown(reason='hardware SDK core exited'))])) for p in (bridge, robot)]
    return handlers + [bridge, robot]


def generate_launch_description():
    share = Path(get_package_share_directory('episode_vision'))
    defaults = [('namespace', 'vision'), ('windows_python', '/mnt/d/anconda3/python.exe'),
                ('windows_port', '12345'), ('sdk_bridge_port', '12349'), ('enable_commands', 'false'),
                ('sdk_config', str(share / 'config/sdk_hardware.yaml'))]
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults] + [OpaqueFunction(function=nodes)])
