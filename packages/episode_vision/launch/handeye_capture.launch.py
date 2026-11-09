"""小板 + 真实 get_T 配对采样；只读 SDK，由用户手动改变机器人姿态。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('episode_vision'))
    defaults = [('namespace','vision'), ('board_file',str(share/'config/charuco_handeye_10mm.json')),
        ('intrinsics_file',str(share/'config/intrinsics_astra_640x480.json')),
        ('measured_square_m','0.0'), ('output_dir',''), ('sdk_config',str(share/'config/sdk_hardware.yaml')),
        ('windows_python','/mnt/d/anconda3/python.exe'), ('windows_port','12345'), ('sdk_bridge_port','12349')]
    sdk = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/sdk_hardware.launch.py')),
        launch_arguments={**{k:LaunchConfiguration(k) for k in ('namespace','sdk_config','windows_python','windows_port','sdk_bridge_port')},
                          'enable_commands':'false'}.items())
    collector = Node(package='episode_vision',executable='handeye_collector.py',namespace=LaunchConfiguration('namespace'),
        output='screen',parameters=[{**{k:LaunchConfiguration(k) for k in ('board_file','intrinsics_file','output_dir')},
            'measured_square_m':ParameterValue(LaunchConfiguration('measured_square_m'),value_type=float)}])
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults]+[RegisterEventHandler(OnProcessExit(target_action=collector,on_exit=[EmitEvent(event=Shutdown(reason='handeye collector exited'))])),sdk,collector])
