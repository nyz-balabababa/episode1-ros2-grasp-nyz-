"""已有相机和 YOLO → 实际内参/平面/TCP → 厂家笛卡尔 SDK；默认只读。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('episode_vision'))
    defaults = [('namespace', 'vision'), ('geometry_file', str(share / 'config/visual_guidance_hardware.json')),
        ('sdk_config', str(share / 'config/sdk_hardware.yaml')), ('enable_commands', 'false'),
        ('windows_python', '/mnt/d/anconda3/python.exe'), ('windows_port', '12345'), ('sdk_bridge_port', '12349'),
        ('robot_view', 'false'), ('intrinsics_file', ''), ('image_topic', 'camera/color/image_raw')]
    keys = ['namespace', 'sdk_config', 'enable_commands', 'windows_python', 'windows_port', 'sdk_bridge_port']
    sdk = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/sdk_hardware.launch.py')),
                                  launch_arguments={k: LaunchConfiguration(k) for k in keys}.items())
    guidance = Node(package='episode_vision', executable='visual_guidance_hardware.py',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[{'geometry_file': LaunchConfiguration('geometry_file')}])
    camera_info = Node(package='episode_vision', executable='camera_info_publisher.py',
        namespace=LaunchConfiguration('namespace'), output='screen',
        parameters=[{'intrinsics_file': LaunchConfiguration('intrinsics_file'),
            'geometry_file': LaunchConfiguration('geometry_file'), 'image_topic': LaunchConfiguration('image_topic')}])
    handler = RegisterEventHandler(OnProcessExit(target_action=guidance,
        on_exit=[EmitEvent(event=Shutdown(reason='visual guidance exited'))]))
    # 未核实真实模型时不显示教学机器人冒充设备；可查看真实 robot/tool_state 与目标 Pose。
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults] + [handler, sdk, guidance, camera_info])
