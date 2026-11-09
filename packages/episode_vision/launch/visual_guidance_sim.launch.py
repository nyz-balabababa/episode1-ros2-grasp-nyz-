"""接已有 detections -> 几何/IK -> 原 SDK motion_server -> 本地协议模拟对端。
不启动相机/YOLO，不连接 Windows 上位机；正常识别链只需 include 本文件。
"""
import importlib.util
from pathlib import Path
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown, OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    namespace = value('namespace').strip('/')
    share = Path(get_package_share_directory('episode_vision'))
    path = Path(get_package_prefix('episode_vision'))/'lib/episode_vision/sdk_sim_peer.py'
    spec = importlib.util.spec_from_file_location('episode_sdk_sim_peer', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    peer = module.SdkSimPeer()
    def cleanup(context, *args, **kwargs):
        peer.close()
        return []
    robot_namespace = '/'.join(x for x in [namespace, 'robot'] if x)
    model = Path(value('robot_model_file'))
    #仅当前启动拥有的随机回环对端可执行教学写入；真实 SDK 默认只读配置不做修改。
    sdk = Node(package='episode_driver', executable='motion_server', namespace=robot_namespace,
        output='screen', parameters=[{
            'sdk_ip': '127.0.0.1', 'sdk_port': peer.server_address[1],
            'sdk_enable_commands': True, 'sdk_angle_unit': 'degrees',
            'sdk_timeout_ms': 300, 'sdk_state_timeout_s': .75,
            'sdk_goal_tolerance_rad': .001, 'sdk_stop_tolerance_rad': .0001,
            'sdk_stop_timeout_s': 3., 'goal_timeout_s': 20.,
            'sdk_lower_limits_rad': [-3.141592653589793]*6,
            'sdk_upper_limits_rad': [3.141592653589793]*6,
            'sdk_max_speed_ratio': .2, 'sdk_motion_ack_policy': 'duration_seconds',
            'sdk_ack_policy': 'vendor_fixed_duration'}])
    guidance = Node(package='episode_vision', executable='visual_guidance', namespace=namespace,
        output='screen', parameters=[{'geometry_file': value('geometry_file'),
            'robot_model_file': str(model), 'execution_target': 'sdk_mock'}])
    try:
        description = model.read_text()
    except Exception:
        peer.close()
        raise
    display = Node(package='robot_state_publisher', executable='robot_state_publisher',
        namespace=namespace, parameters=[{'robot_description': description}],
        remappings=[('joint_states', 'guidance/model_joint_states'),('/tf','tf'),('/tf_static','tf_static')], output='screen')
    viewer = Node(package='rviz2', executable='rviz2', namespace=namespace,
        arguments=['-d', str(share/'config/visual_guidance.rviz')],
        remappings=[('/tf','tf'),('/tf_static','tf_static')],
        condition=IfCondition(LaunchConfiguration('robot_view')), output='screen')
    handlers = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]
    handlers += [RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason='visual guidance core exited'))])) for process in [sdk,guidance,display]]
    return handlers + [sdk,guidance,display,viewer]


def generate_launch_description():
    share=Path(get_package_share_directory('episode_vision'))
    model=Path(get_package_share_directory('episode_description'))/'urdf/demo_six_dof.urdf'
    defaults=[('namespace','vision'),('geometry_file',str(share/'config/visual_guidance_teaching.json')),
        ('robot_model_file',str(model)),('robot_view','false')]
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults]+[OpaqueFunction(function=nodes)])
