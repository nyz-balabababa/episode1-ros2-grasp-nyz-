"""D08 真实 UVC 彩色采集 → ROS Image → 可选 rqt 窗口；不启动机械臂或识别。"""
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    def value(name): return LaunchConfiguration(name).perform(context)
    namespace = value('namespace').strip('/')
    topic = value('image_topic')
    full_topic = topic if topic.startswith('/') else '/' + '/'.join(x for x in [namespace, topic] if x)
    bridge_path = Path(get_package_prefix('episode_vision')) / 'lib/episode_vision/windows_camera_bridge.py'
    bridge = ExecuteProcess(cmd=['/usr/bin/python3', '-u', str(bridge_path),
        '--windows-python', value('windows_python'), '--camera-name', value('camera_name'),
        '--usb-id', value('usb_id'), '--port', value('bridge_port'),
        '--width', value('width'), '--height', value('height'), '--fps', value('capture_fps')], output='screen')
    publisher = Node(package='episode_vision', executable='live_camera_publisher',
        namespace=namespace, output='screen', parameters=[{
            'bridge_port': ParameterValue(LaunchConfiguration('bridge_port'), value_type=int),
            'publish_rate_hz': ParameterValue(LaunchConfiguration('publish_rate_hz'), value_type=float),
            'camera_name': value('camera_name'), 'image_topic': topic,
            'frame_id': value('frame_id')}])
    #任一核心进程退出，都关闭同一次启动的采集与 ROS 节点，避免孤立相机进程。
    handlers = [RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason='live camera core process exited'))]))
        for process in [bridge, publisher]]
    viewer = Node(package='rqt_image_view', executable='rqt_image_view',
        arguments=[full_topic], condition=IfCondition(LaunchConfiguration('view')), output='screen')
    handlers.append(RegisterEventHandler(OnProcessExit(target_action=viewer,
        on_exit=[EmitEvent(event=Shutdown(reason='image viewer closed'))])))
    return handlers + [bridge, publisher, viewer]


def generate_launch_description():
    defaults = [('namespace', 'vision'), ('windows_python', '/mnt/d/anconda3/python.exe'),
        ('camera_name', 'Astra Pro HD Camera'), ('usb_id', 'vid_2bc5&pid_0501'),
        ('bridge_port', '12348'), ('width', '640'), ('height', '480'), ('capture_fps', '15'),
        ('publish_rate_hz', '10'), ('image_topic', 'camera/color/image_raw'),
        ('frame_id', 'camera_color_optical_frame'), ('view', 'true')]
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in defaults]
        + [OpaqueFunction(function=nodes)])
