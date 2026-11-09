"""真实 Astra 彩色输入 → YOLO 手机检测 → 带框画面；可选接入真实笛卡尔 SDK 视觉引导。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    folder = Path(get_package_share_directory('episode_vision')) / 'launch'
    workspace = Path.home() / 'ros2_ws'
    defaults = [('namespace', 'vision'), ('windows_python', '/mnt/d/anconda3/python.exe'),
        ('camera_name', 'Astra Pro HD Camera'), ('usb_id', 'vid_2bc5&pid_0501'),
        ('bridge_port', '12348'), ('width', '640'), ('height', '480'), ('capture_fps', '15'),
        ('publish_rate_hz', '10'), ('image_topic', 'camera/color/image_raw'),
        ('yolo_python', str(workspace / '.venv-yolo/bin/python')),
        ('weights', str(workspace / 'models/yolo11s.pt')), ('device', 'auto'),
        ('class_ids', '[67]'), ('confidence', '0.35'), ('iou', '0.45'),
        ('imgsz', '640'), ('max_frame_age_s', '1.5'), ('view', 'true'),
        ('guidance', 'false'), ('robot_view', 'false'),
        ('enable_commands', 'false'), ('sdk_bridge_port', '12349'),
        ('geometry_file', str(folder.parent/'config/visual_guidance_hardware.json')),
        ('sdk_config', str(folder.parent/'config/sdk_hardware.yaml'))]
    def include(file, keys, extra=None):
        args = {key: LaunchConfiguration(key) for key in keys}
        args.update(extra or {})
        #每个子启动文件使用独立参数作用域，避免相机 view=false 覆盖检测窗口 view。
        return GroupAction(actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(folder/file)), launch_arguments=args.items())])
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in defaults] + [
        include('live_camera.launch.py', ['namespace', 'windows_python', 'camera_name', 'usb_id',
            'bridge_port', 'width', 'height', 'capture_fps', 'publish_rate_hz', 'image_topic'], {'view': 'false'}),
        include('yolo.launch.py', ['namespace', 'yolo_python', 'weights', 'device', 'class_ids',
            'confidence', 'iou', 'imgsz', 'max_frame_age_s', 'view', 'image_topic']),
        #复用原相机和 YOLO；新增可选后续环节，不改变检测回调。真机路径默认只读，配置齐全后由服务请求显式提交。
        GroupAction(condition=IfCondition(LaunchConfiguration('guidance')), actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(str(folder/'visual_guidance.launch.py')),
                launch_arguments={'namespace': LaunchConfiguration('namespace'),
                    'robot_view': LaunchConfiguration('robot_view'),
                    'enable_commands': LaunchConfiguration('enable_commands'),
                    'geometry_file': LaunchConfiguration('geometry_file'),
                    'sdk_config': LaunchConfiguration('sdk_config'),
                    'sdk_bridge_port': LaunchConfiguration('sdk_bridge_port'),
                    'windows_python': LaunchConfiguration('windows_python')}.items())])])
