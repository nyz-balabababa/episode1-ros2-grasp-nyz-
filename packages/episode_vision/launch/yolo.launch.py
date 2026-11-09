"""独立 YOLO 检测节点：订阅已有图像话题，可选显示带框画面，不启动相机或机械臂。"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def nodes(context):
    def value(name): return LaunchConfiguration(name).perform(context)
    python = Path(value('yolo_python')).expanduser()
    weights = Path(value('weights')).expanduser()
    if not python.is_file() or not weights.is_file():
        raise ValueError('YOLO Python or local weights missing; see docs/D09-yolo.md')
    namespace = value('namespace').strip('/')
    classes = yaml.safe_load(value('class_ids'))
    if not isinstance(classes, list) or any(type(x) is not int or not 0 <= x < 80 for x in classes):
        raise ValueError('class_ids must be a list of COCO IDs, default [67]')
    parameters = {'weights': str(weights), 'device': value('device'),
        'image_topic': value('image_topic'), 'confidence': float(value('confidence')),
        'iou': float(value('iou')), 'imgsz': int(value('imgsz')),
        'max_frame_age_s': float(value('max_frame_age_s'))}
    #空列表显式选择全部 COCO 类别；默认 [67] 只检测手机。
    parameters['all_classes'] = not classes
    if classes: parameters['class_ids'] = classes
    detector = Node(package='episode_vision', executable='yolo_detector.py',
        prefix=str(python), namespace=namespace, output='screen', parameters=[parameters])
    topic = '/' + '/'.join(x for x in [namespace, 'detections/image'] if x)
    viewer = Node(package='rqt_image_view', executable='rqt_image_view', arguments=[topic],
        condition=IfCondition(LaunchConfiguration('view')), output='screen')
    handlers = [RegisterEventHandler(OnProcessExit(target_action=process,
        on_exit=[EmitEvent(event=Shutdown(reason='YOLO detector or viewer exited'))]))
        for process in [detector, viewer]]
    return handlers + [detector, viewer]


def generate_launch_description():
    workspace = Path.home() / 'ros2_ws'
    defaults = [('namespace', 'vision'), ('yolo_python', str(workspace / '.venv-yolo/bin/python')),
        ('weights', str(workspace / 'models/yolo11s.pt')), ('device', 'auto'),
        ('image_topic', 'camera/color/image_raw'), ('class_ids', '[67]'),
        ('confidence', '0.35'), ('iou', '0.45'), ('imgsz', '640'),
        ('max_frame_age_s', '1.5'), ('view', 'true')]
    return LaunchDescription([DeclareLaunchArgument(name, default_value=value) for name, value in defaults]
        + [OpaqueFunction(function=nodes)])
