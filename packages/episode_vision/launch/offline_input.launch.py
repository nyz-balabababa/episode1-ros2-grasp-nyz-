"""D08 离线图像输入：独立启动，不包含机械臂、SDK、识别或运动请求。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='vision'),
        DeclareLaunchArgument('input_path', description='Existing local image/video file; required'),
        DeclareLaunchArgument('source_type', default_value='image'),
        DeclareLaunchArgument('publish_rate_hz', default_value='5.0'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='camera/color/image_raw'),
        DeclareLaunchArgument('frame_id', default_value='offline_camera_optical_frame'),
        Node(package='episode_vision', executable='offline_image_publisher', output='screen',
             namespace=LaunchConfiguration('namespace'), parameters=[{
                 'input_path': ParameterValue(LaunchConfiguration('input_path'), value_type=str),
                 'source_type': ParameterValue(LaunchConfiguration('source_type'), value_type=str),
                 'publish_rate_hz': ParameterValue(LaunchConfiguration('publish_rate_hz'), value_type=float),
                 'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool),
                 'image_topic': ParameterValue(LaunchConfiguration('image_topic'), value_type=str),
                 'frame_id': ParameterValue(LaunchConfiguration('frame_id'), value_type=str),
             }]),
    ])
