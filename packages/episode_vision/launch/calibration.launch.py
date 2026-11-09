"""订阅已有原始彩色图，显示 ChArUco 角点；不启动相机或机械臂，默认不保存。"""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def viewer(context):
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    topic = '/' + '/'.join(part for part in [namespace, 'calibration/image'] if part)
    return [Node(package='rqt_image_view', executable='rqt_image_view',
                 condition=IfCondition(LaunchConfiguration('view')), arguments=[topic], output='screen')]


def generate_launch_description():
    board = Path(get_package_share_directory('episode_vision')) / 'config/charuco_a4.json'
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='vision'),
        DeclareLaunchArgument('image_topic', default_value='camera/color/image_raw'),
        DeclareLaunchArgument('board_file', default_value=str(board)),
        DeclareLaunchArgument('output_dir', default_value=''),
        DeclareLaunchArgument('measured_square_m', default_value='0.0'),
        DeclareLaunchArgument('view', default_value='true'),
        Node(package='episode_vision', executable='charuco_observer',
             namespace=LaunchConfiguration('namespace'), output='screen', parameters=[{
                 'board_file': LaunchConfiguration('board_file'), 'image_topic': LaunchConfiguration('image_topic'),
                 'output_dir': LaunchConfiguration('output_dir'),
                 'measured_square_m': ParameterValue(LaunchConfiguration('measured_square_m'), value_type=float)}]),
        OpaqueFunction(function=viewer),
    ])
