from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('python', description='Absolute Python executable from the VLA venv (package installed with pip -e)'),
        DeclareLaunchArgument('scene', description='Imported Episode1 MuJoCo scene.xml'),
        DeclareLaunchArgument('policy_url', default_value='ws://127.0.0.1:8765'),
        ExecuteProcess(cmd=[LaunchConfiguration('python'), '-m', 'episode_vla.ros_node', '--ros-args',
                            '-p', ['scene:=', LaunchConfiguration('scene')],
                            '-p', ['policy_url:=', LaunchConfiguration('policy_url')]], output='screen')
    ])
