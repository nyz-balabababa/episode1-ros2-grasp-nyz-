"""D04: 状态读取 -> 关节映射 -> robot_state_publisher -> RViz。默认转发 SDK 状态，不生成模拟位置。"""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def validate_model_mapping(urdf_file, mapping_file):
    """提前拒绝模型与关节名不匹配，避免窗口打开后模型静止却没有清楚原因。"""
    description = Path(urdf_file).read_text()
    robot = ET.fromstring(description)
    if robot.tag != "robot":
        raise ValueError("URDF root must be robot")
    joints = {joint.attrib["name"]: joint for joint in robot.findall("joint")}
    links = {link.attrib["name"] for link in robot.findall("link")}
    children = {joint.find("child").attrib["link"] for joint in joints.values()}
    roots = links - children
    if len(roots) != 1:
        raise ValueError("URDF must have one root link")
    config = yaml.safe_load(Path(mapping_file).read_text())
    parameters = config["/**"]["ros__parameters"]
    targets = parameters["target_joint_names"]
    if len(targets) != 6 or len(set(targets)) != 6:
        raise ValueError("mapping must define six distinct target joints")
    for name in targets:
        if name not in joints or joints[name].attrib["type"] not in ("revolute", "continuous"):
            raise ValueError("mapped rotational joint not found in URDF: " + str(name))
    return description, roots.pop()


def launch_nodes(context):
    urdf_file = LaunchConfiguration("urdf_file").perform(context)
    mapping_file = LaunchConfiguration("joint_mapping_file").perform(context)
    description, root_link = validate_model_mapping(urdf_file, mapping_file)
    namespace = LaunchConfiguration("namespace")
    share = Path(get_package_share_directory("episode_description"))
    return [
        LogInfo(msg="URDF: " + urdf_file + "; root: " + root_link),
        LogInfo(msg="Default teaching model is not a calibrated Episode1 model."),
        Node(
            package="episode_driver", executable="state_publisher",
            namespace=namespace, output="screen",
            condition=IfCondition(LaunchConfiguration("start_driver")),
            parameters=[{
                "data_source": ParameterValue(LaunchConfiguration("data_source"), value_type=str),
                "command_state_topic": ParameterValue(LaunchConfiguration("command_state_topic"), value_type=str),
                "publish_rate_hz": ParameterValue(
                    LaunchConfiguration("publish_rate_hz"), value_type=float),
                "angle_unit": ParameterValue(LaunchConfiguration("angle_unit"), value_type=str),
                "sdk_ip": ParameterValue(LaunchConfiguration("sdk_ip"), value_type=str),
                "sdk_port": ParameterValue(LaunchConfiguration("sdk_port"), value_type=int),
                "timeout_ms": ParameterValue(LaunchConfiguration("timeout_ms"), value_type=int),
            }],
            remappings=[("joint_states", "raw_joint_states")],
        ),
        Node(
            package="episode_driver", executable="joint_state_mapper",
            namespace=namespace, output="screen", parameters=[mapping_file]),
        Node(
            package="robot_state_publisher", executable="robot_state_publisher",
            namespace=namespace, output="screen",
            parameters=[{"robot_description": description}]),
        Node(
            package="rviz2", executable="rviz2", namespace=namespace, output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
            arguments=["-d", str(share / "rviz/demo.rviz"), "-f", root_link],
            remappings=[("/robot_description", "robot_description")]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory("episode_description"))
    defaults = [
        ("urdf_file", str(share / "urdf/demo_six_dof.urdf")),
        ("joint_mapping_file", str(share / "config/demo_joint_mapping.yaml")),
        ("rviz", "true"), ("start_driver", "true"), ("namespace", ""),
        ("data_source", "command"), ("command_state_topic", "sdk_joint_states"), ("publish_rate_hz", "10.0"),
        ("angle_unit", "radians"), ("sdk_ip", "127.0.0.1"),
        ("sdk_port", "12345"), ("timeout_ms", "1000"),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in defaults]
        + [OpaqueFunction(function=launch_nodes)]
    )
