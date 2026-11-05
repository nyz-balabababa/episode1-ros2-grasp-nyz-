#!/usr/bin/env python3
"""D04 离线闭环：fake -> mapper -> robot_state_publisher -> TF，不连接上位机。"""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "80"

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
import yaml

SHARE = Path(get_package_share_directory("episode_description"))


def stamp_key(message):
    return message.header.stamp.sec, message.header.stamp.nanosec


def expected_tool_translation(q):
    # 独立计算教学模型的前向运动学；不作为真实机械臂的运动学模型。
    matrix = np.eye(4)
    origins = [0.08, 0.16, 0.22, 0.20, 0.09, 0.08]
    axes = ["z", "y", "y", "x", "y", "x"]
    for angle, height, axis in zip(q, origins, axes):
        translation = np.eye(4)
        translation[2, 3] = height
        c, s = math.cos(angle), math.sin(angle)
        rotation = np.eye(4)
        if axis == "z":
            rotation[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
        elif axis == "y":
            rotation[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        else:
            rotation[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]
        matrix = matrix @ translation @ rotation
    tool = np.eye(4)
    tool[2, 3] = 0.07
    return (matrix @ tool)[:3, 3]


def run_case(label, mapping_file):
    parameters = yaml.safe_load(Path(mapping_file).read_text())["/**"]["ros__parameters"]
    namespace = "/episode_d04_" + str(os.getpid()) + "_" + label
    observer = rclpy.create_node("d04_observer_" + label)
    raw = {}
    mapped = []
    observer.create_subscription(
        JointState, namespace + "/raw_joint_states", lambda msg: raw.update({stamp_key(msg): msg}), 10)
    observer.create_subscription(
        JointState, namespace + "/joint_states", mapped.append, 10)
    buffer = Buffer()
    listener = TransformListener(buffer, observer)
    log = tempfile.TemporaryFile(mode="w+")
    process = subprocess.Popen(
        ["ros2", "launch", "episode_description", "sim_display.launch.py",
         "rviz:=false", "namespace:=" + namespace, "joint_mapping_file:=" + str(mapping_file)],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 12
        matches = []
        while time.monotonic() < deadline:
            rclpy.spin_once(observer, timeout_sec=0.05)
            if process.poll() is not None:
                raise AssertionError("launch exited before states arrived")
            matches = [
                msg for msg in mapped if stamp_key(msg) in raw and buffer.can_transform(
                    "demo_base_link", "demo_tool_link", Time.from_msg(msg.header.stamp))]
            if len(matches) >= 3:
                break
        assert len(matches) >= 3, "did not receive matching states and complete TF chain"
        for message in matches:
            source = raw[stamp_key(message)]
            by_name = dict(zip(source.name, source.position))
            expected = [
                sign * by_name[name] + offset for name, sign, offset in zip(
                    parameters["source_joint_names"],
                    parameters["directions"], parameters["zero_offsets_rad"])]
            assert list(message.name) == parameters["target_joint_names"]
            assert np.allclose(message.position, expected, atol=1e-12)
            assert stamp_key(message) == stamp_key(source)
            transform = buffer.lookup_transform(
                "demo_base_link", "demo_tool_link", Time.from_msg(message.header.stamp))
            actual = transform.transform.translation
            assert np.allclose(
                [actual.x, actual.y, actual.z], expected_tool_translation(message.position),
                atol=1e-6), "TF does not match the teaching URDF kinematics"
        assert list(matches[0].position) != list(matches[-1].position)
        print("PASS " + label + ": raw -> mapped states; header preserved; "
              "complete TF matches independent forward kinematics")
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=2)
        log.seek(0)
        text = log.read()
        if process.returncode not in (0, 130, -2):
            print(text)
        log.close()
        listener.unregister()
        observer.destroy_node()


def main():
    rclpy.init()
    try:
        normal = SHARE / "config/demo_joint_mapping.yaml"
        run_case("identity", normal)
        with tempfile.TemporaryDirectory(prefix="episode_d04_") as directory:
            config = yaml.safe_load(normal.read_text())
            parameters = config["/**"]["ros__parameters"]
            parameters["source_joint_names"] = list(reversed(parameters["source_joint_names"]))
            parameters["directions"][0] = -1.0
            parameters["zero_offsets_rad"][0] = 0.25
            changed = Path(directory) / "changed.yaml"
            changed.write_text(yaml.safe_dump(config))
            run_case("reorder_sign_offset", changed)
        print("ALL D04 OFFLINE TF CHECKS PASSED; teaching geometry only, no real device contacted.")
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
