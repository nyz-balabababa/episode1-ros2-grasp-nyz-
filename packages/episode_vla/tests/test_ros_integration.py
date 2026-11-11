"""Opt-in ROS test: actual DDS image/state messages and real Trigger services."""
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import pytest


@pytest.mark.skipif(os.environ.get("EPISODE_VLA_ROS_TEST") != "1", reason="Source ROS/install and set EPISODE_VLA_ROS_TEST=1")
def test_simulation_ros_messages_and_cancel_reset():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from episode_interfaces.msg import RobotToolState
    scene = os.environ["EPISODE_VLA_SCENE"]
    with tempfile.TemporaryFile(mode="w+") as log:
        process = subprocess.Popen([sys.executable, "-m", "episode_vla.ros_node", "--ros-args", "-p", f"scene:={scene}"],
                                   stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = Node("vla_integration_test")
        received = {}
        subscriptions = []
        for topic, kind, qos in [("/vla/camera/front/image_raw", Image, qos_profile_sensor_data),
                                  ("/vla/camera/wrist/image_raw", Image, qos_profile_sensor_data),
                                  ("/vla/joint_states", JointState, 1), ("/vla/robot/tool_state", RobotToolState, 1),
                                  ("/vla/status", String, 1)]:
            subscriptions.append(node.create_subscription(kind, topic, lambda msg, topic=topic: received.update({topic: msg}), qos))
        try:
            until = time.monotonic() + 20
            while len(received) < 5 and time.monotonic() < until and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.1)
            if len(received) != 5:
                log.seek(0)
                pytest.fail(log.read())
            assert received["/vla/camera/front/image_raw"].encoding == "rgb8"
            assert received["/vla/joint_states"].name == [f"joint{i}" for i in range(1, 7)]
            assert not received["/vla/robot/tool_state"].convention_verified
            assert json.loads(received["/vla/status"].data)["state"] == "IDLE"
            for name in ("cancel", "reset"):
                client = node.create_client(Trigger, f"/vla/{name}")
                assert client.wait_for_service(timeout_sec=3)
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                assert future.done() and future.result().success
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
