"""Opt-in ROS test: actual DDS image/state messages and real Trigger services."""
import json
import os
import signal
import subprocess
from pathlib import Path
import tempfile
import threading
import time
import pytest


@pytest.mark.skipif(os.environ.get("EPISODE_VLA_ROS_TEST") != "1", reason="Source ROS/install and set EPISODE_VLA_ROS_TEST=1")
def test_simulation_ros_messages_and_cancel_reset():
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from episode_interfaces.msg import RobotToolState
    from websockets.sync.server import serve
    from episode_vla.protocol import PROTOCOL, validate_request
    from episode_vla.simulation import SCHEMA

    old_received, release_old = threading.Event(), threading.Event()
    sessions = []

    def policy(socket):
        socket.send(json.dumps({"protocol": PROTOCOL, "schema": SCHEMA, "fps": 30}))
        for message in socket:
            request = json.loads(message)
            validate_request(request)
            if not sessions:
                sessions.append(request["session"])
                old_received.set()
                if not release_old.wait(10):
                    return
                action = [999.] * 7  # Valid packet, unsafe action, belongs to the cancelled task.
            else:
                sessions.append(request["session"])
                action = request["state"]
                action[6] = min(1., max(0., action[6]))
            response = {key: request[key] for key in ("protocol", "schema", "session", "sequence", "fps")}
            response["actions"] = [action] * 50
            socket.send(json.dumps(response))

    scene = os.environ["EPISODE_VLA_SCENE"]
    executable = Path(os.environ.get("EPISODE_VLA_NODE", str(Path(get_package_prefix("episode_vla")) / "lib/episode_vla/vla_simulation")))
    with serve(policy, "127.0.0.1", 0) as server, tempfile.TemporaryFile(mode="w+") as log:
        port = server.socket.getsockname()[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        process = subprocess.Popen([str(executable), "--ros-args", "-p", f"scene:={scene}",
                                    "-p", f"policy_url:=ws://127.0.0.1:{port}"],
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
            status = json.loads(received["/vla/status"].data)
            assert status["executor"] == "cpp"
            assert status["state"] == "IDLE"
            def call(name):
                client = node.create_client(Trigger, f"/vla/{name}")
                assert client.wait_for_service(timeout_sec=3)
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                assert future.done() and future.result().success

            call("start")
            assert old_received.wait(3), "C++ client did not send an observation"
            call("cancel")
            call("reset")
            call("start")
            release_old.set()
            until = time.monotonic() + 5
            while time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.1)
                status = json.loads(received["/vla/status"].data)
                if status["state"] in {"FAULT", "RUNNING"}:
                    break
            assert status["state"] == "RUNNING", status
            assert status["metrics"]["inference_failures"] == 0
            assert len(set(sessions)) >= 2
            call("cancel")
        finally:
            release_old.set()
            server.shutdown()
            thread.join(timeout=3)
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
        assert process.returncode == 0


@pytest.mark.skipif(os.environ.get("EPISODE_VLA_ROS_TEST") != "1", reason="Opt-in live ROS target test")
def test_ros_red_blue_target_selection_and_service_lifecycle():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
    from websockets.sync.server import serve
    from episode_vla.protocol import PROTOCOL, validate_request
    from episode_vla.simulation import SCHEMA
    prompts = []
    blue = "Pick up the blue cube and hold it above the table."
    red = "Pick up the red cube and hold it above the table."
    def policy(socket):
        socket.send(json.dumps(dict(protocol=PROTOCOL, schema=SCHEMA, fps=30)))
        for packet in socket:
            request = json.loads(packet)
            validate_request(request)
            assert "target_color" not in request and "target_xyz" not in request
            prompts.append(request["prompt"])
            action = list(request["state"])
            action[6] = min(1., max(0., action[6]))
            response = {k: request[k] for k in ("protocol", "schema", "session", "sequence", "fps")}
            response["actions"] = [action] * 50
            socket.send(json.dumps(response))
    executable = Path(os.environ["EPISODE_VLA_NODE"])
    with serve(policy, "127.0.0.1", 0) as server, tempfile.TemporaryFile(mode="w+") as log:
        thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
        port = server.socket.getsockname()[1]
        process = subprocess.Popen([str(executable), "--ros-args",
            "-p", f"scene:={os.environ['EPISODE_VLA_SCENE']}",
            "-p", f"policy_url:=ws://127.0.0.1:{port}", "-p", f"instruction:={blue}",
            "-p", "object_xy:=[0.23, -0.035]", "-p", "blue_object_xy:=[0.25, 0.045]"],
            stdout=log, stderr=subprocess.STDOUT)
        rclpy.init(); node = Node("vla_target_test"); received = {}
        sub = node.create_subscription(String, "/vla/status",
            lambda msg: received.update(json.loads(msg.data)), 1)
        def wait_color(color):
            until = time.monotonic() + 8
            while time.monotonic() < until and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=.05)
                if received.get("target_color") == color and received.get("state") == "RUNNING":
                    return dict(received)
            log.seek(0); pytest.fail(str(received) + log.read())
        def call(name):
            client = node.create_client(Trigger, f"/vla/{name}")
            assert client.wait_for_service(timeout_sec=5)
            future = client.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done()
            return future.result()
        try:
            assert call("start").success
            blue_status = wait_color("blue")
            assert not call("start").success
            assert call("cancel").success
            params = node.create_client(SetParameters, "/vla/vla_simulation/set_parameters")
            assert params.wait_for_service(timeout_sec=5)
            request = SetParameters.Request()
            request.parameters = [Parameter(name="instruction", value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=red))]
            future = params.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5)
            assert future.done() and all(x.successful for x in future.result().results)
            assert call("reset").success
            assert call("start").success
            red_status = wait_color("red")
            assert blue in prompts and red in prompts
            assert not blue_status["success"] and not red_status["success"]
            assert call("cancel").success
            if os.environ.get("EPISODE_VLA_EVIDENCE"):
                Path(os.environ["EPISODE_VLA_EVIDENCE"]).write_text(json.dumps(dict(
                    passed=True, blue_target=blue_status["target_color"],
                    red_target=red_status["target_color"],double_start_rejected=True,
                    original_prompts_forwarded=True,hold_only_policy=True,
                    grasp_accuracy_experiment=False),indent=2))
        finally:
            server.shutdown(); thread.join(timeout=3)
            process.send_signal(signal.SIGINT)
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired: process.kill(); process.wait(timeout=3)
            node.destroy_node(); rclpy.shutdown()
        assert process.returncode == 0
