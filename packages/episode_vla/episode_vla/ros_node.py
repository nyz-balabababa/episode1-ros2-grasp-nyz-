"""ROS 2 interface to the same continuous controller and Episode1 physics backend.

This node owns simulation only. It cannot call the real SDK, does not advertise
robot/move_cartesian, and publishes under the /vla namespace by default.
"""
import json
import time
import numpy as np
from .control import ContinuousController, PolicyClient
from .data import TASK
from .simulation import Simulation, JOINT_NAMES


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from episode_interfaces.msg import RobotToolState

    class VlaSimulationNode(Node):
        def __init__(self):
            super().__init__("vla_simulation", namespace="vla")
            scene = self.declare_parameter("scene", "").value
            url = self.declare_parameter("policy_url", "ws://127.0.0.1:8765").value
            self.declare_parameter("instruction", TASK)
            self.declare_parameter("seed", 1000)
            self.sim = Simulation(scene)
            self.sim.reset(self.get_parameter("seed").value)
            self.controller = ContinuousController(PolicyClient(url), self.sim.lower, self.sim.upper)

            self.images = {name: self.create_publisher(Image, f"camera/{name}/image_raw", qos_profile_sensor_data) for name in ("front", "wrist")}
            self.joints = self.create_publisher(JointState, "joint_states", 1)
            self.tool = self.create_publisher(RobotToolState, "robot/tool_state", 1)
            self.status = self.create_publisher(String, "status", 1)

            self.create_service(Trigger, "start", self.start)
            self.create_service(Trigger, "cancel", self.cancel)
            self.create_service(Trigger, "reset", self.reset)
            self.sequence, self.snapshot = 0, None

            self.sim.image("front")
            self.sim.image("wrist")
            self.last_tick = time.monotonic()
            self.create_timer(1 / self.sim.fps, self.tick)
            self.get_logger().info("Episode1 physics ready; start with /vla/start. No hardware connection.")

        def start(self, request, response):
            try:
                self.controller.start(self.get_parameter("instruction").value)
                response.success, response.message = True, "VLA task accepted; observe /vla/status"
            except Exception as error:
                response.success, response.message = False, str(error)
            return response

        def cancel(self, request, response):
            self.controller.cancel()
            self.sim.hold()
            response.success, response.message = True, "Cancelled; simulator holds measured position"
            return response

        def reset(self, request, response):
            if self.controller.state in {"WAITING", "RUNNING"}:
                response.success, response.message = False, "Cancel the active task before resetting"
            else:
                self.sim.reset(self.get_parameter("seed").value)
                self.snapshot = None
                self.controller.cancel("Simulation reset")
                self.controller.state, self.controller.detail = "IDLE", "Ready for a new instruction"
                response.success, response.message = True, "Simulation reset"
            return response

        def tick(self):
            now = time.monotonic()
            if now - self.last_tick > .25 and self.controller.session is not None:
                self.controller.fault("ROS servo timer missed its deadline")
            self.last_tick = now
            stamp = self.get_clock().now().to_msg()
            # Both cameras and joints refer to the same physics state before stepping.
            images = {}
            if self.snapshot is None or now - self.snapshot["captured"] >= .1:
                images = {name: self.sim.image(name) for name in self.images}
                self.snapshot = {"sequence": self.sequence, "captured": now, "state": self.sim.state(), "images": images}
            action = self.controller.tick(self.snapshot, self.sim.state(), self.sim.last_target)
            state = self.sim.state()
            joints = JointState()
            joints.header.stamp, joints.header.frame_id = stamp, "episode1_sim_base"
            joints.name, joints.position = list(JOINT_NAMES), state[:6].tolist()
            self.joints.publish(joints)
            transform = np.eye(4)
            transform[:3, :3] = self.sim.data.site_xmat[self.sim.tcp_id].reshape(3, 3)
            transform[:3, 3] = self.sim.data.site_xpos[self.sim.tcp_id]
            tool = RobotToolState()
            tool.header = joints.header
            tool.tool_frame_id = "episode1_sim_tcp"
            tool.base_tool = transform.reshape(-1).tolist()
            tool.joint_positions = state[:6].tolist()
            tool.convention_verified = False  # Deliberately cannot satisfy the real hardware gate.
            self.tool.publish(tool)
            for name, image in images.items():
                msg = Image()
                msg.header.stamp, msg.header.frame_id = stamp, f"episode1_sim_{name}_optical"
                msg.height, msg.width, msg.encoding = image.shape[0], image.shape[1], "rgb8"
                msg.step, msg.data = image.shape[1] * 3, image.tobytes()
                self.images[name].publish(msg)
            self.sim.hold() if action is None else self.sim.step(action)
            if self.sim.success and self.controller.session is not None:
                self.controller.finish()
            self.status.publish(String(data=json.dumps({"backend": "mujoco", "state": self.controller.state,
                "detail": self.controller.detail, "success": bool(self.sim.success), "metrics": self.controller.metrics})))
            self.sequence += 1

        def destroy_node(self):
            self.controller.close()
            self.sim.close()
            return super().destroy_node()

    rclpy.init()
    node = VlaSimulationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
