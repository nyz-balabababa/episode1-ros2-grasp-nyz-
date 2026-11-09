"""生产 SDK/ROS 节点集成验证；仅使用本测试创建的随机回环协议对端。"""
import json
import time
import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from std_srvs.srv import Trigger
from test_hardware_sdk import Peer, geometry_fixture
from sdk_robot_node import SdkRobot
from visual_guidance_hardware import Guidance
from episode_sdk import fill_pose
from episode_interfaces.action import MoveCartesian
from episode_interfaces.msg import Detection2DArray, Detection2D


def params(**values):
    return [Parameter(k,value=v) for k,v in values.items()]


class Harness:
    def __init__(self, enabled=True):
        rclpy.init()
        self.peer=Peer()
        self.robot=SdkRobot(namespace='hardware_test',parameter_overrides=params(
            sdk_port=self.peer.server_address[1],sdk_timeout_s=.5,enable_commands=enabled,
            pose_convention_verified=True,workspace_min_m=[.1,-.25,.2],workspace_max_m=[.48,.25,.55],
            gripper_mode='servo',gripper_closed_deg=95,gripper_open_deg=70))
        self.client=Node('test_client',namespace='hardware_test')
        self.executor=SingleThreadedExecutor();self.executor.add_node(self.robot);self.executor.add_node(self.client)
        self.action=ActionClient(self.client,MoveCartesian,'robot/move_cartesian')
        self.guidance=None
    def until(self, condition, seconds=8):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            self.executor.spin_once(timeout_sec=.01)
            if condition():return
        raise AssertionError('condition timed out')
    def wait(self, future, seconds=8):
        self.until(future.done,seconds);return future.result()
    def ready(self):
        self.until(lambda:self.robot.fresh() and self.action.server_is_ready())
    def send(self, x=.26):
        goal=MoveCartesian.Goal();goal.target.header.frame_id='episode_base'
        t=np.eye(4);t[:3,3]=[x,0,.4];fill_pose(goal.target.pose,t)
        goal.speed_ratio=.02;goal.timeout_s=5.
        return self.wait(self.action.send_goal_async(goal))
    def close(self):
        if self.guidance:self.executor.remove_node(self.guidance);self.guidance.destroy_node()
        self.action.destroy();self.executor.remove_node(self.robot);self.robot.destroy_node()
        self.executor.remove_node(self.client);self.client.destroy_node();self.executor.shutdown()
        rclpy.shutdown();self.peer.close()


def test_cartesian_ack_readback_and_no_retry():
    h=Harness()
    try:
        h.ready();handle=h.send();assert handle.accepted
        result=h.wait(handle.get_result_async())
        assert result.status==GoalStatus.STATUS_SUCCEEDED
        assert result.result.final_pose.pose.position.x==pytest.approx(.26)
        assert len([c for c in h.peer.commands if c['action']=='move_xyz_rotation'])==1
        assert any(c['action']=='get_pose' for c in h.peer.commands)
        assert any(c['action']=='get_T' for c in h.peer.commands)
    finally:h.close()


def test_disabled_and_cancel_fault_retained():
    h=Harness(enabled=False)
    try:
        h.ready();assert not h.send().accepted
        assert not any(c['action']=='move_xyz_rotation' for c in h.peer.commands)
    finally:h.close()
    h=Harness()
    try:
        h.ready();handle=h.send();assert handle.accepted
        outcome=handle.get_result_async()
        assert h.wait(handle.cancel_goal_async()).goals_canceling
        result=h.wait(outcome)
        assert result.status==GoalStatus.STATUS_CANCELED
        assert h.robot.fault and not h.send().accepted
        assert len([c for c in h.peer.commands if c['action']=='emergency_stop'])==1
        assert not any(c.get('params')==0 for c in h.peer.commands if c['action']=='emergency_stop')
    finally:h.close()


def test_detection_to_approach_and_gripper_sequence(tmp_path):
    h=Harness()
    try:
        path=geometry_fixture(tmp_path)
        h.guidance=Guidance(namespace='hardware_test',parameter_overrides=params(geometry_file=str(path)))
        h.executor.add_node(h.guidance)
        publisher=h.client.create_publisher(Detection2DArray,'detections',10)
        move=h.client.create_client(Trigger,'guidance/move_to_target')
        grasp=h.client.create_client(Trigger,'guidance/grasp')
        h.ready();h.until(lambda:publisher.get_subscription_count()>0 and move.service_is_ready())
        def detect():
            m=Detection2DArray();m.valid=True;m.header.frame_id='camera';m.header.stamp=h.client.get_clock().now().to_msg()
            m.image_width,m.image_height=640,480
            d=Detection2D();d.class_id=67;d.confidence=.95;d.xmin,d.xmax=300.,340.;d.ymin,d.ymax=220.,260.;d.center_u,d.center_v=320.,240.
            m.detections=[d];publisher.publish(m)
        for _ in range(4):
            count=h.guidance.count;detect();h.until(lambda:h.guidance.count>count)
        h.until(lambda:h.guidance.robot is not None)
        assert h.wait(move.call_async(Trigger.Request())).success
        h.until(lambda:not h.guidance.busy)
        assert h.peer.T[2,3]==pytest.approx(.35)
        for _ in range(4):
            detect();h.executor.spin_once(timeout_sec=.02)
        h.until(lambda:h.guidance.count>=3)
        assert h.wait(grasp.call_async(Trigger.Request())).success
        h.until(lambda:not h.guidance.busy,seconds=15)
        assert h.peer.T[2,3]==pytest.approx(.38)
        writes=[c for c in h.peer.commands if c['action']=='servo_gripper']
        assert [c['params'] for c in writes]==[70,95]
        assert len([c for c in h.peer.commands if c['action']=='move_xyz_rotation'])==4
        publisher.destroy();move.destroy();grasp.destroy()
    finally:h.close()
