#!/usr/bin/env python3
"""D05 end-to-end simulator checks. Own namespace and subprocess group only."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy
from episode_interfaces.action import MoveJoints
from episode_interfaces.srv import SetGripper


def wait(node, future, timeout=8):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    assert future.done(), 'future timed out'
    return future.result()


def pump(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.03)


def exercise(fail=False):
    namespace = '/d05_' + uuid.uuid4().hex[:8]
    log_dir = Path(os.environ.get('D05_LOG_DIR', '/tmp/episode_d05'))
    log_dir.mkdir(parents=True, exist_ok=True)
    log = (log_dir/('fault-server.log' if fail else 'normal-server.log')).open('w')
    process = subprocess.Popen([
        'ros2', 'launch', 'episode_description', 'motion_demo.launch.py',
        'rviz:=false', 'namespace:='+namespace,
        'fail_after_ticks:='+('3' if fail else '-1')],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    node = rclpy.create_node('motion_smoke', namespace=namespace)
    received = {}
    subscriptions = [node.create_subscription(JointState, topic,
        lambda msg, name=topic: received.__setitem__(name, msg), 10)
        for topic in ('sim_joint_states', 'raw_joint_states', 'joint_states')]
    transforms = {}
    subscriptions.append(node.create_subscription(TFMessage, '/tf',
        lambda msg: transforms.update({x.child_frame_id: x for x in msg.transforms}), 100))
    subscriptions.append(node.create_subscription(TFMessage, '/tf_static',
        lambda msg: transforms.update({x.child_frame_id: x for x in msg.transforms}),
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    action = ActionClient(node, MoveJoints, 'move_joints')
    feedback = []

    def send(positions, speed=0.8):
        goal = MoveJoints.Goal(positions=positions, speed_rad_s=speed)
        return wait(node, action.send_goal_async(goal,
            feedback_callback=lambda msg: feedback.append(msg.feedback)))

    def result(handle):
        return wait(node, handle.get_result_async())

    try:
        assert action.wait_for_server(timeout_sec=12), 'server not discovered'
        target = [0.35, -0.2, 0.1, 0.0, 0.0, 0.0]
        handle = send(target)
        assert handle.accepted
        if fail:
            outcome = result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED
            assert 'injected' in outcome.result.message
            frozen = list(outcome.result.final_positions)
            pump(node, 0.7)
            assert list(received['raw_joint_states'].position) == frozen
            print('PASS injected backend failure -> ABORTED, position held', flush=True)
            return

        outcome = result(handle)
        assert outcome.status == GoalStatus.STATUS_SUCCEEDED
        assert max(abs(a-b) for a, b in zip(target, outcome.result.final_positions)) <= .001
        assert len(feedback) >= 2
        assert feedback[-1].max_error_rad < feedback[0].max_error_rad
        pump(node, 0.6)
        for topic in ('sim_joint_states', 'raw_joint_states', 'joint_states'):
            assert topic in received, topic
            assert max(abs(a-b) for a,b in zip(received[topic].position, target)) <= .001
        mapped = received['joint_states']
        assert mapped.name == ['demo_joint'+str(i) for i in range(1, 7)]
        assert 'demo_tool_link' in transforms, 'no model TF'
        assert any(t.header.stamp == mapped.header.stamp for t in transforms.values())
        print('PASS accepted -> feedback -> SUCCEEDED; simulator -> D03 -> D04 -> TF', flush=True)

        invalid = [([0.0], .2), ([4.0]*6, .2), ([float('nan')]*6, .2),
                   ([float('inf')]*6, .2), ([0.0]*6, 0.0), ([0.0]*6, -1.0),
                   ([0.0]*6, 2.0), ([0.0]*6, float('nan'))]
        for positions, speed in invalid:
            assert not send(positions, speed).accepted
        print('PASS 8 invalid goal cases rejected', flush=True)

        feedback.clear()
        long_goal = send([2.0]*6, .1)
        assert long_goal.accepted
        assert not send([0.0]*6).accepted, 'busy server accepted second motion'
        pump(node, .35)
        assert feedback
        response = wait(node, long_goal.cancel_goal_async())
        assert response.goals_canceling
        outcome = result(long_goal)
        assert outcome.status == GoalStatus.STATUS_CANCELED
        frozen = list(outcome.result.final_positions)
        pump(node, .7)
        assert list(received['raw_joint_states'].position) == frozen
        assert result(send([0.0]*6)).status == GoalStatus.STATUS_SUCCEEDED
        print('PASS busy rejection; cancellation stops position; next goal succeeds', flush=True)

        gripper = node.create_client(SetGripper, 'set_gripper')
        assert gripper.wait_for_service(timeout_sec=5)
        response = wait(node, gripper.call_async(SetGripper.Request(opening=.25)))
        assert response.success and response.current_opening == .25
        for opening in (2.0, float('nan')):
            response = wait(node, gripper.call_async(SetGripper.Request(opening=opening)))
            assert not response.success and response.current_opening == .25
        print('PASS gripper setting and invalid-input state preservation', flush=True)

    finally:
        action.destroy()
        node.destroy_node()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        log.close()


if __name__ == '__main__':
    rclpy.init()
    try:
        exercise()
        exercise(fail=True)
        print('D05 integration checks passed (simulation only).', flush=True)
    finally:
        rclpy.shutdown()
