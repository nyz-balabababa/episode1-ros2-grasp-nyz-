#!/usr/bin/env python3
"""D06 simulation-only task timeout, stale-state and recovery checks."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from episode_interfaces.action import MoveJoints


def main():
    namespace = '/d06_'+uuid.uuid4().hex[:8]
    logs = Path(os.environ.get('D06_LOG_DIR', '/tmp/episode_d06'))
    logs.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('reliability_test', namespace=namespace)
    health = []
    positions = []
    subscriptions = [
        node.create_subscription(DiagnosticArray, 'state_health', health.append, 20),
        node.create_subscription(JointState, 'sim_joint_states', positions.append, 20)]
    action = ActionClient(node, MoveJoints, 'move_joints')
    toggles = {name: node.create_client(SetBool, name) for name in
               ('set_simulated_connection', 'set_simulated_stall')}
    log = (logs/'reliability-server.log').open('w')
    process = subprocess.Popen(['ros2', 'launch', 'episode_description',
        'reliability_demo.launch.py', 'rviz:=false', 'namespace:='+namespace,
        'goal_timeout_s:=0.8', 'state_timeout_s:=0.3'],
        stdout=log, stderr=log, start_new_session=True)

    def wait(future, seconds=6):
        rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        assert future.done(), 'response timed out'
        return future.result()

    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def expect_health(expected, seconds=5):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if health and health[-1].status[0].message == expected:
                return
        raise AssertionError((expected, [m.status[0].message for m in health]))

    def toggle(name, value):
        assert toggles[name].wait_for_service(timeout_sec=5)
        answer = wait(toggles[name].call_async(SetBool.Request(data=value)))
        assert answer.success

    def send(target, speed=1.):
        handle = wait(action.send_goal_async(MoveJoints.Goal(
            positions=target, speed_rad_s=speed)))
        return handle

    def result(handle):
        return wait(handle.get_result_async())

    try:
        assert action.wait_for_server(timeout_sec=12)
        expect_health('READY')
        normal = send([.2, 0., 0., 0., 0., 0.])
        assert normal.accepted
        assert result(normal).status == GoalStatus.STATUS_SUCCEEDED
        print('PASS normal target succeeds; state health READY', flush=True)

        toggle('set_simulated_stall', True)
        before = list(positions[-1].position)
        handle = send([1.]*6, .1)
        assert handle.accepted
        outcome = result(handle)
        assert outcome.status == GoalStatus.STATUS_ABORTED
        assert 'timeout' in outcome.result.message
        assert list(outcome.result.final_positions) == before
        expect_health('READY')
        print('PASS stalled motion -> task timeout ABORTED; fresh state remains READY', flush=True)
        toggle('set_simulated_stall', False)
        assert result(send([0.]*6)).status == GoalStatus.STATUS_SUCCEEDED
        print('PASS stall recovery accepts a new target', flush=True)

        handle = send([1.]*6, .1)
        assert handle.accepted
        pump(.1)
        toggle('set_simulated_connection', False)
        outcome = result(handle)
        assert outcome.status == GoalStatus.STATUS_ABORTED
        assert 'disconnected' in outcome.result.message
        expect_health('STALE')
        assert not send([0.]*6).accepted
        count = len(positions)
        pump(.3)
        assert len(positions) == count, 'disconnected simulator still emits samples'
        frozen = list(outcome.result.final_positions)
        print('PASS disconnect -> ABORTED, no new samples, STALE, new goals rejected', flush=True)

        toggle('set_simulated_connection', True)
        expect_health('READY')
        pump(.15)
        assert list(positions[-1].position) == frozen, 'old goal restarted after reconnect'
        assert result(send([0.]*6)).status == GoalStatus.STATUS_SUCCEEDED
        print('PASS reconnect -> READY; position held, new target succeeds', flush=True)

        # With task deadlines now enabled, normal cancellation must still work.
        handle = send([1.]*6, .1)
        pump(.1)
        assert wait(handle.cancel_goal_async()).goals_canceling
        assert result(handle).status == GoalStatus.STATUS_CANCELED
        print('PASS cancellation still returns CANCELED', flush=True)

        handle = send([1.]*6, .1)
        assert handle.accepted
        toggle('set_simulated_connection', False)
        toggle('set_simulated_connection', True)
        outcome = result(handle)
        assert outcome.status == GoalStatus.STATUS_ABORTED
        assert 'disconnected' in outcome.result.message
        expect_health('READY')
        assert result(send([0.]*6)).status == GoalStatus.STATUS_SUCCEEDED
        print('PASS quick reconnect cannot silently resume the interrupted goal', flush=True)
        print('D06 reliability checks passed (simulation only).', flush=True)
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
