#!/usr/bin/env python3
"""Verify command state bridge never emits invalid or expired simulator data."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from sensor_msgs.msg import JointState


def main():
    namespace = '/relay_'+uuid.uuid4().hex[:8]
    rclpy.init()
    node = rclpy.create_node('relay_test', namespace=namespace)
    publisher = node.create_publisher(JointState, 'sim_joint_states', 10)
    received = []
    subscription = node.create_subscription(JointState, 'joint_states', received.append, 10)
    log_dir = Path(os.environ.get('D05_LOG_DIR', '/tmp/episode_d05'))
    log_dir.mkdir(parents=True, exist_ok=True)
    with (log_dir/'command-source-server.log').open('w') as log:
        process = subprocess.Popen(['ros2', 'run', 'episode_driver', 'state_publisher',
            '--ros-args', '-r', '__ns:='+namespace,
            '-p', 'data_source:=command', '-p', 'angle_unit:=radians'],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

        def pump(seconds):
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)

        def publish(message):
            publisher.publish(message)
            pump(.2)

        try:
            deadline = time.monotonic()+8
            while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                pump(.1)
            assert publisher.get_subscription_count() > 0
            pump(.2)
            assert not received, 'fabricated state before first simulator sample'
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = ['joint'+str(i) for i in range(1, 7)]
            msg.position = [.1]*6
            publish(msg)
            assert received and received[-1].header.stamp == msg.header.stamp
            msg.position = [float('nan')]*6
            publish(msg)
            received.clear()
            pump(.3)
            assert not received, 'invalid sample did not clear cache'
            msg.position = [.2]*6
            publish(msg)
            assert received and list(received[-1].position) == [.2]*6
            pump(.6)
            received.clear()
            pump(.3)
            assert not received, 'expired source is still being published'
            msg.header.stamp = node.get_clock().now().to_msg()
            publish(msg)
            assert received, 'fresh state did not recover the bridge'
            print('PASS command source: absent/invalid/stale samples skipped; timestamp kept; fresh sample recovers')
        finally:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
