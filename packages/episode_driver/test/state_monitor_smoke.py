#!/usr/bin/env python3
"""Independent monitor checks: waiting, duplicates, invalid data and recovery."""
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from sensor_msgs.msg import JointState
from diagnostic_msgs.msg import DiagnosticArray


def main():
    namespace = '/monitor_'+uuid.uuid4().hex[:8]
    logs = Path(os.environ.get('D06_LOG_DIR', '/tmp/episode_d06'))
    logs.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('monitor_test', namespace=namespace)
    publisher = node.create_publisher(JointState, 'raw_joint_states', 10)
    health = []
    subscription = node.create_subscription(DiagnosticArray, 'state_health', health.append, 20)
    log = (logs/'monitor-server.log').open('w')
    process = subprocess.Popen(['ros2', 'run', 'episode_driver', 'state_monitor',
        '--ros-args', '-r', '__ns:='+namespace, '-p', 'state_timeout_s:=0.3'],
        stdout=log, stderr=log, start_new_session=True)

    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def expect(value):
        end = time.monotonic()+5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if health and health[-1].status[0].message == value:
                return
        raise AssertionError((value, [x.status[0].message for x in health]))

    try:
        expect('WAITING')
        message = JointState()
        message.name = ['joint'+str(i) for i in range(1,7)]
        message.position = [0.]*6
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)
        expect('READY')
        for _ in range(10):
            publisher.publish(message)  # same source timestamp, not new data
            pump(.06)
        expect('STALE')
        message.header.stamp = node.get_clock().now().to_msg()
        message.position = [float('nan')]*6
        publisher.publish(message)
        expect('INVALID')
        message.header.stamp = node.get_clock().now().to_msg()
        message.position = [.1]*6
        publisher.publish(message)
        expect('READY')
        print('PASS WAITING -> READY -> STALE despite duplicates -> INVALID -> READY')
    finally:
        os.killpg(process.pid, signal.SIGINT)
        process.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
        log.close()


if __name__ == '__main__':
    main()
