#!/usr/bin/env python3
"""SDK adapter integration via a local framed-TCP peer; NEVER use a hardware port."""
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import threading
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool
from episode_interfaces.action import MoveJoints
from episode_interfaces.srv import SetGripper
import yaml


def receive(sock, size):
    data = b''
    while len(data) < size:
        chunk = sock.recv(size-len(data))
        if not chunk:
            raise ConnectionError('closed')
        data += chunk
    return data


class Peer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self):
        super().__init__(('127.0.0.1', 0), Handler)
        self.lock = threading.Lock()
        self.positions = [.1, -.2, .3, 0., 0., 0.]
        self.target = self.positions[:]
        self.commands = []
        self.stalled = False
        self.drop = False
        self.invalid_state = False
        self.motion_delay = 0.
        self.motion_ack = .3  # 厂家示例：预计运动时间，而不是布尔成功或实际到达。
        self.stop_ack = True
        self.gripper_ack = True
        self.success_object = False
        threading.Thread(target=self.serve_forever, daemon=True).start()

    def count(self, action):
        with self.lock:
            return sum(command['action'] == action for command in self.commands)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        try:
            self.request.settimeout(3.)
            length = struct.unpack('!Q', receive(self.request, 8))[0]
            assert 0 < length < 65536
            command = json.loads(receive(self.request, length))
            peer = self.server
            delay = 0.
            with peer.lock:
                peer.commands.append(command)
                if peer.drop:
                    return
                action = command['action']
                if action == 'get_motor_angles':
                    if not peer.stalled:
                        peer.positions = [q + max(-.04, min(.04, t-q))
                                          for q, t in zip(peer.positions, peer.target)]
                    answer = None if peer.invalid_state else [math.degrees(q) for q in peer.positions]
                elif action == 'angle_mode':
                    angles, ratio = command['params']
                    assert len(angles) == 6 and 0 < ratio <= .2
                    peer.target = [math.radians(q) for q in angles]
                    answer = peer.motion_ack
                    delay = peer.motion_delay
                elif action == 'emergency_stop':
                    assert command['params'] == 1
                    peer.target = peer.positions[:]
                    answer = peer.stop_ack
                elif action == 'servo_gripper':
                    assert isinstance(command['params'], int)
                    answer = peer.gripper_ack
                else:
                    raise AssertionError(command)
                if action != 'get_motor_angles' and peer.success_object:
                    answer = {'success': bool(answer)}
            if delay:
                time.sleep(delay)
            payload = json.dumps(answer).encode()
            frame = struct.pack('!Q', len(payload)) + payload
            # 分片响应验证复用传输仍正确处理 TCP 帧，而非假设一次 recv 就能收全。
            self.request.sendall(frame[:3])
            self.request.sendall(frame[3:])
        except (ConnectionError, OSError):
            pass


class Harness:
    def __init__(self, namespace):
        self.node = rclpy.create_node('sdk_integration_test', namespace=namespace)
        self.action = ActionClient(self.node, MoveJoints, 'move_joints')
        self.gripper = self.node.create_client(SetGripper, 'set_gripper')
        self.recovery = self.node.create_client(SetBool, 'acknowledge_sdk_recovery')
        self.raw, self.health = [], []
        self.subscriptions = [
            self.node.create_subscription(JointState, 'raw_joint_states', self.raw.append, 30),
            self.node.create_subscription(DiagnosticArray, 'state_health', self.health.append, 30)]

    def until(self, predicate, seconds=8):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)
            if predicate():
                return
        raise AssertionError('condition timed out')

    def wait(self, future, seconds=8):
        self.until(future.done, seconds)
        return future.result()

    def pump(self, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def expect_health(self, name):
        self.until(lambda: self.health and self.health[-1].status[0].message == name)
        assert self.health[-1].status[0].hardware_id == 'sdk_tcp'

    def send(self, target, ratio=.1, speed=0., feedback=None):
        return self.wait(self.action.send_goal_async(MoveJoints.Goal(
            positions=target, speed_rad_s=speed, speed_ratio=ratio),
            feedback_callback=feedback))

    def result(self, handle):
        return self.wait(handle.get_result_async())

    def recover(self):
        self.expect_health('READY')
        assert self.wait(self.recovery.call_async(SetBool.Request(data=True))).success

    def close(self):
        self.action.destroy()
        self.node.destroy_node()


@contextmanager
def running(peer, logs, name, enabled, policy='boolean_true', gripper_open_deg=90, probe_angle=-1):
    namespace = '/sdk_' + uuid.uuid4().hex[:8]
    parameters = {
        'sdk_enable_commands': enabled,
        'sdk_gripper_probe_angle_deg': probe_angle,
        'sdk_timeout_ms': 250,
        'sdk_state_timeout_s': .45,
        'sdk_stop_timeout_s': 1.5,
        'sdk_goal_tolerance_rad': .002,
        'goal_timeout_s': 2.,
        'sdk_ack_policy': policy,
        'sdk_motion_ack_policy': 'success_bool' if policy == 'success_bool' else 'duration_seconds',
        'sdk_max_speed_ratio': .2,
        'sdk_lower_limits_rad': [-.6]*6,
        'sdk_upper_limits_rad': [.6]*6,
        'sdk_gripper_closed_deg': 10,
        'sdk_gripper_open_deg': gripper_open_deg,
    }
    config = logs / (name + '.yaml')
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    log = (logs / (name + '-server.log')).open('w')
    arguments = ['ros2', 'launch', 'episode_description',
        'sdk_motion.launch.py', 'rviz:=false', 'namespace:='+namespace,
        'sdk_ip:=127.0.0.1', 'sdk_port:='+str(peer.server_address[1])]
    if enabled or probe_angle >= 0:
        arguments.append('sdk_config:='+str(config))
    process = subprocess.Popen(arguments, stdout=log, stderr=log, start_new_session=True)
    harness = Harness(namespace)
    try:
        assert harness.action.wait_for_server(timeout_sec=15)
        assert harness.gripper.wait_for_service(timeout_sec=5)
        harness.expect_health('READY')
        yield harness
    finally:
        harness.close()
        if process.poll() is None:
            process.send_signal(signal.SIGINT)  # 让 launch 向子进程转发一次，避免重复发信号。
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        log.close()


def main():
    logs = Path(os.environ.get('SDK_LOG_DIR', '/tmp/episode_sdk'))
    logs.mkdir(parents=True, exist_ok=True)
    peer = Peer()
    rclpy.init()
    try:
        with running(peer, logs, 'readonly', False) as test:
            test.until(lambda: bool(test.raw))
            assert max(abs(a-b) for a, b in zip(test.raw[-1].position, peer.positions)) < 1e-10
            assert not test.send([.2]*6).accepted
            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
            assert not reply.success and not reply.current_opening_valid
            assert math.isnan(reply.current_opening)
            assert all(command['action'] == 'get_motor_angles' for command in peer.commands)
            print('PASS read-only SDK launch: real TCP frames, degree conversion, READY, writes rejected', flush=True)

        with running(peer, logs, 'commands', True) as test:
            for target, ratio, speed in [([.7]*6, .1, 0.), ([.2]*6, .3, 0.),
                                          ([.2]*6, .1, .2), ([float('nan')]*6, .1, 0.)]:
                assert not test.send(target, ratio, speed).accepted
            assert peer.count('angle_mode') == 0
            print('PASS configured limits, ratio, nonfinite and rad/s mismatch reject before TCP write', flush=True)

            feedback = []
            before = peer.count('angle_mode')
            handle = test.send([.2, -.1, .1, 0., 0., 0.], feedback=feedback.append)
            assert handle.accepted
            assert not test.send([0.]*6).accepted
            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
            assert not reply.success
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_SUCCEEDED and len(feedback) >= 3
            assert max(abs(a-b) for a, b in zip(outcome.result.final_positions, [.2, -.1, .1, 0, 0, 0])) < .002
            assert peer.count('angle_mode') == before+1
            command = [c for c in peer.commands if c['action'] == 'angle_mode'][-1]
            assert abs(command['params'][0][0]-math.degrees(.2)) < 1e-10
            print('PASS one SDK target write, busy exclusion, readback feedback and three-sample success', flush=True)

            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
            assert reply.success and not reply.current_opening_valid and math.isnan(reply.current_opening)
            assert reply.commanded_opening == .5
            assert [c for c in peer.commands if c['action'] == 'servo_gripper'][-1]['params'] == 50
            print('PASS calibrated gripper mapping, command acknowledgement, actual opening explicitly unknown', flush=True)

            peer.stalled = True
            peer.motion_delay = .18
            handle = test.send([.5]*6)
            started = time.monotonic()
            assert test.wait(handle.cancel_goal_async()).goals_canceling
            assert time.monotonic()-started < .4
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_CANCELED, outcome.result.message
            assert 'three new readbacks stable' in outcome.result.message
            assert not test.send([0.]*6).accepted
            peer.motion_delay = 0.
            test.recover()
            print('PASS cancel stays responsive during network wait, stop request/readback, recovery lock', flush=True)

            handle = test.send([.5]*6)
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'task timeout' in outcome.result.message
            test.expect_health('READY')
            test.recover()
            print('PASS stalled SDK readback -> task timeout ABORTED while data health READY', flush=True)

            # 上位机可能已执行，但响应延迟超过截止时间：不重试，停止并锁住。
            peer.motion_delay = .8
            before = peer.count('angle_mode')
            handle = test.send([.4]*6)
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'uncertain' in outcome.result.message
            assert peer.count('angle_mode') == before+1
            peer.motion_delay = 0.
            test.recover()
            print('PASS lost/late acknowledgement -> uncertain ABORTED, no command retry', flush=True)

            peer.motion_ack = -1.0
            outcome = test.result(test.send([.4]*6))
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'estimated duration' in outcome.result.message
            peer.motion_ack = .3
            test.recover()
            print('PASS negative vendor duration rejected; numeric reply never treated as target completion', flush=True)

            handle = test.send([.5]*6)
            peer.drop = True
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'UNKNOWN' in outcome.result.message
            test.expect_health('STALE')
            before = peer.count('angle_mode')
            peer.drop = False
            peer.target = peer.positions[:]  # 代表现场停止/排障，ROS 不会自动发送复位。
            test.expect_health('READY')
            assert not test.send([0.]*6).accepted
            test.pump(.3)
            assert peer.count('angle_mode') == before
            test.recover()
            print('PASS disconnect -> ABORTED/unknown stop, STALE -> READY, no replay and no automatic unlock', flush=True)

            peer.invalid_state = True
            test.expect_health('STALE')
            assert not test.send([0.]*6).accepted
            peer.invalid_state = False
            test.expect_health('READY')
            print('PASS null SDK state cannot create zero/fresh samples; valid samples recover health', flush=True)

            peer.stop_ack = False
            handle = test.send([.5]*6)
            assert test.wait(handle.cancel_goal_async()).goals_canceling
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'UNKNOWN' in outcome.result.message
            peer.stop_ack = True
            test.recover()
            print('PASS stop rejection returns ABORTED with unknown physical state, never false CANCELED', flush=True)

            peer.stalled = False
            assert test.result(test.send([0.]*6)).status == GoalStatus.STATUS_SUCCEEDED
            client_log = (logs / 'installed-sdk-client.log').open('w')
            client = subprocess.Popen(['ros2', 'run', 'episode_driver', 'move_joints.py',
                '--namespace', test.node.get_namespace(), '--positions', '.1', '0', '0', '0', '0', '0',
                '--speed-ratio', '.1'], stdout=client_log, stderr=client_log)
            test.until(lambda: client.poll() is not None)
            assert client.returncode == 0
            client_log.close()
            print('PASS installed move_joints.py --speed-ratio client interoperates with C++ SDK server', flush=True)
            assert not any(c['action'] == 'emergency_stop' and c['params'] == 0 for c in peer.commands)
            print('PASS recovered new task succeeds; never auto release emergency stop', flush=True)

        peer.success_object = True
        with running(peer, logs, 'object-ack', True, 'success_bool') as test:
            assert test.result(test.send([.1]*6)).status == GoalStatus.STATUS_SUCCEEDED
            print('PASS explicit success_bool acknowledgement policy', flush=True)
        peer.success_object = False
        peer.stop_ack = .05
        peer.gripper_ack = 1.0
        with running(peer, logs, 'vendor-fixed', True, 'vendor_fixed_duration') as test:
            assert test.result(test.send([.1]*6)).status == GoalStatus.STATUS_SUCCEEDED
            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
            assert reply.success and not reply.current_opening_valid
            for rejected in (True, .5):
                peer.gripper_ack = rejected
                reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
                assert not reply.success and 'fixed duration' in reply.message
                test.recover()
            peer.gripper_ack = 1.0
            peer.stop_ack = 1.0
            peer.stalled = True
            handle = test.send([.4]*6)
            assert test.wait(handle.cancel_goal_async()).goals_canceling
            outcome = test.result(handle)
            assert outcome.status == GoalStatus.STATUS_ABORTED and 'UNKNOWN' in outcome.result.message
            peer.stop_ack = .05
            peer.stalled = False
            test.recover()
            print('PASS vendor fixed durations: gripper=1, stop=.05; bool/wrong values rejected, no false stop success', flush=True)
        with running(peer, logs, 'bad-gripper-endpoint', True, gripper_open_deg=111) as test:
            before = peer.count('servo_gripper')
            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=.5)))
            assert not reply.success and '[0, 110]' in reply.message
            assert peer.count('servo_gripper') == before
            print('PASS vendor gripper endpoint above 110 rejected before TCP write', flush=True)
        with running(peer, logs, 'gripper-probe', False, 'vendor_fixed_duration', probe_angle=85) as test:
            before_motion = peer.count('angle_mode')
            before_gripper = peer.count('servo_gripper')
            assert not test.send([.1]*6).accepted
            assert not test.wait(test.gripper.call_async(SetGripper.Request(opening=.5))).success
            reply = test.wait(test.gripper.call_async(SetGripper.Request(opening=1.0)))
            assert reply.success and not reply.current_opening_valid
            assert [c for c in peer.commands if c['action'] == 'servo_gripper'][-1]['params'] == 85
            assert not test.wait(test.gripper.call_async(SetGripper.Request(opening=1.0))).success
            assert peer.count('servo_gripper') == before_gripper + 1
            assert peer.count('angle_mode') == before_motion
            print('PASS one-shot gripper probe: fixed 85, only opening=1, no repeat and joint writes disabled', flush=True)
        print('ALL SDK ADAPTER CHECKS PASSED; random local mock port only, NO REAL HARDWARE contacted.', flush=True)
    finally:
        peer.shutdown()
        peer.server_close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
