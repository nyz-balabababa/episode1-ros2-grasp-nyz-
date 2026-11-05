#!/usr/bin/env python3
"""开发验证：随机回环端口 + 独立 ROS 命名空间，绝不连接真实上位机。"""
import json
import math
import os
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import tempfile
import threading
import time

# 在初始化 ROS 前限制到本机，并隔离于用户通常使用的默认 domain。
os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "79"

import rclpy
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import JointState

BINARY = Path(get_package_prefix("episode_driver")) / "lib/episode_driver/state_publisher"
EXPECTED = [0, math.pi / 2, -math.pi / 2, math.pi, -math.pi, math.pi / 4]


def recv_exact(conn, count, allow_empty=False):
    data = b""
    while len(data) < count:
        chunk = conn.recv(count - len(data))
        if not chunk:
            if allow_empty and not data:
                raise EOFError("connection closed before request bytes")
            raise RuntimeError("incomplete request")
        data += chunk
    return data


class MockUpperComputer(socketserver.ThreadingTCPServer):
    daemon_threads = True

    def __init__(self):
        super().__init__(("127.0.0.1", 0), Handler)
        self.lock = threading.Lock()
        self.mode = "valid"
        self.requests = []
        self.errors = []
        self.counts = {}

    def select_mode(self, mode):
        with self.lock:
            self.mode = mode

    def mode_count(self, mode):
        with self.lock:
            return self.counts.get(mode, 0)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        try:
            self.request.settimeout(1)
            size = struct.unpack(">Q", recv_exact(self.request, 8, allow_empty=True))[0]
            if not 0 < size < 1024:
                raise RuntimeError("unexpected request size")
            command = json.loads(recv_exact(self.request, size))
            if command != {"action": "get_motor_angles"}:
                raise RuntimeError("unexpected device command: " + repr(command))
            with self.server.lock:
                mode = self.server.mode
                self.server.requests.append(command)
                self.server.counts[mode] = self.server.counts.get(mode, 0) + 1
            payload = b"[0,90,-90,180,-180,45]"
            if mode == "null":
                payload = b"null"
            elif mode == "bad_json":
                payload = b"None"
            elif mode == "timeout":
                time.sleep(0.35)
            packet = struct.pack(">Q", len(payload)) + payload
            # 特意拆分长度头与正文，验证不能假设一次 recv 就得到全部数据。
            self.request.sendall(packet[:5])
            time.sleep(0.005)
            self.request.sendall(packet[5:])
        except EOFError:
            # A client deadline can close an accepted TCP connection before it sends
            # any bytes. This is transport cancellation, not a decoded wrong command.
            # Partial headers/bodies and unexpected decoded commands still fail.
            pass
        except OSError:
            pass  # 超时测试中，节点会在这里之前主动关闭连接。
        except Exception as error:
            with self.server.lock:
                self.server.errors.append(repr(error))


class RunningPublisher:
    def __init__(self, observer, label, parameters):
        self.observer = observer
        self.messages = []
        namespace = "/episode_d03_" + str(os.getpid()) + "_" + label
        self.subscription = observer.create_subscription(
            JointState, namespace + "/joint_states", self.messages.append, 10)
        self.log = tempfile.TemporaryFile(mode="w+")
        binary = BINARY.with_name("state_publisher_sim") if parameters.get("data_source") == "fake" else BINARY
        command = [str(binary), "--ros-args", "-r", "__ns:=" + namespace]
        for name, value in parameters.items():
            command += ["-p", name + ":=" + str(value)]
        self.process = subprocess.Popen(
            command, stdout=self.log, stderr=subprocess.STDOUT, start_new_session=True)

    def wait_until(self, predicate, timeout=6):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.observer, timeout_sec=0.05)
            if predicate():
                return
            if self.process.poll() is not None:
                raise AssertionError("publisher exited early")
        raise AssertionError("timed out waiting for expected state")

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.observer, timeout_sec=0.03)

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            os.killpg(self.process.pid, signal.SIGKILL)
            self.process.wait(timeout=2)
        self.log.seek(0)
        log_text = self.log.read()
        self.log.close()
        self.observer.destroy_subscription(self.subscription)
        return log_text


def main():
    rclpy.init()
    observer = rclpy.create_node("episode_d03_smoke_" + str(os.getpid()))
    active = None
    try:
        active = RunningPublisher(observer, "fake", {"data_source": "fake"})
        active.wait_until(lambda: len(active.messages) >= 4)
        for message in active.messages:
            assert len(message.name) == len(set(message.name)) == len(message.position) == 6
            assert all(math.isfinite(x) and abs(x) <= 0.201 for x in message.position)
            assert message.header.stamp.sec > 0
            assert not message.velocity and not message.effort
        assert active.messages[0].position != active.messages[-1].position
        logs = active.close()
        active = None
        assert "source=fake" in logs
        print("PASS fake: six finite changing joints, radians, timestamps, source label")

        with MockUpperComputer() as server:
            worker = threading.Thread(target=server.serve_forever, daemon=True)
            worker.start()
            try:
                active = RunningPublisher(observer, "sdk", {
                    "data_source": "sdk", "sdk_ip": "127.0.0.1",
                    "sdk_port": server.server_address[1], "timeout_ms": 120,
                    "publish_rate_hz": 20.0, "angle_unit": "degrees",
                })
                active.wait_until(lambda: len(active.messages) >= 3)
                assert all(abs(a - b) < 1e-10 for a, b in zip(
                    active.messages[-1].position, EXPECTED))
                print("PASS sdk: real TCP framing against mock, degree-to-radian conversion")
                for mode in ["null", "bad_json", "timeout"]:
                    server.select_mode(mode)
                    active.wait_until(lambda: server.mode_count(mode) >= 2)
                    active.spin_for(0.2)  # 排空切换前已经在途的合法消息。
                    active.messages.clear()
                    active.spin_for(0.4)
                    assert not active.messages, mode + " incorrectly published a sample"
                    print("PASS " + mode + ": no zero, stale or fake fallback messages")
                    server.select_mode("valid")
                    active.wait_until(lambda: len(active.messages) >= 2)
                    assert all(abs(a - b) < 1e-10 for a, b in zip(
                        active.messages[-1].position, EXPECTED))
                    print("PASS recovery after " + mode)
                assert server.requests and not server.errors, server.errors
                logs = active.close()
                active = None
                assert "source=sdk" in logs and "skipped sample" in logs
                print("PASS read-only: all mock requests were get_motor_angles")
            finally:
                server.shutdown()
                worker.join(timeout=2)

        cases = [
            ("data_source", "unknown", "data_source must be sdk or command"),
            ("sdk_port", "4294979641", "sdk_port must be 1..65535"),
            ("timeout_ms", "0", "timeout_ms must be 1..600000"),
            ("publish_rate_hz", "0.0", "publish_rate_hz must be finite"),
        ]
        for name, value, expected_error in cases:
            invalid = subprocess.run(
                [str(BINARY), "--ros-args", "-p", name + ":=" + value],
                capture_output=True, text=True, timeout=5)
            assert invalid.returncode == 2, (name, invalid.stdout, invalid.stderr)
            assert expected_error in invalid.stderr, invalid.stderr
            print("PASS invalid startup " + name + ": clear failure and exit code")
        print("ALL OFFLINE SMOKE CHECKS PASSED; no real upper computer contacted.")
    finally:
        if active is not None:
            print(active.close())
        observer.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
