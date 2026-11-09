#!/usr/bin/env python3
"""本地厂家 TCP 协议模拟器：原 SDK motion_server 不变；本文件不连接任何上位机。
只模拟关节插值/读回/停止，没有动力学、碰撞或夹爪物理模型。
"""
import json
import math
import socketserver
import struct
import threading
import time


def receive_exact(stream, size):
    data = bytearray()
    while len(data) < size:
        part = stream.recv(size-len(data))
        if not part:
            raise EOFError('incomplete request')
        data.extend(part)
    return bytes(data)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        try:
            self.request.settimeout(2.)
            length = struct.unpack('!Q', receive_exact(self.request, 8))[0]
            if not 0 < length <= 65536:
                return
            command = json.loads(receive_exact(self.request, length))
            answer = self.server.apply(command)
            payload = json.dumps(answer, allow_nan=False).encode('utf-8')
            self.request.sendall(struct.pack('!Q', len(payload)) + payload)
        except (OSError, EOFError, ValueError, TypeError, KeyError):
            return


class SdkSimPeer(socketserver.ThreadingTCPServer):
    """绑定随机回环端口；启动文件取得实际端口后只连接本实例，不接受硬件 IP 参数。"""
    daemon_threads = True
    allow_reuse_address = False

    def __init__(self):
        super().__init__(('127.0.0.1', 0), Handler)
        self.lock = threading.Lock()
        self.positions = [0.] * 6
        self.begin = self.positions[:]
        self.target = self.positions[:]
        self.started = time.monotonic()
        self.duration = .01
        self.commands = []
        self.stalled = False
        self.drop = False
        self.thread = threading.Thread(target=self.serve_forever, daemon=True)
        self.thread.start()

    def update(self):
        if self.stalled:
            return
        alpha = min(1., max(0., (time.monotonic()-self.started)/self.duration))
        self.positions = [a+(b-a)*alpha for a,b in zip(self.begin,self.target)]

    def apply(self, command):
        with self.lock:
            if self.drop:
                raise OSError('injected drop')
            self.update()
            action = command['action']
            if action == 'get_motor_angles':
                return [math.degrees(q) for q in self.positions]
            if action == 'angle_mode':
                angles, ratio = command['params']
                if (len(angles) != 6 or any(type(q) not in (int,float) or not math.isfinite(q) or abs(q)>180.00001 for q in angles)
                        or type(ratio) not in (int,float) or not math.isfinite(ratio) or not 0 < ratio <= .2):
                    raise ValueError('invalid teaching model target')
                self.begin = self.positions[:]
                self.target = [math.radians(q) for q in angles]
                self.started = time.monotonic()
                self.duration = max(.01, max(abs(a-b) for a,b in zip(self.begin,self.target))/(ratio*5.))
                self.commands.append(command)
                return self.duration
            if action == 'emergency_stop' and command.get('params') == 1:
                self.begin = self.positions[:]
                self.target = self.positions[:]
                self.started = time.monotonic()
                self.duration = .01
                self.commands.append(command)
                return .05
            raise ValueError('unsupported mock command; no gripper or emergency reset')

    def close(self):
        self.shutdown()
        self.server_close()
        self.thread.join(timeout=2.)
