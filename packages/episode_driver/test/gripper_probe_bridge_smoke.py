#!/usr/bin/env python3
"""单次夹爪桥回归：只用随机本地假服务，不接真实设备。"""
from pathlib import Path
import json
import signal
import socket
import socketserver
import struct
import subprocess
import sys
import threading

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/windows_gripper_probe_bridge.py'


def exact(conn, size):
    data = b''
    while len(data) < size:
        piece = conn.recv(size-len(data))
        if not piece:
            raise ConnectionError('closed')
        data += piece
    return data


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(2)
        size = struct.unpack('!Q', exact(self.request, 8))[0]
        command = json.loads(exact(self.request, size))
        assert command == {'action': 'get_motor_angles'} or command == {'action': 'servo_gripper', 'params': 85}
        self.server.commands.append(command)
        payload = json.dumps(self.server.response if command['action'] == 'get_motor_angles' else 1.0).encode()
        self.request.sendall(struct.pack('!Q', len(payload)) + payload)


def main():
    with socketserver.ThreadingTCPServer(('127.0.0.1', 0), Handler) as peer:
        peer.commands = []
        peer.response = [180., 90., 83., 30., 110., 30.]
        thread = threading.Thread(target=peer.serve_forever, daemon=True)
        thread.start()
        bridge = subprocess.Popen([sys.executable, '-u', str(SCRIPT), '--windows-python', sys.executable,
                                   '--listen-port', '0', '--angle-deg', '85', '--upstream-port', str(peer.server_address[1])],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            line = bridge.stdout.readline()
            assert 'GRIPPER_PROBE_BRIDGE_READY' in line, line
            port = int(line.split('port=')[1].split()[0])
            def request(command):
                with socket.create_connection(('127.0.0.1', port), timeout=3) as conn:
                    conn.settimeout(3)
                    payload = json.dumps(command).encode()
                    conn.sendall(struct.pack('!Q', len(payload)) + payload)
                    size = struct.unpack('!Q', exact(conn, 8))[0]
                    return json.loads(exact(conn, size))
            assert request({'action': 'get_motor_angles'}) == peer.response
            before = len(peer.commands)
            for command in [{'action': 'angle_mode', 'params': [[0]*6, .1]},
                            {'action': 'servo_gripper', 'params': 1},
                            {'action': 'emergency_stop', 'params': 1},
                            {'action': 'home'},
                            {'action': 'get_motor_angles', 'params': 'unexpected'}]:
                assert request(command)['success'] is False
            assert len(peer.commands) == before
            assert request({'action': 'servo_gripper', 'params': 85}) == 1.0
            assert request({'action': 'servo_gripper', 'params': 85})['success'] is False
            assert len([cmd for cmd in peer.commands if cmd['action'] == 'servo_gripper']) == 1
            peer.response = None
            assert request({'action': 'get_motor_angles'}) is None
            print('PASS probe bridge: reads work; exact 85 written once; joint/stop/home/wrong-angle/repeat blocked; null preserved')
        finally:
            bridge.send_signal(signal.SIGINT)
            bridge.communicate(timeout=5)
            peer.shutdown()
            thread.join(timeout=2)


if __name__ == '__main__':
    main()
