#!/usr/bin/env python3
"""只读桥回归：上游为随机本地假服务，Windows 查询解释器替换为本机 Python，不接真实设备。"""
from pathlib import Path
import json
import signal
import socket
import socketserver
import struct
import subprocess
import sys
import threading

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/windows_readonly_bridge.py'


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
        assert command == {'action': 'get_motor_angles'}
        self.server.commands.append(command)
        payload = json.dumps(self.server.response).encode()
        self.request.sendall(struct.pack('!Q', len(payload)) + payload)


def main():
    with socketserver.ThreadingTCPServer(('127.0.0.1', 0), Handler) as peer:
        peer.commands = []
        peer.response = [180., 90., 83., 30., 110., 30.]
        thread = threading.Thread(target=peer.serve_forever, daemon=True)
        thread.start()
        bridge = subprocess.Popen([sys.executable, '-u', str(SCRIPT), '--windows-python', sys.executable,
                                   '--listen-port', '0', '--upstream-port', str(peer.server_address[1])],
                                  stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        try:
            line = bridge.stdout.readline()
            assert 'READ_ONLY_BRIDGE_READY' in line, line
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
            peer.response = None
            assert request({'action': 'get_motor_angles'}) is None
            print('PASS bridge: framed real read request, exact response forwarding, all write/extra requests blocked, null preserved')
        finally:
            bridge.send_signal(signal.SIGINT)
            bridge.communicate(timeout=5)
            peer.shutdown()
            thread.join(timeout=2)


if __name__ == '__main__':
    main()
