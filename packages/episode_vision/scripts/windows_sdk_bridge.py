#!/usr/bin/env python3
"""WSL 回环 → 持久 Windows Python → Windows 上位机；不模拟任何 SDK 响应。"""
import argparse
import json
import math
import os
from pathlib import Path
import select
import socketserver
import struct
import subprocess
import threading
import time

WINDOWS_RELAY = r'''
import json,socket,struct,sys
port=int(sys.argv[1]); timeout=float(sys.argv[2])
def exact(stream,n):
    b=bytearray()
    while len(b)<n:
        p=stream.read(n-len(b))
        if not p: raise EOFError()
        b.extend(p)
    return bytes(b)
while True:
    try: size=struct.unpack('!Q',exact(sys.stdin.buffer,8))[0]
    except EOFError: break
    if not 0<size<=4096: break
    payload=exact(sys.stdin.buffer,size)
    try:
        with socket.create_connection(('127.0.0.1',port),timeout=timeout) as c:
            c.settimeout(timeout);c.sendall(struct.pack('!Q',len(payload))+payload)
            def recv(n):
                b=bytearray()
                while len(b)<n:
                    p=c.recv(n-len(b))
                    if not p:raise EOFError('upstream closed')
                    b.extend(p)
                return bytes(b)
            n=struct.unpack('!Q',recv(8))[0]
            if not 0<n<=65536:raise ValueError('invalid upstream response length')
            result=recv(n);json.loads(result)
    except Exception as e:
        result=json.dumps({'_bridge_error':str(e)}).encode()
    sys.stdout.buffer.write(struct.pack('!Q',len(result))+result);sys.stdout.buffer.flush()
'''


def validate(command, writes=False):
    if not isinstance(command, dict):
        raise ValueError('command must be object')
    action = command.get('action')
    if action in ('get_T', 'get_motor_angles', 'gripper_on', 'gripper_off'):
        if set(command) != {'action'} or (action.startswith('gripper_') and not writes):
            raise ValueError('write disabled or invalid command fields')
    elif action == 'get_pose':
        if set(command) != {'action', 'params'} or command['params'] not in ('xyz', 'zyx'):
            raise ValueError('invalid pose order')
    elif action == 'move_xyz_rotation' and writes:
        p = command.get('params')
        if (set(command) != {'action', 'params'} or not isinstance(p, list) or len(p) != 8 or
                any(type(x) not in (float, int) or not math.isfinite(x) for x in p[:6] + p[7:]) or
                p[6] not in ('xyz', 'zyx') or not 0 < p[7] <= .2):
            raise ValueError('invalid Cartesian command')
    elif action == 'servo_gripper' and writes:
        if set(command) != {'action', 'params'} or type(command['params']) is not int or not 0 <= command['params'] <= 110:
            raise ValueError('invalid servo angle')
    elif action == 'emergency_stop' and writes:
        if set(command) != {'action', 'params'} or type(command['params']) is not int or command['params'] != 1:
            raise ValueError('automatic emergency-stop reset is forbidden')
    else:
        raise ValueError('SDK action not enabled: ' + str(action))
    return command


def exact_socket(conn, n):
    data = bytearray()
    while len(data) < n:
        piece = conn.recv(n - len(data))
        if not piece:
            raise EOFError('downstream closed')
        data.extend(piece)
    return bytes(data)


class Relay:
    def __init__(self, options):
        self.options, self.lock = options, threading.Lock()
        self.child = subprocess.Popen([options.windows_python, '-B', '-u', '-c', WINDOWS_RELAY,
                                      str(options.upstream_port), str(options.timeout)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)

    def query(self, command):
        validate(command, self.options.enable_commands)
        payload = json.dumps(command, allow_nan=False).encode()
        deadline = time.monotonic() + self.options.timeout + .5
        if not self.lock.acquire(timeout=self.options.timeout):
            raise TimeoutError('relay busy; request not forwarded')
        try:
            if self.child.poll() is not None:
                raise RuntimeError('Windows relay exited; restart bridge explicitly')
            # PIPE 为无缓冲 FileIO；write 可能短写，需要显式循环。
            view = memoryview(struct.pack('!Q', len(payload)) + payload)
            while view:
                n = os.write(self.child.stdin.fileno(), view)
                if n <= 0:
                    raise BrokenPipeError('relay input closed')
                view = view[n:]
            def read(n):
                data = bytearray()
                while len(data) < n:
                    left = deadline - time.monotonic()
                    if left <= 0 or not select.select([self.child.stdout], [], [], left)[0]:
                        raise TimeoutError('relay response deadline exceeded')
                    p = os.read(self.child.stdout.fileno(), n - len(data))
                    if not p:
                        raise EOFError('relay output closed')
                    data.extend(p)
                return bytes(data)
            size = struct.unpack('!Q', read(8))[0]
            if not 0 < size <= 65536:
                raise ValueError('invalid relay frame')
            result = read(size)
            json.loads(result)
            return result
        except Exception:
            # 超时后不能继续复用可能错位的流，也绝不重发刚才的写命令。
            if self.child.poll() is None:
                self.child.kill()
            self.child.wait(timeout=2)
            raise
        finally:
            self.lock.release()

    def close(self):
        self.child.stdin.close()
        try:
            self.child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.child.kill(); self.child.wait(timeout=2)
        self.child.stdout.close()


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(2.)
        try:
            size = struct.unpack('!Q', exact_socket(self.request, 8))[0]
            if not 0 < size <= 4096:
                raise ValueError('invalid downstream length')
            result = self.server.relay.query(json.loads(exact_socket(self.request, size)))
        except Exception as error:
            result = json.dumps({'_bridge_error': str(error)}).encode()
        try:
            self.request.sendall(struct.pack('!Q', len(result)) + result)
        except OSError:
            pass


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--windows-python', default='/mnt/d/anconda3/python.exe')
    p.add_argument('--port', type=int, default=12349)
    p.add_argument('--upstream-port', type=int, default=12345)
    p.add_argument('--timeout', type=float, default=.5)
    p.add_argument('--enable-commands', action='store_true')
    args = p.parse_args()
    if not Path(args.windows_python).is_file() or not 0 < args.port < 65536 or not 0 < args.upstream_port < 65536 or not .05 <= args.timeout <= 2:
        p.error('invalid executable, port or deadline')
    relay = Relay(args)
    try:
        with Server(('127.0.0.1', args.port), Handler) as server:
            server.relay = relay
            print('SDK_BRIDGE_READY port=' + str(args.port), flush=True)
            server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt:
        pass
    finally:
        relay.close()


if __name__ == '__main__':
    main()
