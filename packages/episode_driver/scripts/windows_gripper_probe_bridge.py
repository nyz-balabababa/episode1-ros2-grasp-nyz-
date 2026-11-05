#!/usr/bin/env python3
"""独立单次夹爪测试桥：允许关节读取和一个明确角度的一次夹爪请求，拒绝所有六轴/停止/复位命令。"""
import argparse
import json
from pathlib import Path
import socketserver
import struct
import subprocess
import time

#代码通过 Windows Python 的 -c 执行，留在 WSL 源文件里，不复制脚本到 Windows。
#上游动作由本桥校验结果决定，不执行下游的任意 action；夹爪角度必须等于启动时的明确角度。
WINDOWS_QUERY = r'''
import json,socket,struct,sys

def exact(conn,n):
    data=bytearray()
    while len(data)<n:
        part=conn.recv(n-len(data))
        if not part:
            raise ConnectionError("incomplete upstream frame")
        data.extend(part)
    return bytes(data)

with socket.create_connection(("127.0.0.1",int(sys.argv[1])),timeout=float(sys.argv[2])) as conn:
    conn.settimeout(float(sys.argv[2]))
    request=b'{"action":"get_motor_angles"}'
    if len(sys.argv) == 4:
        angle=int(sys.argv[3])
        if not 0<=angle<=110:
            raise ValueError("invalid approved probe angle")
        request=json.dumps({"action":"servo_gripper","params":angle},separators=(",",":")).encode()
    conn.sendall(struct.pack("!Q",len(request))+request)
    size=struct.unpack("!Q",exact(conn,8))[0]
    if not 0<size<=65536:
        raise ValueError("invalid upstream response length")
    response=exact(conn,size)
    json.loads(response.decode("utf-8"))
    sys.stdout.buffer.write(response)
'''


def receive_exact(conn, count):
    """收取下游的完整帧；长度头和正文可能由多次 recv 才能收到。"""
    data = bytearray()
    while len(data) < count:
        chunk = conn.recv(count - len(data))
        if not chunk:
            raise ConnectionError('incomplete downstream frame')
        data.extend(chunk)
    return bytes(data)


class GripperProbeServer(socketserver.TCPServer):
    allow_reuse_address = True

    def __init__(self, address, options):
        self.options = options
        self.successful_reads = 0
        self.probe_used = False
        super().__init__(address, GripperProbeHandler)


class GripperProbeHandler(socketserver.BaseRequestHandler):
    def handle(self):
        """校验固定角度与单次预算，再调用上游；其他写请求一律拒绝，不自动重试。"""
        self.request.settimeout(1.)
        try:
            size = struct.unpack('!Q', receive_exact(self.request, 8))[0]
            if not 0 < size <= 1024:
                raise ValueError('invalid downstream request length')
            command = json.loads(receive_exact(self.request, size).decode('utf-8'))
            options = self.server.options
            is_read = command == {'action': 'get_motor_angles'}
            is_probe = (command == {'action': 'servo_gripper', 'params': options.angle_deg}
                        and type(command.get('params')) is int) if isinstance(command, dict) else False
            if not is_read and (not is_probe or self.server.probe_used):
                response = b'{"success":false,"error":"probe bridge rejects request or attempt already used"}'
                print('REJECTED request; nothing forwarded', flush=True)
            else:
                if is_probe:
                    #先消耗一次机会，超时/丢响应也不重发；再次请求会被拒绝。
                    self.server.probe_used = True
                    print('PROBE_WRITE_CONSUMED angle=' + str(options.angle_deg) + ' no_retry=true', flush=True)
                arguments = [options.windows_python, '-B', '-u', '-c', WINDOWS_QUERY,
                             str(options.upstream_port), str(options.upstream_timeout)]
                if is_probe:
                    arguments.append(str(options.angle_deg))
                answer = subprocess.run(arguments, capture_output=True,
                                        timeout=options.upstream_timeout + 1.0, check=True)
                response = answer.stdout
                json.loads(response.decode('utf-8'))
                if is_probe:
                    print('PROBE_UPSTREAM_RESPONSE ' + response.decode('utf-8'), flush=True)
                else:
                    self.server.successful_reads += 1
            self.request.sendall(struct.pack('!Q', len(response)) + response)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print('PROBE_QUERY_FAILED ' + str(error), flush=True)
            #失败不返回旧关节或零位；null 交由原 SDK 校验与健康监控处理。
            try:
                self.request.sendall(struct.pack('!Q', 4) + b'null')
            except OSError:
                pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--windows-python', required=True,
                        help='WSL path of existing Windows python.exe; no Python files are written on Windows')
    parser.add_argument('--listen-port', type=int, default=12347)
    parser.add_argument('--angle-deg', type=int, required=True)
    parser.add_argument('--upstream-port', type=int, default=12345)
    parser.add_argument('--upstream-timeout', type=float, default=.75)
    args = parser.parse_args()
    if not 0 <= args.angle_deg <= 110:
        parser.error('--angle-deg must be in [0,110]')
    if not Path(args.windows_python).is_file():
        parser.error('--windows-python must point to an existing executable')
    if not 0 <= args.listen_port <= 65535 or not 1 <= args.upstream_port <= 65535:
        parser.error('invalid listen/upstream port')
    if not .05 <= args.upstream_timeout <= 3.0:
        parser.error('--upstream-timeout must be in [.05, 3.0]')
    #只监听 WSL 本地回环，不把厂家 API 暴露到局域网；单请求串行处理，不堆积后台线程。
    with GripperProbeServer(('127.0.0.1', args.listen_port), args) as server:
        print('GRIPPER_PROBE_BRIDGE_READY port=' + str(server.server_address[1]) +
              ' upstream=Windows/127.0.0.1:' + str(args.upstream_port), flush=True)
        try:
            server.serve_forever(poll_interval=.1)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
