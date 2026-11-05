#!/usr/bin/env python3
"""WSL 只读桥：本地 TCP → 已安装 Windows Python → Windows 127.0.0.1 上位机。

只允许 get_motor_angles；不修改 Windows 文件、服务绑定或防火墙，不转发写命令。
"""
import argparse
import json
from pathlib import Path
import socketserver
import struct
import subprocess
import time

#代码通过 Windows Python 的 -c 执行，留在 WSL 源文件里，不复制脚本到 Windows。
#上游地址固定为 Windows 回环，只发送一个固定只读动作，绝不采用下游传来的 action。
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


class ReadOnlyServer(socketserver.TCPServer):
    allow_reuse_address = True

    def __init__(self, address, options):
        self.options = options
        self.successful_reads = 0
        super().__init__(address, ReadOnlyHandler)


class ReadOnlyHandler(socketserver.BaseRequestHandler):
    def handle(self):
        """严格检查只读请求，再启动一次有期限的 Windows 查询；上游失败只返回 null。"""
        self.request.settimeout(1.)
        try:
            size = struct.unpack('!Q', receive_exact(self.request, 8))[0]
            if not 0 < size <= 1024:
                raise ValueError('invalid downstream request length')
            command = json.loads(receive_exact(self.request, size).decode('utf-8'))
            if command != {'action': 'get_motor_angles'}:
                response = b'{"success":false,"error":"read-only bridge rejects this request"}'
                print('REJECTED non-readonly request; nothing forwarded', flush=True)
            else:
                options = self.server.options
                started = time.monotonic()
                answer = subprocess.run([
                    options.windows_python, '-u', '-c', WINDOWS_QUERY,
                    str(options.upstream_port), str(options.upstream_timeout)],
                    capture_output=True, timeout=options.upstream_timeout + 1.0, check=True)
                response = answer.stdout
                json.loads(response.decode('utf-8'))
                self.server.successful_reads += 1
                if self.server.successful_reads == 1 or self.server.successful_reads % 20 == 0:
                    print('READ_ONLY_OK reads=' + str(self.server.successful_reads) +
                          ' elapsed_s=' + str(round(time.monotonic() - started, 4)), flush=True)
            self.request.sendall(struct.pack('!Q', len(response)) + response)
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print('READ_ONLY_FAILED ' + str(error), flush=True)
            #失败不返回旧关节或零位；null 交由原 SDK 校验与健康监控处理。
            try:
                self.request.sendall(struct.pack('!Q', 4) + b'null')
            except OSError:
                pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--windows-python', required=True,
                        help='WSL path of existing Windows python.exe; no Python files are written on Windows')
    parser.add_argument('--listen-port', type=int, default=12346)
    parser.add_argument('--upstream-port', type=int, default=12345)
    parser.add_argument('--upstream-timeout', type=float, default=.75)
    args = parser.parse_args()
    if not Path(args.windows_python).is_file():
        parser.error('--windows-python must point to an existing executable')
    if not 0 <= args.listen_port <= 65535 or not 1 <= args.upstream_port <= 65535:
        parser.error('invalid listen/upstream port')
    if not .05 <= args.upstream_timeout <= 3.0:
        parser.error('--upstream-timeout must be in [.05, 3.0]')
    #只监听 WSL 本地回环，不把厂家 API 暴露到局域网；单请求串行处理，不堆积后台线程。
    with ReadOnlyServer(('127.0.0.1', args.listen_port), args) as server:
        print('READ_ONLY_BRIDGE_READY port=' + str(server.server_address[1]) +
              ' upstream=Windows/127.0.0.1:' + str(args.upstream_port), flush=True)
        try:
            server.serve_forever(poll_interval=.1)
        except KeyboardInterrupt:
            pass


if __name__ == '__main__':
    main()
