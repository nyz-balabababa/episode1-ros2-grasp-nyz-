#!/usr/bin/env python3
"""WSL 本地彩色帧桥：启动具名 Windows UVC 采集，单帧缓存；不保存图片、不接机械臂。
采集端 RGB1 为 32 字节头；对 C++ 返回 RGB2 的 40 字节头，附 Windows 当前时间。
仅监听回环；原始读帧时刻保留，由 C++ 显式换算时钟域，不伪造新曝光时刻。
"""

import argparse
import os
import select
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import sys
import threading
import time

#在 WSL 中启动 Windows 相机采集程序，持续接收图像，只保存最新一帧；其他程序通过本地 TCP 连接来取这一帧
#供 C++ 图像发布节点取图；处理采集进程退出、有限次数重启和跨系统时间信息。
HEADER = struct.Struct('!4sIIIQQ')
MAX_BYTES = 1920 * 1080 * 3


def stop_child(child):
    """停止自己创建的采集/时钟子进程；正常退出失败才终止，不操作其他设备进程。"""
    if child.poll() is None:
        try: child.stdin.write(b'q'); child.stdin.flush()
        except (OSError, BrokenPipeError): pass
        try: child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            child.kill(); child.wait(timeout=2)


class WindowsClock:
    """持久 Windows 时间探针；每次取帧查询真正的 Windows 当前时间，不用 WSL 时钟冒充。"""
    def __init__(self, executable):
        code = ('import os,sys,time,struct\n'
                'while os.read(0,1):\n'
                ' sys.stdout.buffer.write(struct.pack("!Q",time.time_ns()));sys.stdout.buffer.flush()\n')
        self.child = subprocess.Popen([executable, '-B', '-u', '-c', code],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)

    def now_ns(self, timeout=.5):
        if self.child.poll() is not None: raise RuntimeError('Windows clock probe exited')
        self.child.stdin.write(b't'); self.child.stdin.flush()
        data = bytearray(); deadline = time.monotonic() + timeout
        while len(data) < 8:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([self.child.stdout], [], [], left)[0]:
                raise TimeoutError('Windows clock probe timeout')
            piece = os.read(self.child.stdout.fileno(), 8-len(data))
            if not piece: raise EOFError('Windows clock probe closed')
            data.extend(piece)
        return struct.unpack('!Q', data)[0]

    def close(self):
        self.child.stdin.close()
        try: self.child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self.child.kill(); self.child.wait(timeout=2)
        self.child.stdout.close()


def read_exact(stream, count):
    data = bytearray()
    while len(data) < count:
        piece = stream.read(count - len(data))
        if not piece: raise EOFError('capture process closed its frame stream')
        data.extend(piece)
    return bytes(data)


class FrameCache:
    def __init__(self, child, restart_factory=None):
        self.child = child
        self.restart_factory = restart_factory
        self.stopped = threading.Event()
        self.terminal_error = False
        self.restarts = 0
        self.sequence = 0
        self.started = time.monotonic()
        self.lock = threading.Lock()
        self.frame = None
        self.received = 0.
        self.error = ''
        self.first = threading.Event()

    def receive(self):
        """持续收帧；失败立即清空缓存，同一具名相机最多重启三次，桥序号跨重启递增。"""
        while not self.stopped.is_set():
            try:
                while not self.stopped.is_set():
                    header = read_exact(self.child.stdout, HEADER.size)
                    magic, width, height, size, sequence, stamp = HEADER.unpack(header)
                    if magic != b'RGB1' or not (0 < width <= 1920 and 0 < height <= 1080) or size != width * height * 3 or size > MAX_BYTES or not sequence or not stamp:
                        raise ValueError('invalid capture frame header')
                    payload = read_exact(self.child.stdout, size)
                    with self.lock:
                        self.sequence += 1
                        self.frame = HEADER.pack(magic, width, height, size, self.sequence, stamp) + payload
                        self.received = time.monotonic()
                        self.error = ''
                    self.first.set()
            except (OSError, ValueError, EOFError) as error:
                with self.lock:
                    self.frame = None
                    self.error = str(error)
                if self.stopped.is_set(): return
                print('LIVE_BRIDGE_CAPTURE_ERROR ' + str(error), file=sys.stderr, flush=True)
                if self.restart_factory is None or self.restarts >= 3:
                    self.terminal_error = True; self.first.set(); return
                stop_child(self.child)
                self.child.stdout.close(); self.child.stdin.close()
                self.restarts += 1
                if self.stopped.wait(.5 * self.restarts): return
                try:
                    self.child = self.restart_factory()
                    self.started = time.monotonic()
                    print('LIVE_BRIDGE_RESTART attempt=' + str(self.restarts), file=sys.stderr, flush=True)
                except OSError as error:
                    self.error = str(error); self.terminal_error = True; self.first.set(); return


class FrameHandler(socketserver.BaseRequestHandler):
    def handle(self):
        """每次只读请求返回当前新鲜帧；断流、子进程退出或缓存过期时返回 ERR1。"""
        self.request.settimeout(1.)
        try:
            if self.request.recv(1) != b'F': return
            cache = self.server.cache
            with cache.lock:
                fresh = (cache.frame is not None and cache.child.poll() is None and
                         time.monotonic() - cache.received < self.server.max_age)
                frame = cache.frame if fresh else HEADER.pack(b'ERR1', 0, 0, 0, 0, 0)
            if fresh:
                host_now = self.server.clock.now_ns()
                #先取缓存再采 Windows 时钟；保留原始读帧时刻，C++ 用往返区间换算到 ROS 时钟。
                frame = b'RGB2' + frame[4:HEADER.size] + struct.pack('!Q', host_now) + frame[HEADER.size:]
            self.request.sendall(frame)
        except (OSError, RuntimeError, TimeoutError, EOFError): pass


class FrameServer(socketserver.TCPServer):
    allow_reuse_address = True

    def service_actions(self):
        #读线程已用尽恢复次数就退出整个启动链；读调用卡住时终止自己的子进程触发恢复。
        cache = self.cache
        if cache.terminal_error: raise RuntimeError('camera recovery exhausted: ' + cache.error)
        if time.monotonic() - max(cache.received, cache.started) > 15. and cache.child.poll() is None:
            stop_child(cache.child)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--windows-python', default='/mnt/d/anconda3/python.exe')
    parser.add_argument('--camera-name', default='Astra Pro HD Camera')
    parser.add_argument('--usb-id', default='vid_2bc5&pid_0501')
    parser.add_argument('--port', type=int, default=12348)
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=15.)
    parser.add_argument('--max-age', type=float, default=1.)
    args = parser.parse_args()
    if not Path(args.windows_python).is_file() or not 0 <= args.port <= 65535 or not .1 <= args.max_age <= 5:
        parser.error('invalid executable, port or max-age')
    script = Path(__file__).with_name('windows_camera_capture.py').read_text()
    #辅助源码由 Windows Python -c 执行，全部源文件仍在 WSL。
    def start_capture():
        return subprocess.Popen([args.windows_python, '-B', '-u', '-c', script,
                              '--name', args.camera_name, '--usb-id', args.usb_id,
                              '--width', str(args.width), '--height', str(args.height), '--fps', str(args.fps)],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    child = start_capture()
    cache = FrameCache(child, start_capture)
    clock = None
    reader = threading.Thread(target=cache.receive, daemon=True)
    def interrupted(*unused): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        clock = WindowsClock(args.windows_python)
        clock.now_ns(timeout=5.)  #预热，启动耗时不混入取帧计时。
        reader.start()
        if not cache.first.wait(30): raise TimeoutError('camera startup timed out')
        if cache.frame is None: raise RuntimeError(cache.error)
        with FrameServer(('127.0.0.1', args.port), FrameHandler) as server:
            server.cache, server.max_age, server.clock = cache, args.max_age, clock
            print('LIVE_CAMERA_BRIDGE_READY port=' + str(server.server_address[1]) +
                  ' camera=' + args.camera_name, flush=True)
            server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt: pass
    finally:
        #先禁止重启，再结束当前采集子进程；清理读线程和持久时钟探针。
        cache.stopped.set()
        stop_child(cache.child)
        if reader.is_alive(): reader.join(timeout=3)
        stop_child(cache.child)  #覆盖关闭请求与恢复线程创建新进程之间的竞态。
        if not reader.is_alive():
            cache.child.stdout.close(); cache.child.stdin.close()
        if clock is not None: clock.close()
    return 0


if __name__ == '__main__':
    try: raise SystemExit(main())
    except Exception as error:
        print('LIVE_CAMERA_BRIDGE_ERROR ' + str(error), file=sys.stderr, flush=True)
        raise SystemExit(2)
