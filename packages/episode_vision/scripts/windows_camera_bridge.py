#!/usr/bin/env python3
"""WSL 本地彩色帧桥：启动具名 Windows UVC 采集，单帧缓存；不保存图片、不接机械臂。
RGB1 + width/height/bytes/sequence/host_read_ns，网络字节序，32 字节头；只监听回环。
"""
import argparse
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import sys
import threading
import time

HEADER = struct.Struct('!4sIIIQQ')
MAX_BYTES = 1920 * 1080 * 3


def read_exact(stream, count):
    data = bytearray()
    while len(data) < count:
        piece = stream.read(count - len(data))
        if not piece: raise EOFError('capture process closed its frame stream')
        data.extend(piece)
    return bytes(data)


class FrameCache:
    def __init__(self, child):
        self.child = child
        self.lock = threading.Lock()
        self.frame = None
        self.received = 0.
        self.error = ''
        self.first = threading.Event()

    def receive(self):
        """持续收取真实帧，仅保留最新一帧；错误后清空缓存，不回放旧图。"""
        try:
            while True:
                header = read_exact(self.child.stdout, HEADER.size)
                magic, width, height, size, sequence, stamp = HEADER.unpack(header)
                if magic != b'RGB1' or not (0 < width <= 1920 and 0 < height <= 1080) or size != width * height * 3 or size > MAX_BYTES or not sequence or not stamp:
                    raise ValueError('invalid capture frame header')
                payload = read_exact(self.child.stdout, size)
                with self.lock:
                    self.frame = header + payload
                    self.received = time.monotonic()
                self.first.set()
        except (OSError, ValueError, EOFError) as error:
            with self.lock:
                self.frame = None
                self.error = str(error)
            self.first.set()
            print('LIVE_BRIDGE_CAPTURE_ERROR ' + str(error), file=sys.stderr, flush=True)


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
            self.request.sendall(frame)
        except OSError: pass


class FrameServer(socketserver.TCPServer):
    allow_reuse_address = True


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
    child = subprocess.Popen([args.windows_python, '-B', '-u', '-c', script,
                              '--name', args.camera_name, '--usb-id', args.usb_id,
                              '--width', str(args.width), '--height', str(args.height), '--fps', str(args.fps)],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE)
    cache = FrameCache(child)
    reader = threading.Thread(target=cache.receive, daemon=True)
    reader.start()
    def interrupted(*unused): raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if not cache.first.wait(15): raise TimeoutError('camera startup timed out')
        if cache.frame is None: raise RuntimeError(cache.error)
        with FrameServer(('127.0.0.1', args.port), FrameHandler) as server:
            server.cache, server.max_age = cache, args.max_age
            print('LIVE_CAMERA_BRIDGE_READY port=' + str(server.server_address[1]) +
                  ' camera=' + args.camera_name, flush=True)
            server.serve_forever(poll_interval=.1)
    except KeyboardInterrupt: pass
    finally:
        #通过 stdin 通知 Windows 采集循环退出并释放摄像头；超时才终止子进程。
        if child.poll() is None:
            try:
                child.stdin.write(b'q'); child.stdin.flush()
            except (OSError, BrokenPipeError): pass
            try: child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill(); child.wait(timeout=3)
        reader.join(timeout=2)
        child.stdout.close(); child.stdin.close()
    return 0


if __name__ == '__main__':
    try: raise SystemExit(main())
    except Exception as error:
        print('LIVE_CAMERA_BRIDGE_ERROR ' + str(error), file=sys.stderr, flush=True)
        raise SystemExit(2)
