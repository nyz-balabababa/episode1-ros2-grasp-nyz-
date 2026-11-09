#!/usr/bin/env python3
"""Windows 彩色采集辅助代码：由 WSL 读取源码后以 python.exe -c 执行，不复制到 Windows。
按 DirectShow 设备名称和 USB VID/PID 选择相机，不尝试默认摄像头、不采集音频、不录制。
stdout 仅输出 RGB1 帧协议；日志写 stderr。时间戳是主机 read 完成时刻，不是曝光时刻。
DirectShow 的打开/读取/释放均在主线程；后台只发送最新帧和读取退出信号。
"""
import argparse
import os
import ctypes as ct
from ctypes import wintypes as wt
import json
import struct
import sys
import time
import threading
import uuid


#在 Windows Python 进程中运行；
#查找指定 USB 摄像头，通过 OpenCV 读取图像，把图像和帧编号、时间戳打包，写入标准输出管道。

def enumerate_cameras():
    """读取 DirectShow 视频设备的 FriendlyName/DevicePath，与 OpenCV DSHOW 的索引顺序对应。"""
    ole = ct.OleDLL('ole32')
    automation = ct.OleDLL('oleaut32')
    class GUID(ct.Structure):
        _fields_ = [('data', ct.c_ubyte * 16)]
    class VALUE(ct.Union):
        _fields_ = [('bstr', ct.c_void_p), ('storage', ct.c_ubyte * 16)]
    class VARIANT(ct.Structure):
        _fields_ = [('vt', ct.c_ushort), ('reserved', ct.c_ushort * 3), ('value', VALUE)]
    def guid(text):
        return GUID((ct.c_ubyte * 16).from_buffer_copy(uuid.UUID(text).bytes_le))
    def method(obj, slot, result, *args):
        table = ct.cast(obj, ct.POINTER(ct.POINTER(ct.c_void_p))).contents
        return ct.WINFUNCTYPE(result, ct.c_void_p, *args)(table[slot])
    def release(obj):
        if obj: method(obj, 2, wt.ULONG)(obj)
    automation.VariantClear.argtypes = [ct.POINTER(VARIANT)]
    ole.CoInitializeEx(None, 0)
    device_enum, monikers = ct.c_void_p(), ct.c_void_p()
    found = []
    try:
        cls = guid('62BE5D10-60EB-11D0-BD3B-00A0C911CE86')
        iid = guid('29840822-5B84-11D0-BD3B-00A0C911CE86')
        category = guid('860BB310-5D01-11D0-BD3B-00A0C911CE86')
        bag_iid = guid('55272A00-42CB-11CE-8135-00AA004BB851')
        ole.CoCreateInstance(ct.byref(cls), None, 1, ct.byref(iid), ct.byref(device_enum))
        hr = method(device_enum, 3, wt.LONG, ct.POINTER(GUID), ct.POINTER(ct.c_void_p), wt.DWORD)(
            device_enum, ct.byref(category), ct.byref(monikers), 0)
        if hr == 1: return []
        if hr < 0: raise OSError('cannot enumerate DirectShow cameras')
        while True:
            moniker, bag, fetched = ct.c_void_p(), ct.c_void_p(), wt.ULONG()
            hr = method(monikers, 3, wt.LONG, wt.ULONG, ct.POINTER(ct.c_void_p), ct.POINTER(wt.ULONG))(
                monikers, 1, ct.byref(moniker), ct.byref(fetched))
            if hr != 0: break
            try:
                hr = method(moniker, 9, wt.LONG, ct.c_void_p, ct.c_void_p, ct.POINTER(GUID), ct.POINTER(ct.c_void_p))(
                    moniker, None, None, ct.byref(bag_iid), ct.byref(bag))
                if hr < 0: raise OSError('cannot inspect camera identity')
                properties = {}
                for key in ('FriendlyName', 'DevicePath'):
                    value = VARIANT()
                    try:
                        hr = method(bag, 3, wt.LONG, wt.LPCWSTR, ct.POINTER(VARIANT), ct.c_void_p)(bag, key, ct.byref(value), None)
                        if hr == 0 and value.vt == 8:
                            properties[key] = ct.wstring_at(value.value.bstr)
                    finally: automation.VariantClear(ct.byref(value))
                found.append({'index': len(found), 'name': properties.get('FriendlyName', ''),
                              'path': properties.get('DevicePath', '').lower()})
            finally:
                release(bag); release(moniker)
        return found
    finally:
        release(monikers); release(device_enum); ole.CoUninitialize()


class LatestCapture:
    """持续读取同一相机，只留最新帧；真实设备在主线程运行，后台发送慢时不积压旧帧。"""
    def __init__(self, index, args, stopped, camera_factory=None):
        self.index, self.args, self.stopped = index, args, stopped
        self.camera_factory = camera_factory
        self.condition = threading.Condition()
        self.latest = None
        self.error = None

    def run(self):
        import cv2
        camera = None
        try:
            factory = self.camera_factory or cv2.VideoCapture
            camera = factory(self.index, cv2.CAP_DSHOW)
            if not camera.isOpened(): raise RuntimeError('cannot open approved camera')
            camera.set(cv2.CAP_PROP_FRAME_WIDTH, self.args.width)
            camera.set(cv2.CAP_PROP_FRAME_HEIGHT, self.args.height)
            camera.set(cv2.CAP_PROP_FPS, self.args.fps)
            print('LIVE_CAMERA_OPEN name=' + self.args.name + ' usb=' + self.args.usb_id,
                  file=sys.stderr, flush=True)
            sequence, failures = 0, 0
            while not self.stopped.is_set():
                ok, frame = camera.read()
                read_ns = time.time_ns()
                if not ok or frame is None or frame.size == 0:
                    failures += 1
                    if failures >= 5: raise RuntimeError('camera returned no frame five times')
                    self.stopped.wait(.05)
                    continue
                failures = 0
                if frame.dtype.name != 'uint8' or frame.ndim != 3 or frame.shape[2] != 3:
                    raise RuntimeError('expected 8-bit BGR color frame')
                if frame.shape[:2] != (self.args.height, self.args.width):
                    raise RuntimeError('actual resolution changed; no silent image-mode fallback')
                sequence += 1
                with self.condition:
                    self.latest = (sequence, read_ns, frame.copy())
                    self.condition.notify_all()
        except Exception as error:
            with self.condition:
                self.error = error
                self.latest = None
                self.condition.notify_all()
        finally:
            if camera is not None: camera.release()


def write_exact_fd(fd, data):
    """原始管道写入可能分段；不持有 Python stdout 缓冲锁，退出时不会与 daemon 析构冲突。"""
    view = memoryview(data)
    while view:
        count = os.write(fd, view)
        if count <= 0: raise BrokenPipeError('capture output closed')
        view = view[count:]


def send_latest(capture, stopped, output_fd):
    """后台仅传输最新帧；所有 OpenCV 相机操作留在主线程，兼容本机 DirectShow 驱动。"""
    last_sent = 0
    try:
        while not stopped.is_set():
            with capture.condition:
                capture.condition.wait_for(lambda: stopped.is_set() or capture.error is not None or
                    (capture.latest is not None and capture.latest[0] > last_sent), timeout=.5)
                if capture.error is not None or stopped.is_set(): return
                item = capture.latest
                if item is None or item[0] <= last_sent: continue
            sequence, read_ns, frame = item
            height, width = frame.shape[:2]
            payload = frame.tobytes()
            write_exact_fd(output_fd, struct.pack('!4sIIIQQ', b'RGB1', width, height,
                len(payload), sequence, read_ns))
            write_exact_fd(output_fd, payload)
            last_sent = sequence
    except (OSError, ValueError) as error:
        with capture.condition:
            capture.error = error
            stopped.set(); capture.condition.notify_all()


def main():
    #读取用户传进来的参数
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true')
    parser.add_argument('--name', default='Astra Pro HD Camera')
    parser.add_argument('--usb-id', default='vid_2bc5&pid_0501')
    parser.add_argument('--width', type=int, default=640)
    parser.add_argument('--height', type=int, default=480)
    parser.add_argument('--fps', type=float, default=15.)
    args = parser.parse_args()
    #从设备列表中找到目标摄像头
    devices = enumerate_cameras()
    if args.list:
        #不输出设备路径中的序列信息。
        print(json.dumps([{'index': x['index'], 'name': x['name']} for x in devices], ensure_ascii=False))
        return
    matches = [x for x in devices if x['name'] == args.name and args.usb_id.lower() in x['path']]
    if len(matches) != 1:
        raise RuntimeError('expected exactly one named USB camera; no fallback: ' + args.name)
    if not 1 <= args.width <= 1920 or not 1 <= args.height <= 1080 or not 1 <= args.fps <= 60:
        raise ValueError('invalid capture size/rate')
    stopped = threading.Event()
    capture = LatestCapture(matches[0]['index'], args, stopped)
    #退出控制直接读文件描述符，避免解释器结束时 daemon 占住 stdin 的缓冲锁。
    def stop_on_parent_close():
        try: os.read(sys.stdin.fileno(), 1)
        except OSError: pass
        stopped.set()
        with capture.condition: capture.condition.notify_all()
    control = threading.Thread(target=stop_on_parent_close, daemon=True)
    sender = threading.Thread(target=send_latest, args=(capture, stopped, sys.stdout.fileno()), daemon=True)
    control.start(); sender.start()
    try:
        capture.run()  #DirectShow 采集固定在主线程；后台只写管道。
        if capture.error is not None: raise capture.error
    finally:
        stopped.set()
        with capture.condition: capture.condition.notify_all()
        sender.join(timeout=2)


if __name__ == '__main__':
    try: main()
    except (Exception, KeyboardInterrupt) as error:
        print('LIVE_CAMERA_ERROR ' + str(error), file=sys.stderr, flush=True)
        raise SystemExit(2)
