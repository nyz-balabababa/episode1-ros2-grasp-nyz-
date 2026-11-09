"""采集最新帧/桥恢复/时钟探针测试：只用假相机和本地 Python 子进程。"""
import importlib.util
import io
from pathlib import Path
import struct
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import numpy as np

ROOT = Path(__file__).parents[1]


def load(name):
    spec=importlib.util.spec_from_file_location(name, ROOT/'scripts'/name)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module);return module


def test_latest_capture_and_transient_read_failure():
    module=load('windows_camera_capture.py');stopped=threading.Event()
    class Fake:
        released=False
        count=0
        def isOpened(self):return True
        def set(self,*args):pass
        def read(self):
            self.count+=1;time.sleep(.003)
            if self.count==1:return False,None
            if self.count==18:stopped.set()
            return True,np.full((2,3,3),self.count,dtype=np.uint8)
        def release(self):self.released=True
    camera=Fake()
    args=SimpleNamespace(width=3,height=2,fps=15.,name='fake',usb_id='fake')
    latest=module.LatestCapture(0,args,stopped,lambda *args:camera)
    thread=threading.Thread(target=latest.run);thread.start();thread.join(timeout=3)
    assert not thread.is_alive() and latest.error is None and camera.released
    assert latest.latest[0]>=16 and latest.latest[2][0,0,0]==18


def test_bridge_recovery_keeps_sequence_and_clears_old_frame():
    module=load('windows_camera_bridge.py')
    header=struct.pack('!4sIIIQQ',b'RGB1',2,2,12,1,time.time_ns())
    def child(wait):
        code='import sys,time;sys.stdout.buffer.write('+repr(header+bytes(12))+');sys.stdout.buffer.flush();'+('sys.stdin.buffer.read(1)' if wait else '')
        return subprocess.Popen([sys.executable,'-u','-c',code],stdin=subprocess.PIPE,stdout=subprocess.PIPE)
    cache=module.FrameCache(child(False),lambda:child(True))
    reader=threading.Thread(target=cache.receive);reader.start()
    try:
        end=time.monotonic()+5
        while time.monotonic()<end and cache.sequence<2:time.sleep(.02)
        assert cache.sequence==2 and cache.restarts==1 and cache.frame is not None
        assert module.HEADER.unpack(cache.frame[:32])[4]==2
        assert not cache.terminal_error
    finally:
        cache.stopped.set();module.stop_child(cache.child);reader.join(timeout=3)
        cache.child.stdout.close();cache.child.stdin.close()
    assert cache.frame is None


def test_clock_probe_returns_real_time_and_exits_cleanly():
    module=load('windows_camera_bridge.py');clock=module.WindowsClock(sys.executable)
    try:
        before=time.time_ns();value=clock.now_ns();after=time.time_ns()
        assert before<=value<=after
    finally:clock.close()
    assert clock.child.returncode==0


def test_background_sender_protocol_and_stop():
    import os
    module=load('windows_camera_capture.py');stopped=threading.Event()
    args=SimpleNamespace(width=3,height=2,fps=15.,name='fake',usb_id='fake')
    capture=module.LatestCapture(0,args,stopped)
    pixels=np.full((2,3,3),117,dtype=np.uint8)
    capture.latest=(7,123456789,pixels)
    read_fd,write_fd=os.pipe()
    sender=threading.Thread(target=module.send_latest,args=(capture,stopped,write_fd))
    sender.start()
    try:
        with os.fdopen(read_fd,'rb',buffering=0) as stream:
            header=module.struct.unpack('!4sIIIQQ',stream.read(32))
            assert header==(b'RGB1',3,2,18,7,123456789)
            assert stream.read(18)==pixels.tobytes()
    finally:
        stopped.set()
        with capture.condition:capture.condition.notify_all()
        sender.join(timeout=2);os.close(write_fd)
    assert not sender.is_alive()
