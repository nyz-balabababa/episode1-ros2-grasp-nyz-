"""YOLO ROS 调度/消息契约测试：替换推理器，不需 GPU、不下载权重、不访问相机。"""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import sys
import threading
import time
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from episode_interfaces.msg import Detection2DArray


def test_yolo_contract(tmp_path, monkeypatch):
    class Data:
        def __init__(self, rows): self.rows = np.asarray(rows, dtype=float).reshape((-1, 6))
        def cpu(self): return self
        def numpy(self): return self.rows
    class Model:
        names = {67: 'cell phone'}
        rows = [[-2, 3, 30, 20, .9, 67]]
        gate = threading.Event()
        gate.set()
        calls = []
        def __init__(self, *args, **kwargs): pass
        def predict(self, **kwargs):
            self.calls.append(kwargs['source'][0, 0, 0])
            assert kwargs['classes'] == [67] and not kwargs['save'] and not kwargs['show']
            assert self.gate.wait(3)
            return [SimpleNamespace(boxes=SimpleNamespace(data=Data(self.rows)), names=self.names)]
    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace(cuda=SimpleNamespace(is_available=lambda: False)))
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=Model))
    spec = importlib.util.spec_from_file_location('detector_under_test', Path(__file__).parents[1]/'scripts/yolo_detector.py')
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    dummy = tmp_path/'local.pt'; dummy.write_bytes(b'unit-test-only-not-model')
    rclpy.init(args=['--ros-args', '-p', 'weights:=' + str(dummy), '-p', 'max_frame_age_s:=0.2', '-p', 'enforce_source_stamp:=false'])
    detector = module.YoloDetector()
    observer = rclpy.create_node('detector_observer')
    detections, images = [], []
    observer.create_subscription(Detection2DArray, '/detections', detections.append, 10)
    observer.create_subscription(Image, '/detections/image', images.append, qos_profile_sensor_data)
    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(observer, timeout_sec=.01)
            detector.timer_callback()
    def wait(predicate):
        end = time.monotonic()+4
        while time.monotonic()<end:
            if predicate(): return
            pump(.02)
        raise AssertionError('missing detector result')
    def frame(value, sec):
        message = Image(width=32,height=24,encoding='bgr8',step=96,data=bytes([value]*32*24*3))
        message.header.frame_id='test_optical_frame'; message.header.stamp.sec=sec
        return message
    try:
        pump(.3)
        detector.image_callback(frame(1, 123))
        wait(lambda: any(x.valid for x in detections))
        result = next(x for x in detections if x.valid)
        box = result.detections[0]
        assert box.class_id==67 and box.class_name=='cell phone'
        assert (box.xmin,box.ymin,box.xmax,box.ymax,box.center_u,box.center_v)==(0,3,30,20,15,11.5)
        assert result.header.stamp.sec==123 and result.header.frame_id=='test_optical_frame'
        wait(lambda: bool(images)); assert images[-1].header==result.header
        wait(lambda: any(not x.valid and x.status.startswith('STALE') for x in detections))
        Model.rows=[]; detections.clear()
        detector.image_callback(frame(2,124))
        wait(lambda: any(x.valid for x in detections))
        assert not next(x for x in detections if x.valid).detections
        #worker 被占用时输入 3/4/5，仅首帧及最新一帧有机会处理，不排队每帧。
        Model.gate.clear(); Model.calls.clear()
        detector.image_callback(frame(3,125)); detector.timer_callback()
        wait(lambda: bool(Model.calls))
        detector.image_callback(frame(4,126)); detector.image_callback(frame(5,127))
        Model.gate.set()
        wait(lambda: 5 in Model.calls)
        assert 4 not in Model.calls
        bad = SimpleNamespace(boxes=SimpleNamespace(data=Data([[0,0,1,1,float('nan'),67],[4,1,2,2,.9,67]])), names=Model.names)
        assert module.normalized_boxes(bad,32,24)==[]
        edge = SimpleNamespace(boxes=SimpleNamespace(data=Data([[0,0,99,99,.9,67]])), names=Model.names)
        clipped = module.normalized_boxes(edge,32,24)[0]
        assert clipped[5:7]==(32.0,24.0) and type(clipped[5]) is float and type(clipped[6]) is float
        from episode_interfaces.msg import Detection2D
        Detection2D(xmin=clipped[3],ymin=clipped[4],xmax=clipped[5],ymax=clipped[6])
        detector.enforce_source_stamp=True
        detector.image_callback(frame(9,1))
        assert detector.latest is None and detector.state=='STALE'
        print('PASS YOLO contract: original pixels/header, empty != invalid, stale invalidation, bounded latest-frame worker, invalid boxes')
    finally:
        Model.gate.set(); detector.destroy_node(); observer.destroy_node(); rclpy.shutdown()
