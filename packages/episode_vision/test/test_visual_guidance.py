"""检测消息到原 SDK Action 的离线 ROS 集成测试；对端由启动文件绑定随机回环端口。"""
import math
import importlib.util
import sys
from types import SimpleNamespace
import numpy as np
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import pytest
import rclpy
from episode_interfaces.action import MoveJoints
from episode_interfaces.msg import Detection2D, Detection2DArray
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Harness:
    def __init__(self, namespace):
        self.node = rclpy.create_node('visual_guidance_test', namespace=namespace)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.publisher = self.node.create_publisher(Detection2DArray, 'detections', 10)
        self.status, self.targets, self.tools, self.feedback = [], [], [], []
        self.subscriptions = [
            self.node.create_subscription(String, 'guidance/status', lambda m:self.status.append(m.data), 100),
            self.node.create_subscription(PoseStamped, 'guidance/target_pose', self.targets.append, 20),
            self.node.create_subscription(PoseStamped, 'guidance/tool_pose', self.tools.append, 20),
            self.node.create_subscription(MoveJoints.Impl.FeedbackMessage,
                'robot/move_joints/_action/feedback', lambda m:self.feedback.append(m.feedback.max_error_rad), 30)]
        self.move = self.node.create_client(Trigger, 'guidance/move_to_target')
        self.cancel = self.node.create_client(Trigger, 'guidance/cancel')
        self.enabled = False
        self.u, self.v = 320., 240.
        self.invalid = None
        self.timer = self.node.create_timer(.10, self.publish)

    def publish(self):
        if not self.enabled:
            return
        m = Detection2DArray()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'camera_color_optical_frame'
        m.image_width, m.image_height = 640, 480
        m.valid, m.status = True, 'TEST_FIXTURE_NOT_MODEL_INFERENCE'
        m.detections = [Detection2D(class_id=67, class_name='cell phone', confidence=.95,
            xmin=self.u-20., ymin=self.v-30., xmax=self.u+20., ymax=self.v+30., center_u=self.u, center_v=self.v)]
        if self.invalid == 'empty':m.detections=[]
        if self.invalid == 'stale':m.header.stamp.sec-=10
        if self.invalid == 'frame':m.header.frame_id='wrong_camera'
        if self.invalid == 'nan':m.detections[0].confidence=float('nan')
        if self.invalid == 'invalid':m.valid=False
        if self.invalid == 'outside':m.detections[0].xmin=-1.
        self.publisher.publish(m)

    def until(self, predicate, timeout=12.):
        deadline = time.monotonic()+timeout
        while time.monotonic()<deadline:
            self.executor.spin_once(timeout_sec=.03)
            if predicate():return
        raise AssertionError('timeout; recent statuses: '+repr(self.status[-8:]))

    def pump(self, seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:self.executor.spin_once(timeout_sec=.03)

    def call(self, client):
        future=client.call_async(Trigger.Request())
        self.until(future.done)
        return future.result()

    def wait_state(self, state, start=0):
        self.until(lambda:any(s.startswith(state+';') for s in self.status[start:]),18.)


def test_visual_guidance_sdk_roundtrip(tmp_path):
    namespace='/visual_'+uuid.uuid4().hex[:8]
    env=dict(os.environ)
    log_path=tmp_path/'pipeline.log'
    with log_path.open('w') as log:
        process=subprocess.Popen(['ros2','launch','episode_vision','visual_guidance_sim.launch.py',
            'namespace:='+namespace,'robot_view:=false'],stdout=log,stderr=log,env=env,start_new_session=True)
        rclpy.init()
        h=Harness(namespace)
        evidence=[]
        try:
            assert h.move.wait_for_service(timeout_sec=18),log_path.read_text()
            h.until(lambda:bool(h.tools))
            assert not h.call(h.move).success
            evidence.append('no target rejects before Action')
            h.enabled=True
            for kind in ['empty','stale','frame','nan','invalid','outside']:
                h.invalid=kind;start=len(h.status);h.wait_state('TARGET_INVALID',start)
                assert not h.call(h.move).success
            evidence.append('empty/stale/wrong-frame/nonfinite/invalid/out-of-bounds reject')
            h.invalid=None;start=len(h.status);h.wait_state('TARGET_READY',start)
            h.pump(.3)
            p=h.targets[-1].pose.position
            assert abs(p.x-.25)<1e-8 and abs(p.y)<1e-8 and abs(p.z-.35)<1e-8
            #有稳定目标也不会自动发送任务，必须显式调用服务。
            assert not h.feedback
            start=len(h.status)
            assert h.call(h.move).success
            assert not h.call(h.move).success
            #执行中改动视觉候选，只能更新下一次候选，不得改变已冻结的目标。
            h.u,h.v=340.,250.
            h.wait_state('SUCCEEDED',start)
            assert len(h.feedback)>=3 and h.feedback[-1]<=.0011
            h.until(lambda:abs(h.tools[-1].pose.position.x-.25)<.003 and abs(h.tools[-1].pose.position.z-.35)<.003)
            evidence.append('pixel center -> plane -> approach -> six-axis IK -> SDK Action -> TCP -> fresh readbacks -> final FK')
            h.u,h.v=360.,260.;h.pump(.5);start=len(h.status)
            assert h.call(h.move).success
            h.wait_state('SUCCEEDED',start)
            p=h.tools[-1].pose.position
            expected_x=.25+40/570*.45;expected_y=-20/570*.45
            assert abs(p.x-expected_x)<.003 and abs(p.y-expected_y)<.003
            evidence.append('changed image target changes Cartesian and joint execution result')
            h.enabled=False;start=len(h.status);h.wait_state('TARGET_STALE',start)
            assert not h.call(h.move).success
            evidence.append('stopped detections invalidate target; no old target replay')
            h.u,h.v=490.,140.;h.enabled=True;start=len(h.status);h.wait_state('TARGET_READY',start)
            start=len(h.status)
            assert h.call(h.move).success
            h.wait_state('EXECUTING',start)
            assert h.call(h.cancel).success
            h.wait_state('CANCELED',start)
            #原 SDK 服务端保留停止后故障锁；新请求可以到达，但 Action 必须拒绝，不自动解锁。
            start=len(h.status)
            assert h.call(h.move).success
            h.wait_state('REJECTED',start)
            evidence.append('cancel -> original SDK stop/stability -> CANCELED; subsequent Action rejected by fault lock')
            for item in evidence:print('PASS',item,flush=True)
        except Exception:
            print(log_path.read_text()[-18000:])
            raise
        finally:
            h.executor.shutdown();h.node.destroy_node();rclpy.shutdown()
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)


def test_original_yolo_callbacks_to_sdk_motion(tmp_path, monkeypatch):
    """测试只替换神经网络预测器；ROS 订阅、worker、归一化、发布和运动链均使用原实现。"""
    class Data:
        def cpu(self):return self
        def numpy(self):return np.array([[280.,200.,360.,280.,.95,67.]])
    class Model:
        names={67:'cell phone'}
        def __init__(self,*args,**kwargs):pass
        def predict(self,**kwargs):
            return [SimpleNamespace(boxes=SimpleNamespace(data=Data()),names=self.names)]
    monkeypatch.setitem(sys.modules,'torch',SimpleNamespace(cuda=SimpleNamespace(is_available=lambda:False)))
    monkeypatch.setitem(sys.modules,'ultralytics',SimpleNamespace(YOLO=Model))
    spec=importlib.util.spec_from_file_location('original_yolo_pipeline',Path(__file__).parents[1]/'scripts/yolo_detector.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    weights=tmp_path/'stub_not_real_weights.pt';weights.write_bytes(b'explicit inference test double')
    namespace='/yolo_motion_'+uuid.uuid4().hex[:8]
    with (tmp_path/'yolo-sdk.log').open('w') as log:
        process=subprocess.Popen(['ros2','launch','episode_vision','visual_guidance_sim.launch.py',
            'namespace:='+namespace],stdout=log,stderr=log,start_new_session=True)
        rclpy.init(args=['--ros-args','-r','__ns:='+namespace,'-p','weights:='+str(weights)])
        detector=module.YoloDetector();h=Harness(namespace);h.executor.add_node(detector)
        image_pub=h.node.create_publisher(Image,'camera/color/image_raw',qos_profile_sensor_data)
        count=[0]
        def image():
            message=Image(width=640,height=480,encoding='bgr8',step=1920,data=bytes(640*480*3))
            message.header.frame_id='camera_color_optical_frame';message.header.stamp=h.node.get_clock().now().to_msg()
            image_pub.publish(message);count[0]+=1
        timer=h.node.create_timer(.1,image)
        try:
            assert h.move.wait_for_service(timeout_sec=18)
            h.wait_state('TARGET_READY')
            assert h.call(h.move).success
            h.wait_state('SUCCEEDED')
            assert count[0]>=3 and h.feedback and detector.last_published>=3
            print('PASS raw Image -> original YOLO subscription/worker/timer/boxes -> guidance -> SDK Action/TCP -> final FK (predictor is explicitly stubbed)',flush=True)
        except Exception:
            print((tmp_path/'yolo-sdk.log').read_text()[-16000:]);raise
        finally:
            h.node.destroy_timer(timer);h.executor.remove_node(detector);detector.destroy_node()
            h.executor.shutdown();h.node.destroy_node();rclpy.shutdown()
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:process.wait(timeout=8)
                except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=3)
