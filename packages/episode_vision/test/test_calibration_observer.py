"""通过合成标定板 ROS Image 验证 C++ 检测/采样/时效；不启动物理相机或机械臂。"""
import json
from pathlib import Path
import signal
import subprocess
import time
import uuid
import cv2
import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


@pytest.mark.parametrize("measured", [0., .03])
def test_observer_contract(tmp_path, measured):
    folder = Path(__file__).parents[1]
    exe = Path(get_package_prefix('episode_vision'))/'lib/episode_vision/charuco_observer'
    board = cv2.aruco.CharucoBoard_create(5, 7, .03, .022,
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    image = board.draw((600, 840), marginSize=0, borderBits=1)
    warp = cv2.getPerspectiveTransform(np.float32([[0,0],[599,0],[599,839],[0,839]]),
        np.float32([[195,45],[430,70],[455,420],[165,390]]))
    image = cv2.cvtColor(cv2.warpPerspective(image, warp, (640,480), borderValue=255), cv2.COLOR_GRAY2BGR)
    ns = '/calib_test_'+uuid.uuid4().hex[:8]
    rclpy.init();node = rclpy.create_node('calibration_test', namespace=ns)
    publisher = node.create_publisher(Image, 'camera/color/image_raw', qos_profile_sensor_data)
    statuses, previews = [], []
    node.create_subscription(String, 'calibration/status', lambda message: statuses.append(message.data),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Image, 'calibration/image', previews.append, qos_profile_sensor_data)
    training = node.create_client(Trigger, 'calibration/save_training_sample')
    validation = node.create_client(Trigger, 'calibration/save_validation_sample')
    log = (tmp_path/'observer.log').open('w')
    child = subprocess.Popen([str(exe), '--ros-args', '-r', '__ns:='+ns,
        '-p', 'board_file:='+str(folder/'config/charuco_a4.json'),
        '-p', 'output_dir:='+str(tmp_path/'samples'), '-p', 'measured_square_m:='+str(measured),
        '-p', 'max_frame_age_s:=1.0'], stdout=log, stderr=subprocess.STDOUT)
    def pump(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:rclpy.spin_once(node, timeout_sec=.01)
    def wait(predicate):
        end = time.monotonic()+6
        while time.monotonic() < end:
            if predicate():return
            assert child.poll() is None, (tmp_path/'observer.log').read_text()
            pump(.02)
        raise AssertionError(statuses[-5:])
    def send(value, frame='synthetic_optical'):
        message = CvBridge().cv2_to_imgmsg(value, encoding='bgr8')
        message.header.stamp = node.get_clock().now().to_msg();message.header.frame_id=frame
        #传感器 best_effort 不保证单帧送达；以短视频流验证实际使用方式。
        before = len(statuses)
        preview_count = len(previews)
        for _ in range(20):
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            pump(.1)
            updates = statuses[before:]
            if any('ERROR;' in item or 'NO_BOARD' in item for item in updates):
                return message
            if any('DETECTED;' in item for item in updates) and len(previews) > preview_count:
                pump(.05)
                return message
        raise AssertionError('image stream did not reach observer: '+repr(statuses[-5:]))
    def call(client):
        future=client.call_async(Trigger.Request());wait(future.done);return future.result()
    try:
        assert training.wait_for_service(timeout_sec=5)
        assert validation.wait_for_service(timeout_sec=2)
        wait(lambda: publisher.get_subscription_count() > 0)
        pump(.2)
        assert not call(training).success  #未收到图像时拒绝采样。
        send(image);wait(lambda: any('DETECTED;' in status for status in statuses))
        assert not (tmp_path/'samples').exists()  #预览不自动保存图像。
        wait(lambda: bool(previews));assert previews[-1].header.frame_id=='synthetic_optical'
        response=call(training)
        if measured == 0.:
            assert not response.success and 'measured_square_m' in response.message
            assert not (tmp_path/'samples').exists()
            return
        assert response.success,response.message
        record=json.loads((Path(response.message)/'observation.json').read_text())
        assert len(record['corners']) >= 12 and record['sample_role']=='training'
        assert record['robot_pose_available']==0 and record['measured_square_m']==.03
        assert not call(validation).success  #同一帧不能泄漏到独立验证集。
        statuses.clear();send(image);wait(lambda: any('DETECTED;' in status for status in statuses))
        assert call(validation).success
        wait(lambda: any('STALE;' in status for status in statuses));assert not call(training).success
        statuses.clear();send(np.full_like(image,255));wait(lambda: any('NO_BOARD' in status for status in statuses))
        assert not call(training).success
        statuses.clear();send(image,'changed_optical');wait(lambda: any('ERROR;' in status for status in statuses))
        assert not call(training).success
        print('PASS synthetic board observer: detect, original header, manual split saves, duplicate/stale/no-board/source-change rejection')
    finally:
        child.send_signal(signal.SIGINT);child.wait(timeout=6);log.close()
        node.destroy_node();rclpy.shutdown()
    #缺少板配置时拒绝启动，不自动换板。
    result = subprocess.run([str(exe),'--ros-args','-p','board_file:=/missing/board.json'],
        capture_output=True,text=True,timeout=5)
    assert result.returncode==2
