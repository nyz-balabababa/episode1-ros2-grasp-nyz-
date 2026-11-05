"""D08 集成检查：只用临时合成文件，检查消息、来源、视频结束/循环与启动拒绝。"""
from contextlib import contextmanager
from pathlib import Path
import os
import signal
import subprocess
import time
import uuid

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from ament_index_python.packages import get_package_prefix
from sensor_msgs.msg import Image
from std_msgs.msg import String
import yaml


def test_offline_input(tmp_path):
    prefix = Path(get_package_prefix('episode_vision')) / 'lib/episode_vision'
    executable = prefix / 'offline_image_publisher'
    samples = tmp_path / 'samples'
    subprocess.run([str(prefix / 'make_offline_samples.py'), '--output-dir', str(samples)],
                   check=True, capture_output=True, text=True, timeout=10)
    manifest = (samples / 'source.json').read_text()
    assert '"real_camera": false' in manifest
    image_path = samples / 'scene.png'
    frame = cv2.imread(str(image_path))
    assert frame.shape == (240, 320, 3)
    assert np.array_equal(frame[100, 100], [0, 0, 255])
    rclpy.init()

    @contextmanager
    def running(parameters, launch=False):
        namespace = '/d08_' + uuid.uuid4().hex[:8]
        node = rclpy.create_node('offline_observer', namespace=namespace)
        images, info = [], []
        node.create_subscription(Image, 'camera/color/image_raw', images.append,
                                 qos_profile_sensor_data)
        retained_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, 'image_source', lambda msg: info.append(msg.data), retained_qos)
        config = tmp_path / (namespace[1:] + '.yaml')
        config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
        with (tmp_path / (namespace[1:] + '.log')).open('w') as output:
            command = [str(executable), '--ros-args', '--params-file', str(config), '-r', '__ns:=' + namespace]
            if launch:
                command = ['ros2', 'launch', 'episode_vision', 'offline_input.launch.py',
                           'namespace:=' + namespace]
                command += [key + ':=' + str(value) for key, value in parameters.items()]
            process = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            def wait(predicate, timeout=8):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.03)
                    if predicate():
                        return
                    assert process.poll() is None, 'offline publisher exited early'
                raise AssertionError('timeout: ' + repr(info[-3:]))
            try:
                yield node, images, info, wait
            finally:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=2)
                node.destroy_node()

    try:
        with running({'input_path': str(image_path), 'publish_rate_hz': 10.0}, launch=True) as (node, images, info, wait):
            wait(lambda: len(images) >= 3 and info)
            message = images[-1]
            assert message.encoding == 'bgr8' and message.height == 240 and message.width == 320
            assert message.step == 960 and len(message.data) == 240 * 960
            assert message.header.frame_id == 'offline_camera_optical_frame'
            assert message.header.stamp.sec > 0
            offset = 100 * message.step + 100 * 3
            assert list(message.data[offset:offset + 3]) == [0, 0, 255]
            assert images[0].header.stamp != images[-1].header.stamp
            assert 'OFFLINE' in info[-1] and 'playback_publication_time' in info[-1]
            assert 'depth=false; camera_info=false' in info[-1]
            wait(lambda: bool(node.get_publisher_names_and_types_by_node(
                'offline_image_publisher', node.get_namespace())))
            advertised = node.get_publisher_names_and_types_by_node(
                'offline_image_publisher', node.get_namespace())
            assert not any('CameraInfo' in t or 'JointState' in t for _, types in advertised for t in types)
            print('PASS D08 image: BGR pixels, dimensions, playback stamps, explicit offline source; no fabricated depth/intrinsics')

        with running({'input_path': str(samples / 'scene.avi'), 'source_type': 'video',
                      'publish_rate_hz': 10.0, 'loop': False}) as (node, images, info, wait):
            wait(lambda: info and 'status=END;' in info[-1])
            assert images and 'published_frames=15;' in info[-1]
            # END 可能晚于图像到达；先排空在途消息，再确认定时器没有继续重复旧帧。
            end = time.monotonic() + .2
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
            count = len(images)
            end = time.monotonic() + .4
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.02)
            assert len(images) == count
            late = []
            node.create_subscription(String, 'image_source', lambda msg: late.append(msg.data),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            wait(lambda: bool(late))
            assert 'status=END;' in late[-1]
            print('PASS D08 video: finite playback ends, no stale frames after END, retained final status')

        with running({'input_path': str(samples / 'scene.avi'), 'source_type': 'video',
                      'publish_rate_hz': 30.0, 'loop': True}) as (_, images, info, wait):
            wait(lambda: any('loop_count=1;' in item for item in info))
            assert images and not any('status=END;' in item for item in info)
            print('PASS D08 loop: video reopens explicitly and reports replay count')

        corrupt = tmp_path / 'broken.png'
        corrupt.write_text('not an image')
        cases = [
            ({'input_path': str(tmp_path / 'missing.png')}, 'existing local'),
            ({'input_path': str(corrupt)}, 'cannot decode input image'),
            ({'input_path': str(image_path), 'source_type': 'camera'}, 'source_type'),
            ({'input_path': str(image_path), 'publish_rate_hz': 0.0}, 'publish_rate_hz'),
            ({'input_path': str(image_path), 'frame_id': ''}, 'nonempty'),
            ({'input_path': str(corrupt), 'source_type': 'video'}, 'first video frame'),
        ]
        for i, (parameters, expected) in enumerate(cases):
            config = tmp_path / ('invalid_' + str(i) + '.yaml')
            config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
            result = subprocess.run([str(executable), '--ros-args', '--params-file', str(config)],
                                    capture_output=True, text=True, timeout=8)
            assert result.returncode == 2 and expected in result.stderr, result.stderr
        print('PASS D08 invalid inputs: missing/corrupt file, invalid source/rate/frame and unreadable video')
    finally:
        rclpy.shutdown()
