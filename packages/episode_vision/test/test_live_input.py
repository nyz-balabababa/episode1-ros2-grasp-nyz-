"""实时节点的协议/断流回归：仅随机本地假帧服务，不打开任何物理摄像头。"""
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import threading
import time
import uuid
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ament_index_python.packages import get_package_prefix

HEADER = struct.Struct('!4sIIIQQ')


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        self.request.settimeout(1)
        if self.request.recv(1) != b'F': return
        with self.server.lock: frame = self.server.frame
        #模拟长度头/像素跨多次 TCP recv 的情况。
        for start in range(0, len(frame), 7):
            try: self.request.sendall(frame[start:start + 7])
            except OSError: break


def test_live_input(tmp_path):
    rclpy.init()
    peer = socketserver.TCPServer(('127.0.0.1', 0), Handler)
    peer.lock = threading.Lock()
    stamp = time.time_ns()
    pixels = bytes([3, 7, 251] * 12)
    peer.frame = HEADER.pack(b'RGB1', 4, 3, len(pixels), 1, stamp) + pixels
    thread = threading.Thread(target=peer.serve_forever, daemon=True)
    thread.start()
    namespace = '/live_test_' + uuid.uuid4().hex[:8]
    node = rclpy.create_node('observer', namespace=namespace)
    images, sources = [], []
    node.create_subscription(Image, 'camera/color/image_raw', images.append, qos_profile_sensor_data)
    node.create_subscription(String, 'image_source', lambda m: sources.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    exe = Path(get_package_prefix('episode_vision')) / 'lib/episode_vision/live_camera_publisher'
    output = (tmp_path/'live.log').open('w')
    child = subprocess.Popen([str(exe), '--ros-args', '-r', '__ns:=' + namespace,
        '-p', 'bridge_port:=' + str(peer.server_address[1]), '-p', 'stale_timeout_s:=0.3'],
        stdout=output, stderr=subprocess.STDOUT)
    def pump(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.02)
    def wait(condition):
        end = time.monotonic() + 7
        while time.monotonic() < end:
            if condition(): return
            assert child.poll() is None
            pump(.03)
        raise AssertionError('timeout ' + repr(sources[-3:]))
    try:
        wait(lambda: bool(images))
        msg = images[-1]
        assert (msg.width, msg.height, msg.encoding, msg.step) == (4, 3, 'bgr8', 12)
        assert bytes(msg.data) == pixels
        assert msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec == stamp
        assert msg.header.frame_id == 'camera_color_optical_frame'
        wait(lambda: sources and 'status=STALE;' in sources[-1])
        pump(.2); count = len(images); pump(.4)
        assert len(images) == count  #重复序号不重发旧帧，不用 now() 伪造新时间戳。
        assert any('LIVE;' in s and 'depth=false; camera_info=false' in s for s in sources)
        with peer.lock:
            peer.frame = HEADER.pack(b'RGB1', 4, 3, len(pixels), 2, stamp + 1) + pixels
        wait(lambda: len(images) > count)
        with peer.lock: peer.frame = HEADER.pack(b'ERR1', 0, 0, 0, 0, 0)
        wait(lambda: sources and 'status=ERROR;' in sources[-1])
        pump(.2); count = len(images); pump(.4); assert len(images) == count
        with peer.lock: peer.frame = HEADER.pack(b'RGB1', 1921, 1080, 1, 3, stamp + 2)
        pump(.4); assert len(images) == count  #超限元数据不分配像素、不发布。
        with peer.lock:
            peer.frame = HEADER.pack(b'RGB1', 4, 3, len(pixels), 3, stamp + 3) + pixels
        wait(lambda: len(images) > count)
        print('PASS live frame protocol: BGR/stamp, fragmented TCP, duplicate/stale suppression, source failure, bounds, recovery')
    finally:
        child.send_signal(signal.SIGINT); child.wait(timeout=5)
        output.close(); node.destroy_node(); rclpy.shutdown()
        peer.shutdown(); peer.server_close(); thread.join(timeout=2)
    result = subprocess.run([str(exe), '--ros-args', '-p', 'bridge_port:=0'],
                            text=True, capture_output=True, timeout=5)
    assert result.returncode == 2 and 'invalid live camera configuration' in result.stderr
