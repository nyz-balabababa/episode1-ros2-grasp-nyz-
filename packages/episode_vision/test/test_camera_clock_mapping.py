"""RGB2 时钟域转换的 ROS 集成回归；随机假 TCP 对端，不连接相机。"""
from pathlib import Path
import signal
import socketserver
import struct
import subprocess
import threading
import time
import uuid
import rclpy
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from ament_index_python.packages import get_package_prefix


class Peer(socketserver.BaseRequestHandler):
    def handle(self):
        if self.request.recv(1)!=b'F':return
        p=self.server
        if not p.enabled:
            self.request.sendall(struct.pack('!4sIIIQQ',b'ERR1',0,0,0,0,0));return
        now=time.time_ns()+120*10**9
        time.sleep(p.delay)
        payload=bytes([2,4,6]*12)
        data=struct.pack('!4sIIIQQQ',b'RGB2',4,3,len(payload),p.sequence,
            now-int(p.age*1e9),now)+payload
        try:self.request.sendall(data)
        except OSError:pass


def test_source_clock_mapping_and_stale_refusal(tmp_path):
    peer=socketserver.TCPServer(('127.0.0.1',0),Peer)
    peer.sequence=1;peer.age=.03;peer.delay=0.;peer.enabled=False
    worker=threading.Thread(target=peer.serve_forever,daemon=True);worker.start()
    rclpy.init();namespace='/clock_test_'+uuid.uuid4().hex[:8]
    node=rclpy.create_node('clock_observer',namespace=namespace);images=[];info=[]
    node.create_subscription(Image,'camera/color/image_raw',images.append,qos_profile_sensor_data)
    node.create_subscription(String,'image_source',lambda m:info.append(m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    exe=Path(get_package_prefix('episode_vision'))/'lib/episode_vision/live_camera_publisher'
    log=(tmp_path/'clock.log').open('w')
    child=subprocess.Popen([str(exe),'--ros-args','-r','__ns:='+namespace,
        '-p','bridge_port:='+str(peer.server_address[1])],stdout=log,stderr=subprocess.STDOUT)
    def pump(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
    def wait(test):
        end=time.monotonic()+5
        while time.monotonic()<end:
            if test():return
            assert child.poll() is None
            pump(.04)
        raise AssertionError(info[-3:])
    try:
        wait(lambda: node.count_publishers('camera/color/image_raw') > 0)
        pump(.3)
        peer.enabled=True
        wait(lambda: bool(images))
        message=images[-1];stamp=message.header.stamp.sec+message.header.stamp.nanosec/1e9
        assert -.1<time.time()-stamp<.6
        wait(lambda: any('wsl_mapped_windows_host_read_completion_time' in text for text in info))
        pump(.3);count=len(images);pump(.4);assert len(images)==count  #同序号不因重新映射而重发。
        peer.sequence+=1;peer.age=2.
        wait(lambda: any('source older than 500ms' in text for text in info))
        pump(.2);assert len(images)==count
        info.clear();peer.sequence+=1;peer.age=.03;peer.delay=.25
        wait(lambda:any('clock mapping uncertain' in text for text in info))
        assert len(images)==count
        peer.sequence+=1;peer.delay=0.
        wait(lambda:len(images)>count)
    finally:
        child.send_signal(signal.SIGINT);child.wait(timeout=5);log.close()
        node.destroy_node();rclpy.shutdown();peer.shutdown();peer.server_close();worker.join(timeout=2)
