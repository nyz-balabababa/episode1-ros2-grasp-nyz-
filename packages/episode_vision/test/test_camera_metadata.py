"""CameraInfo 与原始图像的尺寸、坐标系和源时间保持对应。"""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).parents[1]/'scripts'))
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from camera_info_publisher import CameraMetadata


def test_camera_info_uses_measured_intrinsics_and_source_header():
    rclpy.init()
    path=Path(__file__).parents[1]/'config/visual_guidance_hardware.json'
    metadata=CameraMetadata(namespace='camera_metadata_test',parameter_overrides=[Parameter('geometry_file',value=str(path))])
    node=Node('metadata_observer',namespace='camera_metadata_test')
    executor=SingleThreadedExecutor();executor.add_node(metadata);executor.add_node(node)
    messages=[]
    pub=node.create_publisher(Image,'camera/color/image_raw',qos_profile_sensor_data)
    sub=node.create_subscription(CameraInfo,'camera/color/camera_info',messages.append,qos_profile_sensor_data)
    try:
        end=time.monotonic()+5
        while time.monotonic()<end and not (pub.get_subscription_count() and node.count_publishers('camera/color/camera_info')):
            executor.spin_once(timeout_sec=.01)
        image=Image();image.width=640;image.height=480;image.header.frame_id='camera_color_optical_frame'
        image.header.stamp=node.get_clock().now().to_msg()
        while not messages and time.monotonic()<end:
            pub.publish(image);executor.spin_once(timeout_sec=.02)
        assert messages
        info=messages[-1]
        assert info.header==image.header and info.width==640 and info.height==480
        assert info.k[0]==570.9020773924198 and len(info.d)==5
        count=len(messages)
        for _ in range(10):executor.spin_once(timeout_sec=.01)
        count=len(messages)
        image.width=320
        pub.publish(image)
        for _ in range(10):executor.spin_once(timeout_sec=.01)
        assert len(messages)==count
    finally:
        executor.remove_node(metadata);executor.remove_node(node)
        metadata.destroy_node();node.destroy_node();executor.shutdown();rclpy.shutdown()
