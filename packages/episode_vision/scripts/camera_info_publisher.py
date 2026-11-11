#!/usr/bin/env python3
"""根据实际内参为每张原始图像发布同时间戳 CameraInfo，不改变原图像素。"""
import json
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy


class CameraMetadata(Node):
    def __init__(self, **kwargs):
        super().__init__('calibrated_camera_info', **kwargs)
        intrinsic_file = self.declare_parameter('intrinsics_file', '').value
        geometry_file = self.declare_parameter('geometry_file', '').value
        if not intrinsic_file:
            config_path = Path(geometry_file)
            intrinsic_file = config_path.parent / json.loads(config_path.read_text())['intrinsics_file']
        #把内参标定的 JSON 文件读进来，转成 Python 字典，存到 self.calibration
        self.calibration = json.loads(Path(intrinsic_file).read_text())
        c = self.calibration

        if c.get('schema') != 'episode_intrinsics_candidate_v1' or c.get('distortion_model') != 'plumb_bob':
            raise ValueError('expected actual plumb_bob intrinsic result')
        #得到内参标定计算出来的K和D
        self.k = np.asarray(c['camera_matrix'], float)
        self.d = np.asarray(c['distortion'], float).reshape(-1)

        if self.k.shape != (3,3) or self.d.size != 5 or not np.isfinite(self.k).all() or not np.isfinite(self.d).all() or self.k[0,0]<=0 or self.k[1,1]<=0:
            raise ValueError('invalid K/D')

        self.pub = self.create_publisher(CameraInfo, 'camera/color/camera_info', qos_profile_sensor_data)
        self.status = self.create_publisher(String, 'camera/calibration_status',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status.publish(String(data='source=measured_intrinsics; physical_validated=' + str(c.get('physical_validated') is True)))
        self.create_subscription(Image,self.declare_parameter('image_topic','camera/color/image_raw').value,self.image,qos_profile_sensor_data)

    '''
    收到原始图像
        ↓
    检查尺寸、坐标系和时间
        ↓
    把已有的 K、D 等参数填进 CameraInfo
        ↓
    带上这张图像的时间戳并发布
    '''
    def image(self, image):
        c = self.calibration
        age = (self.get_clock().now().nanoseconds - (image.header.stamp.sec*10**9+image.header.stamp.nanosec))/1e9
        if (image.width,image.height,image.header.frame_id)!=(c['width'],c['height'],c['frame_id']) or not -.5<=age<=1.5:
            return
        m=CameraInfo();m.header=image.header;m.width=image.width;m.height=image.height
        m.distortion_model='plumb_bob';m.d=self.d.tolist();m.k=self.k.reshape(-1).tolist()
        m.r=np.eye(3).reshape(-1).tolist();m.p=np.column_stack((self.k,np.zeros(3))).reshape(-1).tolist()
        self.pub.publish(m)


def main():
    rclpy.init();node=None
    try:node=CameraMetadata();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
