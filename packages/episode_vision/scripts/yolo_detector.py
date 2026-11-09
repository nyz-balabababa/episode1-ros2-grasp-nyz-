#!/usr/bin/env python3
"""D09：ROS Image → YOLO11 二维检测与带框图像；不计算三维、不发机械臂命令。"""
from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from pathlib import Path
import math
import time

import cv2
import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import String
from episode_interfaces.msg import Detection2D, Detection2DArray

#创建 ROS 2 节点，订阅原始图像；
#后台执行 YOLO 推理；发布检测框数据、画框图像和检测状态。当前没有把检测框转换成机械臂运动目标。

def normalized_boxes(result, width, height):
    """Ultralytics xyxy 已还原到输入图像像素；裁剪边界并过滤无效值，不再手动反算 letterbox。"""
    output = []
    if result.boxes is None:
        return output
    rows = result.boxes.data.cpu().numpy()
    for row in rows:
        if len(row) != 6 or not np.isfinite(row).all():
            continue
        x1, y1, x2, y2, confidence, class_number = map(float, row)
        x1, x2 = max(0., min(float(width), x1)), max(0., min(float(width), x2))
        y1, y2 = max(0., min(float(height), y1)), max(0., min(float(height), y2))
        if x2 <= x1 or y2 <= y1 or not 0 <= confidence <= 1 or class_number < 0 or not class_number.is_integer():
            continue
        class_id = int(class_number)
        name = result.names.get(class_id, str(class_id))
        output.append((class_id, name, confidence, x1, y1, x2, y2))
    return output


class YoloDetector(Node):
    #启动时读取模型和固定参数；默认禁止自动下载，权重必须已在本机存在。
    def __init__(self):
        super().__init__('yolo_detector')
        fixed = ParameterDescriptor(read_only=True)
        def param(name, default):
            return self.declare_parameter(name, default, fixed).value
        weight = Path(param('weights', '/home/nayra/ros2_ws/models/yolo11s.pt')).expanduser()
        self.device = str(param('device', 'auto'))
        self.confidence = float(param('confidence', .35))
        self.iou = float(param('iou', .45))
        self.imgsz = int(param('imgsz', 640))
        self.classes = list(param('class_ids', [67]))
        if param('all_classes', False):
            self.classes = []
        self.max_age = float(param('max_frame_age_s', 1.5))
        self.enforce_source_stamp = bool(param('enforce_source_stamp', True))
        input_topic = str(param('image_topic', 'camera/color/image_raw'))
        if not weight.is_file() or weight.suffix != '.pt':
            raise ValueError('weights must be an existing local .pt file; automatic download disabled')
        if not (0 < self.confidence <= 1 and 0 < self.iou <= 1 and
                32 <= self.imgsz <= 1920 and self.imgsz % 32 == 0 and
                math.isfinite(self.max_age) and .1 <= self.max_age <= 10 and
                input_topic and all(type(x) is int and 0 <= x < 80 for x in self.classes)):
            raise ValueError('invalid YOLO detection configuration')
        import torch
        from ultralytics import YOLO
        if self.device == 'auto':
            self.device = '0' if torch.cuda.is_available() else 'cpu'
        if self.device != 'cpu' and (self.device != '0' or not torch.cuda.is_available()):
            raise ValueError('device must be cpu, auto or available CUDA device 0')
        self.model = YOLO(str(weight.resolve()), task='detect')
        if self.model.names.get(67) != 'cell phone':
            raise ValueError('expected COCO detection weights with class 67=cell phone')
        self.bridge = CvBridge()
        #线程池初始化
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='yolo')
        self.pending = None
        self.latest = None
        self.received = 0.
        self.serial = 0
        self.submitted = 0
        self.last_published = 0
        self.state = ''
        self.output = self.create_publisher(Detection2DArray, 'detections', 10)
        self.annotated = self.create_publisher(Image, 'detections/image',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.info = self.create_publisher(String, 'detection_status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        #主线程回调只替换最新输入；推理在一个 worker 中运行，不排入无限帧队列。
        self.subscription = self.create_subscription(Image, input_topic, self.image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.timer = self.create_timer(.02, self.timer_callback)
        self.publish_status('WAITING', 'model loaded; waiting for image')
        self.get_logger().info('YOLO11 local weights=' + str(weight) + '; device=' + self.device +
                               '; classes=' + str(self.classes) + '; pixel detections only')

    #ROS 图像消息触发；只保存新帧和单调时钟接收时间，不在订阅回调中等待 GPU。
    def image_callback(self, message):
        if not message.width or not message.height or not message.header.frame_id:
            self.latest = None
            self.invalidate('ERROR', 'invalid input image metadata')
            return
        source_age = (self.get_clock().now().nanoseconds -
                      (message.header.stamp.sec * 10**9 + message.header.stamp.nanosec)) / 1e9
        if self.enforce_source_stamp and (source_age > self.max_age or source_age < -.5):
            self.latest = None
            self.invalidate('STALE', 'source timestamp too old or incompatible with node clock')
            return
        self.serial += 1
        self.latest = (self.serial, time.monotonic(), message)
        self.received = self.latest[1]

    #后台推理：不调用 ROS publish；保留原始尺寸，禁止 save/show/日志图片目录。
    def infer(self, item):
        serial, received, message = item
        pixels = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        start = time.monotonic()
        result = self.model.predict(source=pixels, device=self.device, imgsz=self.imgsz,
            conf=self.confidence, iou=self.iou, classes=self.classes or None,
            verbose=False, save=False, show=False)[0]
        elapsed = (time.monotonic() - start) * 1000
        boxes = normalized_boxes(result, message.width, message.height)
        canvas = pixels.copy()
        for _, name, score, x1, y1, x2, y2 in boxes:
            cv2.rectangle(canvas, (round(x1), round(y1)), (round(x2), round(y2)), (0, 255, 0), 2)
            cv2.putText(canvas, name + ' ' + format(score, '.2f'),
                (round(x1), max(16, round(y1) - 5)), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
        return serial, received, message, boxes, canvas, elapsed

    #状态单独保留最近一条；空检测与输入过期/推理失败明确区分。
    def publish_status(self, state, detail):
        self.state = state
        self.info.publish(String(data='YOLO; status=' + state + '; device=' + self.device + '; ' + detail))

    def invalidate(self, state, detail):
        array = Detection2DArray(valid=False, status=state + ': ' + detail)
        if self.latest:
            message = self.latest[2]
            array.header = deepcopy(message.header)
            array.image_width, array.image_height = message.width, message.height
        self.output.publish(array)
        self.publish_status(state, detail)

    #定时器收取后台结果 → 校验时效 → 发检测消息/带框图 → 再提交最新尚未处理帧。
    def timer_callback(self):
        now = time.monotonic()
        if self.pending is not None and self.pending.done():
            future, self.pending = self.pending, None
            try:
                serial, received, source, boxes, canvas, elapsed = future.result()
                source_age = (self.get_clock().now().nanoseconds -
                    (source.header.stamp.sec * 10**9 + source.header.stamp.nanosec)) / 1e9
                if self.latest is None or now - received > self.max_age or (
                        self.enforce_source_stamp and (source_age > self.max_age or source_age < -.5)):
                    self.invalidate('STALE', 'inference result too old; discarded')
                else:
                    array = Detection2DArray(header=deepcopy(source.header),
                        image_width=source.width, image_height=source.height,
                        valid=True, status='OK', inference_ms=elapsed)
                    for class_id, name, score, x1, y1, x2, y2 in boxes:
                        array.detections.append(Detection2D(class_id=class_id, class_name=name,
                            confidence=score, xmin=x1, ymin=y1, xmax=x2, ymax=y2,
                            center_u=(x1 + x2) / 2, center_v=(y1 + y2) / 2))
                    annotated = self.bridge.cv2_to_imgmsg(canvas, encoding='bgr8')
                    annotated.header = deepcopy(source.header)
                    self.output.publish(array)
                    self.annotated.publish(annotated)
                    self.last_published = serial
                    self.publish_status('READY', 'targets=' + str(len(boxes)))
            except Exception as error:
                self.invalidate('ERROR', str(error))
                self.get_logger().error('YOLO inference failed: ' + str(error))
        if self.latest and now - self.received > self.max_age:
            if self.state != 'STALE':
                self.invalidate('STALE', 'input stream stopped; no old boxes reused')
            return
        if self.latest and self.pending is None and self.serial > self.submitted:
            self.submitted = self.serial
            self.pending = self.pool.submit(self.infer, self.latest)

    #退出先等待当前推理结束；没有相机、运动 Action 或 SDK 停止请求。
    def destroy_node(self):
        self.pool.shutdown(wait=True, cancel_futures=True)
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = YoloDetector()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
