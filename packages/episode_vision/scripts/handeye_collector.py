#!/usr/bin/env python3
"""小板角点 + 真实 SDK 位姿配对。用户手动摆姿态，服务每次保存一组，绝不自动移动机器人。"""
from collections import deque
import json
from pathlib import Path
import shutil
import time
import cv2
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger
from std_msgs.msg import String
from cv_bridge import CvBridge
from episode_interfaces.msg import RobotToolState
from calibration_tools import load_board, board_pose, save_json
from handeye_pairing import pair_observation


class HandeyeCollector(Node):
    def __init__(self):
        super().__init__('handeye_collector')
        fixed = ParameterDescriptor(read_only=True)
        def param(k, default):
            return self.declare_parameter(k, default, fixed).value
        self.board = load_board(str(param('board_file', '')))
        self.calibration = json.loads(Path(str(param('intrinsics_file', ''))).read_text())
        output = str(param('output_dir', ''))
        if not output:
            raise ValueError('set an explicit handeye output directory')
        self.output = Path(output).expanduser().absolute()
        self.measured = float(param('measured_square_m', 0.))
        if not .8 * self.board['nominal_square_m'] <= self.measured <= 1.2 * self.board['nominal_square_m']:
            raise ValueError('enter actual measured small-board square size')
        self.base = str(param('base_frame_id', 'episode_base'))
        self.tool = str(param('sdk_tool_frame_id', 'episode_sdk_tool'))
        self.states = deque(maxlen=100)
        self.images = deque(maxlen=20)
        self.saved = set()
        self.bridge = CvBridge()
        self.status = self.create_publisher(String, 'handeye/status', 10)
        from rclpy.qos import qos_profile_sensor_data
        self.create_subscription(Image, 'camera/color/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(RobotToolState, 'robot/tool_state', self.state, 50)
        self.create_service(Trigger, 'handeye/save_training_sample', lambda q, r: self.save('training', r))
        self.create_service(Trigger, 'handeye/save_validation_sample', lambda q, r: self.save('validation', r))

    def image(self, message):
        self.images.append(message)

    def state(self, message):
        if message.header.frame_id == self.base and message.tool_frame_id == self.tool:
            self.states.append({'request_start_ns': int(message.request_start_ns),
                                'request_end_ns': int(message.request_end_ns),
                                'T_base_tool': list(message.base_tool),
                                'convention_verified': message.convention_verified})

    def save(self, role, response):
        folder = None
        created = False
        try:
            # 状态矩阵展开形式来自 ROS fixed array，显式还原后进入共同校验。
            states = [dict(s, T_base_tool=[s['T_base_tool'][i:i+4] for i in range(0, 16, 4)]) for s in self.states]
            selection = None
            for image in reversed(self.images):
                stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                if stamp in self.saved or not 0 <= age <= 1:
                    continue
                try:
                    pair = pair_observation(stamp, states)
                    selection = image, stamp, pair
                    break
                except ValueError:
                    continue
            if selection is None:
                raise ValueError('no fresh, unsaved image bracketed by verified stationary SDK poses')
            image, stamp, pair = selection
            raw = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
            board = cv2.aruco.CharucoBoard_create(self.board['squares_x'], self.board['squares_y'], self.measured,
                self.board['nominal_marker_m'] * self.measured / self.board['nominal_square_m'],
                cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50))
            markers, ids, _ = cv2.aruco.detectMarkers(raw, board.dictionary)
            if ids is None:
                raise ValueError('small board not detected')
            _, corners, corner_ids = cv2.aruco.interpolateCornersCharuco(markers, ids, raw, board)
            if corner_ids is None:
                raise ValueError('no ChArUco corners')
            observation = {'schema': 'episode_board_observation_v1', 'board_id': self.board['board_id'],
                'sample_role': role, 'frame_id': image.header.frame_id, 'width': image.width, 'height': image.height,
                'stamp_sec': image.header.stamp.sec, 'stamp_nanosec': image.header.stamp.nanosec,
                'measured_square_m': self.measured, 'robot_pose_available': True,
                'corners': [{'id': int(i), 'u': float(p[0]), 'v': float(p[1])}
                            for i, p in zip(corner_ids.reshape(-1), corners.reshape(-1, 2))]}
            pose = board_pose(observation, self.board, self.calibration)
            pair.update(sample_id=str(stamp), board_id=self.board['board_id'], camera_frame_id=image.header.frame_id,
                        base_frame_id=self.base, tool_frame_id=self.tool, T_camera_board=pose['T_camera_board'],
                        pose_source_verified=True, origin='hardware_get_T_stationary_capture',
                        reprojection_rmse_px=pose['reprojection_rmse_px'])
            folder = self.output / role / ('sample_' + str(stamp))
            folder.mkdir(parents=True, exist_ok=False)
            created = True
            if not cv2.imwrite(str(folder / 'raw.png'), raw):
                raise OSError('raw image write failed')
            save_json(folder / 'observation.json', observation)
            save_json(folder / 'pair.json', pair)
            self.saved.add(stamp)
            response.success, response.message = True, str(folder)
        except Exception as error:
            if created and folder is not None and not (folder / 'pair.json').exists():
                shutil.rmtree(folder)
            response.success, response.message = False, str(error)
        self.status.publish(String(data=response.message))
        return response


def main():
    rclpy.init(); node = None
    try:
        node = HandeyeCollector(); rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
