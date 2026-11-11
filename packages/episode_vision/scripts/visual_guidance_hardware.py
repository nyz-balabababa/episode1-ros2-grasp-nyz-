#!/usr/bin/env python3
"""YOLO → 标定几何 → SDK 笛卡尔 Action。显式请求冻结目标，不依赖教学机器人模型。"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rcl_interfaces.msg import ParameterDescriptor
from episode_interfaces.msg import Detection2DArray, RobotToolState
from episode_interfaces.action import MoveCartesian
from episode_interfaces.srv import SetGripper
from episode_sdk import fill_pose, rigid
from hardware_geometry import HardwareGeometry


class Guidance(Node):
    def __init__(self, **kwargs):
        super().__init__('visual_guidance', **kwargs)
        fixed = ParameterDescriptor(read_only=True)
        def param(k, v):
            return self.declare_parameter(k, v, fixed).value

        self.geometry = HardwareGeometry(str(param('geometry_file', '')))
        self.ratio = float(param('speed_ratio', .02))
        self.max_age = float(param('max_detection_age_s', 1.5))
        self.confidence = float(param('confidence', .5))
        self.required = int(param('stable_samples', 3))

        if not 0 < self.ratio <= .2 or not .1 <= self.max_age <= 5 or not 1 <= self.required <= 30 or not 0 < self.confidence <= 1:
            raise ValueError('invalid guidance limits')

        self.target = None
        self.anchor = None
        self.count = 0
        self.last_stamp = 0
        self.robot = None
        self.robot_received = 0.
        self.busy = False
        self.cancel_requested = False
        self.goal_handle = None
        self.waiting = None

        self.status = self.create_publisher(String, 'guidance/status', 10)
        #PoseStamped：算出基座坐标系里的三维位置
        self.pose_pub = self.create_publisher(PoseStamped, 'guidance/target_pose', 10)
        self.commanded = self.create_publisher(PoseStamped, 'guidance/commanded_pose', 10)

        #Detection2DArray：描述一帧图像里检测到了什么：类别、置信度、框的边界、框中心
        self.create_subscription(Detection2DArray, 'detections', self.detect, 1)
        #RobotToolState：记录机械臂当前读回的末端位姿和关节位置
        self.create_subscription(RobotToolState, 'robot/tool_state', self.robot_callback, 10)

        self.move_client = ActionClient(self, MoveCartesian, 'robot/move_cartesian')
        self.gripper = self.create_client(SetGripper, 'robot/set_gripper')

        self.create_service(Trigger, 'guidance/move_to_target', lambda q, r: self.start(r, False))
        self.create_service(Trigger, 'guidance/grasp', lambda q, r: self.start(r, True))
        self.create_service(Trigger, 'guidance/cancel', self.cancel)

        self.create_timer(.05, self.tick)
        self.report('WAITING', 'real SDK route; no automatic motion')
    #
    def report(self, state, detail):
        self.status.publish(String(data='GUIDANCE; status=' + state + '; ' + detail))

    def fresh_stamp(self, stamp, age=None):
        age = self.max_age if age is None else age
        delta = (self.get_clock().now().nanoseconds - (stamp.sec * 10**9 + stamp.nanosec)) / 1e9
        return -.5 <= delta <= age

    #检查坐标系和末端位姿是否合法，然后保存最新机器人状态及接收时间，供 start() 启动任务时使用
    def robot_callback(self, message):
        if (message.header.frame_id != self.geometry.data['base_frame_id'] or
                message.tool_frame_id != self.geometry.data['sdk_tool_frame_id']):
            self.robot = None
            return
        try:
            rigid(np.asarray(message.base_tool).reshape(4, 4))
            self.robot, self.robot_received = message, time.monotonic()
        except ValueError:
            self.robot = None

    def detect(self, message):
        try:
            stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
            if (not message.valid or not self.fresh_stamp(message.header.stamp) or stamp <= self.last_stamp or
                    message.header.frame_id != self.geometry.data['camera_frame_id'] or
                    (message.image_width, message.image_height) != (self.geometry.width, self.geometry.height)):
                raise ValueError('invalid, stale or repeated detection source')
            self.last_stamp = stamp
            #创建一个空列表，绑定到变量 candidates
            candidates = []
            #筛选符合的message.detections放入candidates列表里
            for d in message.detections:
                values = [d.confidence, d.xmin, d.ymin, d.xmax, d.ymax, d.center_u, d.center_v]
                if (d.class_id == 67 and np.isfinite(values).all() and self.confidence <= d.confidence <= 1 and
                        0 <= d.xmin < d.xmax <= message.image_width and 0 <= d.ymin < d.ymax <= message.image_height and
                        abs(d.center_u - (d.xmin + d.xmax) / 2) <= 1 and abs(d.center_v - (d.ymin + d.ymax) / 2) <= 1):
                    candidates.append(d)
            if not candidates:
                raise ValueError('no valid phone target')
            #选择置信度最高的检测框
            d = max(candidates, key=lambda item: item.confidence)
            #把框中心像素转换成三维目标位姿，target：NumPy 4×4 位姿矩阵：目标位置和工具朝向
            target = self.geometry.target(d.center_u, d.center_v)
            #判断这次目标是否延续了之前的稳定位置
            stable = self.anchor is not None and self.target is not None and time.monotonic() - self.target[3] <= self.max_age and np.linalg.norm(target[:3, 3] - self.anchor) <= .005
            #累计稳定次数，必要时重新设置参考位置
            self.count = self.count + 1 if stable else 1
            if not stable:
                self.anchor = target[:3, 3].copy()

            #更新候选目标，并发布位姿
            #self.target：四项元组：中心像素、图像时间戳、本次更新时间
            self.target = (d.center_u, d.center_v, message.header.stamp, time.monotonic())
            self.pose_pub.publish(self.pose(target, message.header.stamp))

            if not self.busy:
                state = 'TARGET_READY' if self.count >= self.required else 'STABILIZING'
                suffix = '' if self.geometry.extrinsics_verified else '; extrinsics placeholder: preview only'
                self.report(state, 'pixel ray intersected measured object plane' + suffix)
        except Exception as error:
            self.target, self.anchor, self.count = None, None, 0
            if not self.busy:
                self.report('TARGET_INVALID', str(error))

    def pose(self, t, stamp=None):
        p = PoseStamped()
        p.header.frame_id = self.geometry.data['base_frame_id']
        p.header.stamp = self.get_clock().now().to_msg() if stamp is None else stamp
        fill_pose(p.pose, t)
        return p
    #收到移动或抓取请求后，检查执行条件，固定本次目标，生成动作步骤，然后启动执行。
    def start(self, response, grasp):
        try:
            if self.busy or self.target is None or self.count < self.required or not self.fresh_stamp(self.target[2]) or time.monotonic() - self.target[3] > self.max_age:
                raise ValueError('busy or no fresh stable target')
            #检查几何配置和机器人状态
            self.geometry.require_geometry(for_motion=True)
            #检查之前 robot_callback() 保存的机器人状态
            if self.robot is None or not self.robot.convention_verified or not self.fresh_stamp(self.robot.header.stamp, 1.) or time.monotonic() - self.robot_received > 1.:
                raise ValueError('real SDK pose unavailable/unverified/stale')
            #确认运动 Action 服务端可用；如果要抓取，还要求夹爪服务可用
            if not self.move_client.server_is_ready() or (grasp and not self.gripper.service_is_ready()):
                raise ValueError('SDK Action/gripper unavailable')
            #根据候选像素，计算本次动作的三个位姿
            u, v, stamp, _ = self.target
            g = self.geometry.data
            self.sdk_tcp = rigid(g['T_sdk_tcp'])

            #这三个变量都是 4×4 目标位姿矩阵
            #接近位姿，在目标平面上方
            approach = self.geometry.target(u, v, g['approach_height_m'])
            #抓取位姿，位于配置的目标平面上
            contact = self.geometry.target(u, v)
            #抬起位姿，在目标平面上方
            lift = self.geometry.target(u, v, g['lift_height_m'])
            #生成动作步骤列表，默认只执行一个动作：移动到接近位姿。
            self.steps = [('move', approach)]

            if grasp:
                self.steps = [('gripper', 1.), ('move', approach), ('move', contact),
                              ('gripper', 0.), ('move', lift)]
            self.busy, self.cancel_requested, self.goal_handle, self.waiting = True, False, None, None
            self.step_index = 0
            self.advance()
            response.success = True
            response.message = 'frozen target submitted; observe guidance/status for completion'
        except Exception as error:
            response.success, response.message = False, str(error)
        return response

    def advance(self):
        if self.cancel_requested:
            self.finish('CANCELED', 'remaining stages discarded')
            return
        if self.step_index == len(self.steps):
            self.finish('COMPLETED', 'sequence acknowledged; object retention requires external confirmation')
            return
        kind, value = self.steps[self.step_index]
        self.step_deadline = time.monotonic() + (35 if kind == 'move' else 8)
        self.report('EXECUTING', 'stage=' + str(self.step_index + 1) + '/' + str(len(self.steps)) + '; ' + kind)
        if kind == 'gripper':
            self.waiting = self.gripper.call_async(SetGripper.Request(opening=value))
            self.waiting.add_done_callback(self.gripper_done)
        else:
            goal = MoveCartesian.Goal()
            # SDK 反馈末端到实际夹持 TCP 的固定变换，必须在一个明确位置补偿。
            goal.target = self.pose(value @ np.linalg.inv(self.sdk_tcp))
            goal.speed_ratio, goal.timeout_s = self.ratio, 30.
            self.commanded.publish(self.pose(value))
            self.waiting = self.move_client.send_goal_async(goal)
            self.waiting.add_done_callback(self.accepted)

    def accepted(self, future):
        try:
            self.goal_handle = future.result()
            if not self.goal_handle.accepted:
                self.finish('REJECTED', 'SDK rejected target; no retry')
                return
            self.waiting = self.goal_handle.get_result_async()
            self.waiting.add_done_callback(self.moved)
            if self.cancel_requested:
                self.goal_handle.cancel_goal_async()
        except Exception as error:
            self.finish('FAILED', str(error))

    def moved(self, future):
        self.goal_handle = None
        try:
            result = future.result()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                self.finish('CANCELED' if result.status == GoalStatus.STATUS_CANCELED else 'FAILED', result.result.message)
                return
            self.step_index += 1
            self.advance()
        except Exception as error:
            self.finish('FAILED', str(error))

    def gripper_done(self, future):
        try:
            result = future.result()
            if not result.success:
                raise RuntimeError(result.message)
            self.step_index += 1
            self.advance()
        except Exception as error:
            self.finish('FAILED', str(error))

    def finish(self, state, detail):
        self.busy = False
        self.waiting = None
        self.report(state, detail)

    def cancel(self, request, response):
        self.cancel_requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        response.success = self.busy
        response.message = 'cancel requested; wait for active operation terminal response'
        return response

    def tick(self):
        if self.busy and time.monotonic() > self.step_deadline and not self.cancel_requested:
            self.cancel_requested = True
            if self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()
            self.report('TIMEOUT_PENDING', 'cancel requested; not declaring physical completion')
        if self.target is not None and not self.fresh_stamp(self.target[2]):
            self.target, self.count = None, 0
            if not self.busy:
                self.report('TARGET_STALE', 'waiting for a new source image')

    def destroy_node(self):
        if self.busy and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        self.move_client.destroy()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = Guidance()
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
