#!/usr/bin/env python3
"""真实厂家笛卡尔控制：异步 get_T 读回、MoveCartesian、夹爪、停止与故障锁。
不使用教学 URDF；move_xyz_rotation 的实际 IK 由厂家上位机完成。默认只读。
"""
from concurrent.futures import ThreadPoolExecutor
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.task import Future
from rclpy.callback_groups import ReentrantCallbackGroup
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String
from std_srvs.srv import SetBool
from geometry_msgs.msg import PoseStamped
from episode_interfaces.action import MoveCartesian
from episode_interfaces.msg import RobotToolState
from episode_interfaces.srv import SetGripper
from episode_sdk import EpisodeSDK, pose_matrix, fill_pose, rigid, pose_error


class SdkRobot(Node):
    def __init__(self, **kwargs):
        super().__init__('sdk_robot', **kwargs)
        fixed = ParameterDescriptor(read_only=True)
        def param(k, v):
            descriptor = ParameterDescriptor(read_only=True, dynamic_typing=True) if v == [] else fixed
            value = self.declare_parameter(k, v, descriptor).value
            return [] if v == [] and value is None else value

        self.sdk = EpisodeSDK(str(param('sdk_ip', '127.0.0.1')), int(param('sdk_port', 12349)),
                              float(param('sdk_timeout_s', .75)), str(param('sdk_translation_unit', 'mm')),
                              str(param('sdk_rotation_order', 'xyz')))
        self.enabled = bool(param('enable_commands', False))
        self.confirmed = bool(param('pose_convention_verified', False))
        self.base = str(param('base_frame_id', 'episode_base'))
        self.tool = str(param('sdk_tool_frame_id', 'episode_sdk_tool'))
        self.max_ratio = float(param('max_speed_ratio', .05))
        self.max_step = float(param('max_translation_step_m', .1))
        self.max_rotation = float(param('max_rotation_step_rad', .35))
        self.age = float(param('state_timeout_s', 1.))
        self.ptol, self.rtol = .003, .03
        self.lo = np.array(param('workspace_min_m', []), float)
        self.hi = np.array(param('workspace_max_m', []), float)
        self.gripper_mode = str(param('gripper_mode', 'unconfigured'))
        self.closed = int(param('gripper_closed_deg', -1))
        self.opened = int(param('gripper_open_deg', -1))
        if not (0 < self.max_ratio <= .2 and .01 <= self.max_step <= .5 and
                0 < self.max_rotation <= np.pi and .1 <= self.age <= 5):
            raise ValueError('invalid SDK operating limits')
        self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='sdk')
        self.read = self.command = None
        self.sample = None
        self.received = 0.
        self.version = 0
        self.next_read = 0.
        self.reserved = False
        self.active = None
        self.completion = None
        self.fault = False
        self.stop_requested = False
        self.stopping = False
        self.command_ack = False
        self.settle_until = 0.
        self.count = 0
        self.observed = 0
        self.previous = None
        self.pose_consistency_checked = False
        self.gripper_completion = None

        self.state_pub = self.create_publisher(RobotToolState, 'robot/tool_state', 10)
        self.status = self.create_publisher(String, 'robot/status', 10)
        #创建callbacks对象：用于控制这些回调的调度规则，允许回调重入、并发调度
        self.callbacks = ReentrantCallbackGroup()

        #callback_group=self.callbacks：运动 Action 和夹爪服务放入回调组
        self.server = ActionServer(self, MoveCartesian, 'robot/move_cartesian', self.execute,
                                   goal_callback=self.goal, cancel_callback=self.cancel,
                                   callback_group=self.callbacks)
        self.create_service(SetGripper, 'robot/set_gripper', self.gripper, callback_group=self.callbacks)

        self.create_service(SetBool, 'robot/acknowledge_recovery', self.recover)
        self.create_timer(.02, self.tick)

    def report(self, text):
        self.status.publish(String(data='SDK_HARDWARE; ' + text))

    def fresh(self):
        return (self.sample is not None and time.monotonic() - self.received < self.age and
                0 <= (time.time_ns()-self.sample['request_end_ns'])/1e9 < self.age)

    def require_idle(self):
        if (not self.enabled or not self.confirmed or self.fault or self.reserved or
                self.command is not None or not self.fresh()):
            raise ValueError('SDK disabled/unverified/faulted/busy or state stale')

    #用来检查目标位姿是否满足当前配置的运动限制
    def validate_target(self, target):
        rigid(target)
        if (self.lo.shape != (3,) or self.hi.shape != (3,) or
                not np.isfinite([self.lo, self.hi]).all() or np.any(self.lo >= self.hi)):
            raise ValueError('configure measured workspace before writing')
        p = target[:3, 3]
        if np.any(p < self.lo) or np.any(p > self.hi):
            raise ValueError('SDK target outside workspace')
        dp, dr = pose_error(self.sample['T_base_tool'], target)
        if dp > self.max_step or dr > self.max_rotation:
            raise ValueError('target exceeds configured single-step displacement')

    def goal(self, request):
        try:
            self.require_idle()
            if (request.target.header.frame_id != self.base or not np.isfinite(request.speed_ratio) or
                    not 0 < request.speed_ratio <= self.max_ratio or not np.isfinite(request.timeout_s) or
                    not 1 <= request.timeout_s <= 120):
                raise ValueError('invalid Cartesian goal')

            self.validate_target(pose_matrix(request.target.pose))
            self.reserved = True
            self.deadline = time.monotonic() + request.timeout_s
            return GoalResponse.ACCEPT
        except Exception as error:
            self.report('REJECTED; ' + str(error))
            return GoalResponse.REJECT

    def cancel(self, handle):
        return CancelResponse.ACCEPT if handle == self.active else CancelResponse.REJECT

    async def execute(self, handle):
        self.active = handle
        #创建一个空的“结果盒子”
        self.completion = Future()
        self.target = pose_matrix(handle.request.target.pose)
        self.deadline = time.monotonic() + handle.request.timeout_s
        self.command_ack = self.stop_requested = self.stopping = False
        self.count = 0
        try:
            self.validate_target(self.target)
            #后台线程调用move_pose函数，返回的future对象赋值给self.command
            self.command = self.pool.submit(self.sdk.move_pose, self.target.copy(), handle.request.speed_ratio)
            #先挂起这个协程，等盒子里有结果，再把结果返回给 Action 客户端
            return await self.completion
        except Exception as error:
            self.request_stop(str(error))
            return await self.completion

    def request_stop(self, reason):
        self.fault = True
        self.stop_requested = True
        self.reason = reason

    def stamped_pose(self, t):
        result = PoseStamped()
        result.header.frame_id = self.base
        if self.sample is not None:
            mid = (self.sample['request_start_ns'] + self.sample['request_end_ns']) // 2
            result.header.stamp.sec, result.header.stamp.nanosec = divmod(mid,10**9)
        fill_pose(result.pose, t)
        return result

    def finish(self, success=False, canceled=False, detail=''):
        if self.active is not None:
            result = MoveCartesian.Result()
            if self.sample is not None:
                result.final_pose = self.stamped_pose(self.sample['T_base_tool'])
            result.message = detail
            if success:
                self.active.succeed()
            elif canceled:
                self.active.canceled()
            else:
                self.active.abort()
            self.completion.set_result(result)
        if self.gripper_completion is not None:
            self.gripper_completion.set_result((success, detail))
            self.gripper_completion = None
        self.active = None
        self.reserved = False
        self.stop_requested = self.stopping = False
        self.report(('SUCCEEDED; ' if success else 'STOPPED_OR_FAILED; ') + detail)

    async def gripper(self, request, response):
        response.current_opening_valid = False
        response.current_opening = float('nan')
        try:
            self.require_idle()
            self.reserved = True
            self.gripper_completion = Future()
            self.deadline = time.monotonic() + 5.
            self.command_ack = False
            self.command = self.pool.submit(self.sdk.gripper, request.opening,
                                            self.gripper_mode, self.closed, self.opened)
            response.success, response.message = await self.gripper_completion
            response.commanded_opening = request.opening
        except Exception as error:
            self.reserved = False
            response.success = False
            response.message = str(error)
        return response

    def recover(self, request, response):
        response.success = bool(request.data and not self.reserved and self.command is None and self.fresh())
        if response.success:
            self.fault = False
        response.message = 'local acknowledgement only; no emergency reset or motion sent'
        return response

    def read_state(self):
        result = self.sdk.read_sample()
        result['joint_positions'] = self.sdk.get_motor_angles().tolist()
        if not self.pose_consistency_checked:
            # get_pose 真正接入并与 get_T 比较，检查欧拉角约定；不是生成模拟反馈。
            from scipy.spatial.transform import Rotation
            p = self.sdk.get_pose()
            t = np.eye(4)
            t[:3, 3] = p[:3] * self.sdk.scale
            t[:3, :3] = Rotation.from_euler(self.sdk.order, p[3:], degrees=True).as_matrix()
            dp, dr = pose_error(result['T_base_tool'], t)
            if dp > .005 or dr > .05:
                raise ValueError('get_pose/get_T disagree; confirm SDK units/order while stationary')
        return result

    def tick(self):
        now = time.monotonic()
        if self.read is not None and self.read.done():
            future, self.read = self.read, None
            try:
                self.sample = future.result()
                self.pose_consistency_checked = True
                self.received = now
                self.version += 1
                m = RobotToolState()
                midpoint = (self.sample['request_start_ns'] + self.sample['request_end_ns']) // 2
                m.header.stamp.sec, m.header.stamp.nanosec = divmod(midpoint, 10**9)
                m.header.frame_id, m.tool_frame_id = self.base, self.tool
                m.base_tool = self.sample['T_base_tool'].reshape(-1).tolist()
                m.joint_positions = self.sample['joint_positions']
                m.request_start_ns, m.request_end_ns = self.sample['request_start_ns'], self.sample['request_end_ns']
                m.convention_verified = self.confirmed
                self.state_pub.publish(m)
            except Exception as error:
                self.sample = None
                self.report('READ_ERROR; ' + str(error))
        if self.read is None and now >= self.next_read:
            self.next_read = now + .1
            self.read = self.pool.submit(self.read_state)
        if not self.reserved:
            if self.command is not None and self.command.done():
                try:
                    self.command.result()
                except Exception:
                    pass
                self.command = None
            return
        if not self.stopping and (not self.fresh() or now > self.deadline or
                                  (self.active is not None and self.active.is_cancel_requested)):
            self.request_stop('cancel/timeout/stale readback; no command retry')
        if self.command is not None and self.command.done():
            future, self.command = self.command, None
            try:
                duration = future.result()
                if self.stopping:
                    self.command_ack = True
                    self.stop_ack_wall = time.time_ns()
                    self.observed = self.version
                    self.previous = None if self.sample is None else self.sample['T_base_tool'].copy()
                    self.previous_joints = None if self.sample is None else np.asarray(self.sample['joint_positions'])
                else:
                    self.command_ack = True
                    self.settle_until = now + duration
                    self.observed = self.version
            except Exception as error:
                if self.stopping:
                    self.finish(detail='stop response failed; physical state UNKNOWN: ' + str(error))
                    return
                self.request_stop(str(error))
        if self.stop_requested and not self.stopping and self.command is None:
            # 等本次写请求结束后再发停止，避免停止后才发送旧目标。
            self.stopping = True
            self.command_ack = False
            self.count = 0
            self.stop_deadline = now + 4.
            self.command = self.pool.submit(self.sdk.stop)
        if self.stopping:
            if self.command_ack and self.fresh() and self.version != self.observed and self.sample['request_start_ns'] > self.stop_ack_wall:
                current = self.sample['T_base_tool']
                self.observed = self.version
                dp, dr = pose_error(self.previous, current) if self.previous is not None else (1., 1.)
                joints = np.asarray(self.sample['joint_positions'])
                joint_change = np.inf if self.previous_joints is None else np.max(np.abs(joints-self.previous_joints))
                self.previous = current.copy()
                self.previous_joints = joints
                self.count = self.count + 1 if dp <= .0005 and dr <= .005 and joint_change <= .0001 else 0
                if self.count >= 3:
                    canceled = self.active is not None and self.active.is_cancel_requested
                    self.finish(canceled=canceled, detail=self.reason + '; stop acknowledged and three readbacks stable; fault retained')
                    return
            if now > self.stop_deadline:
                self.finish(detail='stop observation timeout; physical state UNKNOWN; fault retained')
            return
        if self.command_ack and now >= self.settle_until:
            if self.gripper_completion is not None:
                self.finish(success=True, detail='gripper command acknowledged; actual opening/grasp not sensed')
            elif self.active is not None and self.fresh() and self.version != self.observed:
                self.observed = self.version
                dp, dr = pose_error(self.sample['T_base_tool'], self.target)
                feedback = MoveCartesian.Feedback()
                feedback.current_pose = self.stamped_pose(self.sample['T_base_tool'])
                feedback.position_error_m, feedback.rotation_error_rad = dp, dr
                self.active.publish_feedback(feedback)
                self.count = self.count + 1 if dp <= self.ptol and dr <= self.rtol else 0
                if self.count >= 3:
                    self.finish(success=True, detail='three new SDK get_T readbacks within Cartesian tolerance')

    def destroy_node(self):
        # 退出不留下尚未结束的写；写过且任务未完成时，尽力停止，不能将异常当成已停止。
        if self.reserved:
            if self.command is not None:
                try:
                    self.command.result(timeout=self.sdk.timeout + 1)
                except Exception:
                    pass
            try:
                self.sdk.stop()
            except Exception as error:
                self.get_logger().error('shutdown stop unconfirmed: ' + str(error))
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.server.destroy()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = SdkRobot()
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
