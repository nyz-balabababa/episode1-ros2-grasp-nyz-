#!/usr/bin/env python3
"""Episode1 原始 TCP 协议。一次调用一个连接，共用截止时间；写入不重试。"""
import json
import math
import socket
import struct
import time
import numpy as np
from scipy.spatial.transform import Rotation


def numbers(value, size):
    if (not isinstance(value, list) or len(value) != size or
            any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise ValueError('expected finite numeric array of length ' + str(size))
    return np.asarray(value, dtype=float)


def rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all() or
            not np.allclose(t[3], [0, 0, 0, 1], atol=1e-7) or
            not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5) or
            abs(np.linalg.det(t[:3, :3]) - 1) > 1e-5):
        raise ValueError('expected SE(3) matrix')
    return t


def pose_matrix(pose):
    q = numbers([pose.orientation.x, pose.orientation.y,
                 pose.orientation.z, pose.orientation.w], 4)
    if abs(np.linalg.norm(q) - 1) > 1e-4:
        raise ValueError('quaternion must be normalized')
    t = np.eye(4)
    t[:3, :3] = Rotation.from_quat(q).as_matrix()
    t[:3, 3] = numbers([pose.position.x, pose.position.y, pose.position.z], 3)
    return t


def fill_pose(pose, t):
    t = rigid(t)
    pose.position.x, pose.position.y, pose.position.z = map(float, t[:3, 3])
    q = Rotation.from_matrix(t[:3, :3]).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    return pose


def pose_error(a, b):
    a, b = rigid(a), rigid(b)
    return (float(np.linalg.norm(a[:3, 3] - b[:3, 3])),
            float(Rotation.from_matrix(a[:3, :3].T @ b[:3, :3]).magnitude()))


def acknowledgement(reply, expected=None):
    if type(reply) not in (int, float) or not math.isfinite(reply) or not 0 <= reply <= 600:
        raise ValueError('SDK rejected/invalid acknowledgement: ' + repr(reply))
    if expected is not None and abs(reply - expected) > 1e-6:
        raise ValueError('unexpected SDK fixed-duration acknowledgement')
    return float(reply)


class EpisodeSDK:
    def __init__(self, host='127.0.0.1', port=12345, timeout=.75,
                 translation_unit='mm', rotation_order='xyz'):
        if translation_unit not in ('mm', 'm') or rotation_order not in ('xyz', 'zyx'):
            raise ValueError('explicit SDK unit/order required')
        if not 1 <= int(port) <= 65535 or not .05 <= timeout <= 10:
            raise ValueError('invalid SDK endpoint/deadline')
        self.host, self.port, self.timeout = host, int(port), timeout
        self.scale = .001 if translation_unit == 'mm' else 1.
        self.order = rotation_order

    def query(self, command):
        payload = json.dumps(command, allow_nan=False, separators=(',', ':')).encode()
        deadline = time.monotonic() + self.timeout
        with socket.create_connection((self.host, self.port), timeout=self.timeout) as conn:
            def remaining():
                left = deadline - time.monotonic()
                if left <= 0:
                    raise TimeoutError('SDK request deadline exceeded; not retried')
                conn.settimeout(left)
            def exact(size):
                result = bytearray()
                while len(result) < size:
                    remaining()
                    piece = conn.recv(size - len(result))
                    if not piece:
                        raise ConnectionError('incomplete SDK response')
                    result.extend(piece)
                return bytes(result)
            remaining()
            conn.sendall(struct.pack('!Q', len(payload)) + payload)
            size = struct.unpack('!Q', exact(8))[0]
            if not 0 < size <= 65536:
                raise ValueError('invalid SDK response length')
            reply = json.loads(exact(size))
            if isinstance(reply, dict) and '_bridge_error' in reply:
                raise ConnectionError(reply['_bridge_error'])
            return reply

    def get_T(self):
        raw = self.query({'action': 'get_T'})
        if not isinstance(raw, list) or len(raw) != 4:
            raise ValueError('SDK get_T unavailable')
        t = np.vstack([numbers(row, 4) for row in raw])
        t[:3, 3] *= self.scale
        return rigid(t)

    def get_pose(self):
        return numbers(self.query({'action': 'get_pose', 'params': self.order}), 6)

    def get_motor_angles(self):
        return np.deg2rad(numbers(self.query({'action': 'get_motor_angles'}), 6))

    def read_sample(self):
        # 时间属于主机请求区间，不声称为编码器硬件采样/曝光时刻。
        start, steady = time.time_ns(), time.monotonic_ns()
        t = self.get_T()
        end = time.time_ns()
        if abs((end - start) - (time.monotonic_ns() - steady)) > 25_000_000:
            raise ValueError('host clock jumped during SDK read')
        return {'T_base_tool': t, 'request_start_ns': start, 'request_end_ns': end}

    #把 4×4 目标位姿矩阵转换成机器人控制端需要的参数，通过 TCP 发送运动指令，并解析响应
    def move_pose(self, t, ratio):
        #检查 t 是不是合法的 4×4 刚体变换矩阵
        t = rigid(t)
        if type(ratio) not in (int, float) or not math.isfinite(ratio) or not 0 < ratio <= 1:
            raise ValueError('invalid speed ratio')
        # SciPy 小写顺序为外禀欧拉角；现场必须确认上位机版本的姿态约定。
        euler = Rotation.from_matrix(t[:3, :3]).as_euler(self.order, degrees=True)
        params = (t[:3, 3] / self.scale).tolist() + euler.tolist() + [self.order, ratio]
        #self.query():发送运动请求并读取响应
        return acknowledgement(self.query({'action': 'move_xyz_rotation', 'params': params}))

    def stop(self):
        return acknowledgement(self.query({'action': 'emergency_stop', 'params': 1}), .05)

    def gripper(self, opening, mode, closed, opened):
        if type(opening) not in (int, float) or not math.isfinite(opening) or not 0 <= opening <= 1:
            raise ValueError('invalid normalized opening')
        if mode == 'servo':
            if not all(type(x) is int and 0 <= x <= 110 for x in (closed, opened)) or closed == opened:
                raise ValueError('measure distinct servo endpoints first')
            angle = round(closed + opening * (opened - closed))
            return acknowledgement(self.query({'action': 'servo_gripper', 'params': angle}), 1.)
        if mode == 'vacuum' and opening in (0, 1):
            return acknowledgement(self.query({'action': 'gripper_off' if opening == 1 else 'gripper_on'}), .05)
        raise ValueError('select calibrated servo or binary vacuum gripper')
