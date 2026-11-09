"""真实内参/外参/平面/TCP 数据契约；不生成虚构桌面高度或工具偏置。"""
import json
from pathlib import Path
import cv2
import numpy as np
from episode_sdk import rigid


class HardwareGeometry:
    def __init__(self, path):
        path = Path(path)
        self.data = json.loads(path.read_text())
        d = self.data
        if d.get('schema') != 'episode_hardware_geometry_v1':
            raise ValueError('wrong hardware geometry schema')
        intr = json.loads((path.parent / d['intrinsics_file']).read_text())
        ext = json.loads((path.parent / d['extrinsics_file']).read_text())
        if intr.get('schema') != 'episode_intrinsics_candidate_v1' or intr['frame_id'] != d['camera_frame_id']:
            raise ValueError('intrinsics/camera frame mismatch')
        if (ext.get('schema') != 'episode_eye_to_hand_candidate_v1' or
                ext.get('translation_unit') != 'm' or ext['camera_frame_id'] != d['camera_frame_id'] or
                ext['base_frame_id'] != d['base_frame_id'] or ext['tool_frame_id'] != d['sdk_tool_frame_id']):
            raise ValueError('extrinsics units/frames mismatch')
        self.K = np.asarray(intr['camera_matrix'], float)
        self.D = np.asarray(intr['distortion'], float).reshape(-1)
        self.width, self.height = intr['width'], intr['height']
        if (self.K.shape != (3, 3) or not np.isfinite(self.K).all() or
                self.K[0, 0] <= 0 or self.K[1, 1] <= 0 or not np.allclose(self.K[2], [0, 0, 1]) or
                self.D.size not in (4, 5, 8, 12, 14) or not np.isfinite(self.D).all()):
            raise ValueError('invalid intrinsics')
        self.T = rigid(ext['T_base_camera'])
        self.extrinsics_verified = ext.get('physical_validated') is True and 'synthetic' not in ext.get('origin', '').lower()
        self.intrinsics_verified = intr.get('physical_validated') is True

    def require_geometry(self, for_motion=False):
        d = self.data
        required = ['target_plane_base', 'tool_rotation_base', 'T_sdk_tcp',
                    'workspace_min_m', 'workspace_max_m', 'approach_height_m', 'lift_height_m']
        if any(d.get(key) is None for key in required):
            raise ValueError('measure target plane, tool/TCP, workspace and approach/lift distances in geometry file')
        plane = np.asarray(d['target_plane_base'], float)
        r = np.asarray(d['tool_rotation_base'], float)
        if plane.shape != (4,) or not np.isfinite(plane).all() or np.linalg.norm(plane[:3]) < 1e-8:
            raise ValueError('invalid target plane')
        check = np.eye(4); check[:3, :3] = r.reshape(3, 3); rigid(check)
        rigid(d['T_sdk_tcp'])
        lo, hi = np.asarray(d['workspace_min_m'], float), np.asarray(d['workspace_max_m'], float)
        if lo.shape != (3,) or hi.shape != (3,) or not np.isfinite([lo, hi]).all() or np.any(lo >= hi):
            raise ValueError('invalid workspace')
        if not all(type(d[k]) in (int, float) and np.isfinite(d[k]) and 0 < d[k] <= .3
                   for k in ('approach_height_m', 'lift_height_m')):
            raise ValueError('invalid approach/lift clearance')
        if for_motion and (not self.extrinsics_verified or not self.intrinsics_verified or
                           d.get('geometry_verified') is not True):
            raise ValueError('real motion requires verified calibration, plane and tool geometry')

    def target(self, u, v, height=0.):
        self.require_geometry()
        if not np.isfinite([u, v, height]).all() or not 0 <= u < self.width or not 0 <= v < self.height:
            raise ValueError('invalid target pixel')
        p = cv2.undistortPoints(np.array([[[u, v]]], dtype=float), self.K, self.D)[0, 0]
        ray = self.T[:3, :3] @ np.array([p[0], p[1], 1.])
        plane = np.asarray(self.data['target_plane_base'], float)
        normal = plane[:3] / np.linalg.norm(plane[:3]); offset = plane[3] / np.linalg.norm(plane[:3])
        if normal[2] < .5 or abs(normal @ ray) < 1e-8:
            raise ValueError('invalid plane normal or parallel ray')
        distance = -(normal @ self.T[:3, 3] + offset) / (normal @ ray)
        if distance <= 0:
            raise ValueError('target plane behind camera')
        t = np.eye(4)
        t[:3, :3] = np.asarray(self.data['tool_rotation_base']).reshape(3, 3)
        t[:3, 3] = self.T[:3, 3] + distance * ray + height * normal
        lo, hi = np.asarray(self.data['workspace_min_m']), np.asarray(self.data['workspace_max_m'])
        if np.any(t[:3, 3] < lo) or np.any(t[:3, 3] > hi):
            raise ValueError('target outside measured workspace')
        return t
