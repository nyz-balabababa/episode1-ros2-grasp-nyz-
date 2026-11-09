#!/usr/bin/env python3
"""将配对采样目录导出为 eye_to_hand() 的真实输入，或直接求解候选。"""
import argparse
import json
from pathlib import Path
from calibration_tools import eye_to_hand, save_json


def collect(folder):
    groups, seen, identity = {}, set(), None
    for role in ('training', 'validation'):
        groups[role] = []
        for path in sorted((Path(folder) / role).glob('*/pair.json')):
            row = json.loads(path.read_text())
            current = tuple(row[k] for k in ('board_id', 'camera_frame_id', 'base_frame_id', 'tool_frame_id'))
            if (row.get('pose_source_verified') is not True or row.get('origin') != 'hardware_get_T_stationary_capture' or
                    (identity is not None and current != identity) or row['image_stamp_ns'] in seen):
                raise ValueError('unverified/mixed/duplicate handeye capture')
            if not path.with_name('raw.png').is_file() or not path.with_name('observation.json').is_file():
                raise ValueError('incomplete capture')
            identity = current
            seen.add(row['image_stamp_ns']); groups[role].append(row)
    if identity is None:
        raise ValueError('empty handeye dataset')
    return dict(schema='episode_eye_to_hand_v1', translation_unit='m', robot_pose_convention='T_base_tool',
                board_pose_convention='T_camera_board', pose_source_verified=True,
                origin='hardware_get_T_stationary_capture',
                **dict(zip(('board_id', 'camera_frame_id', 'base_frame_id', 'tool_frame_id'), identity)), **groups)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--dataset', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--solve', action='store_true')
    args = p.parse_args()
    data = collect(args.dataset)
    save_json(args.output, eye_to_hand(data) if args.solve else data)


if __name__ == '__main__': main()
