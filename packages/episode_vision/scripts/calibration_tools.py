#!/usr/bin/env python3
"""离线标定工具：内参候选、板到相机 PnP、眼在手外候选；不访问相机/SDK，不发布 TF 或运动。"""
import argparse
import json
import math
from pathlib import Path
import cv2
import numpy as np


def read_json(path):
    return json.loads(Path(path).read_text())


def save_json(path, value):
    """拒绝覆盖已有结果；所有求解先输出候选，物理验证不能由数值残差代替。"""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')


def load_board(path):
    board = read_json(path)
    nx, ny = board.get('squares_x'), board.get('squares_y')
    square, marker = board.get('nominal_square_m', 0), board.get('nominal_marker_m', 0)
    if (board.get('schema') != 'episode_charuco_v1' or not board.get('board_id') or
            board.get('dictionary') != 'DICT_4X4_50' or type(nx) is not int or type(ny) is not int or
            not 3 <= nx <= 10 or not 3 <= ny <= 10 or
            not all(type(x) in (int,float) and math.isfinite(x) for x in (square,marker)) or
            not .005 <= square <= .1 or not 0 < marker < square):
        raise ValueError('wrong board identity/geometry')
    model = cv2.aruco.CharucoBoard_create(nx, ny, square, marker,
        cv2.aruco.Dictionary_get(cv2.aruco.DICT_4X4_50))
    points = np.asarray(board['corner_points_m'], dtype=float)
    if (points.shape != model.chessboardCorners.shape or not np.isfinite(points).all() or
            not np.allclose(points, model.chessboardCorners, atol=1e-7) or
            board.get('marker_ids') != model.ids.reshape(-1).tolist()):
        raise ValueError('board points/marker IDs disagree with OpenCV model')
    return board


def observation_points(record, board):
    """只接受实测方格尺寸、已编号角点及一致的图像元数据；单位为米和原图像素。"""
    if record.get('schema') != 'episode_board_observation_v1' or record.get('board_id') != board['board_id']:
        raise ValueError('observation board/schema mismatch')
    width, height = record['width'], record['height']
    square = record['measured_square_m']
    if (type(width) is not int or type(height) is not int or not 1 <= width <= 1920 or
            not 1 <= height <= 1080 or not record['frame_id'] or
            not math.isfinite(square) or not .8 * board['nominal_square_m'] <= square <= 1.2 * board['nominal_square_m']):
        raise ValueError('invalid image/measured geometry')
    corners = record['corners']
    ids = [point['id'] for point in corners]
    pixels = np.asarray([[point['u'], point['v']] for point in corners], dtype=np.float32)
    if (len(ids) < board.get('min_corners', 12) or len(set(ids)) != len(ids) or
            any(type(i) is not int or not 0 <= i < len(board['corner_points_m']) for i in ids) or
            not np.isfinite(pixels).all() or np.any(pixels < 0) or
            np.any(pixels[:, 0] >= width) or np.any(pixels[:, 1] >= height) or
            cv2.contourArea(cv2.convexHull(pixels)) < width * height * .01):
        raise ValueError('invalid/insufficient board corners')
    points = np.asarray(board['corner_points_m'], dtype=np.float32)[ids]
    points *= square / board['nominal_square_m']
    return points, pixels


def stamp_key(record):
    sec, nsec = record['stamp_sec'], record['stamp_nanosec']
    if type(sec) is not int or type(nsec) is not int or sec < 0 or not 0 <= nsec < 10**9 or sec * 10**9 + nsec <= 0:
        raise ValueError('invalid sample source timestamp')
    return record['frame_id'], sec, nsec


def load_dataset(folder, board):
    groups, seen, geometry = {}, set(), None
    for role in ['training', 'validation']:
        records = []
        for path in sorted((Path(folder) / role).glob('*/observation.json')):
            record = read_json(path)
            if record.get('sample_role') != role:
                raise ValueError('sample role does not match directory')
            observation_points(record, board)
            key = stamp_key(record)
            if key in seen:
                raise ValueError('same source frame reused across dataset/splits')
            seen.add(key)
            current = (record['frame_id'], record['width'], record['height'], record['measured_square_m'])
            if geometry is not None and current != geometry:
                raise ValueError('mixed frame/resolution/square size')
            geometry = current
            image = cv2.imread(str(path.with_name('raw.png')))
            if image is None or image.shape[:2] != (record['height'], record['width']):
                raise ValueError('missing or incompatible original image')
            record['_source'] = str(path.resolve())
            records.append(record)
        groups[role] = records
    return groups


def transform(rotation, translation):
    output = np.eye(4)
    output[:3, :3] = rotation
    output[:3, 3] = np.asarray(translation).reshape(3)
    return output


def matrix(value):
    output = np.asarray(value, dtype=np.float64)
    if (output.shape != (4, 4) or not np.isfinite(output).all() or
            not np.allclose(output[3], [0, 0, 0, 1], atol=1e-8) or
            not np.allclose(output[:3, :3].T @ output[:3, :3], np.eye(3), atol=1e-5) or
            abs(np.linalg.det(output[:3, :3]) - 1) > 1e-5):
        raise ValueError('expected rigid 4x4 transform, translation in meters')
    return output


def rotation_diversity(matrices):
    rotations = np.asarray([cv2.Rodrigues(matrices[0][:3, :3].T @ m[:3, :3])[0].reshape(3) for m in matrices[1:]])
    singular = np.linalg.svd(rotations, compute_uv=False)
    if len(singular) < 2 or singular[1] < .05:
        raise ValueError('insufficient non-parallel rotations; collect more varied poses')


def reprojection(points, pixels, rotation_vector, translation, camera, distortion):
    projected = cv2.projectPoints(points, rotation_vector, translation, camera, distortion)[0].reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((projected - pixels) ** 2, axis=1))))


def intrinsics(groups, board, max_error=1.):
    """训练图像求 K/D，独立图像检查投影；输出候选，不能代替物理尺度/空间验证。"""
    training, validation = groups['training'], groups['validation']
    if len(training) < 15 or len(validation) < 5:
        raise ValueError('need >=15 training and >=5 separately captured validation views')
    geometry = (training[0]['frame_id'], training[0]['width'], training[0]['height'], training[0]['measured_square_m'])
    seen = set()
    for record in training + validation:
        if (record['frame_id'], record['width'], record['height'], record['measured_square_m']) != geometry:
            raise ValueError('mixed image geometry')
        key = stamp_key(record)
        if key in seen: raise ValueError('duplicate source frame across splits')
        seen.add(key)
    object_points, image_points = zip(*(observation_points(record, board) for record in training))
    centers = np.asarray([points.mean(axis=0) for points in image_points])
    if np.any(np.ptp(centers, axis=0) < np.array(geometry[1:3]) * .15):
        raise ValueError('training views do not cover enough of the image')
    rms, camera, distortion, rotations, translations = cv2.calibrateCamera(
        list(object_points), list(image_points), geometry[1:3], None, None)
    if (not np.isfinite(camera).all() or not np.isfinite(distortion).all() or
            camera[0, 0] <= 0 or camera[1, 1] <= 0 or
            not 0 <= camera[0, 2] < geometry[1] or not 0 <= camera[1, 2] < geometry[2]):
        raise ValueError('implausible camera parameters')
    rotation_diversity([transform(cv2.Rodrigues(r)[0], t) for r, t in zip(rotations, translations)])
    errors = []
    for record in validation:
        points, pixels = observation_points(record, board)
        ok, rotation, translation = cv2.solvePnP(points, pixels, camera, distortion)
        if not ok or translation[2, 0] <= 0: raise ValueError('validation pose unavailable')
        errors.append(reprojection(points, pixels, rotation, translation, camera, distortion))
    if not math.isfinite(rms) or rms > max_error or max(errors) > max_error:
        raise ValueError('reprojection error exceeds threshold; no accepted candidate written')
    return {'schema': 'episode_intrinsics_candidate_v1', 'board_id': board['board_id'],
            'status': 'candidate_requires_physical_validation', 'physical_validated': False,
            'frame_id': geometry[0], 'width': geometry[1], 'height': geometry[2],
            'measured_square_m': geometry[3], 'camera_matrix': camera.tolist(),
            'distortion_model': 'plumb_bob', 'distortion': distortion.reshape(-1).tolist(),
            'training_views': len(training), 'validation_views': len(validation),
            'training_rms_px': float(rms), 'validation_rmse_px': errors,
            'max_reprojection_error_px': max_error, 'opencv_version': cv2.__version__,
            'source_samples': [record.get('_source', 'synthetic') for record in training + validation]}


def board_pose(record, board, calibration, max_error=1.):
    """平面 PnP 得 T_camera_board；拒绝近似等价的双解，不输出任意高度目标的位置。"""
    if (calibration.get('schema') != 'episode_intrinsics_candidate_v1' or
            any(record[key] != calibration[key] for key in ['frame_id', 'width', 'height'])):
        raise ValueError('intrinsics/source mismatch')
    points, pixels = observation_points(record, board)
    camera = np.asarray(calibration['camera_matrix'], dtype=np.float64)
    distortion = np.asarray(calibration['distortion'], dtype=np.float64)
    if camera.shape != (3, 3) or not np.isfinite(camera).all() or not np.isfinite(distortion).all():
        raise ValueError('invalid camera parameters')
    answer = cv2.solvePnPGeneric(points, pixels, camera, distortion, flags=cv2.SOLVEPNP_IPPE)
    candidates = []
    for rotation, translation in zip(answer[1], answer[2]):
        pose = transform(cv2.Rodrigues(rotation)[0], translation)
        if np.min((pose[:3, :3] @ points.T + pose[:3, 3:4])[2]) <= 0: continue
        error = reprojection(points, pixels, rotation, translation, camera, distortion)
        candidates.append((error, pose))
    candidates.sort(key=lambda item: item[0])
    if not candidates or candidates[0][0] > max_error:
        raise ValueError('board pose cannot be confirmed')
    if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < .05:
        raise ValueError('ambiguous planar pose; change board orientation/view')
    return {'schema': 'episode_board_pose_v1', 'board_id': board['board_id'],
            'direction': 'T_camera_board', 'translation_unit': 'm',
            'frame_id': record['frame_id'], 'stamp_sec': record['stamp_sec'],
            'stamp_nanosec': record['stamp_nanosec'], 'T_camera_board': candidates[0][1].tolist(),
            'reprojection_rmse_px': candidates[0][0], 'physical_validated': False}


def eye_to_hand(dataset, max_translation_m=.003, max_rotation_deg=2.):
    """按 A_i Y = X B_i 求 X=T_base_camera、Y=T_tool_board；只处理已核实的离线位姿。"""
    if (dataset.get('schema') != 'episode_eye_to_hand_v1' or dataset.get('translation_unit') != 'm' or
            dataset.get('robot_pose_convention') != 'T_base_tool' or
            dataset.get('board_pose_convention') != 'T_camera_board' or
            dataset.get('pose_source_verified') is not True or
            not dataset.get('board_id') or
            not all(dataset.get(key) for key in ['camera_frame_id', 'base_frame_id', 'tool_frame_id'])):
        raise ValueError('robot pose source, units and transform directions must be verified')
    training, validation = dataset['training'], dataset['validation']
    if len(training) < 12 or len(validation) < 5:
        raise ValueError('need >=12 training poses and >=5 independent validation poses')
    names, a, b = set(), [], []
    for record in training + validation:
        if record['sample_id'] in names: raise ValueError('duplicate handeye sample')
        names.add(record['sample_id'])
        dt = record['robot_stamp_ns'] - record['image_stamp_ns']
        if (not math.isfinite(dt) or abs(dt) > 100_000_000 or
                record.get('stationary_capture') is not True):
            raise ValueError('stationary, timestamp-paired samples required (<=100ms)')
        a.append(matrix(record['T_base_tool'])); b.append(matrix(record['T_camera_board']))
        if b[-1][2, 3] <= 0: raise ValueError('board must be in front of camera optical frame')
    count = len(training);rotation_diversity(a[:count]);rotation_diversity(b[:count])
    #OpenCV 的 AX=ZB：A=真实 T_base_tool，B=PnP T_camera_board；返回 Y 和 X。
    #这里按代数方程映射接口参数，不照搬 eye-in-hand 的输入取逆示例。
    ry, ty, rx, tx = cv2.calibrateRobotWorldHandEye(
        [m[:3, :3] for m in a[:count]], [m[:3, 3] for m in a[:count]],
        [m[:3, :3] for m in b[:count]], [m[:3, 3] for m in b[:count]],
        method=cv2.CALIB_ROBOT_WORLD_HAND_EYE_SHAH)
    x, y = matrix(transform(rx, tx)), matrix(transform(ry, ty))
    residuals = []
    for index, (ai, bi) in enumerate(zip(a, b)):
        left, right = ai @ y, x @ bi
        translation = float(np.linalg.norm(left[:3, 3] - right[:3, 3]))
        angle = math.degrees(float(np.linalg.norm(cv2.Rodrigues(left[:3, :3].T @ right[:3, :3])[0])))
        residuals.append({'split': 'training' if index < count else 'validation',
                          'translation_m': translation, 'rotation_deg': angle})
    if any(row['translation_m'] > max_translation_m or row['rotation_deg'] > max_rotation_deg for row in residuals):
        raise ValueError('handeye residual exceeds threshold; inspect pose directions/units')
    return {'schema': 'episode_eye_to_hand_candidate_v1', 'status': 'requires_independent_spatial_validation',
            'physical_validated': False, 'translation_unit': 'm',
            'board_id': dataset['board_id'], 'camera_frame_id': dataset['camera_frame_id'],
            'base_frame_id': dataset['base_frame_id'], 'tool_frame_id': dataset['tool_frame_id'],
            'T_base_camera': x.tolist(), 'T_tool_board': y.tolist(),
            'training_poses': count, 'validation_poses': len(validation), 'residuals': residuals,
            'max_translation_m': max_translation_m, 'max_rotation_deg': max_rotation_deg,
            'opencv_version': cv2.__version__, 'origin': dataset.get('origin', 'unspecified')}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    for name in ['intrinsics', 'board-pose']:
        command = sub.add_parser(name)
        command.add_argument('--board', required=True, type=Path)
        command.add_argument('--output', required=True, type=Path)
        command.add_argument('--max-error-px', type=float, default=1.)
        if name == 'intrinsics': command.add_argument('--dataset', required=True, type=Path)
        else:
            command.add_argument('--observation', required=True, type=Path)
            command.add_argument('--intrinsics', required=True, type=Path)
    command = sub.add_parser('eye-to-hand')
    command.add_argument('--dataset', required=True, type=Path)
    command.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if args.command == 'eye-to-hand': result = eye_to_hand(read_json(args.dataset))
    else:
        if not math.isfinite(args.max_error_px) or not 0 < args.max_error_px <= 5:
            parser.error('max-error-px must be in (0,5]')
        board = load_board(args.board)
        if args.command == 'intrinsics':
            result = intrinsics(load_dataset(args.dataset, board), board, args.max_error_px)
        else: result = board_pose(read_json(args.observation), board, read_json(args.intrinsics), args.max_error_px)
    save_json(args.output, result)
    print('Candidate saved: ' + str(args.output) + '; no physical calibration claim or robot command')


if __name__ == '__main__':
    main()
