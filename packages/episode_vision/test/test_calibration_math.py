"""标定求解与方向/退化回归：数据全部合成，不代表相机/机械臂实测。"""
import copy
import importlib.util
from pathlib import Path
import cv2
import numpy as np
import pytest

FOLDER = Path(__file__).parents[1]
spec = importlib.util.spec_from_file_location('calibration_math', FOLDER/'scripts/calibration_tools.py')
module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
BOARD = module.load_board(FOLDER/'config/charuco_a4.json')


def synthetic_views():
    rng = np.random.default_rng(317)
    camera = np.array([[610., 0., 320.], [0., 605., 240.], [0., 0., 1.]])
    points = np.asarray(BOARD['corner_points_m'], dtype=np.float32)
    records, poses = [], []
    while len(records) < 38:
        rotation = rng.uniform(-.6, .6, 3)
        translation = np.array([rng.uniform(-.18, .1), rng.uniform(-.20, .06), rng.uniform(.45, .8)])
        pixels = cv2.projectPoints(points, rotation, translation, camera, np.zeros(5))[0].reshape(-1, 2)
        if (pixels[:, 0].min() < 4 or pixels[:, 0].max() > 636 or
                pixels[:, 1].min() < 4 or pixels[:, 1].max() > 476): continue
        if cv2.contourArea(cv2.convexHull(pixels)) < 3500: continue
        pixels += rng.normal(0, .02, pixels.shape)
        index = len(records)
        records.append({'schema': 'episode_board_observation_v1', 'board_id': BOARD['board_id'],
            'sample_role': 'training' if index < 30 else 'validation', 'frame_id': 'synthetic_optical',
            'width': 640, 'height': 480, 'stamp_sec': index+100, 'stamp_nanosec': 0,
            'measured_square_m': .03,
            'corners': [{'id': i, 'u': float(uv[0]), 'v': float(uv[1])} for i, uv in enumerate(pixels)]})
        poses.append(module.transform(cv2.Rodrigues(rotation)[0], translation))
    return {'training': records[:30], 'validation': records[30:]}, camera, poses


def test_intrinsics_and_pnp_known_ground_truth():
    groups, camera, poses = synthetic_views()
    result = module.intrinsics(groups, BOARD)
    estimate = np.asarray(result['camera_matrix'])
    assert np.max(np.abs(estimate-camera)) < 2.
    assert max(result['validation_rmse_px']) < .1
    assert not result['physical_validated']
    record = groups['validation'][0]
    pose = module.board_pose(record, BOARD, result)
    assert np.max(np.abs(np.asarray(pose['T_camera_board'])-poses[30])) < .005
    assert pose['direction'] == 'T_camera_board'


def test_sample_rejection_and_split_leakage(tmp_path):
    groups, _, _ = synthetic_views()
    bad = copy.deepcopy(groups);bad['validation'][0] = copy.deepcopy(bad['training'][0])
    with pytest.raises(ValueError, match='duplicate'):module.intrinsics(bad, BOARD)
    bad = copy.deepcopy(groups);bad['validation'][0]['frame_id'] = 'different_camera'
    with pytest.raises(ValueError, match='mixed'):module.intrinsics(bad, BOARD)
    bad = copy.deepcopy(groups['training'][0]);bad['measured_square_m'] = 0
    with pytest.raises(ValueError):module.observation_points(bad, BOARD)
    bad = copy.deepcopy(groups['training'][0]);bad['corners'][0]['u'] = float('nan')
    with pytest.raises(ValueError):module.observation_points(bad, BOARD)
    bad = copy.deepcopy(groups);bad['training'] = [copy.deepcopy(groups['training'][0]) for _ in range(15)]
    for i, record in enumerate(bad['training']):record['stamp_sec'] = 1000+i
    with pytest.raises(ValueError, match='cover'):module.intrinsics(bad, BOARD)
    file = tmp_path/'candidate.json';module.save_json(file, {'test': True})
    with pytest.raises(FileExistsError):module.save_json(file, {'test': False})


def synthetic_handeye():
    rng = np.random.default_rng(418)
    x = module.transform(cv2.Rodrigues(np.array([3., .1, .2]))[0], [.1, -.2, .8])
    y = module.transform(cv2.Rodrigues(np.array([-.1, .2, .25]))[0], [.02, -.03, .08])
    rows = []
    for index in range(22):
        a = module.transform(cv2.Rodrigues(rng.uniform(-.8, .8, 3))[0], rng.uniform(-.3, .3, 3))
        b = np.linalg.inv(x) @ a @ y
        rows.append({'sample_id': str(index), 'robot_stamp_ns': (index+1)*10**9,
            'image_stamp_ns': (index+1)*10**9, 'stationary_capture': True,
            'T_base_tool': a.tolist(), 'T_camera_board': b.tolist()})
    data = {'schema': 'episode_eye_to_hand_v1', 'translation_unit': 'm',
        'robot_pose_convention': 'T_base_tool', 'board_pose_convention': 'T_camera_board',
        'pose_source_verified': True, 'origin': 'synthetic_test_only',
        'board_id': BOARD['board_id'], 'camera_frame_id': 'synthetic_camera',
        'base_frame_id': 'synthetic_base', 'tool_frame_id': 'synthetic_tool',
        'training': rows[:16], 'validation': rows[16:]}
    return data, x, y


def test_eye_to_hand_direction_with_independent_poses():
    data, x, y = synthetic_handeye();result = module.eye_to_hand(data)
    assert np.max(np.abs(np.asarray(result['T_base_camera'])-x)) < 1e-7
    assert np.max(np.abs(np.asarray(result['T_tool_board'])-y)) < 1e-7
    assert not result['physical_validated']


def test_eye_to_hand_bad_direction_time_units_and_degeneracy():
    data, _, _ = synthetic_handeye()
    wrong = copy.deepcopy(data);wrong['translation_unit'] = 'mm'
    with pytest.raises(ValueError):module.eye_to_hand(wrong)
    wrong = copy.deepcopy(data);wrong['training'][0]['robot_stamp_ns'] += 200_000_000
    with pytest.raises(ValueError, match='timestamp'):module.eye_to_hand(wrong)
    wrong = copy.deepcopy(data);wrong['validation'][0]['T_camera_board'][0][3] += .1
    with pytest.raises(ValueError, match='residual'):module.eye_to_hand(wrong)
    wrong = copy.deepcopy(data)
    for row in wrong['training'] + wrong['validation']:
        row['T_camera_board'] = np.linalg.inv(row['T_camera_board']).tolist()
    with pytest.raises(ValueError):module.eye_to_hand(wrong)
    with pytest.raises(ValueError, match='rotations'):
        module.rotation_diversity([np.eye(4) for _ in range(16)])
