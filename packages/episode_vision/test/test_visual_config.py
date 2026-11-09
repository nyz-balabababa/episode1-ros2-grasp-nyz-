"""标定数据替换保留来源和未验证状态，非法配置必须在运动前拒绝。"""
from copy import deepcopy
import importlib.util
import json
from pathlib import Path
import subprocess

import pytest


SPEC = importlib.util.spec_from_file_location('geometry_assembler',
    Path(__file__).parents[1] / 'scripts/prepare_visual_geometry.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def sample():
    template = json.loads((Path(__file__).parents[1] / 'config/visual_guidance_teaching.json').read_text())
    intrinsic = dict(schema='episode_intrinsics_candidate_v1', frame_id=template['camera_frame_id'],
        width=640, height=480, camera_matrix=[[570,0,320],[0,570,240],[0,0,1]],
        distortion=[0,0,0,0,0], physical_validated=False)
    extrinsic = dict(schema='episode_eye_to_hand_candidate_v1', translation_unit='m',
        camera_frame_id=template['camera_frame_id'], base_frame_id=template['base_frame_id'],
        tool_frame_id=template['tool_frame_id'], physical_validated=False,
        T_base_camera=[[1,0,0,.25],[0,-1,0,0],[0,0,-1,.75],[0,0,0,1]])
    return template, intrinsic, extrinsic


def test_assemble_preserves_candidate_and_input():
    template, intrinsic, extrinsic = sample()
    original = deepcopy(template)
    result = MODULE.assemble(template, intrinsic, extrinsic)
    assert template == original
    assert result['camera_matrix'] == [570.,0.,320.,0.,570.,240.,0.,0.,1.]
    assert not result['physical_validated']
    assert not result['calibration_provenance']['extrinsics_physical_validated']
    #即便两个局部标定文件通过，也不能代替平面、工具和模型的系统级验证。
    intrinsic['physical_validated'] = extrinsic['physical_validated'] = True
    assert not MODULE.assemble(template, intrinsic, extrinsic)['physical_validated']


@pytest.mark.parametrize('bad', ['units','camera_frame','tool_frame','reflection','nan','intrinsics'])
def test_bad_calibration_rejected(bad):
    template, intrinsic, extrinsic = sample()
    if bad == 'units': extrinsic['translation_unit'] = 'mm'
    if bad == 'camera_frame': extrinsic['camera_frame_id'] = 'other_camera'
    if bad == 'tool_frame': extrinsic['tool_frame_id'] = 'other_tool'
    if bad == 'reflection': extrinsic['T_base_camera'][0][0] = -1
    if bad == 'nan': extrinsic['T_base_camera'][0][3] = float('nan')
    if bad == 'intrinsics': intrinsic['camera_matrix'][0][0] = -1
    with pytest.raises(ValueError): MODULE.assemble(template, intrinsic, extrinsic)


def test_hardware_profile_is_not_implemented():
    #非法执行目标必须在读取任何模型或发出 Action 前失败。
    result = subprocess.run(['ros2','run','episode_vision','visual_guidance',
        '--ros-args','-p','execution_target:=sdk_hardware'],capture_output=True,text=True,timeout=10)
    assert result.returncode != 0 and 'hardware is not enabled' in result.stderr
