#!/usr/bin/env python3
"""把内参/手眼求解文件装配到同一个视觉引导配置，不把候选结果提升成实测通过。
平面、工具姿态、工作空间、URDF 和关节映射仍需独立配置；本工具不启用硬件。
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np


def read(path):
    return json.loads(Path(path).read_text())


def assemble(template, intrinsics, extrinsics):
    if template.get('schema') != 'episode_visual_guidance_v1':
        raise ValueError('wrong guidance template')
    if intrinsics.get('schema') != 'episode_intrinsics_candidate_v1':
        raise ValueError('wrong intrinsic result schema')
    if (extrinsics.get('schema') != 'episode_eye_to_hand_candidate_v1'
            or extrinsics.get('translation_unit') != 'm'):
        raise ValueError('wrong handeye schema/units')
    if (intrinsics['frame_id'] != extrinsics['camera_frame_id']
            or template['base_frame_id'] != extrinsics['base_frame_id']
            or template['tool_frame_id'] != extrinsics['tool_frame_id']):
        raise ValueError('camera/base/tool frames do not match; do not rename frames to hide a mismatch')
    width,height=intrinsics['width'],intrinsics['height']
    if type(width) is not int or type(height) is not int or not 1<=width<=1920 or not 1<=height<=1080:
        raise ValueError('invalid image geometry')
    k=np.asarray(intrinsics['camera_matrix'],dtype=float)
    d=np.asarray(intrinsics['distortion'],dtype=float).reshape(-1)
    t=np.asarray(extrinsics['T_base_camera'],dtype=float)
    if (k.shape!=(3,3) or not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0
            or not 0<=k[0,2]<width or not 0<=k[1,2]<height
            or not np.allclose(k[2],[0,0,1]) or abs(k[0,1])+abs(k[1,0])>1e-9
            or d.size not in [4,5,8,12,14] or not np.isfinite(d).all()):
        raise ValueError('invalid intrinsics/distortion')
    if (t.shape!=(4,4) or not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1])
            or not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-6)
            or abs(np.linalg.det(t[:3,:3])-1)>1e-6):
        raise ValueError('invalid T_base_camera rigid transform')
    result=dict(template)
    result.update(camera_frame_id=intrinsics['frame_id'],image_width=width,image_height=height,
        camera_matrix=k.reshape(-1).tolist(),distortion=d.tolist(),T_base_camera=t.reshape(-1).tolist(),
        origin='assembled_calibration_results_requires_system_validation',physical_validated=False,
        calibration_provenance={
            'intrinsics_physical_validated':intrinsics.get('physical_validated') is True,
            'extrinsics_physical_validated':extrinsics.get('physical_validated') is True,
            'system_validation':'plane/model/mapping/tool geometry still require independent validation'})
    return result


def assemble_hardware(template, intrinsics, extrinsics):
    if template.get('schema') != 'episode_hardware_geometry_v1':
        raise ValueError('wrong hardware template')
    if (intrinsics.get('schema') != 'episode_intrinsics_candidate_v1' or
        extrinsics.get('schema') != 'episode_eye_to_hand_candidate_v1' or
        extrinsics.get('translation_unit') != 'm' or
        intrinsics['frame_id'] != template['camera_frame_id'] or
        extrinsics['camera_frame_id'] != template['camera_frame_id'] or
        extrinsics['base_frame_id'] != template['base_frame_id'] or
        extrinsics['tool_frame_id'] != template['sdk_tool_frame_id']):
        raise ValueError('hardware calibration schema/units/frames mismatch')
    # 复用既有装配器的数值校验，不把两份局部标定结果自动升级为系统几何验收。
    old=dict(schema='episode_visual_guidance_v1',base_frame_id=template['base_frame_id'],
             tool_frame_id=template['sdk_tool_frame_id'])
    assemble(old,intrinsics,extrinsics)
    result=dict(template)
    result['geometry_verified']=False
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--template',required=True,type=Path)
    parser.add_argument('--intrinsics',required=True,type=Path)
    parser.add_argument('--extrinsics',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    args=parser.parse_args()
    template=read(args.template)
    if template.get('schema')=='episode_hardware_geometry_v1':
        import os
        result=assemble_hardware(template,read(args.intrinsics),read(args.extrinsics))
        result.update(intrinsics_file=os.path.relpath(args.intrinsics.resolve(),args.output.parent.resolve()),
                      extrinsics_file=os.path.relpath(args.extrinsics.resolve(),args.output.parent.resolve()))
    else:
        result=assemble(template,read(args.intrinsics),read(args.extrinsics))
        result['calibration_provenance'].update(intrinsics_file=str(args.intrinsics.resolve()),extrinsics_file=str(args.extrinsics.resolve()))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result,stream,indent=2,allow_nan=False);stream.write('\n')
    print('Wrote geometry candidate; hardware is not enabled:',args.output)


if __name__=='__main__':
    main()
