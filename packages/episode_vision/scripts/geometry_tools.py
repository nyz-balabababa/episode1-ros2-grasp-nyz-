#!/usr/bin/env python3
"""从真实 SDK 记录 TCP 接触点并拟合目标平面；不发送运动命令。"""
import argparse
import json
from pathlib import Path
import numpy as np
from episode_sdk import EpisodeSDK, rigid
from calibration_tools import save_json


def fit_plane(points):
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 3 or not np.isfinite(p).all():
        raise ValueError('need at least three finite physical points in meters')
    center = p.mean(axis=0)
    _, singular, axes = np.linalg.svd(p - center, full_matrices=False)
    if singular[1] < .01:
        raise ValueError('contact points nearly collinear or insufficiently spread')
    normal = axes[-1]
    if normal[2] < 0:
        normal = -normal
    error = float(np.max(np.abs((p-center) @ normal)))
    if normal[2] < .5 or error > .001:
        raise ValueError('plane tilted too far or residual exceeds 1mm')
    return {'target_plane_base': [*normal.tolist(), float(-normal @ center)],
            'max_residual_m': error, 'points_m': p.tolist(), 'origin': 'sdk_tcp_contact_points'}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    sub = p.add_subparsers(dest='command', required=True)
    capture = sub.add_parser('capture-point')
    capture.add_argument('--host', default='127.0.0.1')
    capture.add_argument('--port', type=int, default=12349)
    capture.add_argument('--sdk-unit', choices=['mm','m'], required=True)
    capture.add_argument('--geometry', type=Path, required=True)
    capture.add_argument('--output', type=Path, required=True)
    fit = sub.add_parser('fit-plane')
    fit.add_argument('--points', nargs='+', type=Path, required=True)
    fit.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    if args.command == 'capture-point':
        config = json.loads(args.geometry.read_text())
        tcp = rigid(config['T_sdk_tcp'])
        sdk = EpisodeSDK(args.host,args.port,translation_unit=args.sdk_unit)
        samples = [sdk.read_sample() for _ in range(3)]
        from episode_sdk import pose_error
        for s in samples[1:]:
            dp,dr=pose_error(samples[0]['T_base_tool'],s['T_base_tool'])
            if dp>.0005 or dr>.005: raise ValueError('hold robot stationary for contact recording')
        result = {'point_m': (samples[-1]['T_base_tool'] @ tcp)[:3,3].tolist(),
                  'base_frame_id': config['base_frame_id'], 'origin':'hardware_get_T_tcp_contact'}
    else:
        records=[json.loads(f.read_text()) for f in args.points]
        if len({r['base_frame_id'] for r in records}) != 1 or any(r.get('origin')!='hardware_get_T_tcp_contact' for r in records):
            raise ValueError('contact point frames/origins mismatch')
        result=fit_plane([r['point_m'] for r in records]);result['base_frame_id']=records[0]['base_frame_id']
    save_json(args.output,result)


if __name__=='__main__': main()
