"""协议替身仅在测试随机回环端口使用；生产代码不生成状态。"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parents[1] / 'scripts'))
import json
import socketserver
import struct
import threading
import time
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from episode_sdk import EpisodeSDK, acknowledgement, pose_error, rigid
from windows_sdk_bridge import validate
from handeye_pairing import pair_observation
from hardware_geometry import HardwareGeometry
from geometry_tools import fit_plane


class Peer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    def __init__(self):
        super().__init__(('127.0.0.1', 0), Handler)
        self.lock = threading.Lock()
        self.T = np.eye(4); self.T[:3,3] = [.25,0,.4]
        self.commands = []
        self.drop = False
        self.thread = threading.Thread(target=self.serve_forever, daemon=True); self.thread.start()
    def close(self):
        self.shutdown();self.server_close();self.thread.join(2)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        def exact(n):
            b=b''
            while len(b)<n:
                p=self.request.recv(n-len(b))
                if not p:raise EOFError()
                b+=p
            return b
        try:
            n=struct.unpack('!Q',exact(8))[0]; cmd=json.loads(exact(n));p=self.server
            with p.lock:
                p.commands.append(cmd)
                if p.drop:return
                action=cmd['action']
                if action=='get_T':
                    t=p.T.copy();t[:3,3]*=1000;answer=t.tolist()
                elif action=='get_pose':
                    answer=(p.T[:3,3]*1000).tolist()+Rotation.from_matrix(p.T[:3,:3]).as_euler(cmd['params'],degrees=True).tolist()
                elif action=='get_motor_angles':answer=[0,1,2,3,4,5]
                elif action=='move_xyz_rotation':
                    q=cmd['params'];p.T[:3,3]=np.array(q[:3])*.001;p.T[:3,:3]=Rotation.from_euler(q[6],q[3:6],degrees=True).as_matrix();answer=0.
                elif action=='emergency_stop':answer=.05
                elif action=='servo_gripper':answer=1.
                elif action in ('gripper_on','gripper_off'):answer=.05
                else:answer=None
            data=json.dumps(answer).encode();packet=struct.pack('!Q',len(data))+data
            self.request.sendall(packet[:3]);self.request.sendall(packet[3:])
        except (OSError,EOFError):pass


@pytest.fixture
def peer():
    p=Peer()
    try:yield p
    finally:p.close()


def test_framing_units_commands_and_errors(peer):
    sdk=EpisodeSDK(port=peer.server_address[1],timeout=.3)
    assert np.allclose(sdk.get_T()[:3,3],[.25,0,.4])
    assert np.allclose(sdk.get_motor_angles(),np.deg2rad([0,1,2,3,4,5]))
    t=np.eye(4);t[:3,3]=[.26,.01,.4];t[:3,:3]=Rotation.from_euler('xyz',[10,20,30],degrees=True).as_matrix()
    assert sdk.move_pose(t,.02)==0
    assert max(pose_error(sdk.get_T(),t))<1e-7
    sdk.gripper(0,'servo',95,70);sdk.gripper(1,'vacuum',-1,-1);sdk.stop()
    commands=[c for c in peer.commands if c['action']=='move_xyz_rotation']
    assert len(commands)==1 and np.allclose(commands[0]['params'][:3],[260,10,400])
    assert any(c=={'action':'servo_gripper','params':95} for c in peer.commands)
    peer.drop=True
    with pytest.raises(ConnectionError):sdk.move_pose(t,.02)
    assert len([c for c in peer.commands if c['action']=='move_xyz_rotation'])==2


@pytest.mark.parametrize('value',[None,True,-1,float('nan'),{},'1'])
def test_invalid_ack(value):
    with pytest.raises(ValueError):acknowledgement(value)


def test_bridge_allowlist():
    validate({'action':'get_T'});validate({'action':'get_pose','params':'zyx'})
    for c in ({'action':'servo_gripper','params':95},{'action':'emergency_stop','params':0},
              {'action':'set_free_mode','params':1},{'action':'move_xyz_rotation','params':[0,0,0,0,0,0,'xyz',.1]}):
        with pytest.raises(ValueError):validate(c)
    with pytest.raises(ValueError):validate({'action':'emergency_stop','params':0},True)
    validate({'action':'emergency_stop','params':1},True)


def test_persistent_relay_roundtrip_and_write_rejection(peer):
    from argparse import Namespace
    from windows_sdk_bridge import Relay
    relay=Relay(Namespace(windows_python=sys.executable,upstream_port=peer.server_address[1],timeout=.3,enable_commands=False))
    try:
        t=json.loads(relay.query({'action':'get_T'}));assert t[0][3]==250
        pid=relay.child.pid
        p=json.loads(relay.query({'action':'get_pose','params':'xyz'}));assert p[2]==400
        assert relay.child.pid==pid
        count=len(peer.commands)
        with pytest.raises(ValueError):relay.query({'action':'servo_gripper','params':95})
        assert len(peer.commands)==count
    finally:relay.close()


def test_pairing_stationary_and_time():
    def state(mid):
        return dict(request_start_ns=mid-5_000_000,request_end_ns=mid+5_000_000,
                    T_base_tool=np.eye(4).tolist(),convention_verified=True)
    rows=[state(int(x*1e9)) for x in [.75,.85,.95,1.05]]
    pair=pair_observation(1_000_000_000,rows)
    assert pair['stationary_capture'] and abs(pair['robot_stamp_ns']-pair['image_stamp_ns'])<=100_000_000
    with pytest.raises(ValueError):pair_observation(1_000_000_000,rows[:-1])
    rows[-1]['T_base_tool'][0][3]=.01
    with pytest.raises(ValueError,match='moved'):pair_observation(1_000_000_000,rows)


def geometry_fixture(tmp_path):
    intr=dict(schema='episode_intrinsics_candidate_v1',frame_id='camera',width=640,height=480,
              camera_matrix=[[570,0,320],[0,570,240],[0,0,1]],distortion=[0]*5,physical_validated=True)
    ext=dict(schema='episode_eye_to_hand_candidate_v1',camera_frame_id='camera',base_frame_id='episode_base',
             tool_frame_id='episode_sdk_tool',translation_unit='m',origin='test_fixture',physical_validated=True,
             T_base_camera=[[1,0,0,.25],[0,-1,0,0],[0,0,-1,.75],[0,0,0,1]])
    g=dict(schema='episode_hardware_geometry_v1',intrinsics_file='intr.json',extrinsics_file='ext.json',
           camera_frame_id='camera',base_frame_id='episode_base',sdk_tool_frame_id='episode_sdk_tool',geometry_verified=True,
           target_plane_base=[0,0,1,-.3],tool_rotation_base=np.eye(3).tolist(),T_sdk_tcp=np.eye(4).tolist(),
           workspace_min_m=[.1,-.25,.2],workspace_max_m=[.48,.25,.55],approach_height_m=.05,lift_height_m=.08)
    for name,data in [('intr.json',intr),('ext.json',ext),('geometry.json',g)]:
        (tmp_path/name).write_text(json.dumps(data))
    return tmp_path/'geometry.json'


def test_geometry_real_config_and_placeholder(tmp_path):
    p=geometry_fixture(tmp_path);g=HardwareGeometry(p);g.require_geometry(True)
    assert np.allclose(g.target(320,240)[:3,3],[.25,0,.3])
    assert np.allclose(g.target(320,240,.05)[:3,3],[.25,0,.35])
    ext=json.loads((tmp_path/'ext.json').read_text());ext['origin']='synthetic_placeholder'
    (tmp_path/'ext.json').write_text(json.dumps(ext))
    with pytest.raises(ValueError,match='verified'):HardwareGeometry(p).require_geometry(True)
    actual=HardwareGeometry(Path(__file__).parents[1]/'config/visual_guidance_hardware.json')
    assert actual.K[0,0]==pytest.approx(570.9020773924198)
    with pytest.raises(ValueError,match='measure'):actual.require_geometry()


def test_plane_from_contact_points():
    fit=fit_plane([[.1,0,.3],[.3,0,.3],[.3,.2,.3],[.1,.2,.3]])
    assert np.allclose(fit['target_plane_base'],[0,0,1,-.3])
    with pytest.raises(ValueError):fit_plane([[0,0,0],[.1,0,0],[.2,0,0]])


def test_small_board_pnp_uses_camera_intrinsics_from_large_board():
    import cv2
    from calibration_tools import load_board,board_pose
    root=Path(__file__).parents[1]
    board=load_board(root/'config/charuco_handeye_10mm.json')
    camera=np.array([[570.,0,320],[0,570.,240],[0,0,1]])
    r,t=np.array([.4,.25,.1]),np.array([-.02,-.03,.18])
    points=np.asarray(board['corner_points_m'],dtype=np.float32)
    pixels=cv2.projectPoints(points,r,t,camera,np.zeros(5))[0].reshape(-1,2)
    record=dict(schema='episode_board_observation_v1',board_id=board['board_id'],frame_id='camera',width=640,height=480,
                stamp_sec=1,stamp_nanosec=0,measured_square_m=.01,
                corners=[dict(id=i,u=float(p[0]),v=float(p[1])) for i,p in enumerate(pixels)])
    calibration=dict(schema='episode_intrinsics_candidate_v1',board_id='episode_a4_5x7_30mm_v1',measured_square_m=.03,
                     frame_id='camera',width=640,height=480,camera_matrix=camera.tolist(),distortion=[0]*5)
    result=board_pose(record,board,calibration)
    assert np.allclose(np.asarray(result['T_camera_board'])[:3,3],t,atol=1e-5)


def test_hardware_assembly_keeps_system_unverified(tmp_path):
    from prepare_visual_geometry import assemble_hardware
    path=geometry_fixture(tmp_path)
    template=json.loads(path.read_text())
    intrinsic=json.loads((tmp_path/'intr.json').read_text())
    extrinsic=json.loads((tmp_path/'ext.json').read_text())
    out=assemble_hardware(template,intrinsic,extrinsic)
    assert not out['geometry_verified']
    assert template['geometry_verified']
    extrinsic['translation_unit']='mm'
    with pytest.raises(ValueError):assemble_hardware(template,intrinsic,extrinsic)
