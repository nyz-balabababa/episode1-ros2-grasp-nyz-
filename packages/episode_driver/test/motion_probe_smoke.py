#!/usr/bin/env python3
"""R01 有限调试工具的本地假上位机回归，随机端口；不连接真实硬件。"""
import importlib.util
import json
import math
from pathlib import Path
import socket
import socketserver
import struct
import subprocess
import sys
import tempfile
import threading

FOLDER=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('gate',FOLDER/'scripts/windows_motion_probe_bridge.py')
gate=importlib.util.module_from_spec(spec);spec.loader.exec_module(gate)


class Handler(socketserver.BaseRequestHandler):
    def handle(self):
        n=struct.unpack('!Q',gate.exact(self.request,8))[0]
        request=json.loads(gate.exact(self.request,n));peer=self.server
        peer.commands.append(request)
        action=request['action']
        if action=='get_motor_angles':
            peer.positions=[q+max(-.1,min(.1,t-q)) for q,t in zip(peer.positions,peer.target)]
            answer=peer.positions
        elif action=='angle_mode':peer.target=request['params'][0][:];answer=.5
        elif action=='emergency_stop':
            assert request['params']==1
            peer.target=peer.positions[:];answer=.05
        else:raise AssertionError(request)
        payload=json.dumps(answer).encode();self.request.sendall(struct.pack('!Q',len(payload))+payload)


def main():
    initial=[180.,90.,83.,30.,110.,30.]
    target=initial[:];target[5]+=1.
    entry={'positions_deg':target,'speed_ratio':.01}
    assert not gate.same_command({'action':'angle_mode','params':[target,True]},entry)
    for bad in [dict(entry, speed_ratio=.1),dict(entry,positions_deg=[400.,90.,83.,30.,110.,30.])]:
        try:gate.validate_manifest({'initial_deg':initial,'commands':[bad]})
        except ValueError:pass
        else:raise AssertionError('bad manifest accepted')
    with socketserver.TCPServer(('127.0.0.1',0),Handler) as peer:
        peer.positions=initial[:];peer.target=initial[:];peer.commands=[]
        thread=threading.Thread(target=peer.serve_forever,daemon=True);thread.start()
        output=Path(tempfile.mkdtemp(prefix='r01_mock_'))
        try:
            result=subprocess.run([sys.executable,str(FOLDER/'test/hardware_motion_probe.py'),
                '--execute','--mock-peer','--windows-python',sys.executable,
                '--upstream-port',str(peer.server_address[1]),'--report-dir',str(output)],timeout=100)
            assert result.returncode==0
            reports=list(output.glob('motion-*.json'));assert len(reports)==1
            report=json.loads(reports[0].read_text())
            assert report['origin']=='mock' and report['status']=='passed'
            assert report['motion_write_attempts']==13 and report['stop_write_attempts']==1
            assert sum(c['action']=='angle_mode' for c in peer.commands)==13
            assert sum(c['action']=='emergency_stop' for c in peer.commands)==1
            assert not any(c.get('params')==0 and c['action']=='emergency_stop' for c in peer.commands)
            print('PASS R01 probe: 12 narrow move/return goals, progress cancel, one stop, lock rejection; NO HARDWARE',flush=True)
        finally:
            peer.shutdown();thread.join(timeout=2)


if __name__=='__main__':main()
