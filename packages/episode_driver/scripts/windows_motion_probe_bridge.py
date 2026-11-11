#!/usr/bin/env python3
"""R01 调试专用限权桥：读取＋清单中按顺序的小幅关节目标＋一次急停。
默认启动不使用本桥。拒绝复位、回零、夹爪、自由模式和清单外运动，不自动重试。
"""
import argparse
import json
import math
from pathlib import Path
import socketserver
import struct
import subprocess

LIMITS = [340., 180., 163., 335., 220., 335.]
WINDOWS_QUERY = r"""
import json,socket,struct,sys,math
port=int(sys.argv[1]); command=json.loads(sys.argv[2]); expected=json.loads(sys.argv[3])
def exact(c,n):
    b=bytearray()
    while len(b)<n:
        p=c.recv(n-len(b))
        if not p:raise ConnectionError('upstream frame incomplete')
        b.extend(p)
    return bytes(b)
def query(command):
    with socket.create_connection(('127.0.0.1',port),timeout=.75) as c:
        c.settimeout(.75)
        b=json.dumps(command,separators=(',',':')).encode();c.sendall(struct.pack('!Q',len(b))+b)
        n=struct.unpack('!Q',exact(c,8))[0]
        if not 0<n<=65536:raise ValueError('invalid frame size')
        b=exact(c,n);json.loads(b);return b
if command['action']=='angle_mode':
    p,ratio=command['params']
    if len(p)!=6 or not all(type(x) in (int,float) and math.isfinite(x) and 0<=x<=limit for x,limit in zip(p,[340,180,163,335,220,335])) or not .005<=ratio<=.02:raise ValueError('unsafe motion parameters')
    actual=json.loads(query({'action':'get_motor_angles'}))
    if not isinstance(actual,list) or len(actual)!=6 or any(type(x) not in (int,float) or not math.isfinite(x) or abs(x-t)>.3 for x,t in zip(actual,expected)):raise ValueError('live position differs from planned start; motion not sent')
elif command not in ({'action':'get_motor_angles'},{'action':'emergency_stop','params':1}):raise ValueError('action not allowed')
sys.stdout.buffer.write(query(command))
"""


def exact(c,n):
    b=bytearray()
    while len(b)<n:
        p=c.recv(n-len(b))
        if not p:raise ConnectionError('downstream frame incomplete')
        b.extend(p)
    return bytes(b)


def same_command(command, approved):
    if not isinstance(command,dict) or set(command)!={'action','params'} or command.get('action')!='angle_mode':return False
    params=command['params']
    if not isinstance(params,list) or len(params)!=2 or not isinstance(params[0],list) or len(params[0])!=6:return False
    numbers=params[0]+[params[1]]
    target=approved['positions_deg']+[approved['speed_ratio']]
    return all(type(a) in (int,float) and math.isfinite(a) and abs(a-b)<=1e-6 for a,b in zip(numbers,target))


def validate_manifest(manifest):
    initial=manifest['initial_deg'];commands=manifest['commands']
    if len(initial)!=6 or not all(type(x) in (int,float) and math.isfinite(x) and 0<=x<=m for x,m in zip(initial,LIMITS)) or not 1<=len(commands)<=16:raise ValueError('invalid initial/command list')
    previous=initial
    for i,item in enumerate(commands):
        target=item['positions_deg'];ratio=item['speed_ratio']
        if len(target)!=6 or not all(type(x) in (int,float) and math.isfinite(x) and 0<=x<=m for x,m in zip(target,LIMITS)) or not .005<=ratio<=.02:raise ValueError('outside documented bounds')
        changed=[j for j in range(6) if abs(target[j]-previous[j])>1e-5]
        if len(changed)!=1:raise ValueError('each target must change exactly one joint')
        j=changed[0]
        #最终取消验证最多单轴 2°；普通逐轴验证最多 1°，不扩大为厂家全范围测试。
        cancel_step=i==len(commands)-1 and item.get('purpose')=='cancel_stop'
        allowed=2.01 if cancel_step else 1.01
        if abs(target[j]-previous[j])>allowed or any(abs(target[k]-initial[k])>(allowed if k==j else 1.01) for k in range(6)):raise ValueError('probe exceeds narrow test envelope')
        item['expected_start_deg']=previous[:]
        previous=target
    return manifest


class ProbeServer(socketserver.TCPServer):
    allow_reuse_address=True
    def __init__(self,address,options,manifest):
        self.options=options;self.manifest=manifest;self.next_motion=0;self.stop_used=False
        super().__init__(address,Handler)


class Handler(socketserver.BaseRequestHandler):
    #先消耗清单项再查询上游，响应丢失也不允许重发；每次运动前再次读真实起点。
    def handle(self):
        self.request.settimeout(1.)
        try:
            size=struct.unpack('!Q',exact(self.request,8))[0]
            if not 0<size<=2048:raise ValueError('invalid downstream size')
            command=json.loads(exact(self.request,size));s=self.server;expected=[]
            if command=={'action':'get_motor_angles'}:pass
            elif command=={'action':'emergency_stop','params':1} and type(command.get('params')) is int and s.next_motion>0 and not s.stop_used:
                s.stop_used=True;print('STOP_WRITE_CONSUMED',flush=True)
            elif s.next_motion<len(s.manifest['commands']) and same_command(command,s.manifest['commands'][s.next_motion]) and not s.stop_used:
                entry=s.manifest['commands'][s.next_motion];expected=entry['expected_start_deg'];s.next_motion+=1
                print('MOTION_WRITE_CONSUMED index='+str(s.next_motion)+' target='+json.dumps(entry['positions_deg']),flush=True)
            else:raise ValueError('probe bridge rejects unlisted, repeated or reset command')
            reply=subprocess.run([s.options.windows_python,'-B','-u','-c',WINDOWS_QUERY,str(s.options.upstream_port),json.dumps(command),json.dumps(expected)],capture_output=True,timeout=2.5,check=True)
            payload=reply.stdout;json.loads(payload)
            if command['action']!='get_motor_angles':print('PROBE_RESPONSE '+command['action']+' '+payload.decode(),flush=True)
        except (OSError,ValueError,subprocess.SubprocessError) as error:
            detail=error.stderr.decode(errors='replace')[-600:] if isinstance(error,subprocess.CalledProcessError) else str(error)
            print('PROBE_REJECT_OR_ERROR '+detail,flush=True)
            payload=b'null'
        try:self.request.sendall(struct.pack('!Q',len(payload))+payload)
        except OSError:pass


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest',type=Path,required=True)
    parser.add_argument('--windows-python',default='/mnt/d/anconda3/python.exe')
    parser.add_argument('--upstream-port',type=int,default=12345)
    parser.add_argument('--port',type=int,default=0)
    args=parser.parse_args()
    if not Path(args.windows_python).is_file() or not 1<=args.upstream_port<=65535 or not 0<=args.port<=65535:parser.error('invalid executable/ports')
    manifest=validate_manifest(json.loads(args.manifest.read_text()))
    with ProbeServer(('127.0.0.1',args.port),args,manifest) as server:
        print('MOTION_PROBE_READY port='+str(server.server_address[1]),flush=True)
        try:server.serve_forever(poll_interval=.1)
        except KeyboardInterrupt:pass


if __name__=='__main__':main()
