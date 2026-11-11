#!/usr/bin/env python3
"""R01 有限真机验证工具；不会被 colcon test 自动运行。需显式 --execute，默认配置仍只读。
现场授权后：各轴 +1°/返回起点，最后 J2 +2°过程请求取消/停止；--stop-only 只补测停止；不自动解急停。
"""
import argparse
from datetime import datetime
from zoneinfo import ZoneInfo
import importlib.util
import json
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
import rclpy
from action_msgs.msg import GoalStatus
from rcl_interfaces.srv import GetParameters
import yaml
from sdk_smoke import Harness


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true')
    parser.add_argument('--windows-python',default='/mnt/d/anconda3/python.exe')
    parser.add_argument('--upstream-port',type=int,default=12345)
    parser.add_argument('--mock-peer',action='store_true')
    parser.add_argument('--stop-only',action='store_true',help='只验证 J2 +2°中的取消，不重复各轴往返')
    parser.add_argument('--report-dir',type=Path,required=True)
    args=parser.parse_args()
    if not args.execute or (args.mock_peer and args.upstream_port==12345):parser.error('explicit execute required; mock must use random port')
    folder=Path(__file__).resolve().parents[1]
    spec=importlib.util.spec_from_file_location('motion_gate',folder/'scripts/windows_motion_probe_bridge.py')
    gate=importlib.util.module_from_spec(spec);spec.loader.exec_module(gate)
    run_id=uuid.uuid4().hex[:10];logs=Path(tempfile.mkdtemp(prefix='episode_r01_motion_'))
    args.report_dir.mkdir(parents=True,exist_ok=True)
    output=args.report_dir/('motion-'+run_id+'.json')
    report={'time':datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),'origin':'mock' if args.mock_peer else 'actual_hardware','status':'not_started','logs':str(logs),'steps':[],'automatic_reset_sent':False}
    def direct(command):
        q=subprocess.run([args.windows_python,'-B','-u','-c',gate.WINDOWS_QUERY,str(args.upstream_port),json.dumps(command),'[]'],capture_output=True,timeout=3,check=True)
        return json.loads(q.stdout)
    initial=direct({'action':'get_motor_angles'})
    if not isinstance(initial,list) or len(initial)!=6:raise RuntimeError('no real initial joints')
    commands=[]
    for j in ([] if args.stop_only else [5,4,3,2,1,0]):
        target=initial[:];target[j]+=1.
        commands.extend([{'positions_deg':target,'speed_ratio':.01,'purpose':'J'+str(j+1)+'_plus1'}, {'positions_deg':initial[:],'speed_ratio':.01,'purpose':'J'+str(j+1)+'_return'}])
    stop_joint=1
    target=initial[:];target[stop_joint]+=2.
    commands.append({'positions_deg':target,'speed_ratio':.005,'purpose':'cancel_stop'})
    manifest=gate.validate_manifest({'initial_deg':initial,'commands':commands})
    manifest_path=logs/'approved.json';manifest_path.write_text(json.dumps(manifest,indent=2))
    report.update(initial_deg=initial,manifest=manifest,stop_only=args.stop_only,stop_joint=stop_joint+1)
    #发送前创建记录，保留明确目标清单；不是把厂家全范围开放给任意客户端。
    output.write_text(json.dumps(report,indent=2)+'\n')
    bridge=launch=harness=None
    bridge_log=(logs/'bridge.log').open('w+');ros_log=(logs/'ros.log').open('w')
    rclpy.init()
    try:
        bridge=subprocess.Popen([sys.executable,'-u',str(folder/'scripts/windows_motion_probe_bridge.py'),'--manifest',str(manifest_path),'--windows-python',args.windows_python,'--upstream-port',str(args.upstream_port)],stdout=bridge_log,stderr=subprocess.STDOUT)
        end=time.monotonic()+5
        while time.monotonic()<end:
            bridge_log.seek(0);text=bridge_log.read()
            if 'MOTION_PROBE_READY' in text:break
            if bridge.poll() is not None:raise RuntimeError(text)
            time.sleep(.03)
        else:raise TimeoutError('probe bridge startup')
        port=int(text.split('port=')[1].split()[0])
        config=yaml.safe_load((folder/'config/sdk_episode1_readonly.yaml').read_text())
        p=config['/**']['ros__parameters']
        p.update(sdk_enable_commands=True,sdk_gripper_probe_angle_deg=-1,sdk_goal_tolerance_rad=.002,
                 sdk_stop_tolerance_rad=.001,sdk_max_speed_ratio=.02,goal_timeout_s=12.)
        cfg=logs/'probe.yaml';cfg.write_text(yaml.safe_dump(config))
        ns='/r01_probe_'+run_id
        launch=subprocess.Popen(['ros2','launch','episode_description','sdk_motion.launch.py','rviz:=false','namespace:='+ns,'sdk_port:='+str(port),'sdk_config:='+str(cfg)],stdout=ros_log,stderr=subprocess.STDOUT)
        harness=Harness(ns)
        assert harness.action.wait_for_server(timeout_sec=8)
        harness.expect_health('READY');harness.pump(3.)
        assert harness.health[-1].status[0].message=='READY'
        observed=[math.degrees(x) for x in harness.raw[-1].position]
        if max(abs(a-b) for a,b in zip(observed,initial))>.1:raise RuntimeError('arm moved since plan was frozen; nothing sent')
        #确认临时节点参数，其余正常入口配置未改。
        params=harness.node.create_client(GetParameters,'episode_motion_server/get_parameters')
        assert params.wait_for_service(timeout_sec=2)
        v=harness.wait(params.call_async(GetParameters.Request(names=['sdk_enable_commands','sdk_gripper_probe_angle_deg']))).values
        assert v[0].bool_value and v[1].integer_value==-1
        for index,item in enumerate(commands[:-1]):
            harness.expect_health('READY')
            print('PROBE_SENDING '+item['purpose']+' '+json.dumps(item['positions_deg']),flush=True)
            handle=harness.send([math.radians(x) for x in item['positions_deg']],ratio=item['speed_ratio'])
            if not handle.accepted:raise RuntimeError('goal rejected '+item['purpose'])
            result=harness.wait(handle.get_result_async(),seconds=18)
            actual=[math.degrees(x) for x in result.result.final_positions]
            step={'purpose':item['purpose'],'status':result.status,'message':result.result.message,'target_deg':item['positions_deg'],'actual_deg':actual}
            report['steps'].append(step);output.write_text(json.dumps(report,indent=2)+'\n')
            print('PROBE_RESULT '+json.dumps(step),flush=True)
            if result.status!=GoalStatus.STATUS_SUCCEEDED:raise RuntimeError('motion did not succeed; stop test sequence')
            if max(abs(a-b) for a,b in zip(actual,item['positions_deg']))>.12:raise RuntimeError('goal result outside test tolerance')
        feedback=[];item=commands[-1]
        handle=harness.send([math.radians(x) for x in item['positions_deg']],ratio=item['speed_ratio'],feedback=feedback.append)
        if not handle.accepted:raise RuntimeError('stop-test goal rejected')
        result_future=handle.get_result_async()
        def progressing():
            if result_future.done():return True
            if not feedback:return False
            q=math.degrees(feedback[-1].feedback.current_positions[stop_joint])
            return abs(q-initial[stop_joint])>=.1 and abs(q-item['positions_deg'][stop_joint])>=.8
        harness.until(progressing,seconds=8)
        if result_future.done():raise RuntimeError('goal arrived before cancellation; physical stop not demonstrated')
        pre_cancel=[math.degrees(x) for x in feedback[-1].feedback.current_positions]
        print('PROBE_CANCEL during observed J2 progress '+json.dumps(pre_cancel),flush=True)
        cancel=harness.wait(handle.cancel_goal_async());assert cancel.goals_canceling
        result=harness.wait(result_future,seconds=8)
        actual=[math.degrees(x) for x in result.result.final_positions]
        report['stop']={'status':result.status,'message':result.result.message,'before_cancel_deg':pre_cancel,'after_stop_deg':actual,'unreached_target_deg':item['positions_deg']}
        if result.status!=GoalStatus.STATUS_CANCELED:raise RuntimeError('stop not confirmed; physical state unknown')
        if abs(actual[stop_joint]-item['positions_deg'][stop_joint])<.5:raise RuntimeError('stop too near target to establish interruption')
        count=len(harness.raw);harness.pump(2.)
        after=harness.raw[count:]
        report['stop']['post_stop_max_change_deg']=max(abs(math.degrees(x)-a) for m in after for x,a in zip(m.position,actual))
        assert report['stop']['post_stop_max_change_deg']<.1
        #停止后业务故障锁拒绝新的目标；不清锁，不解除厂家急停，也不再运动。
        harness.expect_health('READY')
        rejected=harness.send([math.radians(x) for x in actual],ratio=.01)
        assert not rejected.accepted
        assert 'REJECTED: SDK fault locked' in (logs/'ros.log').read_text()
        report.update(status='passed',fault_lock_rejects_new_goal=True,final_deg=[math.degrees(x) for x in harness.raw[-1].position],stop_release_sent=False,stop_latch_feedback_available=False)
    except BaseException as error:
        report['status']='failed';report['error']=repr(error)
        print('PROBE_FAILURE '+repr(error),flush=True)
    finally:
        #ROS 先退出，后台未完成写任务由原后端尽力停止；桥保持到 ROS 完全退出。
        if launch and launch.poll() is None:
            launch.send_signal(signal.SIGINT)
            try:launch.wait(timeout=10)
            except subprocess.TimeoutExpired:launch.kill();launch.wait(timeout=3)
        if harness:harness.close()
        if bridge and bridge.poll() is None:
            bridge.send_signal(signal.SIGINT);bridge.wait(timeout=5)
        if rclpy.ok():rclpy.shutdown()
        bridge_log.seek(0);audit=bridge_log.read()
        report['motion_write_attempts']=audit.count('MOTION_WRITE_CONSUMED')
        report['stop_write_attempts']=audit.count('STOP_WRITE_CONSUMED')
        report['upstream_acknowledgements']=[x for x in audit.splitlines() if x.startswith('PROBE_RESPONSE')]
        report['all_probe_processes_closed']=all(x is None or x.poll() is not None for x in [launch,bridge])
        output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        bridge_log.close();ros_log.close()
        print('PROBE_REPORT '+str(output),flush=True)
        print('PROBE_STATUS '+report['status'],flush=True)
    return 0 if report['status']=='passed' else 2


if __name__=='__main__':raise SystemExit(main())
