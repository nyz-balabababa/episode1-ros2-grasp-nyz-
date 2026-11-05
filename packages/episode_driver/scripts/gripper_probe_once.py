#!/usr/bin/env python3
"""现场确认空载安全后，仅通过原 set_gripper Service 发送一次明确舵机角度；不移动六轴。"""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from episode_interfaces.srv import SetGripper
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--angle-deg', type=int, required=True)
    parser.add_argument('--confirm-empty-clear', action='store_true',
                        help='operator has explicitly confirmed empty gripper and clear surroundings')
    parser.add_argument('--windows-python', default='/mnt/d/anconda3/python.exe')
    parser.add_argument('--windows-port', type=int, default=12345)
    parser.add_argument('--report-dir', type=Path, required=True)
    args = parser.parse_args()
    if not args.confirm_empty_clear or not 0 <= args.angle_deg <= 110:
        parser.error('requires explicit empty/clear confirmation and approved angle in [0,110]')
    if not 1 <= args.windows_port <= 65535 or not Path(args.windows_python).is_file():
        parser.error('invalid upstream port or Windows Python path')
    args.report_dir.mkdir(parents=True, exist_ok=True)
    run_id = uuid.uuid4().hex[:10]
    report_path = args.report_dir / ('probe-' + run_id + '.json')
    report = {'time': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
              'approved_angle_deg': args.angle_deg, 'operator_confirmed_empty_clear': True,
              'ros_request_sent': False, 'normal_writes_enabled': False,
              'physical_motion_observed': 'awaiting_operator', 'status': 'not_sent',
              'full_open_closed_calibration': False}
    #发送前排他创建证据文件，避免重复运行覆盖上一次记录。
    output = report_path.open('x', encoding='utf-8')
    prefix = Path(get_package_prefix('episode_driver')) / 'lib/episode_driver'
    share = Path(get_package_share_directory('episode_driver'))
    log_dir = Path(tempfile.mkdtemp(prefix='episode_gripper_probe_'))
    report['logs'] = str(log_dir)
    bridge_log = (log_dir / 'bridge.log').open('w+')
    sdk_log = (log_dir / 'sdk.log').open('w')
    bridge = launch = node = None
    code = 2
    rclpy.init()
    try:
        bridge = subprocess.Popen([sys.executable, '-u', str(prefix / 'windows_gripper_probe_bridge.py'),
                                   '--windows-python', args.windows_python, '--listen-port', '0',
                                   '--upstream-port', str(args.windows_port), '--angle-deg', str(args.angle_deg)],
                                  stdout=bridge_log, stderr=subprocess.STDOUT, start_new_session=True)
        end = time.monotonic() + 5
        ready = ''
        while time.monotonic() < end:
            bridge_log.seek(0)
            ready = bridge_log.read()
            if 'GRIPPER_PROBE_BRIDGE_READY' in ready:
                break
            if bridge.poll() is not None:
                raise RuntimeError('probe bridge failed: ' + ready)
            time.sleep(.05)
        else:
            raise TimeoutError('probe bridge startup timeout')
        port = int(ready.split('port=')[1].split()[0])
        config = yaml.safe_load((share / 'config/sdk_episode1_readonly.yaml').read_text())
        parameters = config['/**']['ros__parameters']
        parameters['sdk_enable_commands'] = False
        parameters['sdk_gripper_probe_angle_deg'] = args.angle_deg
        config_path = log_dir / 'probe.yaml'
        config_path.write_text(yaml.safe_dump(config))
        namespace = '/gripper_probe_' + run_id
        launch = subprocess.Popen(['ros2', 'launch', 'episode_description', 'sdk_motion.launch.py',
                                   'rviz:=false', 'namespace:=' + namespace, 'sdk_ip:=127.0.0.1',
                                   'sdk_port:=' + str(port), 'sdk_config:=' + str(config_path)],
                                  stdout=sdk_log, stderr=subprocess.STDOUT, start_new_session=True)
        node = rclpy.create_node('gripper_probe_client', namespace=namespace)
        health, joints = [], []
        node.create_subscription(DiagnosticArray, 'state_health', health.append, 10)
        node.create_subscription(JointState, 'sdk_joint_states', joints.append, 10)
        client = node.create_client(SetGripper, 'set_gripper')
        params = node.create_client(GetParameters, 'episode_motion_server/get_parameters')
        def wait(future, seconds=8):
            rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
            if not future.done():
                raise TimeoutError('response timeout; no retry, physical result unknown')
            return future.result()
        end = time.monotonic() + 15
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if health and health[-1].status[0].message == 'READY' and len(joints) >= 3:
                break
            if bridge.poll() is not None or launch.poll() is not None:
                raise RuntimeError('probe bridge or SDK chain exited')
        else:
            raise TimeoutError('no fresh SDK joint state; no gripper request sent')
        if not client.wait_for_service(timeout_sec=2) or not params.wait_for_service(timeout_sec=2):
            raise TimeoutError('required ROS service unavailable')
        values = wait(params.call_async(GetParameters.Request(
            names=['sdk_enable_commands', 'sdk_gripper_probe_angle_deg']))).values
        if values[0].bool_value or values[1].integer_value != args.angle_deg:
            raise RuntimeError('probe parameters mismatch; no command sent')
        report['joint_positions_before_rad'] = list(joints[-1].position)
        print('SENDING_ONCE set_gripper(opening=1 test trigger) -> servo_gripper(' +
              str(args.angle_deg) + '); joint writes disabled; no retry', flush=True)
        report['ros_request_sent'] = True
        #全脚本唯一一次夹爪请求；opening=1 在显式 probe 配置下仅触发固定角度，不是全开标定。
        response = wait(client.call_async(SetGripper.Request(opening=1.0)))
        report.update(status='acknowledged' if response.success else 'failed',
                      service_success=response.success, message=response.message,
                      current_opening_valid=response.current_opening_valid,
                      current_opening=response.current_opening if math.isfinite(response.current_opening) else None)
        #仅留出现场观察时间，不把等待当成到位或抓取成功判据，不发送任何后续动作。
        end = time.monotonic() + 1.2
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        report['joint_positions_after_rad'] = list(joints[-1].position)
        bridge_log.flush()
        bridge_log.seek(0)
        audit = bridge_log.read()
        report['upstream_write_attempts'] = audit.count('PROBE_WRITE_CONSUMED')
        report['upstream_response_lines'] = [line for line in audit.splitlines() if 'PROBE_UPSTREAM_RESPONSE' in line]
        if report['upstream_write_attempts'] != 1:
            raise RuntimeError('unexpected upstream write count; no retry')
        code = 0 if response.success else 2
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = str(error) or 'interrupted'
        if report['ros_request_sent']:
            report['status'] = 'uncertain'
    finally:
        #先结束 ROS 链，再关闭限权桥；不主动发复位或额外夹爪动作。
        for process in (launch, bridge):
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        bridge_log.close()
        sdk_log.close()
        with output:
            json.dump(report, output, ensure_ascii=False, indent=2, allow_nan=False)
            output.write('\n')
        print('PROBE_RESULT', json.dumps(report, ensure_ascii=False), flush=True)
        print('REPORT', report_path, flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
