#!/usr/bin/env python3
"""D07 installed-entrypoint checks with owned simulator processes and reports."""
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import rclpy
from rclpy.action import ActionClient
from std_srvs.srv import SetBool
from episode_interfaces.action import MoveJoints


def main():
    run_id = uuid.uuid4().hex[:8]
    namespace = '/d07_'+run_id
    logs = Path(os.environ.get('D07_LOG_DIR', '/tmp/episode_d07'))
    logs.mkdir(parents=True, exist_ok=True)
    log = (logs/'baseline-server.log').open('w')
    process = subprocess.Popen(['ros2', 'launch', 'episode_description',
        'sim_reliability.launch.py', 'rviz:=false', 'namespace:='+namespace,
        'goal_timeout_s:=2.0', 'state_timeout_s:=0.3'],
        stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('baseline_test', namespace=namespace)
    action = ActionClient(node, MoveJoints, 'move_joints')
    toggles = {name: node.create_client(SetBool, name) for name in
               ('set_simulated_stall', 'set_simulated_connection')}

    def toggle(name, value):
        assert toggles[name].wait_for_service(timeout_sec=8)
        future = toggles[name].call_async(SetBool.Request(data=value))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5)
        assert future.done() and future.result().success

    def run(label, timeout=4.):
        path = logs/(label+'-'+run_id+'.json')
        result = subprocess.run(['ros2', 'run', 'episode_driver', 'sim_baseline_demo.py',
            '--namespace', namespace, '--timeout', str(timeout), '--report', str(path)],
            capture_output=True, text=True, timeout=30)
        (logs/(label+'-client.log')).write_text(result.stdout+result.stderr)
        report = json.loads(path.read_text())
        return result, report, path

    try:
        assert action.wait_for_server(timeout_sec=12)
        normal, report, path = run('normal')
        assert normal.returncode == 0, normal.stdout+normal.stderr
        assert report['status'] == 'passed' and report['simulation_only']
        assert [x['name'] for x in report['steps']] == [
            'open_gripper', 'move_A', 'close_gripper', 'move_B', 'release_gripper', 'return_zero']
        assert all(x['success'] for x in report['steps'])
        assert max(abs(q) for q in report['steps'][-1]['final_positions']) <= .001
        print('PASS installed baseline entrypoint completes six steps and writes result JSON', flush=True)

        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        existing = subprocess.run(['ros2', 'run', 'episode_driver', 'sim_baseline_demo.py',
            '--namespace', namespace, '--report', str(path)], capture_output=True,
            text=True, timeout=6)
        assert existing.returncode == 2 and 'no commands sent' in existing.stdout
        assert hashlib.sha256(path.read_bytes()).hexdigest() == digest
        print('PASS existing report refused before commands; content preserved', flush=True)

        toggle('set_simulated_stall', True)
        failure, report, _ = run('task-timeout')
        assert failure.returncode == 2 and report['status'] == 'failed'
        assert len(report['steps']) == 2, 'continued sequence after failed motion'
        assert report['steps'][-1]['result'] == 'ABORTED'
        assert 'timeout' in report['error']
        print('PASS task timeout stops sequence at move_A and records failure', flush=True)

        # Client deadline shorter than server deadline: it must cancel its own goal.
        failure, report, _ = run('client-timeout', timeout=.4)
        assert failure.returncode == 2 and report['status'] == 'failed'
        assert isinstance(report['cleanup'], dict), report
        assert report['cleanup']['final_status'] == 5  # GoalStatus.STATUS_CANCELED
        print('PASS client wait timeout requests cancellation and records final state', flush=True)
        toggle('set_simulated_stall', False)

        toggle('set_simulated_connection', False)
        time.sleep(.5)
        failure, report, _ = run('no-state', timeout=.5)
        assert failure.returncode == 2 and report['status'] == 'failed'
        assert not report['steps']
        assert 'READY state unavailable' in report['error']
        print('PASS stale-state preflight prevents command sequence', flush=True)
        toggle('set_simulated_connection', True)
        recovery, report, _ = run('recovered')
        assert recovery.returncode == 0 and report['status'] == 'passed'
        print('PASS restored simulator accepts a new full demonstration', flush=True)
        print('D07 baseline checks passed (simulation only).', flush=True)
    finally:
        action.destroy()
        node.destroy_node()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        log.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
