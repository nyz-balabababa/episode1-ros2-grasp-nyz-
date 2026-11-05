#!/usr/bin/env python3
"""D07: finite simulation showcase, stop on failure and save an exclusive JSON report."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from episode_interfaces.action import MoveJoints
from episode_interfaces.srv import SetGripper


VERSION = 'sim-baseline-0.1'


class BaselineDemo:
    def __init__(self, namespace, timeout):
        self.node = rclpy.create_node('baseline_demo', namespace=namespace)
        self.timeout = timeout
        self.health = None
        self.health_received = 0.
        self.active = None
        self.active_result = None
        self.goal_submission_pending = False
        self.subscription = self.node.create_subscription(
            DiagnosticArray, 'state_health', self.on_health, 10)
        self.action = ActionClient(self.node, MoveJoints, 'move_joints')
        self.gripper = self.node.create_client(SetGripper, 'set_gripper')

    def on_health(self, message):
        # Only this namespace's monitor, and only a simulator report, can satisfy preflight.
        expected = self.node.get_namespace().rstrip('/')+'/episode_state_monitor'
        for status in message.status:
            if status.name == expected and status.hardware_id == 'software_simulation':
                self.health = status.message
                self.health_received = time.monotonic()

    def wait(self, future):
        end = time.monotonic()+self.timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
        if not future.done():
            raise TimeoutError('response deadline exceeded; no automatic command retry')
        return future.result()

    def require_ready(self):
        end = time.monotonic()+self.timeout
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if self.health == 'READY' and time.monotonic()-self.health_received < .5:
                return
        raise TimeoutError('fresh simulated READY state unavailable; last state='+str(self.health))

    def preflight(self):
        if not self.action.wait_for_server(timeout_sec=self.timeout):
            raise TimeoutError('move_joints Action unavailable')
        if not self.gripper.wait_for_service(timeout_sec=self.timeout):
            raise TimeoutError('set_gripper Service unavailable')
        self.require_ready()

    def set_opening(self, step, opening):
        self.require_ready()
        response = self.wait(self.gripper.call_async(SetGripper.Request(opening=opening)))
        step.update(request={'opening': opening}, success=response.success,
                    message=response.message, current_opening=response.current_opening)
        if not response.success:
            raise RuntimeError('gripper setting failed: '+response.message)

    def move(self, step, positions):
        self.require_ready()
        feedback = {'count': 0}

        def on_feedback(message):
            feedback['count'] += 1
            feedback['last_max_error_rad'] = message.feedback.max_error_rad

        step['request'] = {'positions': positions, 'speed_rad_s': .5}
        self.goal_submission_pending = True
        self.active = self.wait(self.action.send_goal_async(
            MoveJoints.Goal(positions=positions, speed_rad_s=.5),
            feedback_callback=on_feedback))
        self.goal_submission_pending = False
        if not self.active.accepted:
            self.active = None
            step['result'] = 'REJECTED'
            raise RuntimeError('motion goal rejected; see motion server log')
        self.active_result = self.active.get_result_async()
        outcome = self.wait(self.active_result)
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_ABORTED: 'ABORTED', GoalStatus.STATUS_CANCELED: 'CANCELED'}
        step.update(result=names.get(outcome.status, str(outcome.status)),
                    message=outcome.result.message,
                    final_positions=list(outcome.result.final_positions), feedback=feedback)
        self.active = None
        self.active_result = None
        if outcome.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('motion ended '+step['result']+': '+outcome.result.message)

    def cancel_owned_goal(self):
        if self.active is None:
            if self.goal_submission_pending:
                return 'goal response unresolved; command may have been accepted; final state unknown'
            return 'no active owned goal'
        try:
            # Never cancel all goals: this tool only owns the handle it submitted.
            response = self.wait(self.active.cancel_goal_async())
            outcome = self.wait(self.active_result or self.active.get_result_async())
            self.active = None
            self.active_result = None
            return {'cancel_accepted': bool(response.goals_canceling),
                    'final_status': outcome.status,
                    'final_positions': list(outcome.result.final_positions)}
        except Exception as error:
            return 'final goal state unknown: '+str(error)

    def close(self):
        self.action.destroy()
        self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--namespace', default='')
    parser.add_argument('--timeout', type=float, default=12.)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout < .2 or args.timeout > 120:
        parser.error('--timeout must be finite and in [0.2, 120] seconds')
    run_id = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'-'+uuid.uuid4().hex[:8]
    path = args.report or Path.cwd()/'results'/('baseline-'+run_id+'.json')
    path.parent.mkdir(parents=True, exist_ok=True)
    # Reserve before contacting services. An existing report is never overwritten.
    try:
        output = path.open('x', encoding='utf-8')
    except FileExistsError:
        print('Report already exists; no commands sent:', path)
        return 2
    report = {'version': VERSION, 'run_id': run_id, 'simulation_only': True,
              'namespace': args.namespace, 'status': 'failed', 'steps': []}
    demo = None
    code = 2
    start = time.monotonic()
    rclpy.init()
    try:
        demo = BaselineDemo(args.namespace, args.timeout)
        demo.preflight()
        print('PREFLIGHT READY: simulation data available', flush=True)
        operations = [
            ('open_gripper', 'gripper', 1.),
            ('move_A', 'move', [.3, -.2, .1, 0., 0., 0.]),
            ('close_gripper', 'gripper', 0.),
            ('move_B', 'move', [0., .25, -.1, 0., 0., 0.]),
            ('release_gripper', 'gripper', 1.),
            ('return_zero', 'move', [0.]*6)]
        for name, kind, value in operations:
            step = {'name': name, 'kind': kind, 'success': False}
            report['steps'].append(step)
            step_start = time.monotonic()
            try:
                if kind == 'move':
                    demo.move(step, value)
                else:
                    demo.set_opening(step, value)
                step['success'] = True
            finally:
                step['elapsed_s'] = round(time.monotonic()-step_start, 4)
            print('PASS', name, flush=True)
        report['status'] = 'passed'
        code = 0
    except (Exception, KeyboardInterrupt) as error:
        report['error'] = str(error) or 'client interrupted'
        if demo is not None:
            report['cleanup'] = demo.cancel_owned_goal()
        print('STOP:', report['error'], flush=True)
    finally:
        report['elapsed_s'] = round(time.monotonic()-start, 4)
        if demo is not None:
            demo.close()
        if rclpy.ok():
            rclpy.shutdown()
        with output:
            json.dump(report, output, ensure_ascii=False, indent=2, allow_nan=False)
            output.write('\n')
        print('REPORT:', path.resolve(), flush=True)
    return code


if __name__ == '__main__':
    raise SystemExit(main())
