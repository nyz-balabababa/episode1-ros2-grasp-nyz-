#!/usr/bin/env python3
"""SDK Action 客户端：显式输入厂家关节顺序的六个弧度目标和速度比例。"""
import argparse
import math
import time
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from episode_interfaces.action import MoveJoints


def await_future(node, future, timeout):
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        raise TimeoutError('No response before deadline; goal state must be checked')
    return future.result()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--positions', nargs=6, type=float, required=True,
                        help='six absolute SDK joint targets in radians; no default hardware pose')
    parser.add_argument('--speed-ratio', type=float, required=True,
                        help='explicit vendor speed ratio; must satisfy server limits')
    parser.add_argument('--cancel-after', type=float, default=0)
    parser.add_argument('--namespace', default='')
    args = parser.parse_args()
    if not math.isfinite(args.cancel_after) or args.cancel_after < 0:
        parser.error('--cancel-after must be finite and nonnegative')
    if not all(math.isfinite(value) for value in args.positions):
        parser.error('--positions must contain six finite values')
    if not math.isfinite(args.speed_ratio) or not 0 < args.speed_ratio <= 1:
        parser.error('--speed-ratio must be finite and in (0, 1]')
    rclpy.init()
    node = rclpy.create_node('motion_demo_client', namespace=args.namespace)
    client = ActionClient(node, MoveJoints, 'move_joints')
    try:
        if not client.wait_for_server(timeout_sec=5):
            raise TimeoutError('move_joints server unavailable')
        goal = MoveJoints.Goal(positions=args.positions,
            speed_rad_s=0.0, speed_ratio=args.speed_ratio)
        handle = await_future(node, client.send_goal_async(goal,
            feedback_callback=lambda msg: print(
                'FEEDBACK', list(msg.feedback.current_positions),
                'max_error_rad=', round(msg.feedback.max_error_rad, 4))), 5)
        if not handle.accepted:
            print('REJECTED: see server log for validation/busy reason')
            return 2
        print('ACCEPTED')
        result = handle.get_result_async()
        start = time.monotonic()
        cancel_sent = False
        while not result.done():
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = time.monotonic()-start
            if args.cancel_after > 0 and elapsed >= args.cancel_after and not cancel_sent:
                response = await_future(node, handle.cancel_goal_async(), 5)
                print('CANCEL RESPONSE:', bool(response.goals_canceling))
                cancel_sent = True
            if elapsed > 60:
                # Attempt cancellation; do not claim the backend stopped without a result.
                await_future(node, handle.cancel_goal_async(), 5)
                raise TimeoutError('Result deadline exceeded; cancellation requested, final state unknown')
        outcome = result.result()
        names = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
                 GoalStatus.STATUS_CANCELED: 'CANCELED', GoalStatus.STATUS_ABORTED: 'ABORTED'}
        print(names.get(outcome.status, str(outcome.status)), outcome.result.message,
              list(outcome.result.final_positions))
        return 0 if outcome.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED) else 2
    except (TimeoutError, KeyboardInterrupt) as error:
        print(str(error) or 'Client interrupted; this alone does not cancel the target')
        return 2
    finally:
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
