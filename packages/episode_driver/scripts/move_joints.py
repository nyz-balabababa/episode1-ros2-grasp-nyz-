#!/usr/bin/env python3
"""Motion client: simulation rad/s OR explicit SDK speed ratio; targets are source-order radians."""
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
    parser.add_argument('--positions', nargs=6, type=float, default=[.4, -.2, .1, 0, 0, 0])
    speed = parser.add_mutually_exclusive_group()
    speed.add_argument('--speed', type=float, help='simulation rad/s (default .3)')
    speed.add_argument('--speed-ratio', type=float, help='SDK vendor ratio; does not convert rad/s')
    parser.add_argument('--cancel-after', type=float, default=0)
    parser.add_argument('--namespace', default='')
    args = parser.parse_args()
    if not math.isfinite(args.cancel_after) or args.cancel_after < 0:
        parser.error('--cancel-after must be finite and nonnegative')
    rclpy.init()
    node = rclpy.create_node('motion_demo_client', namespace=args.namespace)
    client = ActionClient(node, MoveJoints, 'move_joints')
    try:
        if not client.wait_for_server(timeout_sec=5):
            raise TimeoutError('move_joints server unavailable')
        goal = MoveJoints.Goal(positions=args.positions,
            speed_rad_s=(0.0 if args.speed_ratio is not None else (.3 if args.speed is None else args.speed)),
            speed_ratio=(0.0 if args.speed_ratio is None else args.speed_ratio))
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
