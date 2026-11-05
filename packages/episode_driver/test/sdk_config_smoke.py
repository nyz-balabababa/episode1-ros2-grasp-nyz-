#!/usr/bin/env python3
"""Fail-closed startup configuration checks: process exits before any timer/connection."""
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix


def main():
    logs = Path(os.environ.get('SDK_LOG_DIR', '/tmp/episode_sdk'))
    logs.mkdir(parents=True, exist_ok=True)
    executable = Path(get_package_prefix('episode_driver'))/'lib/episode_driver/motion_server'
    cases = [
        ('bad-gripper-probe', ['sdk_gripper_probe_angle_deg:=111'], 'gripper probe requires'),
        ('probe-with-general-writes', ['sdk_gripper_probe_angle_deg:=85', 'sdk_enable_commands:=true'], 'gripper probe requires'),
        ('missing-limits', ['sdk_enable_commands:=true'], 'six calibrated'),
        ('unknown-unit', ['sdk_angle_unit:=unknown'], 'sdk_angle_unit'),
        ('unknown-ack', ['sdk_ack_policy:=unknown'], 'sdk_ack_policy'),
        ('bad-port', ['sdk_port:=0'], 'sdk_port'),
        ('bad-timeout', ['sdk_timeout_ms:=0'], 'sdk_timeout_ms'),
        ('bad-ratio', ['sdk_max_speed_ratio:=0.0'], 'sdk_max_speed_ratio'),
        ('sim-backend-in-sdk', ['backend:=sim'], 'SDK-only'),
        ('bad-tolerance', ['sdk_goal_tolerance_rad:=0.0'], 'tolerance'),
    ]
    for name, parameters, expected in cases:
        arguments = [str(executable), '--ros-args']
        for parameter in parameters:
            arguments.extend(['-p', parameter])
        answer = subprocess.run(arguments, text=True, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=8)
        (logs / ('config-'+name+'.log')).write_text(answer.stdout)
        assert answer.returncode == 2 and expected in answer.stdout, answer.stdout
        print('PASS startup rejects '+name, flush=True)
    print('ALL SDK CONFIGURATION CHECKS PASSED; no TCP polling started.', flush=True)


if __name__ == '__main__':
    main()
