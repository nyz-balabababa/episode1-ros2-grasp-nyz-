#!/usr/bin/env python3
"""旧模拟演示入口停用：防止主 SDK 学习路线误用固定模拟路点。"""
import sys

if __name__ == '__main__':
    print('No commands sent. Simulation demo moved to: ros2 run episode_driver sim_baseline_demo.py',
          file=sys.stderr)
    raise SystemExit(2)
