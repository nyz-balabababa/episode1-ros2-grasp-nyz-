"""按源图像时间配对真实 get_T 读回；主机时间配对不等于硬件同步。"""
import numpy as np
from episode_sdk import rigid, pose_error


def pair_observation(stamp_ns, states, max_skew_ns=100_000_000):
    if type(stamp_ns) is not int or stamp_ns <= 0:
        raise ValueError('invalid image source timestamp')
    good = []
    for state in states:
        start, end = state['request_start_ns'], state['request_end_ns']
        if (not state.get('convention_verified') or type(start) is not int or type(end) is not int or
                end < start or end - start > max_skew_ns):
            continue
        row = dict(state)
        row['T_base_tool'] = rigid(row['T_base_tool'])
        row['midpoint'] = (start + end) // 2
        good.append(row)
    good.sort(key=lambda row: row['midpoint'])
    before = [s for s in good if s['request_end_ns'] <= stamp_ns]
    after = [s for s in good if s['request_start_ns'] >= stamp_ns]
    if not before or not after:
        raise ValueError('need SDK readbacks on both sides of image source time')
    left, right = before[-1], after[0]
    if stamp_ns - left['request_start_ns'] > max_skew_ns or right['request_end_ns'] - stamp_ns > max_skew_ns:
        raise ValueError('SDK/image pairing exceeds 100 ms uncertainty budget')
    window = [s for s in good if left['midpoint'] - 500_000_000 <= s['midpoint'] <= right['midpoint']]
    if len(window) < 3 or window[-1]['midpoint'] - window[0]['midpoint'] < 200_000_000:
        raise ValueError('need a stationary readback history of at least 200 ms')
    for state in window:
        dp, dr = pose_error(left['T_base_tool'], state['T_base_tool'])
        if dp > .0005 or dr > .005:
            raise ValueError('robot moved during capture window')
    best = min((left, right), key=lambda row: abs(row['midpoint'] - stamp_ns))
    return {'T_base_tool': best['T_base_tool'].tolist(), 'robot_stamp_ns': best['midpoint'],
            'image_stamp_ns': stamp_ns, 'stationary_capture': True,
            'pairing_semantics': 'host_query_bracket_not_hardware_sync',
            'robot_request_start_ns': best['request_start_ns'], 'robot_request_end_ns': best['request_end_ns'],
            'bracket_request_start_ns': left['request_start_ns'], 'bracket_request_end_ns': right['request_end_ns']}
