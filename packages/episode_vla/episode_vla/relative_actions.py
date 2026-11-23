"""LeRobot/OpenPI relative trajectory convention, adapted to the Episode1 wire.

Reference: https://huggingface.co/docs/lerobot/action_representations
Every future arm target references the SAME measured state at observation time.
The gripper stays absolute. Convert BEFORE normalization and invert AFTER decode.
"""
import numpy as np

RELATIVE_JOINTS = "relative_joint6_absolute_gripper_v1"

def relative_joint_actions(absolute, measured):
    action = np.asarray(absolute, dtype=np.float32).copy()
    state = np.asarray(measured, dtype=np.float32)
    if action.ndim != 2 or action.shape[1] != 7 or state.shape != (7,):
        raise ValueError("Expected N x 7 actions and a seven-dimensional measured anchor")
    if not np.isfinite(action).all() or not np.isfinite(state).all():
        raise ValueError("Nonfinite relative action or measured anchor")
    action[:, :6] -= state[:6]
    return action

def absolute_joint_actions(relative, measured):
    action = np.asarray(relative, dtype=np.float32).copy()
    state = np.asarray(measured, dtype=np.float32)
    if action.ndim != 2 or action.shape[1] != 7 or state.shape != (7,):
        raise ValueError("Expected N x 7 actions and a seven-dimensional measured anchor")
    if not np.isfinite(action).all() or not np.isfinite(state).all():
        raise ValueError("Nonfinite relative action or measured anchor")
    action[:, :6] += state[:6]
    return action
