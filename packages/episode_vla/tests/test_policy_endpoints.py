"""Regression checks for the optional gripper command endpoint mapping."""
import numpy as np
import pytest
import torch
from episode_vla.policy import SmolVLAPolicyAdapter


class FakeModel:
    def reset(self):
        pass

    def predict_action_chunk(self, batch):
        return None


class FakeProcessor:
    def __init__(self, actions):
        self.actions = actions

    def batch(self, *args, **kwargs):
        return {}

    def decode(self, _):
        return self.actions[None].copy()


@pytest.mark.parametrize("margin", [0., .15])
def test_endpoint_mapping_preserves_joint_commands(margin):
    openings = np.array([-.1, 0., .1, .15, .2, .5, .8, .85, .9, 1., 1.1])
    actions = np.column_stack([np.tile(np.arange(6), (len(openings), 1)), openings])
    policy = SmolVLAPolicyAdapter.__new__(SmolVLAPolicyAdapter)
    policy.device, policy.torch = "cpu", torch
    policy.gripper_endpoint_margin = margin
    policy.initial_front_memory = False
    policy.model, policy.processor = FakeModel(), FakeProcessor(actions)
    result = policy.infer(np.zeros(7), {"front": None, "wrist": None}, "task")
    expected = np.clip(openings, 0., 1.)
    if margin:
        expected = np.where(expected >= .85, 1., np.where(expected <= .15, 0., expected))
    np.testing.assert_array_equal(result[:, :6], actions[:, :6])
    np.testing.assert_allclose(result[:, 6], expected)
    np.testing.assert_array_equal(actions[:, 6], openings)


@pytest.mark.parametrize("margin", [-.1, .5, float("nan")])
def test_invalid_endpoint_margin_fails_before_loading_weights(margin):
    with pytest.raises(ValueError, match="endpoint margin"):
        SmolVLAPolicyAdapter("unused-checkpoint", gripper_endpoint_margin=margin)


def test_initial_image_memory_is_scoped_to_session():
    actions = np.zeros((2, 7))
    class Recorder(FakeProcessor):
        def batch(self, *args, **kwargs):
            self.initial = kwargs["initial_fronts"][0].copy()
            return {}
    policy = SmolVLAPolicyAdapter.__new__(SmolVLAPolicyAdapter)
    policy.device, policy.torch = "cpu", torch
    policy.gripper_endpoint_margin = 0.
    policy.initial_front_memory = True
    policy._session, policy._initial_front = None, None
    policy.model, policy.processor = FakeModel(), Recorder(actions)
    first = np.zeros((2, 2, 3), dtype=np.uint8)
    second = np.ones_like(first)
    policy.begin_session("A")
    policy.infer(np.zeros(7), {"front": first, "wrist": first}, "task")
    policy.begin_session("A")
    policy.infer(np.zeros(7), {"front": second, "wrist": second}, "task")
    np.testing.assert_array_equal(policy.processor.initial, first)
    policy.begin_session("B")
    policy.infer(np.zeros(7), {"front": second, "wrist": second}, "task")
    np.testing.assert_array_equal(policy.processor.initial, second)
