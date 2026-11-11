from types import SimpleNamespace
import pytest


def test_physical_action_dimensions_have_priority_over_model_padding():
    torch = pytest.importorskip("torch")
    pytest.importorskip("lerobot")
    from lerobot.utils.constants import OBS_LANGUAGE_TOKENS, OBS_LANGUAGE_ATTENTION_MASK
    from episode_vla.train import flow_matching_loss
    raw_loss = torch.ones((1, 2, 32), requires_grad=True)
    model = SimpleNamespace(
        config=SimpleNamespace(action_feature=SimpleNamespace(shape=(7,))),
        prepare_images=lambda batch: (None, None),
        prepare_state=lambda batch: None,
        prepare_action=lambda batch: None,
        model=SimpleNamespace(forward=lambda *args: raw_loss),
    )
    loss = flow_matching_loss(model, {OBS_LANGUAGE_TOKENS: None, OBS_LANGUAGE_ATTENTION_MASK: None})
    loss.backward()
    assert raw_loss.grad[..., :7].sum().item() == pytest.approx(1.)
    assert raw_loss.grad[..., 7:].sum().item() == pytest.approx(.05)
