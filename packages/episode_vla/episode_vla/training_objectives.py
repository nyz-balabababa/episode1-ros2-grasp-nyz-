"""Opt-in SmolVLA training objectives for simulated grasp demonstrations."""
from contextlib import contextmanager
from dataclasses import dataclass
import numpy as np


def make_target_head(model):
    import torch
    from torch import nn

    if model.model.prefix_length != 0:
        raise ValueError("Target head expects the unpadded vision-language prefix")
    norm = model.model.vlm_with_expert.get_vlm_model().text_model.norm
    width = norm.weight.numel()
    with torch.random.fork_rng(devices=[]):
        head = nn.Sequential(nn.Linear(width, 128), nn.GELU(), nn.Linear(128, 2), nn.Sigmoid())
    return head.to(device=norm.weight.device, dtype=torch.float32)


@contextmanager
def capture_language_features(model, language_mask):
    """Collect instruction tokens after image/language fusion from the same pass."""
    norm = model.model.vlm_with_expert.get_vlm_model().text_model.norm
    pooled = []
    token_count = language_mask.shape[1]
    def capture(_layer, _inputs, hidden):
        # The prefix ends with the language sequence and one state token.
        tokens = hidden[:, -token_count-1:-1].float()
        weights = language_mask.unsqueeze(-1)
        pooled.append((tokens * weights).sum(dim=1) / weights.sum(dim=1).clamp_min(1))
    handle = norm.register_forward_hook(capture)
    try:
        yield pooled
    finally:
        handle.remove()


def take_features(capture):
    if len(capture) != 1:
        raise RuntimeError(f"Expected one SmolVLA prefix pass, got {len(capture)}")
    return capture[0]


@dataclass
class Supervision:
    pixels: object = None
    action_weights: object = None


def reduce_action_loss(losses, dimensions, action_weights=None):
    real = losses[..., :dimensions]
    if action_weights is None:
        loss = real.mean()
    else:
        loss = (real * action_weights).sum() / action_weights.sum()
    if losses.shape[-1] > dimensions:
        loss = loss + .05 * losses[..., dimensions:].mean()
    return loss


class DemonstrationLabels:
    """Look up precomputed pixel labels and weight recorded key action stages."""

    def __init__(self, dataset, pixel_labels=None, stage_weights=False):
        self.dataset = dataset
        self.pixels = pixel_labels
        self.weights = {}
        if stage_weights:
            for episode in dataset.records:
                eid = episode["id"]
                commands = dataset.arrays[eid]["action"]
                weights = np.ones_like(commands, dtype=np.float32)
                if "xy" in episode and episode.get("color") and episode["frames"] == 286:
                    closure = np.flatnonzero(commands[:, 6] < .65)
                    if not closure.size or not 120 <= closure[0] < 165:
                        raise ValueError(f"Episode {eid} does not match the paired grasp stage convention")
                    center = int(closure[0])
                    weights[:60, :6] = 1.25
                    weights[60:120, :6] = 2.
                    weights[center-8:center+9, :6] = 1.5
                    weights[center-8:center+9, 6] = 3.
                self.weights[eid] = weights

    def select(self, indices, device):
        import torch
        rows = [self.dataset.index[int(i)] for i in indices]
        pixels = None
        if self.pixels is not None:
            pixels = torch.as_tensor(np.asarray([self.pixels[eid, frame] for eid, frame in rows]), device=device)
        actions = None
        if self.weights:
            actions = torch.as_tensor(np.stack([
                self.weights[eid][np.arange(frame, frame + self.dataset.chunk_size).clip(max=len(self.weights[eid])-1)]
                for eid, frame in rows
            ]), device=device)
        return Supervision(pixels, actions)
