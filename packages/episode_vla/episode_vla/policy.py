"""Actual pretrained SmolVLA adapter with Episode1-specific normalization.

No IK, YOLO, object ground-truth or scripted trajectory is available to this module.
The base checkpoint must be fine-tuned before it can be served for Episode1.
"""
import json
import os
from pathlib import Path
import numpy as np
from .simulation import SCHEMA, ACTION_NAMES


def load_model(path, device="cuda", new_embodiment=False):
    from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.configs.types import FeatureType, PolicyFeature
    cfg = PreTrainedConfig.from_pretrained(path)
    if not isinstance(cfg, SmolVLAConfig):
        raise ValueError("Expected a SmolVLA checkpoint")
    cfg.device = device
    # The complete VLM weights are already in the SmolVLA checkpoint. Loading
    # a second backbone checkpoint wastes memory/network and is unnecessary.
    cfg.load_vlm_weights = False
    bundled_vlm = Path(path) / "vlm"
    if bundled_vlm.is_dir():
        cfg.vlm_model_name = str(bundled_vlm.resolve())
    elif os.environ.get("EPISODE_VLA_VLM_PATH"):
        cfg.vlm_model_name = os.environ["EPISODE_VLA_VLM_PATH"]
    if new_embodiment:
        cfg.input_features = {"observation.state": PolicyFeature(type=FeatureType.STATE, shape=(7,)),
                              **{f"observation.images.{name}": PolicyFeature(type=FeatureType.VISUAL, shape=(3, 224, 224)) for name in ("front", "wrist")}}
        cfg.output_features = {"action": PolicyFeature(type=FeatureType.ACTION, shape=(7,))}
        # Keep the pretrained model's native 512-pixel processing resolution.
        # Reducing this to 256 loses spatial tokens important for precise grasping.
        cfg.resize_imgs_with_padding = (512, 512)
        cfg.empty_cameras = 0
        cfg.adapt_to_pi_aloha = False
    model = SmolVLAPolicy.from_pretrained(path, config=cfg).to(device)
    return model


class Processor:
    """Identical normalization/tokenization for training and serving."""
    def __init__(self, model, stats, device):
        import torch
        from transformers import AutoTokenizer
        self.torch, self.device, self.stats = torch, device, stats
        self.tokenizer = AutoTokenizer.from_pretrained(model.config.vlm_model_name)
        self.max_length = model.config.tokenizer_max_length

    def batch(self, states, fronts, wrists, prompts, actions=None):
        torch = self.torch
        from lerobot.utils.constants import OBS_LANGUAGE_TOKENS, OBS_LANGUAGE_ATTENTION_MASK
        def tensor(x):
            return torch.as_tensor(np.asarray(x), dtype=torch.float32, device=self.device)
        def norm(x, name):
            return (tensor(x) - tensor(self.stats[name]["mean"])) / tensor(self.stats[name]["std"])
        tokens = self.tokenizer([p.rstrip() + "\n" for p in prompts], padding=True, truncation=True,
                                max_length=self.max_length, return_tensors="pt")
        batch = {"observation.state": norm(states, "state"),
                 "observation.images.front": tensor(fronts).permute(0, 3, 1, 2) / 255.,
                 "observation.images.wrist": tensor(wrists).permute(0, 3, 1, 2) / 255.,
                 OBS_LANGUAGE_TOKENS: tokens["input_ids"].to(self.device),
                 OBS_LANGUAGE_ATTENTION_MASK: tokens["attention_mask"].to(self.device).bool()}
        if actions is not None:
            batch["action"] = norm(actions, "action")
        return batch

    def decode(self, actions):
        x = actions.detach().float().cpu().numpy()
        return x * np.asarray(self.stats["action"]["std"]) + np.asarray(self.stats["action"]["mean"])


class SmolVLAPolicyAdapter:
    def __init__(self, checkpoint, device="cuda"):
        import torch
        self.torch, self.device = torch, device
        torch.set_num_threads(4)
        self.manifest = json.loads((Path(checkpoint) / "episode_vla.json").read_text())
        if self.manifest["schema"] != SCHEMA or self.manifest["trained_steps"] <= 0 or self.manifest["fps"] != 30:
            raise ValueError("A trained Episode1 checkpoint with matching action time base is required")
        if tuple(self.manifest["action_names"]) != ACTION_NAMES:
            raise ValueError("Checkpoint joint ordering does not match Episode1")
        self.model = load_model(checkpoint, device).eval()
        self.processor = Processor(self.model, self.manifest["statistics"], device)

    def warmup(self):
        # Kernel allocation only, before the server advertises readiness. These
        # synthetic tensors and discarded outputs are NEVER robot observations,
        # training examples, evaluated rollouts or fallback motion commands.
        state = np.asarray(self.manifest["statistics"]["state"]["mean"])
        images = {name: np.zeros((224, 224, 3), np.uint8) for name in ("front", "wrist")}
        for _ in range(2):
            self.infer(state, images, "Initialize inference kernels.")

    def infer(self, state, images, prompt):
        batch = self.processor.batch([state], [images["front"]], [images["wrist"]], [prompt])
        # Reset internal observation queues between independent snapshots.
        self.model.reset()
        with self.torch.inference_mode(), self.torch.autocast(device_type=self.device.split(":")[0], dtype=self.torch.bfloat16, enabled=self.device.startswith("cuda")):
            actions = self.model.predict_action_chunk(batch)
        decoded = self.processor.decode(actions)[0]
        # Normalized regression can overshoot physical gripper bounds slightly.
        # Joint limits are checked by the execution controller, not silently clipped.
        decoded[:, 6] = np.clip(decoded[:, 6], 0., 1.)
        return decoded


class OpenPIAdapter:
    """Bridge an explicitly Episode1-trained OpenPI service; no guessed joint mapping."""
    def __init__(self, host, port, manifest):
        from openpi_client.websocket_client_policy import WebsocketClientPolicy
        self.manifest = json.loads(Path(manifest).read_text())
        if self.manifest["schema"] != SCHEMA or tuple(self.manifest["action_names"]) != ACTION_NAMES or self.manifest["fps"] != 30:
            raise ValueError("OpenPI checkpoint requires an explicit matching Episode1 manifest")
        self.client = WebsocketClientPolicy(host=host, port=port)

    def infer(self, state, images, prompt):
        result = self.client.infer({"observation/image": images["front"], "observation/wrist_image": images["wrist"],
                                    "observation/state": state, "prompt": prompt})
        actions = np.asarray(result["actions"])
        if actions.ndim != 2 or actions.shape[1] != 7:
            raise ValueError("OpenPI output must already use Episode1's seven-dimensional action schema")
        return actions
