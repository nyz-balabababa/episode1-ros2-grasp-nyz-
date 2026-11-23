"""Actual pretrained SmolVLA adapter with Episode1-specific normalization.

No IK, YOLO, object ground-truth or scripted trajectory is available to this module.
The base checkpoint must be fine-tuned before it can be served for Episode1.
"""
import json
import os
from pathlib import Path
import numpy as np
from .simulation import SCHEMA, ACTION_NAMES


def _restore_fp32_parameters(model, weights):
    """Restore after promotion so the constructor cannot round FP32 checkpoints."""
    from safetensors.torch import load_model as load_safetensors_model
    model.float()
    load_safetensors_model(model, str(weights), strict=True, device="cpu")
    return model


def load_model(path, device="cuda", new_embodiment=False, initial_front_memory=False,
               fp32_parameters=False):
    from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
    from lerobot.configs.types import FeatureType, PolicyFeature
    manifest_path = Path(path) / "episode_vla.json"
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else {}
    if manifest.get("peft_adapter"):
        if new_embodiment or initial_front_memory or fp32_parameters:
            raise ValueError("Use the PEFT training mode to continue an adapter checkpoint")
        from .peft_training import load_adapter
        return load_adapter(path, device).get_base_model().eval()
    cfg = PreTrainedConfig.from_pretrained(path)
    if not isinstance(cfg, SmolVLAConfig):
        raise ValueError("Expected a SmolVLA checkpoint")
    fp32_parameters = fp32_parameters or manifest.get("training_precision") == "fp32_master_amp_bf16"
    # Construct on CPU before promotion to avoid GPU memory spikes.
    cfg.device = "cpu" if fp32_parameters else device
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
    if initial_front_memory:
        cfg.input_features["observation.images.initial_front"] = PolicyFeature(
            type=FeatureType.VISUAL, shape=(3, 224, 224))
    model = SmolVLAPolicy.from_pretrained(path, config=cfg)
    if fp32_parameters:
        weights = Path(path) / "model.safetensors"
        if not weights.is_file():
            from huggingface_hub import hf_hub_download
            weights = hf_hub_download(str(path), filename="model.safetensors")
        # from_pretrained copies into the constructor's BF16 tensors. Reloading
        # after float() also preserves small FP32 updates when serving a new model.
        _restore_fp32_parameters(model, weights)
    cfg.device = device
    return model.to(device)


class Processor:
    """Identical normalization/tokenization for training and serving."""
    def __init__(self, model, stats, device, image_rois=None, target_cue=None):
        import torch
        from transformers import AutoTokenizer
        self.torch, self.device, self.stats = torch, device, stats
        self.tokenizer = AutoTokenizer.from_pretrained(model.config.vlm_model_name)
        self.max_length = model.config.tokenizer_max_length
        from .grounding import FRONT_TARGET_BOX
        if target_cue not in (None, FRONT_TARGET_BOX):
            raise ValueError(f"Unsupported visual target cue: {target_cue}")
        self.target_cue = target_cue
        self.image_rois = image_rois or {}
        for name,roi in self.image_rois.items():
            if name not in {"front","wrist"} or len(roi)!=4 or not (0<=roi[0]<roi[2]<=1 and 0<=roi[1]<roi[3]<=1):
                raise ValueError("Invalid fixed normalized image ROI")

    def prepare_camera(self, images, name):
        images = np.asarray(images)
        if name not in self.image_rois:
            return images
        from PIL import Image
        h,w = images.shape[1:3]
        x0,y0,x1,y1 = self.image_rois[name]
        box = (round(x0*w),round(y0*h),round(x1*w),round(y1*h))
        return np.stack([np.asarray(Image.fromarray(im).crop(box).resize((w,h),Image.Resampling.BILINEAR))
                         for im in images])

    def batch(self, states, fronts, wrists, prompts, actions=None, initial_fronts=None):
        torch = self.torch
        from lerobot.utils.constants import OBS_LANGUAGE_TOKENS, OBS_LANGUAGE_ATTENTION_MASK
        def tensor(x):
            return torch.as_tensor(np.asarray(x), dtype=torch.float32, device=self.device)
        def norm(x, name):
            return (tensor(x) - tensor(self.stats[name]["mean"])) / tensor(self.stats[name]["std"])
        tokens = self.tokenizer([p.rstrip() + "\n" for p in prompts], padding=True, truncation=True,
                                max_length=self.max_length, return_tensors="pt")
        fronts = self.prepare_camera(fronts, "front")
        if self.target_cue is not None:
            from .grounding import mark_target
            fronts = np.stack([mark_target(img, prompt) for img, prompt in zip(fronts, prompts, strict=True)])
        batch = {"observation.state": norm(states, "state"),
                 "observation.images.front": tensor(fronts).permute(0, 3, 1, 2) / 255.,
                 "observation.images.wrist": tensor(self.prepare_camera(wrists,"wrist")).permute(0, 3, 1, 2) / 255.,
                 OBS_LANGUAGE_TOKENS: tokens["input_ids"].to(self.device),
                 OBS_LANGUAGE_ATTENTION_MASK: tokens["attention_mask"].to(self.device).bool()}
        if initial_fronts is not None:
            initial = self.prepare_camera(initial_fronts, "front")
            batch["observation.images.initial_front"] = tensor(initial).permute(0, 3, 1, 2) / 255.
        if actions is not None:
            batch["action"] = norm(actions, "action")
        return batch

    def decode(self, actions):
        x = actions.detach().float().cpu().numpy()
        return x * np.asarray(self.stats["action"]["std"]) + np.asarray(self.stats["action"]["mean"])


class SmolVLAPolicyAdapter:
    def __init__(self, checkpoint, device="cuda", gripper_endpoint_margin=0.):
        if not 0 <= gripper_endpoint_margin < .5:
            raise ValueError("Gripper endpoint margin must be in [0, 0.5)")
        self.gripper_endpoint_margin = gripper_endpoint_margin
        import torch
        self.torch, self.device = torch, device
        torch.set_num_threads(4)
        self.manifest = json.loads((Path(checkpoint) / "episode_vla.json").read_text())
        if self.manifest["schema"] != SCHEMA or self.manifest["trained_steps"] <= 0 or self.manifest["fps"] != 30:
            raise ValueError("A trained Episode1 checkpoint with matching action time base is required")
        if tuple(self.manifest["action_names"]) != ACTION_NAMES:
            raise ValueError("Checkpoint joint ordering does not match Episode1")
        from .relative_actions import RELATIVE_JOINTS
        representation = self.manifest.get("model_action_representation")
        if representation not in (None, RELATIVE_JOINTS):
            raise ValueError("Unknown model action representation")
        self.relative_joint_actions = representation == RELATIVE_JOINTS
        self.model = load_model(checkpoint, device).eval()
        self.requires_commanded = bool(self.manifest.get("state_representation"))
        if self.requires_commanded:
            from .tracking_state import TRACKING_STATE
            if self.manifest["state_representation"] != TRACKING_STATE:
                raise ValueError("Unknown state representation")
        self._initial_front = None
        self._session = None
        self.initial_front_memory = "observation.images.initial_front" in self.model.config.input_features
        self.processor = Processor(self.model, self.manifest["statistics"], device,
                                   self.manifest.get("image_rois"), self.manifest.get("target_cue"))

    def warmup(self):
        # Kernel allocation only, before the server advertises readiness. These
        # synthetic tensors and discarded outputs are NEVER robot observations,
        # training examples, evaluated rollouts or fallback motion commands.
        state = np.asarray(self.manifest["statistics"]["state"]["mean"][:7])
        images = {name: np.zeros((224, 224, 3), np.uint8) for name in ("front", "wrist")}
        for _ in range(2):
            self.infer(state, images, "Initialize inference kernels.", commanded=state)
        self._initial_front = None

    def begin_session(self, session):
        if session != self._session:
            self._session = session
            self._initial_front = None

    def infer(self, state, images, prompt, *, commanded=None):
        measured_anchor = np.asarray(state, dtype=np.float32).copy()
        if getattr(self, "requires_commanded", False):
            from .tracking_state import encode_state
            if commanded is None:
                raise ValueError("This checkpoint requires the synchronized previous applied command")
            state = encode_state(state, commanded)
        initial = None
        if self.initial_front_memory:
            if self._initial_front is None:
                self._initial_front = images["front"].copy()
            initial = [self._initial_front]
        batch = self.processor.batch([state], [images["front"]], [images["wrist"]], [prompt],
                                     initial_fronts=initial)
        # Reset internal observation queues between independent snapshots.
        self.model.reset()
        with self.torch.inference_mode(), self.torch.autocast(device_type=self.device.split(":")[0], dtype=self.torch.bfloat16, enabled=self.device.startswith("cuda")):
            actions = self.model.predict_action_chunk(batch)
        decoded = self.processor.decode(actions)[0]
        if getattr(self, "relative_joint_actions", False):
            from .relative_actions import absolute_joint_actions
            decoded = absolute_joint_actions(decoded, measured_anchor)
        # Normalized regression can overshoot physical gripper bounds slightly.
        # Joint limits are checked by the execution controller, not silently clipped.
        decoded[:, 6] = np.clip(decoded[:, 6], 0., 1.)
        margin = self.gripper_endpoint_margin
        if margin:
            opening = decoded[:, 6]
            decoded[:, 6] = np.where(opening >= 1. - margin, 1.,
                                    np.where(opening <= margin, 0., opening))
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
