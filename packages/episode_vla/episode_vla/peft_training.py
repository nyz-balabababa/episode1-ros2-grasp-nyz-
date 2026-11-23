"""Official LeRobot/PEFT adapters, preserving the pretrained policy backbone."""
import json
from pathlib import Path



def _configuration_dict(configuration):
    from dataclasses import asdict
    return asdict(configuration)


def _compatible_config(model):
    # LeRobot 0.4.4 uses dataclasses; PEFT 0.17 expects a dict-like config.
    # This adds a view without modifying either dependency or serialized fields.
    from types import MethodType
    if not hasattr(model.config, "to_dict"):
        model.config.to_dict = MethodType(_configuration_dict, model.config)

def vlm_adapter_layers(model, count):
    layers = model.model.vlm_with_expert.get_vlm_model().text_model.layers
    if not 0 < count <= len(layers) - 2:
        raise ValueError("VLM adapter count exceeds usable layers")
    return list(range(len(layers) - 2 - count, len(layers) - 2))


def enable_vlm_adapters(model):
    model.model.vlm_with_expert.train_expert_only = False
    model.config.train_expert_only = False


def wrap_adapter(model, base_checkpoint, rank, vlm_layers=0, vlm_only=False,
                 vision_connector=False):
    _compatible_config(model)
    model.config.pretrained_path = Path(base_checkpoint).resolve()
    overrides = {"method_type": "LORA", "r": rank, "lora_alpha": rank, "lora_dropout": 0.}
    if vlm_only and not vlm_layers:
        raise ValueError("VLM-only adapters require selected VLM layers")
    if vlm_layers or vision_connector:
        default = model._get_default_peft_targets()["target_modules"]
        if not isinstance(default, str):
            import re
            default = r"(?:.*\.)?(?:" + "|".join(re.escape(x) for x in default) + ")"
        targets = [] if vlm_only else [default]
        if vlm_layers:
            chosen = "|".join(map(str, vlm_adapter_layers(model, vlm_layers)))
            targets.append(r"model\.vlm_with_expert\.vlm\.model\.text_model\.layers\.("
                           + chosen + r")\..*\.(q|v)_proj")
        if vision_connector:
            targets.append(r"model\.vlm_with_expert\.vlm\.model\.connector\.modality_projection\.proj")
        overrides["target_modules"] = "(" + "|".join(targets) + ")"
        enable_vlm_adapters(model)
    original_hint = model.config.load_vlm_weights
    model.config.load_vlm_weights = True
    try:
        wrapped = model.wrap_with_peft(peft_cli_overrides=overrides)
    finally:
        model.config.load_vlm_weights = original_hint
    promote_adapters(wrapped)
    return wrapped


def promote_adapters(wrapped):
    # Keep only the small trainable adapters in FP32; do not change frozen-base arithmetic.
    for parameter in wrapped.parameters():
        if parameter.requires_grad:
            parameter.data = parameter.data.float()


def load_adapter(checkpoint, device="cuda", trainable=False):
    from peft import PeftModel
    from .policy import load_model
    checkpoint = Path(checkpoint)
    manifest = json.loads((checkpoint / "episode_vla.json").read_text())
    info = manifest["peft_adapter"]
    base_path = Path(info["base_checkpoint"])
    base_manifest = json.loads((base_path / "episode_vla.json").read_text())
    if base_manifest["weights_sha256"] != info["base_weights_sha256"]:
        raise ValueError("PEFT checkpoint base weights do not match")
    if any(base_manifest[k] != manifest[k] for k in ("schema", "fps", "action_names")):
        raise ValueError("PEFT checkpoint embodiment does not match its base")
    base = load_model(base_path, device)
    if manifest.get("state_representation"):
        from .tracking_state import TRACKING_STATE, configure_tracking_state
        if manifest["state_representation"] != TRACKING_STATE:
            raise ValueError("Unknown state representation")
        configure_tracking_state(base)
    if info.get("vlm_adapter_layers"):
        actual = vlm_adapter_layers(base, len(info["vlm_adapter_layers"]))
        if actual != info["vlm_adapter_layers"]:
            raise ValueError("VLM adapter layer indices do not match")
        enable_vlm_adapters(base)
    if info.get("vision_connector_adapter"):
        enable_vlm_adapters(base)
    _compatible_config(base)
    wrapped = PeftModel.from_pretrained(base, str(checkpoint),
                                       is_trainable=trainable, autocast_adapter_dtype=True)
    wrapped.get_base_model().config.use_peft = True
    if trainable:
        promote_adapters(wrapped)
    return wrapped
