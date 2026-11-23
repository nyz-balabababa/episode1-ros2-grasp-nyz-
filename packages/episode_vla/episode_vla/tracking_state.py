"""Measured state plus prior applied command error; never uses future labels."""
import copy
import numpy as np

TRACKING_STATE = "actual7_previous_command_error7_v1"

def encode_state(actual, commanded):
    actual = np.asarray(actual, dtype=np.float32)
    commanded = np.asarray(commanded, dtype=np.float32)
    if actual.shape != (7,) or commanded.shape != (7,) or not (
            np.isfinite(actual).all() and np.isfinite(commanded).all()):
        raise ValueError("Tracking state requires finite actual and previous commanded 7D states")
    return np.concatenate([actual, commanded - actual])

def tracking_statistics(statistics):
    result = copy.deepcopy(statistics)
    if len(result["state"]["mean"]) != 7:
        raise ValueError("Tracking statistics must extend a seven-dimensional base state")
    result["state"]["mean"] += [0.] * 7
    result["state"]["std"] += [.05] * 6 + [.2]
    return result

def configure_tracking_state(model):
    """Use existing padded state slots; zero their frozen projection on every load.

    Old checkpoints never used slots 7:14. Starting those columns at zero makes
    initial actions identical; the state-projection LoRA learns the new context.
    """
    import torch
    from lerobot.configs.types import PolicyFeature, FeatureType
    layer = model.model.state_proj
    feature = model.config.input_features["observation.state"]
    old_dimensions = feature.shape[0]
    projection = layer.base_layer if hasattr(layer, "base_layer") else layer
    if projection.weight.shape[1] < 14:
        raise ValueError("Policy has too few padded state dimensions")
    with torch.no_grad():
        projection.weight[:, 7:14].zero_()
        if old_dimensions == 7 and hasattr(layer, "lora_A"):
            # A trained adapter already has nonzero B. Its previously unused
            # A columns must also start at zero when extending an old 7D model.
            # For an existing 14D checkpoint retain its learned context columns.
            for adapter in layer.lora_A.values():
                adapter.weight[:, 7:14].zero_()
    model.config.input_features["observation.state"] = PolicyFeature(
        type=FeatureType.STATE, shape=(14,))
