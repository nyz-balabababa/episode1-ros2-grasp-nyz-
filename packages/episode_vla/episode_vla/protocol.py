"""Versioned wire protocol. Client sequence/time is echoed, never server wall time."""
import base64
import io
import json
import numpy as np
from PIL import Image
from .simulation import SCHEMA

PROTOCOL = "episode-vla/1"
MAX_MESSAGE = 8 * 1024 * 1024


def encode_image(rgb):
    a = np.asarray(rgb)
    if a.dtype != np.uint8 or a.ndim != 3 or a.shape[2] != 3:
        raise ValueError("Camera must be HWC RGB uint8")
    b = io.BytesIO()
    Image.fromarray(a).save(b, format="PNG")
    return base64.b64encode(b.getvalue()).decode("ascii")


def decode_image(value):
    if not isinstance(value, str) or len(value) > 2_000_000:
        raise ValueError("Invalid camera payload size")
    data = base64.b64decode(value, validate=True)
    with Image.open(io.BytesIO(data)) as im:
        if im.format != "PNG" or im.mode != "RGB" or not 16 <= im.width <= 1024 or not 16 <= im.height <= 1024:
            raise ValueError("Expected RGB PNG within supported dimensions")
        return np.asarray(im).copy()


def request(session, sequence, state, images, prompt, fps, commanded=None):
    value = {"protocol": PROTOCOL, "schema": SCHEMA, "session": session, "sequence": sequence,
            "fps": fps, "prompt": prompt, "state": np.asarray(state).tolist(),
            "images": {name: encode_image(image) for name, image in images.items()}}
    if commanded is not None:
        value["commanded"] = np.asarray(commanded).tolist()
    return value


def validate_request(value):
    if value.get("protocol") != PROTOCOL or value.get("schema") != SCHEMA:
        raise ValueError("Protocol/action schema mismatch")
    if not isinstance(value.get("session"), str) or not 1 <= len(value["session"]) <= 80:
        raise ValueError("Invalid session")
    if type(value.get("sequence")) is not int or value["sequence"] < 0:
        raise ValueError("Invalid observation sequence")
    if value.get("fps") != 30:
        raise ValueError("Checkpoint action time base requires 30 Hz")
    if not isinstance(value.get("prompt"), str) or not 1 <= len(value["prompt"]) <= 500:
        raise ValueError("A language instruction is required")
    state = np.asarray(value.get("state"), dtype=np.float32)
    if state.shape != (7,) or not np.isfinite(state).all():
        raise ValueError("Missing/nonfinite measured robot state")
    if "commanded" in value:
        commanded = np.asarray(value["commanded"], dtype=np.float32)
        if commanded.shape != (7,) or not np.isfinite(commanded).all():
            raise ValueError("Malformed previous applied command")
    if set(value.get("images", {})) != {"front", "wrist"}:
        raise ValueError("Both synchronized cameras are required; no dummy image fallback")
    images = {k: decode_image(v) for k, v in value["images"].items()}
    return state, images


def validate_response(value, observation):
    for field in ("protocol", "schema", "session", "sequence", "fps"):
        if value.get(field) != observation[field]:
            raise ValueError(f"Response {field} does not match its observation")
    if value.get("error"):
        raise RuntimeError(value["error"])
    actions = np.asarray(value.get("actions"), dtype=float)
    if actions.ndim != 2 or actions.shape[1] != 7 or not 2 <= len(actions) <= 256 or not np.isfinite(actions).all():
        raise ValueError("Malformed/nonfinite action chunk")
    return actions


def dumps(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False)
