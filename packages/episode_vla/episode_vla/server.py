"""WebSocket VLA service. Bounded input, explicit errors, one inference at a time."""
import argparse
import json
import threading
import time
from websockets.sync.server import serve
from websockets.exceptions import ConnectionClosed
from .protocol import PROTOCOL, MAX_MESSAGE, validate_request, dumps
from .simulation import SCHEMA


def handler(policy, lock, socket):
    manifest = getattr(policy, "manifest", {})
    model_info = {k: manifest.get(k) for k in ("trained_steps", "weights_sha256", "base", "dataset_sha256")}
    socket.send(dumps({"protocol": PROTOCOL, "schema": SCHEMA, "policy": type(policy).__name__, "fps": 30, "model_info": model_info}))
    for raw in socket:
        observation = json.loads(raw)
        response = {k: observation.get(k) for k in ("protocol", "schema", "session", "sequence", "fps")}
        try:
            state, images = validate_request(observation)
            # No unbounded queue of inference requests from multiple clients.
            if not lock.acquire(blocking=False):
                raise RuntimeError("Policy busy; another session owns the GPU")
            try:
                started = time.monotonic()
                actions = policy.infer(state, images, observation["prompt"])
                response.update(actions=actions.tolist(), inference_ms=(time.monotonic() - started) * 1000)
            finally:
                lock.release()
        except Exception as error:
            response["error"] = f"{type(error).__name__}: {error}"
        try:
            socket.send(dumps(response))
        except ConnectionClosed:
            return  # The client may cancel/disconnect while GPU inference finishes.


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--backend", choices=["smolvla", "openpi"], default="smolvla")
    p.add_argument("--checkpoint", required=True, help="SmolVLA checkpoint directory or OpenPI Episode1 manifest")
    p.add_argument("--device", default="cuda")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--openpi-host", default="127.0.0.1")
    p.add_argument("--openpi-port", type=int, default=8000)
    p.add_argument("--seed", type=int, default=42, help="Model sampling seed; wall-clock scheduling can still vary")
    args = p.parse_args()
    if args.backend == "smolvla":
        import torch
        torch.manual_seed(args.seed)
        from .policy import SmolVLAPolicyAdapter
        policy = SmolVLAPolicyAdapter(args.checkpoint, args.device)
        policy.warmup()
    else:
        from .policy import OpenPIAdapter
        policy = OpenPIAdapter(args.openpi_host, args.openpi_port, args.checkpoint)
    lock = threading.Lock()
    with serve(lambda ws: handler(policy, lock, ws), args.host, args.port, max_size=MAX_MESSAGE,
               compression=None, close_timeout=1) as server:
        print(f"VLA policy ready: ws://{args.host}:{args.port}", flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
