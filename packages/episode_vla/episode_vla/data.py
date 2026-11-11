"""Synchronized RGB/state/action episodes with explicit privileged-demo provenance."""
import json
from pathlib import Path
import hashlib
import numpy as np
from PIL import Image, ImageDraw
import imageio.v2 as imageio
from .simulation import Simulation, expert_trajectory, SCHEMA, ACTION_NAMES

TASK = "Pick up the red cube and hold it above the table."


def frame_with_label(image, label):
    im = Image.fromarray(image)
    draw = ImageDraw.Draw(im)
    draw.rectangle((0, 0, im.width, 24), fill=(15, 22, 30))
    draw.text((8, 6), label, fill="white")
    return np.asarray(im)


def collect(scene, output, episodes=50, seed=0, video=None):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    if (output / "dataset.json").exists() or list(output.glob("episode_*")):
        raise ValueError("Choose a new dataset directory; existing episodes are never overwritten")
    sim = Simulation(scene)
    metadata = {"schema": SCHEMA, "fps": sim.fps, "action_names": ACTION_NAMES,
                "source": "privileged_ik_physics_demonstrator", "policy": False,
                "task": TASK, "seed": seed, "episodes": [], "cameras": ["front", "wrist"],
                "lower": sim.lower.tolist(), "upper": sim.upper.tolist(),
                "scene_sha256": hashlib.sha256(Path(scene).read_bytes()).hexdigest()}
    writer = imageio.get_writer(video, fps=sim.fps) if video else None
    try:
        for episode in range(episodes):
            sim.reset(seed + episode)
            folder = output / f"episode_{episode:05d}"
            folder.mkdir()
            states, actions, times = [], [], []
            # A bounded one-episode buffer; images are stored as memory-mappable arrays.
            fronts, wrists = [], []
            for step, target in enumerate(expert_trajectory(sim)):
                states.append(sim.state())
                times.append(sim.data.time)
                front, wrist = sim.image("front"), sim.image("wrist")
                fronts.append(front)
                wrists.append(wrist)
                if writer and episode == 0:
                    writer.append_data(frame_with_label(np.concatenate([front, wrist], axis=1), "PHYSICS DEMONSTRATOR - NOT VLA"))
                sim.step(target)
                actions.append(sim.last_target.copy())
            record = {"id": episode, "seed": seed + episode, "frames": len(states),
                      "success": bool(sim.success), "final_object_height_m": sim.object_height}
            for name, array in (("state", states), ("action", actions), ("timestamp", times), ("front", fronts), ("wrist", wrists)):
                np.save(folder / f"{name}.npy", np.asarray(array))
            (folder / "metadata.json").write_text(json.dumps(record, indent=2))
            metadata["episodes"].append(record)
            (output / "dataset.json").write_text(json.dumps(metadata, indent=2))
            print(json.dumps(record), flush=True)
    finally:
        sim.close()
        if writer:
            writer.close()
    return metadata


class EpisodeDataset:
    def __init__(self, root, chunk_size=50, split="train"):
        self.root, self.chunk_size = Path(root), chunk_size
        self.metadata = json.loads((self.root / "dataset.json").read_text())
        if self.metadata["schema"] != SCHEMA:
            raise ValueError("Dataset embodiment mismatch")
        good = [e for e in self.metadata["episodes"] if e["success"]]
        if len(good) < 2:
            raise ValueError("At least two successful physics demonstrations are required")
        # Split whole episodes; adjacent frames never leak across train/validation.
        validation = {e["id"] for e in good[::5]}
        self.records = [e for e in good if (e["id"] in validation) == (split == "validation")]
        self.arrays = {}
        for e in self.records:
            folder = self.root / f"episode_{e['id']:05d}"
            self.arrays[e["id"]] = {k: np.load(folder / f"{k}.npy", mmap_mode="r") for k in ("state", "action", "front", "wrist")}
        self.index = [(e["id"], i) for e in self.records for i in range(e["frames"])]

    def statistics(self):
        result = {}
        for name in ("state", "action"):
            rows = np.concatenate([a[name] for a in self.arrays.values()])
            result[name] = {"mean": rows.mean(0).tolist(), "std": np.maximum(rows.std(0), .01).tolist()}
        return result

    def __len__(self):
        return len(self.index)

    def __getitem__(self, index):
        episode, frame = self.index[index]
        arrays = self.arrays[episode]
        indices = np.minimum(np.arange(frame, frame + self.chunk_size), len(arrays["action"]) - 1)
        return {"state": arrays["state"][frame].astype(np.float32),
                "action": arrays["action"][indices].astype(np.float32),
                "front": arrays["front"][frame].copy(), "wrist": arrays["wrist"][frame].copy()}
