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


class RGBArchive:
    """Random-access lossless RGB frames; keeps each episode in two small ZIP files."""
    def __init__(self, path, frames):
        self.path, self.frames = Path(path), frames

    def __len__(self):
        return self.frames

    def __getitem__(self, index):
        from io import BytesIO
        from zipfile import ZipFile
        index = int(index)
        if not 0 <= index < self.frames:
            raise IndexError(index)
        with ZipFile(self.path) as archive:
            encoded = archive.read(f"{index:06d}.png")
        with Image.open(BytesIO(encoded)) as image:
            return np.asarray(image.convert("RGB"))


class EpisodeDataset:
    def __init__(self, root, chunk_size=50, split="train", initial_front_memory=False, tracking_state=False, relative_actions=False):
        self.root, self.chunk_size = Path(root), chunk_size
        self.initial_front_memory = initial_front_memory
        self.tracking_state = tracking_state
        self.relative_actions = relative_actions
        self.initial_commands = {}
        self.metadata = json.loads((self.root / "dataset.json").read_text())
        if self.metadata["schema"] != SCHEMA:
            raise ValueError("Dataset embodiment mismatch")
        good = [e for e in self.metadata["episodes"] if e["success"]]
        if len(good) < 2:
            raise ValueError("At least two successful physics demonstrations are required")
        # Split whole episodes; adjacent frames never leak across train/validation.
        if self.metadata.get("explicit_splits"):
            if split not in {"train", "validation"} or any(e.get("split") not in {"train", "validation"} for e in good):
                raise ValueError("Invalid explicit dataset split")
            groups = {}
            for e in good:
                group = e["group"]
                if group in groups and groups[group] != e["split"]:
                    raise ValueError("Derived scene episodes cross train/validation")
                groups[group] = e["split"]
            self.records = [e for e in good if e["split"] == split]
        else:
            validation = {e["id"] for e in good[::5]}
            self.records = [e for e in good if (e["id"] in validation) == (split == "validation")]
        if not self.records:
            raise ValueError("Requested dataset split is empty")
        self.tasks = {e["id"]: e.get("task", self.metadata.get("task")) for e in self.records}
        self.arrays = {}
        for e in self.records:
            folder = self.root / f"episode_{e['id']:05d}"
            arrays = {k: np.load(folder / f"{k}.npy", mmap_mode="r") for k in ("state", "action")}
            storage = e.get("image_storage", self.metadata.get("image_storage", "npy"))
            if storage == "png_zip":
                arrays.update({k: RGBArchive(folder / f"{k}.zip", e["frames"]) for k in ("front", "wrist")})
            elif storage == "npy":
                arrays.update({k: np.load(folder / f"{k}.npy", mmap_mode="r") for k in ("front", "wrist")})
            else:
                raise ValueError(f"Unsupported RGB storage: {storage}")
            self.arrays[e["id"]] = arrays
            if tracking_state:
                initial = e.get("initial_command")
                if initial is None:
                    if e.get("source") == "actual_model_failure_expert_takeover":
                        raise ValueError("Recovery episode is missing its previous initial command")
                    # Ordinary episodes start after reset, which sets last_target = state.
                    initial = arrays["state"][0]
                self.initial_commands[e["id"]] = np.asarray(initial, dtype=np.float32)
        self.index = [(e["id"], i) for e in self.records for i in range(e["frames"])]

    def statistics(self):
        result = {}
        for name in ("state", "action"):
            if name == "action" and self.relative_actions:
                # Statistics cover the same padded future chunks as __getitem__.
                # No validation rows; float64 streaming avoids a large frame copy.
                total = 0
                summed = np.zeros(7, np.float64)
                squared = np.zeros(7, np.float64)
                for arrays in self.arrays.values():
                    indices = np.minimum(np.arange(len(arrays["action"]))[:, None]
                                         + np.arange(self.chunk_size), len(arrays["action"]) - 1)
                    rows = np.asarray(arrays["action"][indices], dtype=np.float64).copy()
                    rows[..., :6] -= np.asarray(arrays["state"][:, None, :6])
                    rows = rows.reshape(-1, 7)
                    total += len(rows); summed += rows.sum(0); squared += np.square(rows).sum(0)
                mean = summed / total
                std = np.sqrt(np.maximum(squared / total - np.square(mean), 0.))
                result[name] = {"mean": mean.tolist(), "std": np.maximum(std, .01).tolist()}
            else:
                rows = np.concatenate([a[name] for a in self.arrays.values()])
                result[name] = {"mean": rows.mean(0).tolist(), "std": np.maximum(rows.std(0), .01).tolist()}
        return result

    def __len__(self):
        return len(self.index)

    def __getitem__(self, index):
        episode, frame = self.index[index]
        arrays = self.arrays[episode]
        indices = np.minimum(np.arange(frame, frame + self.chunk_size), len(arrays["action"]) - 1)
        row = {"task": self.tasks[episode], "state": arrays["state"][frame].astype(np.float32),
                "action": arrays["action"][indices].astype(np.float32),
                "front": arrays["front"][frame].copy(), "wrist": arrays["wrist"][frame].copy()}
        if self.relative_actions:
            from .relative_actions import relative_joint_actions
            row["action"] = relative_joint_actions(row["action"], row["state"])
        if self.tracking_state:
            from .tracking_state import encode_state
            previous = arrays["action"][frame - 1] if frame else self.initial_commands[episode]
            row["state"] = encode_state(row["state"], previous)
        if self.initial_front_memory:
            row["initial_front"] = arrays["front"][0].copy()
        return row


class PairedStartSampler:
    """Over-sample instruction-dependent approach without crossing episode splits.

    Half of selected pairs use the identical initial observation. The other half
    use early approach frames. Labels remain the recorded physical commands.
    """
    def __init__(self, dataset, early_frames=16):
        if early_frames < 1:
            raise ValueError("early_frames must be positive")
        groups = {}
        self.offsets = {}
        offset = 0
        for episode in dataset.records:
            if episode.get("source") != "actual_model_failure_expert_takeover":
                groups.setdefault(episode["group"], []).append(episode)
            self.offsets[episode["id"]] = offset
            offset += episode["frames"]
        self.pairs = []
        for group, episodes in groups.items():
            if len(episodes) != 2 or len({dataset.tasks[e["id"]] for e in episodes}) != 2:
                raise ValueError("Paired sampling requires two different instructions per scene")
            self.pairs.append(tuple(episodes))
        if not self.pairs:
            raise ValueError("No ordinary paired demonstrations available")
        self.early_frames = early_frames

    def sample(self, rng, count):
        if count % 2:
            raise ValueError("Paired batch size must be even")
        result = []
        for _ in range(count // 2):
            pair = self.pairs[int(rng.integers(len(self.pairs)))]
            bound = min(self.early_frames, *(e["frames"] for e in pair))
            frame = 0 if rng.random() < .5 else int(rng.integers(bound))
            result.extend(self.offsets[e["id"]] + frame for e in pair)
        return result
