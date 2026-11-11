import json
import numpy as np
from episode_vla.data import EpisodeDataset
from episode_vla.simulation import SCHEMA


def test_episode_split_and_chunk_padding_do_not_cross_episode(tmp_path):
    records = []
    for episode in range(6):
        folder = tmp_path / f"episode_{episode:05d}"
        folder.mkdir()
        for key in ("state", "action"):
            np.save(folder / f"{key}.npy", np.full((3, 7), episode, np.float32))
        for key in ("front", "wrist"):
            np.save(folder / f"{key}.npy", np.zeros((3, 16, 16, 3), np.uint8))
        records.append({"id": episode, "frames": 3, "success": True})
    (tmp_path / "dataset.json").write_text(json.dumps({"schema": SCHEMA, "episodes": records}))
    training = EpisodeDataset(tmp_path, chunk_size=5)
    validation = EpisodeDataset(tmp_path, chunk_size=5, split="validation")
    assert set(training.arrays).isdisjoint(validation.arrays)
    assert len(training) == 12 and len(validation) == 6
    assert training[2]["action"].shape == (5, 7)
    assert np.all(training[2]["action"] == 1)
    assert np.isfinite(training.statistics()["state"]["std"]).all()
