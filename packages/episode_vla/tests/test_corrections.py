"""Regression tests for source isolation and physically continuous expert takeover."""
import json
import os
from pathlib import Path
import numpy as np
import pytest
import mujoco
from episode_vla.corrections import restore, mix
from episode_vla.data import EpisodeDataset
from episode_vla.simulation import Simulation, SCHEMA


def dataset(root):
    root.mkdir()
    records = []
    for i, split in enumerate(("validation", "train", "train")):
        folder = root / f"episode_{i:05d}"
        folder.mkdir()
        for key in ("state", "action"):
            np.save(folder / f"{key}.npy", np.full((3, 7), i, np.float32))
        for key in ("front", "wrist"):
            np.save(folder / f"{key}.npy", np.zeros((3, 16, 16, 3), np.uint8))
        records.append(dict(id=i, frames=3, success=True, split=split, group=f"scene_{i}"))
    metadata = dict(schema=SCHEMA, explicit_splits=True, episodes=records)
    (root / "dataset.json").write_text(json.dumps(metadata))
    return metadata


def test_explicit_split_keeps_original_validation_when_corrections_added(tmp_path):
    root = tmp_path / "data"
    dataset(root)
    assert set(EpisodeDataset(root, split="validation").arrays) == {0}
    training = EpisodeDataset(root)
    assert set(training.arrays) == {1, 2}
    assert np.all(training[len(training) - 1]["action"] == 2)


def test_derived_scene_cannot_cross_train_validation(tmp_path):
    root = tmp_path / "data"
    metadata = dataset(root)
    metadata["episodes"][2]["group"] = "scene_0"
    (root / "dataset.json").write_text(json.dumps(metadata))
    with pytest.raises(ValueError, match="cross train/validation"):
        EpisodeDataset(root)


def test_restore_preserves_velocity_controls_and_rejects_test_source():
    scene = Path(os.environ.get("EPISODE_VLA_SCENE", "/home/nayra/ros2_ws/vla_assets/scene.xml"))
    if not scene.exists():
        pytest.skip("MuJoCo Episode1 scene required")
    sim = Simulation(scene)
    try:
        target = sim.state()
        target[0] += .08
        for _ in range(3):
            sim.step(target)
        spec = int(mujoco.mjtState.mjSTATE_INTEGRATION)
        state = np.empty(mujoco.mj_stateSize(sim.model, spec))
        mujoco.mj_getState(sim.model, sim.data, state, spec)
        saved = dict(format="episode1.mujoco.integration.v1", mujoco_version=mujoco.__version__,
                     source="actual_model_deviation", expert_used_before_capture=False,
                     scene={"split": "train"}, timestep=sim.model.opt.timestep,
                     state_spec=spec, integration_state=state.tolist(),
                     last_target=sim.last_target.tolist(), held_steps=sim.held_steps,
                     **{k: getattr(sim.data, k).tolist() for k in ("qpos", "qvel", "ctrl")})
        assert np.linalg.norm(saved["qvel"]) > 0
        mujoco.mj_step(sim.model, sim.data)
        expected_qpos = sim.data.qpos.copy()
        sim.reset(seed=999)
        assert restore(sim, saved) == 0
        mujoco.mj_step(sim.model, sim.data)
        np.testing.assert_allclose(sim.data.qpos, expected_qpos, rtol=0, atol=1e-12)
        saved["scene"]["split"] = "test"
        with pytest.raises(ValueError, match="test scenes"):
            restore(sim, saved)
        saved["scene"]["split"] = "train"
        saved["source"] = "synthetic_offset"
        with pytest.raises(ValueError, match="real model rollout"):
            restore(sim, saved)
    finally:
        sim.close()


def test_mix_refuses_a_correction_from_test_scene(tmp_path):
    normal, extra, base = (tmp_path / n for n in ("normal", "extra", "base"))
    for folder in (normal, extra, base):
        folder.mkdir()
    (normal / "dataset.json").write_text(json.dumps({"episodes": []}))
    (extra / "dataset.json").write_text(json.dumps({"episodes": [
        {"success": True, "group": "development_0", "scene": {"xy": [.22, .03]}}
    ]}))
    (base / "episode_vla.json").write_text(json.dumps({
        "training_episode_ids": [], "validation_episode_ids": []}))
    scenes = tmp_path / "test.json"
    scenes.write_text(json.dumps([{"group": "independent_test", "xy": [.22, .03]}]))
    with pytest.raises(ValueError, match="leakage"):
        mix(normal, extra, base, tmp_path / "mixed", scenes)
