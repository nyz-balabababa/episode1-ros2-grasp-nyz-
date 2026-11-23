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


def test_paired_start_sampler_keeps_split_and_opposing_instructions():
    from types import SimpleNamespace
    from episode_vla.data import PairedStartSampler
    records = [{"id":20,"group":"train_a","frames":60},
               {"id":21,"group":"train_a","frames":60},
               {"id":30,"group":"train_b","frames":60},
               {"id":31,"group":"train_b","frames":60}]
    dataset = SimpleNamespace(records=records,tasks={20:"red",21:"blue",30:"red",31:"blue"})
    sampler = PairedStartSampler(dataset,16)
    rng = np.random.default_rng(42)
    initial = 0
    for _ in range(100):
        indices = sampler.sample(rng,2)
        first,second = [(records[i//60],i%60) for i in indices]
        assert first[0]["group"] == second[0]["group"]
        assert dataset.tasks[first[0]["id"]] != dataset.tasks[second[0]["id"]]
        assert first[1] == second[1] < 16
        initial += first[1] == 0
    assert 25 < initial < 80


def test_paired_start_sampler_rejects_invalid_pairs():
    from types import SimpleNamespace
    import pytest
    from episode_vla.data import PairedStartSampler
    dataset = SimpleNamespace(records=[{"id":0,"group":"a","frames":10},
                                      {"id":1,"group":"a","frames":10}],tasks={0:"red",1:"red"})
    with pytest.raises(ValueError, match="different instructions"):
        PairedStartSampler(dataset)


def test_fixed_camera_roi_is_shared_and_preserves_other_camera():
    from episode_vla.policy import Processor
    processor = Processor.__new__(Processor)
    processor.image_rois = {"front":[.25,.25,.75,.75]}
    images = np.zeros((2,8,8,3),dtype=np.uint8)
    images[:,2:6,2:6] = 127
    before = images.copy()
    prepared = processor.prepare_camera(images,"front")
    assert prepared.shape == images.shape
    assert np.all(prepared == 127)
    np.testing.assert_array_equal(processor.prepare_camera(images,"wrist"),before)
    np.testing.assert_array_equal(images,before)


def test_paired_sampler_skips_interleaved_corrections_but_preserves_offsets():
    from types import SimpleNamespace
    from episode_vla.data import PairedStartSampler
    records=[{"id":0,"group":"a","frames":10},
             {"id":1,"group":"a","frames":7,"source":"actual_model_failure_expert_takeover"},
             {"id":2,"group":"a","frames":10}]
    dataset=SimpleNamespace(records=records,tasks={0:"red",1:"red",2:"blue"})
    sampler=PairedStartSampler(dataset,1)
    for _ in range(10):
        assert sampler.sample(np.random.default_rng(1),2)==[0,17]


def test_lossless_archive_preserves_rgb_action_alignment_and_episode_boundary(tmp_path):
    from io import BytesIO
    from zipfile import ZipFile, ZIP_STORED
    from PIL import Image
    records = []
    expected = {}
    for episode, split in enumerate(("train", "validation")):
        folder = tmp_path / f"episode_{episode:05d}"
        folder.mkdir()
        state = np.arange(21).reshape(3, 7) + 100 * episode
        np.save(folder / "state.npy", state)
        np.save(folder / "action.npy", state + 10)
        for camera in ("front", "wrist"):
            pixels = np.random.default_rng(episode + (camera == "wrist")).integers(
                0, 256, (3, 8, 8, 3), dtype=np.uint8)
            expected[(episode, camera)] = pixels
            with ZipFile(folder / f"{camera}.zip", "w", compression=ZIP_STORED) as archive:
                for frame, image in enumerate(pixels):
                    buffer = BytesIO()
                    Image.fromarray(image).save(buffer, format="PNG")
                    archive.writestr(f"{frame:06d}.png", buffer.getvalue())
        records.append(dict(id=episode, group=split, split=split, frames=3,
                            success=True, task="red", image_storage="png_zip"))
    (tmp_path / "dataset.json").write_text(json.dumps(
        dict(schema=SCHEMA, explicit_splits=True, episodes=records)))
    dataset = EpisodeDataset(tmp_path, chunk_size=4)
    row = dataset[1]
    for camera in ("front", "wrist"):
        np.testing.assert_array_equal(row[camera], expected[(0, camera)][1])
    np.testing.assert_array_equal(row["state"], np.arange(7, 14))
    np.testing.assert_array_equal(row["action"][0], np.arange(7, 14) + 10)
    np.testing.assert_array_equal(row["action"][-1], np.arange(14, 21) + 10)
    assert set(dataset.arrays) == {0}
