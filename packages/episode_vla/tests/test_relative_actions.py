"""Reference state, normalization and wire semantics of relative trajectories."""
import json
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from episode_vla.relative_actions import relative_joint_actions,absolute_joint_actions
from episode_vla.data import EpisodeDataset
from episode_vla.simulation import SCHEMA
from episode_vla.policy import SmolVLAPolicyAdapter

def test_one_measured_anchor_for_whole_chunk_and_absolute_gripper():
    measured=np.array([1.,2.,3.,4.,5.,6.,.8],np.float32)
    delta=np.array([[.1]*6+[.2],[.2]*6+[.5],[.3]*6+[1.]],np.float32)
    absolute=absolute_joint_actions(delta,measured)
    np.testing.assert_allclose(absolute[:,:6],measured[:6]+delta[:,:6])
    np.testing.assert_array_equal(absolute[:,6],delta[:,6])
    np.testing.assert_allclose(relative_joint_actions(absolute,measured),delta,atol=3e-7)
    np.testing.assert_array_equal(measured,[1.,2.,3.,4.,5.,6.,np.float32(.8)])
    assert not np.isclose(absolute[-1,0],measured[0]+delta[:,0].sum())

def test_relative_dataset_padding_and_statistics_use_observation_anchor(tmp_path):
    records=[]
    original=None
    for e,split in enumerate(("train","validation")):
        folder=tmp_path/f"episode_{e:05d}";folder.mkdir()
        states=np.arange(7,dtype=np.float32)[None,:]/10+np.arange(3,dtype=np.float32)[:,None]/10+100*e
        actions=states.copy();actions[:,:6]+=.05;actions[:,6]=[1.,.5,0.]
        for key,value in (("state",states),("action",actions)):
            np.save(folder/f"{key}.npy",value)
        for key in ("front","wrist"):
            np.save(folder/f"{key}.npy",np.zeros((3,16,16,3),np.uint8))
        records.append(dict(id=e,group=split,split=split,success=True,frames=3,task="red"))
        if e==0:original=actions.copy();anchor_states=states.copy()
    (tmp_path/"dataset.json").write_text(json.dumps(dict(
        schema=SCHEMA,explicit_splits=True,episodes=records)))
    ds=EpisodeDataset(tmp_path,chunk_size=4,relative_actions=True)
    row=ds[1]
    np.testing.assert_allclose(row["action"][:,:6],np.array([[.05],[.15],[.15],[.15]])+np.zeros((4,6)),atol=1e-7)
    np.testing.assert_array_equal(row["action"][:,6],[.5,0.,0.,0.])
    np.testing.assert_array_equal(row["state"],anchor_states[1])
    stats=ds.statistics()
    np.testing.assert_allclose(stats["action"]["mean"][:6],[1.4/12]*6,atol=1e-7)
    np.testing.assert_allclose(stats["action"]["std"][:6],[np.sqrt(1/180)]*6,atol=1e-7)
    np.testing.assert_array_equal(ds.arrays[0]["action"],original)
    legacy=EpisodeDataset(tmp_path,chunk_size=4)
    np.testing.assert_array_equal(legacy[1]["action"][0],original[1])

def test_serving_returns_absolute_joint_targets_using_captured_actual_not_commanded():
    relative=np.array([[.1]*6+[.7],[.2]*6+[.2]],np.float32)
    state=np.arange(7,dtype=np.float32)/10
    commanded=state+.15
    policy=SmolVLAPolicyAdapter.__new__(SmolVLAPolicyAdapter)
    policy.torch,policy.device=torch,"cpu"
    policy.gripper_endpoint_margin=0.
    policy.relative_joint_actions=True
    policy.requires_commanded=True
    policy.initial_front_memory=False
    policy.model=SimpleNamespace(reset=lambda:None,predict_action_chunk=lambda batch:None)
    policy.processor=SimpleNamespace(batch=lambda *args,**kwargs:{},decode=lambda _:relative[None].copy())
    result=policy.infer(state,{"front":None,"wrist":None},"red",commanded=commanded)
    np.testing.assert_allclose(result[:,:6],relative[:,:6]+state[:6])
    np.testing.assert_array_equal(result[:,6],relative[:,6])

@pytest.mark.parametrize("bad",[np.zeros((3,6)),np.full((3,7),float("nan"))])
def test_invalid_relative_block_is_rejected(bad):
    with pytest.raises(ValueError):absolute_joint_actions(bad,np.zeros(7))
