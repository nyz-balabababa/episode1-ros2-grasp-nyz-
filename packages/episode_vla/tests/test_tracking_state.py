import json
from types import SimpleNamespace
import numpy as np
import pytest
import torch
from episode_vla.data import EpisodeDataset
from episode_vla.simulation import SCHEMA
from episode_vla.tracking_state import encode_state, configure_tracking_state, tracking_statistics

def test_previous_command_never_uses_future_label(tmp_path):
    records=[]
    states=np.arange(21,dtype=np.float32).reshape(3,7)/100
    actions=states+.5
    for i,split in enumerate(("train","validation")):
        d=tmp_path/f"episode_{i:05d}";d.mkdir()
        for key,x in (("state",states),("action",actions)):
            np.save(d/f"{key}.npy",x)
        for key in ("front","wrist"):
            np.save(d/f"{key}.npy",np.zeros((3,16,16,3),np.uint8))
        records.append(dict(id=i,group=split,split=split,success=True,frames=3,task="red",
            source="actual_model_failure_expert_takeover",initial_command=[.25]*7))
    meta=tmp_path/"dataset.json"
    meta.write_text(json.dumps(dict(schema=SCHEMA,explicit_splits=True,episodes=records)))
    ds=EpisodeDataset(tmp_path,tracking_state=True)
    np.testing.assert_allclose(ds[0]["state"][7:],.25-states[0])
    np.testing.assert_allclose(ds[1]["state"][7:],actions[0]-states[1])
    assert not np.allclose(ds[1]["state"][7:],actions[1]-states[1])
    np.testing.assert_allclose(ds[1]["action"][0],actions[1])
    records[0].pop("initial_command")
    meta.write_text(json.dumps(dict(schema=SCHEMA,explicit_splits=True,episodes=records)))
    with pytest.raises(ValueError,match="initial command"):
        EpisodeDataset(tmp_path,tracking_state=True)

def test_new_context_projection_preserves_initial_behavior_and_scaling():
    from lerobot.configs.types import PolicyFeature,FeatureType
    proj=torch.nn.Linear(32,16)
    model=SimpleNamespace(model=SimpleNamespace(state_proj=proj),
        config=SimpleNamespace(input_features={"observation.state":
            PolicyFeature(type=FeatureType.STATE,shape=(7,))}))
    old=proj.weight.detach().clone()
    q=torch.randn(4,32);q[:,7:]=0
    before=proj(q).detach().clone()
    configure_tracking_state(model)
    q[:,7:14]=torch.randn(4,7)
    torch.testing.assert_close(proj(q),before,rtol=0,atol=0)
    torch.testing.assert_close(proj.weight[:,:7],old[:,:7],rtol=0,atol=0)
    assert model.config.input_features["observation.state"].shape==(14,)
    stats={"state":{"mean":[0.]*7,"std":[1.]*7},"action":{"mean":[0.]*7,"std":[1.]*7}}
    extended=tracking_statistics(stats)
    assert len(extended["state"]["mean"])==14 and len(stats["state"]["mean"])==7
    assert extended["action"]==stats["action"]

@pytest.mark.parametrize("command",[None,[0.]*6,[float("nan")]*7])
def test_context_rejects_invalid_previous_command(command):
    with pytest.raises(ValueError,match="finite"):
        encode_state(np.zeros(7),command)

def test_websocket_delivers_synchronized_command_and_rejects_missing_context():
    import threading
    from websockets.sync.server import serve
    from episode_vla.control import PolicyClient
    from episode_vla.protocol import request
    from episode_vla.server import handler
    class ContextPolicy:
        requires_commanded=True
        def infer(self,state,images,prompt,*,commanded):
            context=encode_state(state,commanded)
            return np.tile(context[7:],(50,1))
    lock=threading.Lock()
    with serve(lambda ws:handler(ContextPolicy(),lock,ws),"127.0.0.1",0) as server:
        thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
        client=PolicyClient(f"ws://127.0.0.1:{server.socket.getsockname()[1]}")
        measured=np.arange(7)/10
        applied=measured+.123
        obs=request("context",1,measured,
            {c:np.zeros((32,32,3),np.uint8) for c in ("front","wrist")},"red",30,commanded=applied)
        try:
            result=client.infer(obs)
            np.testing.assert_allclose(result[0],applied-measured,rtol=1e-6)
            del obs["commanded"]
            with pytest.raises(RuntimeError,match="finite"):
                client.infer(obs)
        finally:
            client.close();server.shutdown();thread.join(timeout=2)


def test_extending_trained_lora_preserves_actions_and_learns_new_context():
    from lerobot.configs.types import PolicyFeature, FeatureType
    from peft.tuners.lora.layer import Linear
    layer=Linear(torch.nn.Linear(32,16),adapter_name="default",r=4,lora_alpha=4,
                 lora_dropout=0.,init_lora_weights=True)
    torch.nn.init.normal_(layer.lora_B["default"].weight, std=.1)
    model=SimpleNamespace(model=SimpleNamespace(state_proj=layer),
        config=SimpleNamespace(input_features={"observation.state":
            PolicyFeature(type=FeatureType.STATE,shape=(7,))}))
    old=torch.randn(3,32);old[:,7:]=0
    before=layer(old).detach().clone()
    configure_tracking_state(model)
    extended=old.clone();extended[:,7:14]=torch.randn(3,7)
    torch.testing.assert_close(layer(extended),before,rtol=0,atol=0)
    layer(extended).sum().backward()
    assert layer.lora_A["default"].weight.grad[:,7:14].abs().sum()>0
    with torch.no_grad():
        layer.lora_A["default"].weight[:,7:14].add_(.123)
    learned=layer.lora_A["default"].weight.detach().clone()
    configure_tracking_state(model)
    torch.testing.assert_close(layer.lora_A["default"].weight,learned,rtol=0,atol=0)
