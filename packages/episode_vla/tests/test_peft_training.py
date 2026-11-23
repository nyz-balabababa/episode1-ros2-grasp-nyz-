"""Exercise official adapter wrapping, frozen-base updates and checkpoint reload."""
import json
import torch
import pytest
pytest.importorskip("peft")
from lerobot.policies.pretrained import PreTrainedPolicy
from lerobot.policies.smolvla.configuration_smolvla import SmolVLAConfig
from episode_vla.peft_training import wrap_adapter, load_adapter


class TinyPolicy(PreTrainedPolicy):
    config_class = SmolVLAConfig
    name = "tiny_episode_policy"
    def __init__(self):
        super().__init__(SmolVLAConfig(device="cpu"))
        self.fc = torch.nn.Linear(3, 3)
    def forward(self, x): return self.fc(x)
    def reset(self): pass
    def get_optim_params(self): return self.parameters()
    def select_action(self, batch, **kwargs): return self(batch)
    def predict_action_chunk(self, batch, **kwargs): return self(batch)
    def _get_default_peft_targets(self):
        return {"target_modules": ["fc"], "modules_to_save": []}


@pytest.mark.parametrize("dtype", [torch.float32, torch.bfloat16])
def test_official_adapter_preserves_base_and_roundtrips_trained_changes(tmp_path, monkeypatch, dtype):
    from episode_vla import policy
    torch.manual_seed(7)
    base = TinyPolicy()
    base.fc.to(dtype=dtype)
    frozen = {k: v.clone() for k, v in base.state_dict().items()}
    x = torch.tensor([[.2, -.4, .9]], dtype=dtype)
    before = base(x).detach().clone()
    base_path = tmp_path / "base"
    base_path.mkdir()
    shared = {"schema": "test", "fps": 30, "action_names": ["q"]}
    (base_path / "episode_vla.json").write_text(json.dumps({**shared, "weights_sha256": "base_digest"}))
    wrapped = wrap_adapter(base, base_path, 2)
    actual = wrapped.get_base_model()
    torch.testing.assert_close(actual(x), before, rtol=0, atol=0)
    parameters = [p for p in actual.parameters() if p.requires_grad]
    assert parameters and all(p.dtype == torch.float32 for p in parameters)
    optimizer = torch.optim.AdamW(parameters, lr=.01)
    for _ in range(3):
        optimizer.zero_grad()
        actual(x).square().mean().backward()
        optimizer.step()
    expected = actual(x).detach().clone()
    assert not torch.equal(expected, before)
    assert actual.fc.base_layer.weight.dtype == dtype
    assert optimizer.state[parameters[0]]["exp_avg"].dtype == torch.float32
    torch.testing.assert_close(actual.fc.base_layer.weight, frozen["fc.weight"], rtol=0, atol=0)
    torch.testing.assert_close(actual.fc.base_layer.bias, frozen["fc.bias"], rtol=0, atol=0)
    destination = tmp_path / "adapter"
    wrapped.save_pretrained(destination, safe_serialization=True, save_embedding_layers=False)
    (destination / "episode_vla.json").write_text(json.dumps({
        **shared, "peft_adapter": {"base_checkpoint": str(base_path), "base_weights_sha256": "base_digest"}}))
    def load_base(path, device):
        assert str(path) == str(base_path)
        fresh = TinyPolicy()
        fresh.fc.to(dtype=dtype)
        fresh.load_state_dict(frozen)
        return fresh
    monkeypatch.setattr(policy, "load_model", load_base)
    restored = load_adapter(destination, "cpu").get_base_model()
    torch.testing.assert_close(restored(x), expected, rtol=0, atol=0)


def test_rejects_adapter_if_immutable_base_fingerprint_changed(tmp_path):
    base = tmp_path / "base"
    base.mkdir()
    (base / "episode_vla.json").write_text(json.dumps({"weights_sha256": "changed"}))
    adapter = tmp_path / "adapter"
    adapter.mkdir()
    (adapter / "episode_vla.json").write_text(json.dumps({"peft_adapter": {
        "base_checkpoint": str(base), "base_weights_sha256": "original"}}))
    with pytest.raises(ValueError, match="base weights"):
        load_adapter(adapter, "cpu")

class TinyBackbone(torch.nn.Module):
    def __init__(self):
        super().__init__()
        self.vlm=torch.nn.Module();self.vlm.model=torch.nn.Module()
        self.vlm.model.connector=torch.nn.Module()
        self.vlm.model.connector.modality_projection=torch.nn.Module()
        self.vlm.model.connector.modality_projection.proj=torch.nn.Linear(3,3)
        self.vlm.model.text_model=torch.nn.Module()
        self.vlm.model.text_model.layers=torch.nn.ModuleList()
        for _ in range(6):
            layer=torch.nn.Module();layer.self_attn=torch.nn.Module()
            layer.self_attn.q_proj=torch.nn.Linear(3,3)
            layer.self_attn.v_proj=torch.nn.Linear(3,3)
            self.vlm.model.text_model.layers.append(layer)
        self.train_expert_only=True
    def get_vlm_model(self):return self.vlm.model

class TinyVisualPolicy(TinyPolicy):
    def __init__(self):
        super().__init__()
        self.model=torch.nn.Module()
        self.model.vlm_with_expert=TinyBackbone()
    def forward(self,x):
        x=self.fc(x)
        x=self.model.vlm_with_expert.get_vlm_model().connector.modality_projection.proj(x)
        for layer in self.model.vlm_with_expert.get_vlm_model().text_model.layers:
            x=x+.05*layer.self_attn.q_proj(x)+.05*layer.self_attn.v_proj(x)
        return x

@pytest.mark.parametrize("vlm_only", [False, True])
@pytest.mark.parametrize("connector", [False, True])
def test_selected_visual_language_adapters_update_and_reload(tmp_path,monkeypatch,vlm_only,connector):
    from episode_vla import policy
    torch.manual_seed(9)
    model=TinyVisualPolicy()
    saved={k:v.clone() for k,v in model.state_dict().items()}
    x=torch.tensor([[.2,.4,-.1]])
    before=model(x).detach()
    base=tmp_path/"visual_base";base.mkdir()
    shared={"schema":"test","fps":30,"action_names":["q"]}
    (base/"episode_vla.json").write_text(json.dumps({**shared,"weights_sha256":"visual_digest"}))
    wrapped=wrap_adapter(model,base,2,vlm_layers=2,vlm_only=vlm_only,vision_connector=connector)
    actual=wrapped.get_base_model()
    torch.testing.assert_close(actual(x),before,rtol=0,atol=0)
    names=[k for k,v in actual.named_parameters() if v.requires_grad]
    visual=[k for k in names if "text_model.layers" in k]
    assert any(".connector." in k for k in names) == connector
    if vlm_only:
        assert all("vlm_with_expert.vlm." in k for k in names)
        assert not actual.fc.weight.requires_grad
    assert visual and all(any(f"layers.{i}." in k for i in (2,3)) for k in visual)
    assert not actual.model.vlm_with_expert.train_expert_only
    assert all(v.dtype==torch.float32 for v in actual.parameters() if v.requires_grad)
    optimizer=torch.optim.AdamW([v for v in actual.parameters() if v.requires_grad],lr=.01)
    for _ in range(3):
        optimizer.zero_grad();actual(x).square().mean().backward();optimizer.step()
    expected=actual(x).detach()
    assert not torch.equal(expected,before)
    assert any(v.grad is not None and v.grad.abs().sum()>0
               for k,v in actual.named_parameters() if "layers.2." in k and "lora_B" in k)
    destination=tmp_path/"visual_adapter"
    wrapped.save_pretrained(destination,safe_serialization=True,save_embedding_layers=False)
    (destination/"episode_vla.json").write_text(json.dumps({**shared,"peft_adapter":{
        "base_checkpoint":str(base),"base_weights_sha256":"visual_digest","vlm_adapter_layers":[2,3],"vision_connector_adapter":connector}}))
    def load_base(path,device):
        fresh=TinyVisualPolicy();fresh.load_state_dict(saved);return fresh
    monkeypatch.setattr(policy,"load_model",load_base)
    restored=load_adapter(destination,"cpu").get_base_model()
    assert not restored.model.vlm_with_expert.train_expert_only
    torch.testing.assert_close(restored(x),expected,rtol=0,atol=0)
