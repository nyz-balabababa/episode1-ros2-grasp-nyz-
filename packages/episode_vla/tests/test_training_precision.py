"""Numerical regression: retain small optimizer updates and checkpoint values."""
import torch
from safetensors.torch import save_model
from episode_vla.policy import _restore_fp32_parameters


def test_fp32_master_accumulates_updates_that_bf16_storage_loses():
    original = torch.tensor([.02], dtype=torch.bfloat16).float()
    results = {}
    for dtype in (torch.bfloat16, torch.float32):
        parameter = torch.nn.Parameter(original.to(dtype).clone())
        optimizer = torch.optim.AdamW([parameter], lr=2e-5, betas=(.9, .95), weight_decay=1e-5)
        for _ in range(100):
            parameter.grad = torch.ones_like(parameter)
            optimizer.step()
        results[dtype] = parameter.detach().float()
        assert optimizer.state[parameter]["exp_avg"].dtype == dtype
    torch.testing.assert_close(results[torch.bfloat16], original, rtol=0, atol=0)
    assert .0019 < float(original - results[torch.float32]) < .0021


def test_restore_does_not_round_new_fp32_checkpoint_to_constructor_dtype(tmp_path):
    source = torch.nn.Linear(2, 2)
    with torch.no_grad():
        source.weight.fill_(.020001234)
        source.bias.fill_(.030003456)
    checkpoint = tmp_path / "model.safetensors"
    save_model(source, checkpoint)
    target = torch.nn.Linear(2, 2).bfloat16()
    _restore_fp32_parameters(target, checkpoint)
    assert target.weight.dtype == torch.float32
    torch.testing.assert_close(target.weight, source.weight, rtol=0, atol=0)
    torch.testing.assert_close(target.bias, source.bias, rtol=0, atol=0)


def test_separate_learning_rates_update_expert_and_vlm_without_frozen_parameters():
    from episode_vla.train import make_optimizer
    model = torch.nn.Module()
    model.model = torch.nn.Module()
    model.model.vlm_with_expert = torch.nn.Module()
    backbone = model.model.vlm_with_expert
    backbone.vlm = torch.nn.Linear(1, 1, bias=False)
    backbone.lm_expert = torch.nn.Linear(1, 1, bias=False)
    model.frozen = torch.nn.Parameter(torch.tensor([.02]), requires_grad=False)
    with torch.no_grad():
        for p in model.parameters():
            p.fill_(.02)
    optimizer = make_optimizer(model, 1e-5, 1e-4)
    for p in model.parameters():
        if p.requires_grad:
            p.grad = torch.ones_like(p)
    optimizer.step()
    vlm_change = .02 - backbone.vlm.weight.item()
    expert_change = .02 - backbone.lm_expert.weight.item()
    assert abs(expert_change / vlm_change - 10) < .01
    assert model.frozen.item() == torch.tensor(.02).item()
    assert sum(len(group["params"]) for group in optimizer.param_groups) == 2
