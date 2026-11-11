"""Fine-tune a real SmolVLA checkpoint on successful Episode1 physics episodes."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .data import EpisodeDataset
from .policy import load_model, Processor
from .simulation import SCHEMA, ACTION_NAMES


def flow_matching_loss(model, batch):
    """Prioritize the actual seven robot actions over the 32-D model padding.

    A small padding regularizer retains the pretrained latent-space convention.
    This uses LeRobot's actual flow-matching loss, not a surrogate IK objective.
    """
    from lerobot.utils.constants import OBS_LANGUAGE_TOKENS, OBS_LANGUAGE_ATTENTION_MASK
    images, masks = model.prepare_images(batch)
    losses = model.model.forward(images, masks, batch[OBS_LANGUAGE_TOKENS], batch[OBS_LANGUAGE_ATTENTION_MASK],
                                 model.prepare_state(batch), model.prepare_action(batch))
    dimensions = model.config.action_feature.shape[0]
    loss = losses[..., :dimensions].mean()
    if losses.shape[-1] > dimensions:
        loss = loss + .05 * losses[..., dimensions:].mean()
    return loss


def train(args):
    import torch
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    torch.set_num_threads(4)
    output = Path(args.output)
    if output.exists():
        raise ValueError("Use a new output directory to preserve previous checkpoints")
    output.mkdir(parents=True)
    model = load_model(args.base, args.device, new_embodiment=True)
    train_set = EpisodeDataset(args.dataset, model.config.chunk_size)
    valid_set = EpisodeDataset(args.dataset, model.config.chunk_size, "validation")
    stats = train_set.statistics()
    processor = Processor(model, stats, args.device)
    params = [p for p in model.parameters() if p.requires_grad]
    optimizer = torch.optim.AdamW(params, lr=args.lr, betas=(.9, .95), weight_decay=1e-5)
    print(json.dumps({"parameters": sum(p.numel() for p in model.parameters()),
                      "trainable": sum(p.numel() for p in params), "training_frames": len(train_set),
                      "validation_frames": len(valid_set)}), flush=True)
    rng = np.random.default_rng(args.seed)
    def batch(dataset):
        rows = [dataset[int(i)] for i in rng.integers(len(dataset), size=args.batch_size)]
        return processor.batch([r["state"] for r in rows], [r["front"] for r in rows], [r["wrist"] for r in rows],
                               [dataset.metadata["task"]] * len(rows), [r["action"] for r in rows])
    def autocast():
        return torch.autocast(args.device.split(":")[0], dtype=torch.bfloat16, enabled=args.device.startswith("cuda"))
    manifest = {"schema": SCHEMA, "fps": 30, "action_names": ACTION_NAMES, "statistics": stats,
                "base": args.base, "dataset_sha256": hashlib.sha256((Path(args.dataset) / "dataset.json").read_bytes()).hexdigest(),
                "training_episode_ids": [e["id"] for e in train_set.records], "validation_episode_ids": [e["id"] for e in valid_set.records],
                "seed": args.seed, "trained_steps": 0, "source": "simulation_finetuning",
                "rollout_success_rate": None, "hardware_validated": False,
                "training_loss": "real_action_mean_plus_0.05_padding_mean",
                "limitations": ["Single task; language generalization is not established", "Assumed gripper and actuator dynamics"]}
    previous_manifest = Path(args.base) / "episode_vla.json"
    previous_steps = 0
    if previous_manifest.exists():
        previous = json.loads(previous_manifest.read_text())
        if previous["schema"] != SCHEMA:
            raise ValueError("Cannot continue from a different robot embodiment")
        previous_steps = previous["trained_steps"]
        manifest["continued_from"] = args.base
        manifest["optimizer_restarted"] = True
    started = time.monotonic()
    with (output / "training.jsonl").open("w") as log:
        for step in range(1, args.steps + 1):
            model.train()
            optimizer.zero_grad(set_to_none=True)
            losses = []
            for _ in range(args.accumulate):
                with autocast():
                    loss = flow_matching_loss(model, batch(train_set))
                if not torch.isfinite(loss):
                    raise RuntimeError("Nonfinite training loss")
                (loss / args.accumulate).backward()
                losses.append(loss.item())
            grad = torch.nn.utils.clip_grad_norm_(params, 10.)
            optimizer.step()
            record = {"step": step, "total_step": previous_steps + step, "loss": float(np.mean(losses)), "gradient_norm": float(grad), "elapsed_s": time.monotonic() - started}
            if step == 1 or step % args.validate_every == 0 or step == args.steps:
                model.eval()
                with torch.no_grad(), autocast():
                    record["validation_loss"] = float(np.mean([flow_matching_loss(model, batch(valid_set)).item() for _ in range(4)]))
                print(json.dumps(record), flush=True)
            log.write(json.dumps(record) + "\n")
            log.flush()
        manifest["trained_steps"] = previous_steps + args.steps
        model.save_pretrained(output / "checkpoint")
        # Bundle only the small backbone config/tokenizer; backbone weights are
        # already part of model.safetensors. This makes the checkpoint portable.
        backbone = model.model.vlm_with_expert
        backbone.processor.save_pretrained(output / "checkpoint" / "vlm")
        backbone.vlm.config.save_pretrained(output / "checkpoint" / "vlm")
        digest = hashlib.sha256()
        with (output / "checkpoint" / "model.safetensors").open("rb") as weight_file:
            for block in iter(lambda: weight_file.read(1024 * 1024), b""):
                digest.update(block)
        manifest["weights_sha256"] = digest.hexdigest()
        (output / "checkpoint" / "episode_vla.json").write_text(json.dumps(manifest, indent=2))
    return output / "checkpoint"


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--base", default="lerobot/smolvla_base")
    p.add_argument("--dataset", required=True)
    p.add_argument("--output", required=True)
    p.add_argument("--device", default="cuda")
    p.add_argument("--steps", type=int, default=2000)
    p.add_argument("--batch-size", type=int, default=2)
    p.add_argument("--accumulate", type=int, default=2)
    p.add_argument("--lr", type=float, default=1e-4)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--validate-every", type=int, default=100)
    args = p.parse_args()
    if min(args.steps, args.batch_size, args.accumulate, args.validate_every) < 1:
        p.error("Training counts must be positive")
    print(train(args))


if __name__ == "__main__":
    main()
