"""Fine-tune a real SmolVLA checkpoint on successful Episode1 physics episodes."""
import argparse
from contextlib import nullcontext
import hashlib
import json
from pathlib import Path
import time
import numpy as np
from .data import EpisodeDataset, PairedStartSampler
from .policy import load_model, Processor
from .grounding import FRONT_TARGET_BOX
from .simulation import SCHEMA, ACTION_NAMES
from .training_objectives import (DemonstrationLabels, capture_language_features,
                                  make_target_head, reduce_action_loss, take_features)


def flow_matching_loss(model, batch, supervision=None, target_head=None, pose_supervision=None):
    """Prioritize the actual seven robot actions over the 32-D model padding.

    A small padding regularizer retains the pretrained latent-space convention.
    This uses LeRobot's actual flow-matching loss, not a surrogate IK objective.
    """
    import torch
    from lerobot.utils.constants import OBS_LANGUAGE_TOKENS, OBS_LANGUAGE_ATTENTION_MASK
    images, masks = model.prepare_images(batch)
    language_mask = batch[OBS_LANGUAGE_ATTENTION_MASK]
    watch = capture_language_features(model, language_mask) if target_head is not None else nullcontext()
    actions = model.prepare_action(batch)
    outputs = []
    hook = None
    kwargs = {}
    if pose_supervision is not None:
        noise = model.model.sample_noise(actions.shape, actions.device)
        time = model.model.sample_time(actions.shape[0], actions.device)
        kwargs = {"noise": noise, "time": time}
        hook = model.model.action_out_proj.register_forward_hook(
            lambda _module, _inputs, output: outputs.append(output))
    try:
        with watch as features:
            losses = model.model.forward(images, masks, batch[OBS_LANGUAGE_TOKENS], language_mask,
                                         model.prepare_state(batch), actions, **kwargs)
    finally:
        if hook is not None:
            hook.remove()
    dimensions = model.config.action_feature.shape[0]
    weights = supervision.action_weights if supervision is not None else None
    loss = reduce_action_loss(losses, dimensions, weights)
    if pose_supervision is not None:
        t = time[:, None, None]
        xt = t * noise + (1 - t) * actions
        clean_prediction = xt - t * outputs[0]
        loss = loss + pose_supervision(clean_prediction, actions)
    if target_head is not None:
        labels = supervision.pixels
        valid = torch.isfinite(labels).all(dim=1)
        xy = target_head(take_features(features)).float()
        errors = (xy - labels.nan_to_num()).square().mean(dim=1)
        loss = loss + 2.0 * (errors * valid).sum() / valid.sum().clamp_min(1)
    return loss



def make_optimizer(model, lr, expert_lr=None, extra_parameters=()):
    """Allow the robot action expert to adapt faster than pretrained VLM layers."""
    import torch
    named = [(name, p) for name, p in model.named_parameters() if p.requires_grad]
    extra = list(extra_parameters)
    visual = [p for name, p in named if name.startswith("model.vlm_with_expert.vlm.")]
    visual_ids = {id(p) for p in visual}
    expert = [p for _, p in named if id(p) not in visual_ids] + extra
    groups = []
    if visual:
        groups.append({"params": visual, "lr": lr, "name": "vision_language"})
    if expert:
        groups.append({"params": expert, "lr": lr if expert_lr is None else expert_lr, "name": "action_expert"})
    all_ids = [id(p) for group in groups for p in group["params"]]
    if len(all_ids) != len(set(all_ids)):
        raise ValueError("Optimizer parameters must appear exactly once")
    return torch.optim.AdamW(groups, lr=lr, betas=(.9, .95), weight_decay=1e-5)

def train(args):
    import torch
    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    torch.set_num_threads(4)
    output = Path(args.output)
    if output.exists():
        raise ValueError("Use a new output directory to preserve previous checkpoints")
    output.mkdir(parents=True)
    previous_path = Path(args.base) / "episode_vla.json"
    previous = json.loads(previous_path.read_text()) if previous_path.exists() else None
    if previous and previous["schema"] != SCHEMA:
        raise ValueError("Cannot continue from a different robot embodiment")
    initial_memory = getattr(args, "initial_front_memory", False) or (previous or {}).get("initial_front_memory", False)
    rank = getattr(args, "lora_rank", 0)
    lora_vlm_layers = getattr(args, "lora_vlm_layers", 0)
    lora_vlm_only = getattr(args, "lora_vlm_only", False)
    lora_connector = getattr(args, "lora_vision_connector", False)
    peft_info = (previous or {}).get("peft_adapter")
    use_peft = bool(rank or peft_info)
    peft_model = None
    if use_peft and (initial_memory or getattr(args, "train_vision_connector", False) or getattr(args, "vlm_layers", 0)):
        raise ValueError("Official PEFT mode uses its own adapter targets; do not unfreeze base modules")
    if peft_info:
        if lora_connector and not peft_info.get("vision_connector_adapter"):
            raise ValueError("Adding a connector adapter requires a fresh foundation run")
        if rank and rank != peft_info["r"]:
            raise ValueError("Cannot change adapter rank when continuing")
        if lora_vlm_only and not peft_info.get("vlm_only"):
            raise ValueError("Cannot change adapter scope when continuing")
        if lora_vlm_layers and lora_vlm_layers != len(peft_info.get("vlm_adapter_layers", [])):
            raise ValueError("Cannot change VLM adapter layers when continuing")
        from .peft_training import load_adapter
        peft_model = load_adapter(args.base, args.device, trainable=True)
        model = peft_model.get_base_model()
    else:
        model = load_model(args.base, args.device, new_embodiment=previous is None,
                           initial_front_memory=initial_memory, fp32_parameters=not use_peft)
        if use_peft:
            if previous is None:
                raise ValueError("PEFT mode requires a trained Episode1 base checkpoint")
            from .peft_training import wrap_adapter
            peft_model = wrap_adapter(model, args.base, rank, vlm_layers=lora_vlm_layers,
                                      vlm_only=lora_vlm_only, vision_connector=lora_connector)
            model = peft_model.get_base_model()
            peft_info = {"base_checkpoint": str(Path(args.base).resolve()),
                         "base_weights_sha256": previous["weights_sha256"],
                         "r": rank, "lora_alpha": rank, "lora_dropout": 0.,
                         "target_modules": "official SmolVLA expert q/v and state/action/time projections"}
            if lora_vlm_layers:
                from .peft_training import vlm_adapter_layers
                peft_info["vlm_adapter_layers"] = vlm_adapter_layers(model, lora_vlm_layers)
                peft_info["target_modules"] += " plus selected VLM q/v"
                if lora_vlm_only:
                    peft_info["vlm_only"] = True
                    peft_info["target_modules"] = "only selected VLM q/v; action expert and projections frozen"
            if lora_connector:
                peft_info["vision_connector_adapter"] = True
                peft_info["target_modules"] += " plus low-rank vision connector"

    from .relative_actions import RELATIVE_JOINTS
    previous_representation = (previous or {}).get("model_action_representation")
    if previous_representation not in (None, RELATIVE_JOINTS):
        raise ValueError("Unknown model action representation")
    relative_actions = getattr(args, "relative_joint_actions", False) or previous_representation == RELATIVE_JOINTS
    if relative_actions and getattr(args, "tcp_pose_scene", None):
        raise ValueError("FK auxiliary loss expects absolute joint actions; disable it in relative mode")
    tracking_state = getattr(args, "command_tracking_state", False) or bool(
        (previous or {}).get("state_representation"))
    if tracking_state:
        if peft_info and peft_info.get("vlm_only"):
            raise ValueError("Tracking state requires a trainable state projection adapter")
        if not use_peft:
            raise ValueError("Command tracking currently requires a PEFT checkpoint")
        from .tracking_state import TRACKING_STATE, configure_tracking_state
        if (previous or {}).get("state_representation") not in (None, TRACKING_STATE):
            raise ValueError("Unknown state representation")
        configure_tracking_state(model)
    train_set = EpisodeDataset(args.dataset, model.config.chunk_size,
                               initial_front_memory=initial_memory, tracking_state=tracking_state,
                               relative_actions=relative_actions)
    valid_set = EpisodeDataset(args.dataset, model.config.chunk_size, "validation",
                               initial_front_memory=initial_memory, tracking_state=tracking_state,
                               relative_actions=relative_actions)
    if any(not isinstance(task, str) or not task.strip()
           for dataset in (train_set, valid_set) for task in dataset.tasks.values()):
        raise ValueError("Each training and validation episode requires a task instruction")
    # Preserve pretrained robot scaling when continuing; new data must not silently
    # change both the action semantics and validation normalization.
    stats = previous["statistics"] if previous else train_set.statistics()
    if relative_actions and previous and previous_representation != RELATIVE_JOINTS:
        from copy import deepcopy
        stats = deepcopy(stats)
        derived = train_set.statistics()["action"]
        # State and absolute gripper scaling stay exactly at the foundation values.
        for key in ("mean", "std"):
            stats["action"][key][:6] = derived[key][:6]
    if tracking_state and not (previous or {}).get("state_representation"):
        from .tracking_state import tracking_statistics
        stats = tracking_statistics(stats)
    custom_front_roi = getattr(args, "front_roi", None)
    image_rois = ({"front": list(custom_front_roi)} if custom_front_roi is not None else
                  {"front": [88/224,72/224,200/224,184/224]} if getattr(args,"front_workspace_roi",False)
                  else (previous or {}).get("image_rois",{}))
    target_cue = (FRONT_TARGET_BOX if getattr(args, "front_target_box", False)
                  else (previous or {}).get("target_cue"))
    processor = Processor(model, stats, args.device, image_rois, target_cue)
    initial_auditor = None
    if getattr(args, "initial_audit_scene", None):
        from .conditioning_audit import InitialConditioningAudit
        initial_auditor = InitialConditioningAudit(train_set, valid_set,
                                                  args.initial_audit_scene, args.device)
    initial_audit_every = getattr(args, "initial_audit_every", 500)
    pose_supervision = None
    if getattr(args, "tcp_pose_scene", None):
        from .pose_supervision import TCPPoseSupervision
        pose_supervision = TCPPoseSupervision(args.tcp_pose_scene, stats, args.device,
                                              args.tcp_pose_coefficient)
    vlm_layers = getattr(args,"vlm_layers",0)
    adapted_layers = []
    if vlm_layers:
        backbone = model.model.vlm_with_expert
        layers = backbone.get_vlm_model().text_model.layers
        if not 0 < vlm_layers <= len(layers)-2:
            raise ValueError("VLM layer count exceeds usable layers")
        adapted_layers = list(range(len(layers)-2-vlm_layers,len(layers)-2))
        for index in adapted_layers:
            for parameter in layers[index].parameters():
                parameter.requires_grad = True
        backbone.train_expert_only = False
    train_connector = getattr(args, "train_vision_connector", False)
    if train_connector:
        backbone = model.model.vlm_with_expert
        for parameter in backbone.get_vlm_model().connector.parameters():
            parameter.requires_grad = True
        backbone.train_expert_only = False
    pixel_path = getattr(args, "target_pixel_labels", None)
    stage_weights = getattr(args, "stage_action_weights", False)
    if pixel_path and (target_cue or image_rois):
        raise ValueError("Target pixel labels correspond to the original front image")
    target_head = make_target_head(model) if pixel_path else None
    pixels = np.load(pixel_path, mmap_mode="r") if pixel_path else None
    train_labels = DemonstrationLabels(train_set, pixels, stage_weights)
    valid_labels = DemonstrationLabels(valid_set, pixels, stage_weights)
    params = [p for p in model.parameters() if p.requires_grad]
    if target_head is not None:
        params.extend(target_head.parameters())
    if any(p.dtype != torch.float32 for p in params):
        raise RuntimeError("AMP training requires FP32 parameters for small AdamW updates")
    optimizer = make_optimizer(model, args.lr, getattr(args, "expert_lr", None),
                               () if target_head is None else target_head.parameters())
    print(json.dumps({"parameters": sum(p.numel() for p in model.parameters()),
                      "trainable": sum(p.numel() for p in params), "parameter_dtype": "trainable_fp32_frozen_base" if use_peft else "float32", "training_frames": len(train_set),
                      "validation_frames": len(valid_set)}), flush=True)
    rng = np.random.default_rng(args.seed)
    correction_ids = {e["id"] for e in train_set.records if e.get("source") == "actual_model_failure_expert_takeover"}
    correction_indices = np.array([i for i,(episode,_) in enumerate(train_set.index) if episode in correction_ids])
    original_indices = np.array([i for i,(episode,_) in enumerate(train_set.index) if episode not in correction_ids])
    fraction = getattr(args, "correction_fraction", 0.)
    if fraction and (not len(correction_indices) or not len(original_indices)):
        raise ValueError("Mixed sampling requires original and correction frames")
    paired_fraction = getattr(args, "paired_start_fraction", 0.)
    if paired_fraction and args.batch_size % 2:
        raise ValueError("Paired approach sampling needs an even batch size")
    paired = PairedStartSampler(train_set, getattr(args, "paired_start_frames", 16)) if paired_fraction else None
    schedule_path = getattr(args, "batch_schedule", None)
    schedule = None
    if schedule_path is not None:
        schedule = np.load(schedule_path, allow_pickle=False)
        expected_shape = (args.steps, args.accumulate, args.batch_size)
        if (schedule.shape != expected_shape or not np.issubdtype(schedule.dtype, np.integer)
                or np.any(schedule < 0) or np.any(schedule >= len(train_set))):
            raise ValueError(f"Training schedule must be {expected_shape} with valid integer frame indices")

    def batch(dataset, scheduled_indices=None):
        if scheduled_indices is not None:
            indices = scheduled_indices
        elif dataset is train_set and paired is not None and rng.random() < paired_fraction:
            indices = paired.sample(rng, args.batch_size)
        elif dataset is train_set and fraction:
            indices = [rng.choice(correction_indices if rng.random()<fraction else original_indices)
                       for _ in range(args.batch_size)]
        else:
            indices = rng.integers(len(dataset), size=args.batch_size)
        rows = [dataset[int(i)] for i in indices]
        inputs = processor.batch([r["state"] for r in rows], [r["front"] for r in rows], [r["wrist"] for r in rows],
                                 [r["task"] for r in rows], [r["action"] for r in rows],
                                 initial_fronts=[r["initial_front"] for r in rows] if initial_memory else None)
        labels = train_labels if dataset is train_set else valid_labels
        return inputs, labels.select(indices, args.device) if pixel_path or stage_weights else None
    def autocast():
        return torch.autocast(args.device.split(":")[0], dtype=torch.bfloat16, enabled=args.device.startswith("cuda"))
    manifest = {"schema": SCHEMA, "fps": 30, "action_names": ACTION_NAMES, "statistics": stats,
                "base": args.base, "dataset_sha256": hashlib.sha256((Path(args.dataset) / "dataset.json").read_bytes()).hexdigest(),
                "training_episode_ids": [e["id"] for e in train_set.records], "validation_episode_ids": [e["id"] for e in valid_set.records],
                "seed": args.seed, "trained_steps": 0, "source": "simulation_finetuning",
                "rollout_success_rate": None, "hardware_validated": False,
                "training_loss": "real_action_mean_plus_0.05_padding_mean",
                "limitations": ["Language generalization requires paired closed-loop evaluation", "Assumed gripper and actuator dynamics"]}
    if relative_actions:
        manifest["model_action_representation"] = RELATIVE_JOINTS
    if tracking_state:
        manifest["state_representation"] = TRACKING_STATE
    manifest["training_precision"] = "fp32_lora_adapters_frozen_base" if use_peft else "fp32_master_amp_bf16"
    if peft_info:
        manifest["peft_adapter"] = peft_info
        manifest["checkpoint_format"] = "peft_adapter_requires_immutable_base"
    manifest["train_vision_connector"] = train_connector
    manifest["optimizer_group_lrs"] = {g["name"]: g["lr"] for g in optimizer.param_groups}
    manifest["correction_fraction"] = fraction
    manifest["correction_sampling_semantics"] = "conditional probability per frame in non-paired training batches"
    manifest["image_rois"] = image_rois
    manifest["target_cue"] = target_cue
    manifest["initial_front_memory"] = initial_memory
    if pose_supervision is not None:
        manifest["tcp_pose_supervision"] = pose_supervision.manifest()
    if pixel_path:
        manifest["auxiliary_target"] = {"type": "front_uv_v1", "coefficient": 2.0,
                                         "labels_sha256": hashlib.sha256(Path(pixel_path).read_bytes()).hexdigest()}
    if stage_weights:
        manifest["training_loss"] += "_with_key_stage_weighting"
    manifest["adapted_vlm_layers"] = adapted_layers
    manifest["paired_start_fraction"] = paired_fraction
    manifest["paired_start_frames"] = getattr(args, "paired_start_frames", 16)
    manifest["normalization_source"] = "base_checkpoint" if previous else "training_split"
    if relative_actions and previous_representation != RELATIVE_JOINTS:
        manifest["normalization_source"] = "base_state_and_gripper_relative_arm_training_split"
    manifest["dataset_root"] = str(Path(args.dataset).resolve())
    if initial_auditor is not None:
        manifest["initial_conditioning_audit"] = initial_auditor.metadata
    if schedule_path is not None:
        manifest["batch_schedule_sha256"] = hashlib.sha256(Path(schedule_path).read_bytes()).hexdigest()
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
        if initial_auditor is not None:
            record = {"step": 0, "total_step": previous_steps,
                      "initial_conditioning_audit": initial_auditor(model, processor)}
            print(json.dumps(record), flush=True)
            log.write(json.dumps(record) + "\n"); log.flush()
        for step in range(1, args.steps + 1):
            model.train()
            optimizer.zero_grad(set_to_none=True)
            losses = []
            for microbatch in range(args.accumulate):
                indices = None if schedule is None else schedule[step-1, microbatch]
                with autocast():
                    loss = flow_matching_loss(model, *batch(train_set, indices), target_head, pose_supervision)
                if not torch.isfinite(loss):
                    raise RuntimeError("Nonfinite training loss")
                (loss / args.accumulate).backward()
                losses.append(loss.item())
            grad = torch.nn.utils.clip_grad_norm_(params, 10.)
            optimizer.step()
            if step == 1 and any(
                    state[key].dtype != torch.float32
                    for state in optimizer.state.values()
                    for key in ("exp_avg", "exp_avg_sq") if key in state):
                raise RuntimeError("AdamW moments must retain FP32 updates")
            record = {"step": step, "total_step": previous_steps + step, "loss": float(np.mean(losses)), "gradient_norm": float(grad), "elapsed_s": time.monotonic() - started}
            audit_due = initial_auditor is not None and (
                step % initial_audit_every == 0 or step == args.steps)
            if step == 1 or step % args.validate_every == 0 or step == args.steps or audit_due:
                model.eval()
                with torch.no_grad(), autocast():
                    record["validation_loss"] = float(np.mean([flow_matching_loss(model, *batch(valid_set), target_head, pose_supervision).item() for _ in range(4)]))
                if audit_due:
                    record["initial_conditioning_audit"] = initial_auditor(model, processor)
                print(json.dumps(record), flush=True)
            log.write(json.dumps(record) + "\n")
            log.flush()
        manifest["trained_steps"] = previous_steps + args.steps
        # Release optimizer/gradient storage before the CPU safetensors copy.
        # Otherwise laptop WSL memory can spike during checkpoint serialization.
        optimizer.zero_grad(set_to_none=True)
        del optimizer
        import gc
        gc.collect()
        model.to("cpu")
        if target_head is not None:
            target_head.to("cpu")
        if args.device.startswith("cuda"):
            torch.cuda.empty_cache()
        if peft_model is None:
            model.save_pretrained(output / "checkpoint")
        else:
            peft_model.save_pretrained(output / "checkpoint", safe_serialization=True,
                                       save_embedding_layers=False)
            model.config.save_pretrained(output / "checkpoint")
        if target_head is not None:
            from safetensors.torch import save_file
            save_file({k: v.detach().cpu() for k, v in target_head.state_dict().items()},
                      output / "checkpoint" / "auxiliary_target.safetensors")
        # Bundle only the small backbone config/tokenizer; backbone weights are
        # already part of model.safetensors. This makes the checkpoint portable.
        backbone = model.model.vlm_with_expert
        backbone.processor.save_pretrained(output / "checkpoint" / "vlm")
        backbone.vlm.config.save_pretrained(output / "checkpoint" / "vlm")
        digest = hashlib.sha256()
        weight_name = "adapter_model.safetensors" if use_peft else "model.safetensors"
        with (output / "checkpoint" / weight_name).open("rb") as weight_file:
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
    p.add_argument("--batch-schedule", type=Path,
                   help="Optional .npy array of train frame indices with shape (steps, accumulation, batch size)")
    p.add_argument("--correction-fraction", type=float, default=0., help="Probability of sampling a correction frame in training")
    camera = p.add_mutually_exclusive_group()
    camera.add_argument("--front-workspace-roi", action="store_true")
    camera.add_argument("--front-roi", nargs=4, type=float, metavar=("X0","Y0","X1","Y1"),
                        help="Fixed normalized front-camera workspace crop, shared by training and serving")
    p.add_argument("--initial-front-memory", action="store_true")
    p.add_argument("--front-target-box", action="store_true", help="Condition the front image on the instructed cube")
    objectives = p.add_mutually_exclusive_group()
    objectives.add_argument("--target-pixel-labels", type=Path)
    objectives.add_argument("--stage-action-weights", action="store_true")
    p.add_argument("--tcp-pose-scene", type=Path)
    p.add_argument("--tcp-pose-coefficient", type=float, default=1.)
    p.add_argument("--vlm-layers",type=int,default=0)
    p.add_argument("--train-vision-connector", action="store_true")
    p.add_argument("--initial-audit-scene", type=Path)
    p.add_argument("--initial-audit-every", type=int, default=500)
    p.add_argument("--relative-joint-actions", action="store_true")
    p.add_argument("--lora-vision-connector", action="store_true")
    p.add_argument("--lora-vlm-only", action="store_true")
    p.add_argument("--lora-vlm-layers", type=int, default=0)
    p.add_argument("--command-tracking-state", action="store_true")
    p.add_argument("--lora-rank", type=int, default=0, help="Use official LeRobot LoRA targets; zero disables")
    p.add_argument("--expert-lr", type=float, help="Optional separate learning rate for the action expert")
    p.add_argument("--paired-start-fraction", type=float, default=0.)
    p.add_argument("--paired-start-frames", type=int, default=16)
    p.add_argument("--lr", type=float, default=1e-4)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--validate-every", type=int, default=100)
    args = p.parse_args()
    if args.initial_audit_every < 1:
        p.error("Initial audit frequency must be positive")
    if args.lora_vision_connector and not args.lora_rank:
        p.error("Connector adapter requires a positive LoRA rank")
    if args.lora_vlm_only and not args.lora_vlm_layers:
        p.error("VLM-only mode requires positive VLM adapter layer count")
    if args.lora_vlm_layers < 0 or (args.lora_vlm_layers and not args.lora_rank):
        p.error("VLM adapter layers require a positive LoRA rank")
    if args.lora_rank < 0:
        p.error("LoRA rank must be nonnegative")
    if not np.isfinite(args.lr) or args.lr <= 0:
        p.error("Learning rate must be finite and positive")
    if args.expert_lr is not None and (not np.isfinite(args.expert_lr) or args.expert_lr <= 0):
        p.error("Expert learning rate must be finite and positive")
    if not np.isfinite(args.tcp_pose_coefficient) or args.tcp_pose_coefficient <= 0:
        p.error("TCP pose coefficient must be finite and positive")
    if not 0 <= args.paired_start_fraction <= 1 or args.paired_start_frames < 1:
        p.error("Paired sampling fraction must be in [0,1] and frames positive")
    if not 0 <= args.correction_fraction <= 1:
        p.error("Correction fraction must be between zero and one")
    if min(args.steps, args.batch_size, args.accumulate, args.validate_every) < 1:
        p.error("Training counts must be positive")
    print(train(args))


if __name__ == "__main__":
    main()
