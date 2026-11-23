"""Fixed initial-observation diagnostics; NOT closed-loop grasp accuracy."""
import hashlib
from pathlib import Path
import numpy as np

class InitialConditioningAudit:
    def __init__(self, train_set, valid_set, scene, device):
        import mujoco
        from .data import PairedStartSampler
        self.device, self.mujoco = device, mujoco
        self.scene = Path(scene).resolve()
        self.model = mujoco.MjModel.from_xml_path(str(self.scene))
        self.data = mujoco.MjData(self.model)
        self.tcp = self.model.site("tcp").id
        self.groups = []
        rng = np.random.default_rng(2026112045)
        for split, dataset in (("train", train_set), ("validation", valid_set)):
            sampler = PairedStartSampler(dataset, 1)
            chosen = (sorted(rng.choice(len(sampler.pairs), min(12, len(sampler.pairs)), replace=False))
                      if split == "train" else range(len(sampler.pairs)))
            for index in chosen:
                pair = sampler.pairs[int(index)]
                if any("xy" not in e or "color" not in e for e in pair):
                    raise ValueError("Initial audit requires paired geometric metadata")
                self.groups.append((split, dataset, pair, sampler.offsets))
        self.metadata = dict(scope="initial chunk endpoint within35mm and nearest requested cube; not grasp success",
            scene=str(self.scene), scene_sha256=hashlib.sha256(self.scene.read_bytes()).hexdigest(),
            train_groups=[p[0]["group"] for split,_,p,_ in self.groups if split=="train"],
            validation_groups=[p[0]["group"] for split,_,p,_ in self.groups if split=="validation"])

    def __call__(self, model, processor):
        import torch
        rows = []
        previous_mode = model.training
        cuda = self.device.startswith("cuda")
        devices = [torch.device(self.device).index or 0] if cuda else []
        try:
            model.eval()
            # Audits must not consume the training noise RNG or alter dropout mode.
            with torch.random.fork_rng(devices=devices), torch.inference_mode():
                for group_index,(split,dataset,pair,offsets) in enumerate(self.groups):
                    torch.manual_seed(16000+group_index)
                    batch_rows = [dataset[offsets[e["id"]]] for e in pair]
                    batch = processor.batch([x["state"] for x in batch_rows],
                        [x["front"] for x in batch_rows], [x["wrist"] for x in batch_rows],
                        [x["task"] for x in batch_rows],
                        initial_fronts=[x["initial_front"] for x in batch_rows]
                            if dataset.initial_front_memory else None)
                    noise = torch.randn((1,model.config.chunk_size,model.config.max_action_dim),
                                        device=self.device).repeat(len(pair),1,1)
                    model.reset()
                    with torch.autocast(self.device.split(":")[0], dtype=torch.bfloat16, enabled=cuda):
                        predictions = model.predict_action_chunk(batch, noise=noise)
                    actions = processor.decode(predictions)
                    for e,row,prediction in zip(pair,batch_rows,actions,strict=True):
                        if dataset.relative_actions:
                            from .relative_actions import absolute_joint_actions
                            prediction = absolute_joint_actions(prediction, row["state"][:7])
                        self.data.qpos[:6] = prediction[-1,:6]
                        self.mujoco.mj_kinematics(self.model,self.data)
                        xy = self.data.site_xpos[self.tcp,:2]
                        distances = {c:1000*float(np.linalg.norm(xy-np.asarray(p)))
                                     for c,p in e["xy"].items()}
                        nearest = min(distances,key=distances.get)
                        rows.append(dict(split=split,color=e["color"],
                            correct=nearest==e["color"] and distances[e["color"]]<=35.,
                            error_mm=distances[e["color"]]))
        finally:
            model.train(previous_mode)
        return {split:dict(observations=len(sub),correct=sum(x["correct"] for x in sub),
                   median_target_error_mm=float(np.median([x["error_mm"] for x in sub])))
                for split in ("train","validation")
                for sub in [[x for x in rows if x["split"]==split]]}
