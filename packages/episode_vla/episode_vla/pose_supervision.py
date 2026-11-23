"""Optional differentiable TCP supervision; never used as a runtime controller."""
import hashlib
from pathlib import Path
import torch

class TCPPoseSupervision:
    def __init__(self, scene, statistics, device, coefficient=1.0):
        import pytorch_kinematics as pk
        self.scene = Path(scene).resolve()
        self.coefficient = float(coefficient)
        chain = pk.build_chain_from_mjcf(self.scene.read_text(), body="base_link")
        self.chain = pk.SerialChain(chain, "tcp").to(dtype=torch.float32, device=device)
        if self.chain.get_joint_parameter_names() != [f"joint{i}" for i in range(1, 7)]:
            raise ValueError("TCP chain must contain the six action joints in order")
        self.mean = torch.tensor(statistics["action"]["mean"][:6], device=device, dtype=torch.float32)
        self.std = torch.tensor(statistics["action"]["std"][:6], device=device, dtype=torch.float32)

    def transforms(self, normalized_actions):
        q = normalized_actions[..., :6].float() * self.std + self.mean
        return self.chain.forward_kinematics(q.reshape(-1, 6)).get_matrix()

    def __call__(self, prediction, target):
        # FP32 keeps centimetre-level geometry out of BF16 rounding.
        with torch.autocast(prediction.device.type, enabled=False):
            pred = self.transforms(prediction)
            with torch.no_grad():
                truth = self.transforms(target)
            position = ((pred[:, :3, 3] - truth[:, :3, 3]) / .05).square().mean()
            rotation = (pred[:, :3, :3] - truth[:, :3, :3]).square().mean()
            return self.coefficient * (position + .1 * rotation)

    def manifest(self):
        return {"library": "pytorch_kinematics==0.10.0", "scene": str(self.scene),
                "scene_sha256": hashlib.sha256(self.scene.read_bytes()).hexdigest(),
                "coefficient": self.coefficient, "position_scale_m": .05,
                "rotation_coefficient": .1, "runtime_geometry_control": False}
