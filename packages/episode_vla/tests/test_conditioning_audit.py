"""Audit inference must not perturb the optimizer's random stream or train mode."""
from types import SimpleNamespace
import numpy as np
import torch
from episode_vla.conditioning_audit import InitialConditioningAudit

def test_audit_preserves_training_rng_mode_and_weights():
    class Dataset:
        initial_front_memory=False
        relative_actions=False
        def __getitem__(self,i):
            return dict(state=np.zeros(7,np.float32),front=np.zeros((16,16,3),np.uint8),
                wrist=np.zeros((16,16,3),np.uint8),task=("red","blue")[i])
    class Model(torch.nn.Module):
        def __init__(self):
            super().__init__();self.weight=torch.nn.Parameter(torch.tensor(1.))
            self.config=SimpleNamespace(chunk_size=50,max_action_dim=32)
        def reset(self):pass
        def predict_action_chunk(self,batch,noise):
            torch.rand(3)  # Deliberately consume a generator inside the audit.
            return batch["targets"]
    class Processor:
        def batch(self,states,fronts,wrists,prompts,**kwargs):
            target=torch.zeros((len(prompts),50,7))
            for i,p in enumerate(prompts):target[i,:,0]=.1 if p=="red" else .2
            return {"targets":target}
        def decode(self,value):return value.numpy()
    audit=InitialConditioningAudit.__new__(InitialConditioningAudit)
    audit.device="cpu";audit.model=object();audit.tcp=0
    audit.data=SimpleNamespace(qpos=np.zeros(6),site_xpos=np.zeros((1,3)))
    def fk(model,data):data.site_xpos[0]=data.qpos[:3]
    audit.mujoco=SimpleNamespace(mj_kinematics=fk)
    pair=[dict(id=0,color="red",xy={"red":[.1,0.],"blue":[.2,0.]}),
          dict(id=1,color="blue",xy={"red":[.1,0.],"blue":[.2,0.]})]
    audit.groups=[(split,Dataset(),pair,{0:0,1:1}) for split in ("train","validation")]
    model=Model().train();torch.manual_seed(71);before=torch.get_rng_state().clone()
    result=audit(model,Processor())
    assert torch.equal(torch.get_rng_state(),before)
    assert model.training and torch.is_grad_enabled()
    assert model.weight.item()==1. and model.weight.grad is None
    assert result["train"]["correct"]==result["validation"]["correct"]==2
    assert result["train"]["median_target_error_mm"]<1e-4
