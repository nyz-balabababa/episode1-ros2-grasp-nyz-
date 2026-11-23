"""Controlled spatial/language diagnostics. Truth is confined to scoring/expert collection."""
import argparse,copy,json,hashlib
from pathlib import Path
import numpy as np
import mujoco
from .spatial_experiment import SpatialSimulation,PROMPTS
from .simulation import expert_trajectory,SCHEMA,ACTION_NAMES
from .localization_audit import fk
from .policy import SmolVLAPolicyAdapter
from .corrections import restore

def save(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2))

def prepare(source,out):
    out.mkdir(parents=True,exist_ok=False)
    meta=json.loads((source/"data/dataset.json").read_text())
    small=copy.deepcopy(meta)
    small["episodes"]=[e for e in meta["episodes"] if (e["split"]=="train" and e["id"]<4) or e["split"]=="validation"]
    data=out/"tiny_data";data.mkdir()
    for e in small["episodes"]:
        (data/f"episode_{e['id']:05d}").symlink_to((source/"data"/f"episode_{e['id']:05d}").resolve())
    save(data/"dataset.json",small)

def variants(sim,layout,color,mode):
    layout=copy.deepcopy(layout)
    if mode=="swapped":
        layout["xy"]["red"],layout["xy"]["blue"]=layout["xy"]["blue"],layout["xy"]["red"]
    sim.setup(layout,color)
    if mode=="single":
        other="blue" if color=="red" else "red"
        adr=sim.model.jnt_qposadr[sim.model.body_jntadr[sim.ids[other]]]
        sim.data.qpos[adr:adr+3]=[-5,-5,-1]
        mujoco.mj_forward(sim.model,sim.data)
    return layout

def snap(sim,layout):
    spec=int(mujoco.mjtState.mjSTATE_INTEGRATION)
    values=np.empty(mujoco.mj_stateSize(sim.model,spec))
    mujoco.mj_getState(sim.model,sim.data,values,spec)
    return dict(format="episode1.mujoco.integration.v1",mujoco_version=mujoco.__version__,
                source="actual_model_deviation",expert_used_before_capture=False,scene=layout,
                timestep=sim.model.opt.timestep,state_spec=spec,integration_state=values.tolist(),
                last_target=sim.last_target.tolist(),held_steps=sim.held_steps,
                qpos=sim.data.qpos.tolist(),qvel=sim.data.qvel.tolist(),ctrl=sim.data.ctrl.tolist())

def corrections(scene,captures,out):
    records=[]
    for index,cap in enumerate(captures):
        sim=SpatialSimulation(scene)
        sim.setup(cap["saved"]["scene"],cap["color"])
        sim.object_qadr=sim.model.jnt_qposadr[sim.model.body_jntadr[sim.ids[cap["color"]]]]
        error=restore(sim,cap["saved"])
        folder=out/f"episode_{index:05d}";folder.mkdir(parents=True)
        rows={k:[] for k in ("state","action","timestamp","front","wrist")}
        held=0
        for action in expert_trajectory(sim,cap["saved"]["scene"]["support_m"]):
            rows["state"].append(sim.state());rows["timestamp"].append(sim.data.time)
            for camera in ("front","wrist"): rows[camera].append(sim.image(camera))
            sim.step(action);rows["action"].append(sim.last_target.copy())
            held=held+1 if sim.object_height-cap["saved"]["scene"]["support_m"]>.075 and len(sim.contacts_for(cap["color"]))==2 else 0
        for key,values in rows.items():np.save(folder/f"{key}.npy",values)
        record=dict(id=index,group=cap["saved"]["scene"]["group"],split="train",
                    task=PROMPTS[cap["color"]],color=cap["color"],source="actual_model_failure_expert_takeover",
                    success=held>=30,frames=len(rows["state"]),restore_max_error=error,
                    trigger=cap["trigger"],policy=False)
        save(folder/"metadata.json",record);records.append(record)
        sim.close()
    save(out/"dataset.json",dict(schema=SCHEMA,fps=30,action_names=ACTION_NAMES,
         episodes=records,explicit_splits=True,source="diagnostic_expert_corrections_not_policy_success"))
    print("corrections",json.dumps(records),flush=True)

def run(source,checkpoint,out,mode):
    import torch
    policy=SmolVLAPolicyAdapter(checkpoint);policy.warmup()
    meta=json.loads((source/"data/dataset.json").read_text())
    sim=SpatialSimulation(source/"scene.xml")
    output=[];captures=[]
    episodes=[e for e in meta["episodes"] if e["color"]=="red" and e["id"] in (0,2,36,38)]
    modes=("single","dual","swapped") if mode=="ablate" else ("dual",)
    for e in episodes:
        layout={k:e[k] for k in ("group","split","seed","xy","support_m")}
        for variant in modes:
            for color in PROMPTS:
                current=variants(sim,layout,color,variant)
                images={k:sim.image(k) for k in ("front","wrist")}
                imagehash=hashlib.sha256(b"".join(images[k].tobytes() for k in ("front","wrist"))).hexdigest()
                seedrows=[]
                for seed in (0,1,2,42):
                    torch.manual_seed(seed)
                    actions=policy.infer(sim.state(),images,PROMPTS[color])
                    end=fk(sim,actions[-1])
                    distances={c:float(np.linalg.norm(end[:2]-xy)) for c,xy in current["xy"].items()}
                    seedrows.append(dict(seed=seed,endpoint=end.tolist(),target_xy_mm=1000*distances[color],
                                         nearest_correct=min(distances,key=distances.get)==color))
                record=dict(group=e["group"],split=e["split"],variant=variant,color=color,
                            image_sha=imagehash,initial=seedrows)
                if mode=="ablate":
                    torch.manual_seed(42)
                    minimum=1e9;first=None;held=0;captured=False;error=None
                    for chunk in range(12):
                        actions=policy.infer(sim.state(),{k:sim.image(k) for k in ("front","wrist")},PROMPTS[color])
                        for action in actions[:25]:
                            tcp=sim.data.site_xpos[sim.tcp_id].copy()
                            distance=float(np.linalg.norm(tcp[:2]-sim.data.xpos[sim.ids[color],:2]))
                            minimum=min(minimum,distance)
                            if first is None and action[6]<.65 and sim.last_target[6]>=.65:first=1000*distance
                            if (not captured and variant=="dual" and e["split"]=="train"
                                and sim.data.time>=3 and distance>.035):
                                captures.append(dict(color=color,saved=snap(sim,current),
                                     trigger=dict(time=float(sim.data.time),xy_m=distance)))
                                captured=True
                            try:sim.step(action)
                            except ValueError as exc:error=str(exc);break
                            held=held+1 if sim.object_height-current["support_m"]>.075 and len(sim.contacts_for(color))==2 else 0
                            if held>=30:break
                        if error or held>=30:break
                    record.update(minimum_xy_mm=1000*minimum,first_close_xy_mm=first,success=held>=30,error=error,
                                  note="Synchronous 25-action execution; inference pauses physics; not production timing.")
                output.append(record);save(out/"results.json",output)
                print(e["group"],variant,color,record.get("success"),flush=True)
    sim.close()
    if mode=="ablate":
        save(out/"captures.json",captures)
        corrections(source/"scene.xml",captures,out/"corrections")

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--checkpoint",type=Path);p.add_argument("--mode",choices=("prepare","ablate","initial"),default="ablate")
    a=p.parse_args()
    if a.mode=="prepare":prepare(a.source,a.output)
    else:run(a.source,a.checkpoint,a.output,a.mode)
