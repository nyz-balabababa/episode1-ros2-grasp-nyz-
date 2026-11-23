"""Frozen expanded layouts, data lineage, and correction ablation preparation."""
import argparse,copy,json,hashlib
from pathlib import Path
import numpy as np
from . import spatial_experiment as spatial
from .simulation import expert_trajectory

def layouts(count,split,seed):
    rng=np.random.default_rng(seed)
    for i in range(count):
        angle=(0,np.pi/4,np.pi/2,3*np.pi/4)[(i//2)%4]
        center=np.array([rng.uniform(.225,.255),rng.uniform(-.008,.008)])
        delta=rng.uniform(.035,.050)*np.array([np.cos(angle),np.sin(angle)])
        xy=(center-delta,center+delta)
        yield dict(group=f"expanded_{split}_{i:03d}",split=split,seed=seed+i,
                   xy={c:p.tolist() for c,p in zip(spatial.COLORS,xy if i%2==0 else xy[::-1])},
                   support_m=(0.,.012,.024)[(i//8)%3])

def merge(sources,destination):
    destination.mkdir()
    records=[];metadata=None
    for root in sources:
        meta=json.loads((root/"dataset.json").read_text())
        if metadata is None:metadata=copy.deepcopy(meta)
        for e in meta["episodes"]:
            row=dict(e,id=len(records))
            (destination/f"episode_{row['id']:05d}").symlink_to((root/f"episode_{e['id']:05d}").resolve())
            row["source_episode_id"]=e["id"];row["source_dataset"]=str(root.resolve())
            records.append(row)
    metadata.update(episodes=records,explicit_splits=True,source="expanded_paired_experiment")
    (destination/"dataset.json").write_text(json.dumps(metadata,indent=2))

def main(root):
    workspace=Path("/home/nayra/ros2_ws")
    old=workspace/"vla_runs/spatial_20261116"
    root.mkdir(parents=True,exist_ok=False)
    (root/"scene.xml").symlink_to((old/"scene.xml").resolve())
    test=list(layouts(12,"test",20264117))
    # Cover all three heights in the independent test.
    for i,e in enumerate(test):e["support_m"]=(0.,.012,.024)[i//4]
    (root/"test.json").write_text(json.dumps(test,indent=2))
    plan=dict(train_new_layouts=24,train_original_layouts=18,validation_new_layouts=6,
              test_layouts=12,test_trials_per_model=24,
              models=["previous_candidate","expanded_no_corrections","expanded_with_corrections"],
              primary="requested object lifted with bilateral contact for 1 second",
              controller="unchanged ContinuousController/WebSocket, 14 s timeout",
              test_seed=42,pointcloud=False,
              test_sha256=hashlib.sha256((root/"test.json").read_bytes()).hexdigest(),
              paired_fraction=.4,conditional_correction_fraction=.25,
              training="400 start-focused steps; matched 600-step full-trajectory branches")
    (root/"plan.json").write_text(json.dumps(plan,indent=2))
    spatial.layouts=layouts
    spatial.collect_pair(root/"scene.xml",root/"new_data",24,20261117)
    merge([old/"data",root/"new_data"],root/"plain_data")
    merge([old/"data",root/"new_data",workspace/"vla_runs/five_way_20261116/baseline/corrections"],root/"mixed_data")
    sim=spatial.SpatialSimulation(root/"scene.xml")
    controls=[]
    for layout in test:
        for color in spatial.PROMPTS:
            sim.setup(layout,color)
            held=0
            for action in expert_trajectory(sim,layout["support_m"]):
                sim.step(action)
                held=held+1 if sim.object_height-layout["support_m"]>.075 and len(sim.contacts_for(color))==2 else 0
            controls.append(dict(group=layout["group"],color=color,success=held>=30))
    sim.close()
    (root/"expert_test_control.json").write_text(json.dumps(controls,indent=2))
    print("EXPERT TEST",sum(x["success"] for x in controls),"/",len(controls),flush=True)
if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("root",type=Path);a=p.parse_args();main(a.root)
