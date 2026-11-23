"""Offline FK and paired-observation audits; truth is used only for evaluation."""
import argparse
import json
from pathlib import Path
import mujoco
import numpy as np
from .spatial_experiment import SpatialSimulation, PROMPTS

def fk(sim, q):
    data = mujoco.MjData(sim.model)
    data.qpos[:6] = np.asarray(q)[:6]
    mujoco.mj_forward(sim.model, data)
    return data.site_xpos[sim.tcp_id].copy()

def traces(root, output, rollout=None):
    sim = SpatialSimulation(root/"scene.xml")
    records = []
    directories = [rollout] if rollout else [root/"language_final",root/"ab_async"]
    for directory in directories:
        group = directory.name
        for path in sorted(directory.glob("*/trace.jsonl")):
            if path.parent.name.startswith("feedback"):
                continue
            result = json.loads((path.parent/"result.json").read_text())
            target = result["target"]
            other = "red" if target == "blue" else "blue"
            rows = [json.loads(s) for s in path.read_text().splitlines()]
            previous = np.array(rows[0]["state"])
            close = None
            tracking, preclose = [], []
            commands = []
            for row in rows:
                actual = np.array(row["tcp"])
                previous = np.asarray(row.get("commanded",previous)).copy()
                applied = fk(sim, previous)
                tracking.append(float(np.linalg.norm(actual-applied)))
                action = row["action"]
                if action is not None:
                    proposed = fk(sim, action)
                    if close is None and action[6] < .65 and previous[6] >= .65:
                        close = {"tick":row["tick"],"sim_s":row["sim_s"],
                                 "actual_target_xy_mm":1000*float(np.linalg.norm(actual[:2]-np.array(row["truth"][target])[:2])),
                                 "proposed_target_xy_mm":1000*float(np.linalg.norm(proposed[:2]-np.array(row["truth"][target])[:2])),
                                 "actual_other_xy_mm":1000*float(np.linalg.norm(actual[:2]-np.array(row["truth"][other])[:2])),
                                 "proposed_actual_mm":1000*float(np.linalg.norm(proposed-actual)),
                                 "actual_z":float(actual[2]),"proposed_z":float(proposed[2]),
                                 "joint_tracking_rad":float(np.max(np.abs(previous[:6]-np.array(row["state"])[:6])))}
                    if close is None:
                        preclose.append({"actual_target_xy_mm":1000*float(np.linalg.norm(actual[:2]-np.array(row["truth"][target])[:2])),
                                         "proposed_target_xy_mm":1000*float(np.linalg.norm(proposed[:2]-np.array(row["truth"][target])[:2])),
                                         "actual_other_xy_mm":1000*float(np.linalg.norm(actual[:2]-np.array(row["truth"][other])[:2]))})
                    previous += np.clip(np.asarray(action)-previous,-np.r_[np.full(6,1.2),2.]/30,np.r_[np.full(6,1.2),2.]/30)
                else:
                    previous[:6] = row["state"][:6]
            records.append({"trial":path.parent.name,"group":group,"target":target,
                            "success":result["success"],"detail":result["detail"],"close":close,
                            "tracking_median_mm":1000*float(np.median(tracking)),
                            "tracking_p95_mm":1000*float(np.quantile(tracking,.95)),
                            "preclose_min":{k:min(r[k] for r in preclose) for k in preclose[0]} if preclose else None})
    output.mkdir(parents=True,exist_ok=True)
    (output/"trace_audit.json").write_text(json.dumps(records,indent=2))
    for group in sorted({r["group"] for r in records}):
        rr=[r for r in records if r["group"]==group]
        closes=[r["close"] for r in rr if r["close"]]
        print(group,json.dumps({"trials":len(rr),"closes":len(closes),
              "actual_close_xy_median_mm":float(np.median([r["actual_target_xy_mm"] for r in closes])),
              "proposed_close_xy_median_mm":float(np.median([r["proposed_target_xy_mm"] for r in closes])),
              "proposed_vs_actual_median_mm":float(np.median([r["proposed_actual_mm"] for r in closes])),
              "tracking_p95_median_mm":float(np.median([r["tracking_p95_mm"] for r in rr]))}),flush=True)
    sim.close()

def predictions(root, checkpoint, output):
    import torch
    from .policy import SmolVLAPolicyAdapter
    adapter=SmolVLAPolicyAdapter(checkpoint)
    adapter.warmup()
    sim=SpatialSimulation(root/"scene.xml")
    meta=json.loads((root/"data/dataset.json").read_text())
    records=[]
    for episode in meta["episodes"]:
        if episode["split"] != "validation":
            continue
        folder=root/"data"/f"episode_{episode['id']:05d}"
        arrays={k:np.load(folder/f"{k}.npy",mmap_mode="r") for k in ("state","action","front","wrist")}
        for frame in (0,30,60,100,120,150):
            images={k:arrays[k][frame].copy() for k in ("front","wrist")}
            torch.manual_seed(42)
            prediction=adapter.infer(arrays["state"][frame],images,episode["task"])
            indices=np.minimum(np.arange(frame,frame+len(prediction)),len(arrays["action"])-1)
            target=arrays["action"][indices]
            pp=np.array([fk(sim,q) for q in prediction])
            tt=np.array([fk(sim,q) for q in target])
            close=np.where(prediction[:,6]<.65)[0]
            records.append({"episode":episode["id"],"group":episode["group"],"color":episode["color"],"frame":frame,
                            "tcp_error_mean_mm":1000*float(np.linalg.norm(pp-tt,axis=1).mean()),
                            "endpoint_target_xy_mm":1000*float(np.linalg.norm(pp[-1,:2]-episode["xy"][episode["color"]])),
                            "predicted_endpoint":pp[-1].tolist(),"expert_endpoint":tt[-1].tolist(),
                            "first_close_index":int(close[0]) if len(close) else None,
                            "first_close_target_xy_mm":1000*float(np.linalg.norm(pp[close[0],:2]-episode["xy"][episode["color"]])) if len(close) else None,
                            "action_mae":np.abs(prediction-target).mean(0).tolist()})
            output.mkdir(parents=True,exist_ok=True)
            np.savez(output/f"prediction_{episode['id']}_{frame}.npz",prediction=prediction,expert=target,predicted_tcp=pp,expert_tcp=tt)
        print("predicted episode",episode["id"],flush=True)
    (output/"prediction_audit.json").write_text(json.dumps(records,indent=2))
    for frame in (0,30,60,100,120,150):
        rr=[r for r in records if r["frame"]==frame]
        print("frame",frame,"mean TCP error mm",np.mean([r["tcp_error_mean_mm"] for r in rr]),
              "median endpoint XY mm",np.median([r["endpoint_target_xy_mm"] for r in rr]),flush=True)
    sim.close()

def initial_probes(root, checkpoint, output):
    import torch
    from .policy import SmolVLAPolicyAdapter
    adapter = SmolVLAPolicyAdapter(checkpoint)
    adapter.warmup()
    sim = SpatialSimulation(root/"scene.xml")
    meta = json.loads((root/"data/dataset.json").read_text())
    rows = []
    for episode in meta["episodes"]:
        if episode["split"] != "validation" or episode["color"] != "red":
            continue
        folder = root/"data"/f"episode_{episode['id']:05d}"
        state = np.load(folder/"state.npy", mmap_mode="r")[0]
        images = {k:np.load(folder/f"{k}.npy",mmap_mode="r")[0].copy() for k in ("front","wrist")}
        for seed in (0,1,2,42):
            for color,prompt in PROMPTS.items():
                torch.manual_seed(seed)
                prediction = adapter.infer(state,images,prompt)
                position = fk(sim,prediction[-1])
                distances = {c:float(np.linalg.norm(position[:2]-xy)) for c,xy in episode["xy"].items()}
                nearest = min(distances,key=distances.get)
                rows.append({"group":episode["group"],"seed":seed,"color":color,
                             "endpoint":position.tolist(),"distances":distances,
                             "correct_nearest":nearest==color,
                             "correct_within_35mm":nearest==color and distances[color]<.035})
    output.mkdir(parents=True,exist_ok=True)
    pairs = [rows[i:i+2] for i in range(0,len(rows),2)]
    summary = {"checkpoint":str(checkpoint),"trials":len(rows),
               "correct_nearest":sum(r["correct_nearest"] for r in rows),
               "correct_within_35mm":sum(r["correct_within_35mm"] for r in rows),
               "both_correct_pairs":sum(all(r["correct_within_35mm"] for r in pair) for pair in pairs),
               "pairs":len(pairs),
               "median_target_xy_mm":1000*float(np.median([r["distances"][r["color"]] for r in rows])),
               "median_prompt_separation_mm":1000*float(np.median([np.linalg.norm(np.array(p[0]["endpoint"])-p[1]["endpoint"]) for p in pairs])),
               "note":"First 50-action predicted endpoint on identical validation observations; not closed-loop success."}
    (output/"initial_probe_rows.json").write_text(json.dumps(rows,indent=2))
    (output/"initial_probe_summary.json").write_text(json.dumps(summary,indent=2))
    print(json.dumps(summary),flush=True)
    sim.close()

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--checkpoint",type=Path)
    p.add_argument("--initial-only",action="store_true")
    p.add_argument("--trace-dir",type=Path)
    a=p.parse_args()
    if a.initial_only: initial_probes(a.root,a.checkpoint,a.output)
    elif a.checkpoint: predictions(a.root,a.checkpoint,a.output)
    else: traces(a.root,a.output,a.trace_dir)
