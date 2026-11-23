"""Opt-in privileged takeover after a REAL model deviation; never imported by policy."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import numpy as np
import mujoco
from .simulation import Simulation, expert_trajectory, SCHEMA, ACTION_NAMES
from .data import TASK


def restore(sim, saved):
    if saved["format"] != "episode1.mujoco.integration.v1" or saved["mujoco_version"] != mujoco.__version__:
        raise ValueError("Snapshot format/MuJoCo version mismatch")
    if saved.get("source") != "actual_model_deviation" or saved.get("expert_used_before_capture") is not False:
        raise ValueError("Takeover must originate from a real model rollout")
    if saved["scene"]["split"] != "train":
        raise ValueError("Independent test scenes cannot produce training corrections")
    if abs(saved["timestep"] - sim.model.opt.timestep) > 1e-12:
        raise ValueError("Physics timestep mismatch")
    spec = saved["state_spec"]
    if spec != int(mujoco.mjtState.mjSTATE_INTEGRATION):
        raise ValueError("Snapshot must include the complete integration state")
    state = np.asarray(saved["integration_state"], dtype=float)
    if state.shape != (mujoco.mj_stateSize(sim.model, spec),) or not np.isfinite(state).all():
        raise ValueError("Invalid integration state")
    target = np.asarray(saved["last_target"], dtype=float)
    if target.shape != (7,) or not np.isfinite(target).all():
        raise ValueError("Invalid saved command")
    mujoco.mj_setState(sim.model, sim.data, state, spec)
    mujoco.mj_forward(sim.model, sim.data)
    # Forward refreshes derived geometry; restore warm-start/user integration fields unchanged.
    mujoco.mj_setState(sim.model, sim.data, state, spec)
    sim.last_target = target.copy()
    sim.held_steps = int(saved["held_steps"])
    sim.object_xy = sim.data.qpos[sim.object_qadr:sim.object_qadr+2].copy()
    for key in ("qpos", "qvel", "ctrl"):
        np.testing.assert_allclose(getattr(sim.data, key), saved[key], atol=1e-12, rtol=0)
    actual = np.empty_like(state)
    mujoco.mj_getState(sim.model, sim.data, actual, spec)
    np.testing.assert_allclose(actual, state, atol=1e-12, rtol=0)
    return float(np.max(np.abs(actual-state)))


def collect(scene, captures, output, experiment):
    started=time.monotonic()
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    experiment=json.loads(Path(experiment).read_text())
    scene_sha=hashlib.sha256(Path(scene).read_bytes()).hexdigest()
    if scene_sha != experiment["scene_sha256"]:
        raise ValueError("Scene changed since real-model capture")
    records=[]
    for number,path in enumerate(sorted(Path(captures).glob("*/takeover.json"))):
        saved=json.loads(path.read_text())
        sim=Simulation(scene)
        record={"id":number,"source":"actual_model_failure_expert_takeover",
                "source_snapshot":str(path.resolve()),"snapshot_sha256":hashlib.sha256(path.read_bytes()).hexdigest(),
                "group":saved["scene"]["group"],"split":"train","scene":saved["scene"],
                "trigger":saved["trigger"],"policy":False,
                "checkpoint":experiment["base_checkpoint"],"checkpoint_weights_sha256":experiment["base_manifest"]["weights_sha256"]}
        folder=output/f"episode_{number:05d}";folder.mkdir()
        episode_started=time.monotonic()
        try:
            record["restore_max_error"]=restore(sim,saved)
            record["initial_qvel"]=sim.data.qvel.tolist()
            record["initial_command"]=sim.last_target.tolist()
            record["initial_state"]=sim.state().tolist()
            rows={key:[] for key in ("state","action","timestamp","front","wrist")}
            for action in expert_trajectory(sim):
                rows["state"].append(sim.state());rows["timestamp"].append(sim.data.time)
                rows["front"].append(sim.image("front"));rows["wrist"].append(sim.image("wrist"))
                sim.step(action)
                rows["action"].append(sim.last_target.copy())
            n=len(rows["state"])
            checks=(n>50 and all(np.isfinite(rows[k]).all() for k in ("state","action","timestamp"))
                    and np.all(np.diff(rows["timestamp"])>0)
                    and np.allclose(rows["state"][0],record["initial_state"],atol=1e-12))
            record.update(success=bool(sim.success and checks),physics_success=bool(sim.success),
                          quality_passed=bool(checks),frames=n,final_height_m=sim.object_height)
            for name,values in rows.items():np.save(folder/f"{name}.npy",np.asarray(values))
        except Exception as error:
            record.update(success=False,error=str(error),frames=0)
        finally:
            sim.close()
        record["elapsed_s"]=time.monotonic()-episode_started
        (folder/"metadata.json").write_text(json.dumps(record,indent=2))
        records.append(record)
        print(json.dumps(record),flush=True)
    metadata={"schema":SCHEMA,"fps":30,"action_names":ACTION_NAMES,"task":TASK,"episodes":records,
              "source":"real_model_failure_then_privileged_expert","scene_sha256":scene_sha,
              "elapsed_s":time.monotonic()-started}
    (output/"dataset.json").write_text(json.dumps(metadata,indent=2))
    if not any(e["success"] for e in records):raise RuntimeError("No successful real-failure corrections")
    return metadata


def mix(original, corrections, base, output, test_scenes):
    original,corrections,base,output=map(Path,(original,corrections,base,output))
    output.mkdir(parents=True,exist_ok=False)
    normal=json.loads((original/"dataset.json").read_text())
    extra=json.loads((corrections/"dataset.json").read_text())
    checkpoint=json.loads((base/"episode_vla.json").read_text())
    test=json.loads(Path(test_scenes).read_text())
    test_groups={s["group"] for s in test}
    test_xy={tuple(s["xy"]) for s in test}
    train_ids=set(checkpoint["training_episode_ids"]);valid_ids=set(checkpoint["validation_episode_ids"])
    if train_ids & valid_ids:raise ValueError("Base split overlap")
    records=[]
    for e in normal["episodes"]:
        if e["id"] not in train_ids|valid_ids:continue
        row=dict(e,split="validation" if e["id"] in valid_ids else "train",
                 group=f"original_{e['seed']}",source="original_expert")
        records.append(row)
        (output/f"episode_{e['id']:05d}").symlink_to((original/f"episode_{e['id']:05d}").resolve(),target_is_directory=True)
    for i,e in enumerate(extra["episodes"]):
        if not e["success"]:continue
        if e["group"] in test_groups or tuple(e["scene"]["xy"]) in test_xy:
            raise ValueError("Correction/test scene leakage")
        row=dict(e,id=1000+i,split="train")
        records.append(row)
        (output/f"episode_{row['id']:05d}").symlink_to((corrections/f"episode_{e['id']:05d}").resolve(),target_is_directory=True)
    if not any(e["id"]>=1000 for e in records):raise ValueError("No accepted corrections")
    normal.update(episodes=records,explicit_splits=True,source="original_plus_failure_corrections",
                  preserved_validation_ids=sorted(valid_ids),excluded_test_groups=sorted(test_groups),
                  parents=[str(original.resolve()),str(corrections.resolve())])
    (output/"dataset.json").write_text(json.dumps(normal,indent=2))
    return normal


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest="command",required=True)
    c=sub.add_parser("collect")
    for key in ("scene","captures","output","experiment"):c.add_argument("--"+key,required=True)
    m=sub.add_parser("mix")
    for key in ("original","corrections","base","output","test-scenes"):m.add_argument("--"+key,required=True)
    a=vars(p.parse_args());command=a.pop("command")
    result=collect(**a) if command=="collect" else mix(**a)
    print(json.dumps({"episodes":len(result["episodes"]),"success":sum(e["success"] for e in result["episodes"])}))


if __name__=="__main__":main()
