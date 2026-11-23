"""Run frozen C++ evaluation against a private real-model server; no expert fallback."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def evaluate(experiment, checkpoint, output, port=8877):
    started=time.monotonic()
    root=Path(experiment).resolve(); output=Path(output).resolve()
    if output.exists():raise ValueError("Evaluation output must be new")
    exe=root/"failure_rollout"
    identity=hashlib.sha256(exe.read_bytes()).hexdigest()
    manifest=json.loads((root/"experiment.json").read_text())
    if "executor_binary_sha256" in manifest and manifest["executor_binary_sha256"] != identity:
        raise ValueError("Execution binary changed between evaluations")
    manifest["executor_binary_sha256"]=identity
    (root/"experiment.json").write_text(json.dumps(manifest,indent=2))
    phase=output.name
    env=dict(os.environ,MUJOCO_GL="egl")
    with (root/f"{phase}_server.log").open("w") as server_log:
        command=[sys.executable,"-m","episode_vla.server","--checkpoint",str(checkpoint),
                 "--port",str(port),"--seed","42"]
        server=subprocess.Popen(command,stdout=server_log,stderr=subprocess.STDOUT,env=env)
        try:
            deadline=time.monotonic()+180
            while time.monotonic()<deadline:
                if server.poll() is not None:raise RuntimeError("Policy server failed; inspect log")
                if "VLA policy ready" in (root/f"{phase}_server.log").read_text():break
                time.sleep(1)
            else:raise TimeoutError("Policy warmup timeout")
            ready=time.monotonic()
            with (root/f"{phase}_executor.log").open("w") as log:
                subprocess.run([str(exe),manifest["scene"],f"ws://127.0.0.1:{port}",
                                str(root/"test.json"),str(output),"0","25"],
                               stdout=log,stderr=subprocess.STDOUT,env=env,check=True,timeout=240)
            rows=json.loads((output/"summary.json").read_text())
            closing=[r["preclose_xy_error_m"] for r in rows if r["preclose_xy_error_m"] is not None]
            report={"checkpoint":str(Path(checkpoint).resolve()),
                    "weights_sha256":json.loads((Path(checkpoint)/"episode_vla.json").read_text())["weights_sha256"],
                    "executor_binary_sha256":identity,"scenarios_sha256":hashlib.sha256((root/"test.json").read_bytes()).hexdigest(),
                    "successes":sum(r["success"] for r in rows),"trials":len(rows),
                    "deviations":sum(r["triggered"] for r in rows),
                    "recovered_before_close":sum(r["recovered_before_close"] for r in rows),
                    "empty_grasps":sum(r["empty_grasp"] for r in rows),
                    "closed_trials":len(closing),
                    "preclose_mean_error_m":sum(closing)/len(closing) if closing else None,
                    "faults":sum(r["state"]=="FAULT" for r in rows),
                    "warmup_s":ready-started,"evaluation_wall_s":time.monotonic()-ready,
                    "total_wall_s":time.monotonic()-started,
                    "expert_fallback":False,"hardware":False,"sampling_seed":42,
                    "sampling_note":"Same initial RNG seed and scene order; asynchronous scheduling is not bit deterministic"}
            (output/"report.json").write_text(json.dumps(report,indent=2))
            print(json.dumps(report),flush=True)
            return report
        finally:
            server.send_signal(signal.SIGINT)
            try:server.wait(timeout=15)
            except subprocess.TimeoutExpired:
                server.kill();server.wait(timeout=5)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--experiment",required=True)
    p.add_argument("--checkpoint",required=True)
    p.add_argument("--output",required=True)
    p.add_argument("--port",type=int,default=8877)
    evaluate(**vars(p.parse_args()))


if __name__=="__main__":main()
