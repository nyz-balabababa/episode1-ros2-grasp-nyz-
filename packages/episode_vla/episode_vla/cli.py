import argparse
import hashlib
import json
from pathlib import Path
import time
import imageio.v2 as imageio
import numpy as np
from .data import TASK, collect, frame_with_label
from .simulation import Simulation
from .control import ContinuousController, PolicyClient
from .model import build_scene


def rollout(scene, url, prompt, seed, seconds, output, viewer=False):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    sim = Simulation(scene)
    sim.reset(seed)
    controller = ContinuousController(PolicyClient(url), sim.lower, sim.upper, task_timeout=seconds)
    display = None
    if viewer:
        import mujoco.viewer
        display = mujoco.viewer.launch_passive(sim.model, sim.data)
    writer = imageio.get_writer(output / "rollout.mp4", fps=sim.fps)
    # Compile/allocate the graphics context before starting the servo deadline.
    front, wrist = sim.image("front"), sim.image("wrist")
    # FFmpeg startup can take hundreds of milliseconds; it is setup work, not
    # a servo tick. The first frame is explicitly marked as initialization.
    writer.append_data(frame_with_label(np.concatenate([front, wrist], axis=1), "VLA POLICY | INITIALIZING"))
    controller.start(prompt)
    started, deadline, snapshot = time.monotonic(), time.monotonic(), None
    frame, max_lag, success = 0, 0., False
    try:
        with (output / "trace.jsonl").open("w") as log:
            while time.monotonic() - started < seconds:
                if display is not None and not display.is_running():
                    controller.cancel("3D viewer closed by user")
                    break
                now = time.monotonic()
                lag = now - deadline
                max_lag = max(max_lag, lag)
                if lag > .25:
                    controller.fault("Servo deadline missed by more than 250 ms")
                # 10 Hz synchronized observations, independent 30 Hz servo. Rendering
                # does not need to run at every actuator tick to close the policy loop.
                if snapshot is None or now - snapshot["captured"] >= .1:
                    captured = time.monotonic()
                    front, wrist = sim.image("front"), sim.image("wrist")
                    snapshot = {"sequence": frame, "captured": captured, "state": sim.state(), "images": {"front": front, "wrist": wrist}}
                action = controller.tick(snapshot, sim.state(), sim.last_target)
                if action is None:
                    sim.hold()
                else:
                    sim.step(action)
                writer.append_data(frame_with_label(np.concatenate([front, wrist], axis=1), f"VLA POLICY | {controller.state} | seed {seed}"))
                record = {"t": time.monotonic() - started, "sim_t": sim.data.time, "state": controller.state,
                          "joints": sim.state().tolist(), "action": None if action is None else action.tolist(),
                          "object_height_m": sim.object_height, "bilateral_contacts": sorted(sim.finger_contacts()),
                          "success": bool(sim.success), "deadline_lag_s": lag}
                log.write(json.dumps(record) + "\n")
                if display:
                    display.sync()
                frame += 1
                if sim.success:
                    success = True
                    controller.finish()
                    break
                if controller.state == "FAULT":
                    break
                deadline = started + frame / sim.fps
                time.sleep(max(0, deadline - time.monotonic()))
    except KeyboardInterrupt:
        controller.cancel()
    finally:
        if controller.session is not None and not success:
            controller.fault("Evaluation time limit reached without a successful grasp")
        report = {"seed": seed, "prompt": prompt, "success": success, "hardware": False,
                  "policy_server": controller.client.metadata,
                  "scene_sha256": hashlib.sha256(Path(scene).read_bytes()).hexdigest(),
                  "source_sha256": {name: hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
                                    for name in ("simulation.py", "control.py", "protocol.py", "cli.py")},
                  "control": "VLA model output only", "state": controller.state, "detail": controller.detail,
                  "metrics": controller.metrics, "elapsed_s": time.monotonic() - started,
                  "frames": frame, "max_deadline_lag_s": max_lag, "final_height_m": sim.object_height}
        (output / "result.json").write_text(json.dumps(report, indent=2))
        writer.close()
        if display:
            display.close()
        controller.close()
        sim.close()
    return report


def main():
    p = argparse.ArgumentParser(description="Episode1 VLA data, model and continuous simulation tools")
    sub = p.add_subparsers(dest="command", required=True)
    build = sub.add_parser("build-scene")
    build.add_argument("--urdf", required=True)
    build.add_argument("--output", required=True)
    data = sub.add_parser("collect")
    data.add_argument("--scene", required=True)
    data.add_argument("--output", required=True)
    data.add_argument("--episodes", type=int, default=50)
    data.add_argument("--seed", type=int, default=0)
    data.add_argument("--video")
    run = sub.add_parser("run")
    run.add_argument("--scene", required=True)
    run.add_argument("--url", default="ws://127.0.0.1:8765")
    run.add_argument("--prompt", default=TASK)
    run.add_argument("--seed", type=int, default=1000)
    run.add_argument("--seconds", type=float, default=30)
    run.add_argument("--output", required=True)
    run.add_argument("--viewer", action="store_true")
    args = p.parse_args()
    if args.command == "build-scene":
        print(build_scene(args.urdf, args.output))
    elif args.command == "collect":
        collect(args.scene, args.output, args.episodes, args.seed, args.video)
    else:
        report = rollout(args.scene, args.url, args.prompt, args.seed, args.seconds, args.output, args.viewer)
        print(json.dumps(report, indent=2))
        if not report["success"]:
            raise SystemExit(2)


if __name__ == "__main__":
    main()
