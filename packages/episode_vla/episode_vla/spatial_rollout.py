"""Run calibrated point-cloud feedback against the same checkpoint and executor."""
import argparse
from contextlib import nullcontext
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import cv2
import mujoco
import numpy as np
from .control import ContinuousController, PolicyClient
from .grounding import color_pixels
from .spatial_experiment import COLORS, PROMPTS, SpatialSimulation

# Application tolerances frozen before the paired test runs.
CLOSE = .65
MAX_XY_M = .015
MIN_DZ_M, MAX_DZ_M = -.028, .018
MAX_WAIT_S = 1.35


class CameraWorker:
    """Independent camera acquisition from copied, same-time simulated state."""
    def __init__(self, model, size):
        self.model = model
        self.size = size
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="virtual-camera")
        self.integration = mujoco.mjtState.mjSTATE_INTEGRATION
        self.renderer = None

    def submit(self, data, sequence, measured, captured):
        values = np.empty(mujoco.mj_stateSize(self.model,self.integration))
        mujoco.mj_getState(self.model,data,values,self.integration)
        return self.pool.submit(self.render,values,sequence,measured.copy(),captured)

    def render(self, values, sequence, measured, captured):
        render_started = time.monotonic()
        if self.renderer is None:
            self.data = mujoco.MjData(self.model)
            self.renderer = mujoco.Renderer(self.model,width=self.size,height=self.size)
        mujoco.mj_setState(self.model,self.data,values,self.integration)
        mujoco.mj_forward(self.model,self.data)
        images = {}
        for name in ("front","wrist"):
            self.renderer.update_scene(self.data,camera=name)
            images[name] = self.renderer.render()
        return dict(sequence=sequence,captured=captured,state=measured,images=images,
                    render_started=render_started, render_finished=time.monotonic())

    def close(self):
        if self.renderer is not None:
            self.pool.submit(self.renderer.close).result()
        self.pool.shutdown(wait=True,cancel_futures=True)


class RecordedPolicyClient(PolicyClient):
    """Optional audit sink, flushed after the rollout to avoid control-loop I/O."""
    def __init__(self, url, output):
        super().__init__(url)
        self.output = output
        self.records = []

    def infer(self, observation):
        submitted = time.monotonic()
        actions = super().infer(observation)
        self.records.append({"sequence": observation["sequence"],
                             "prompt": observation["prompt"], "state": observation["state"],
                             "submitted": submitted, "received": time.monotonic(),
                             "actions": actions.tolist()})
        return actions

    def save(self):
        self.output.write_text("\n".join(json.dumps(row) for row in self.records) + "\n")


class RGBD:
    def __init__(self, sim, calibration):
        intrinsic = json.loads((calibration/"intrinsics.json").read_text())
        extrinsic = json.loads((calibration/"extrinsics.json").read_text())
        if intrinsic["frame_id"] != extrinsic["camera_frame_id"]:
            raise ValueError("Intrinsics and extrinsics refer to different optical frames")
        self.matrix = np.asarray(intrinsic["camera_matrix"])
        self.distortion = np.asarray(intrinsic["distortion"])
        self.camera = np.asarray(extrinsic["T_base_camera"])
        self.sim = sim
        self.renderer = mujoco.Renderer(sim.model,width=intrinsic["width"],height=intrinsic["height"])

    def observe(self, color, measured_tcp):
        started = time.monotonic()
        self.renderer.update_scene(self.sim.data,camera="front")
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            depth = self.renderer.render()
        finally:
            self.renderer.disable_depth_rendering()
        # Marker-free RGB mask for the colored block. Depth and RGB are aligned.
        mask = color_pixels(rgb, color)
        mask &= np.isfinite(depth)&(depth>.15)&(depth<2.)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8),connectivity=8)
        if n == 1:
            return {"valid":False,"allow":False,"points":0,"processing_ms":1000*(time.monotonic()-started)}
        label = 1+int(np.argmax(stats[1:,cv2.CC_STAT_AREA]))
        if stats[label,cv2.CC_STAT_AREA] < 35:
            return {"valid":False,"allow":False,"points":int(stats[label,cv2.CC_STAT_AREA]),
                    "processing_ms":1000*(time.monotonic()-started)}
        v,u = np.nonzero(labels==label)
        # Same calibrated pinhole reprojection as ROS depth_image_proc, with lens
        # correction from OpenCV. No object pose or segmentation IDs are used.
        xy = cv2.undistortPoints(np.column_stack([u,v]).astype(np.float64).reshape(-1,1,2),
                                 self.matrix,self.distortion).reshape(-1,2)
        z = depth[v,u]
        points = (np.c_[xy*z[:,None],z]@self.camera[:3,:3].T)+self.camera[:3,3]
        extent = np.quantile(points,[.08,.92],axis=0)
        center = extent.mean(axis=0)
        dz = float(measured_tcp[2]-center[2])
        dxy = float(np.linalg.norm(measured_tcp[:2]-center[:2]))
        return {"valid":True,"allow":dxy<=MAX_XY_M and MIN_DZ_M<=dz<=MAX_DZ_M,
                "estimate_base_m":center.tolist(),"xy_m":dxy,"dz_m":dz,
                "points":len(points),"processing_ms":1000*(time.monotonic()-started)}

    def close(self):
        self.renderer.close()


def run_trial(sim, camera, sensor, url, layout, color, variant, timeout, output, diagnostics=False, timing_v2=False, handoff_mode="legacy",
              capture_hook=None, action_filter=None, compact=False):
    sim.setup(layout,color)
    if sensor is not None:
        sensor.observe(color,sim.data.site_xpos[sim.tcp_id].copy())
    if camera.renderer is None:
        camera.submit(sim.data,0,sim.state(),time.monotonic()).result(timeout=5.)
    snap = camera.submit(sim.data,0,sim.state(),time.monotonic()).result(timeout=5.)
    client = RecordedPolicyClient(url, output/"chunks.jsonl") if diagnostics else PolicyClient(url)
    if timing_v2:
        # Do not start a task with an already-aged initial observation. Preserve
        # acquisition timestamps; bounded retries, never relabel a stale frame.
        for _ in range(3):
            if time.monotonic() - snap["captured"] <= .1:
                break
            snap = camera.submit(sim.data,0,sim.state(),time.monotonic()).result(timeout=5.)
        if time.monotonic() - snap["captured"] > .25:
            raise RuntimeError("Fresh startup camera snapshot unavailable")
    controller = ContinuousController(client,sim.lower,sim.upper,task_timeout=timeout,
                                      handoff_mode=handoff_mode)
    controller.start(PROMPTS[color])
    begin = time.monotonic()
    deadline = begin
    tick = 0
    camera_request = None
    next_capture = snap["captured"]+.1 if timing_v2 else begin+.1
    held = {color: 0 for color in COLORS}
    first_target, first_close, accepted_close = None, None, False
    winner, blocked_since = None, None
    empty_grasp = False
    interventions = 0
    depth_traces = []
    file = output/"trace.jsonl"
    buffered_rows = []
    loop_events = []
    row_limit = int(timeout*sim.fps) + 100
    previous_now = begin
    try:
        with (nullcontext() if compact else file.open("w")) as log:
            while time.monotonic()-begin < timeout:
                now = time.monotonic()
                if now-deadline>.25:
                    loop_events.append(dict(kind="servo_deadline", tick=tick, now=now,
                                            lateness_s=now-deadline, gap_s=now-previous_now))
                    controller.fault("Servo scheduling exceeded 250 ms")
                    break
                loop_gap = now-previous_now
                previous_now = now
                state = sim.state()
                tcp = sim.data.site_xpos[sim.tcp_id].copy()
                if camera_request is not None and camera_request.done():
                    snap = camera_request.result()
                    camera_request = None
                if camera_request is None and now>=next_capture:
                    camera_request = camera.submit(sim.data,tick,state,now)
                    next_capture = now+.1
                control_started = time.monotonic()
                action = controller.tick(snap,state,sim.last_target)
                control_finished = time.monotonic()
                wants_close = action is not None and action[6]<CLOSE and sim.last_target[6]>=CLOSE
                cloud = sensor.observe(color,tcp) if wants_close and sensor is not None else None
                if cloud is not None:
                    depth_traces.append(cloud)
                # Independent evaluation uses simulator truth only after proposal/decision.
                positions = {c:sim.data.xpos[b].copy() for c,b in sim.ids.items()}
                if wants_close:
                    distances = {c: float(np.linalg.norm(tcp[:2]-p[:2])) for c,p in positions.items()}
                    nearest = min(distances,key=distances.get)
                    if first_close is None:
                        first_close = distances[color]
                        first_target = nearest if distances[nearest]<=.035 else "neither"
                    if variant=="feedback" and not cloud["allow"]:
                        interventions += 1
                        blocked_since = now if blocked_since is None else blocked_since
                        action = None
                        # Fence any in-flight result captured before the rejected closure.
                        controller.reject_proposed_action()
                    else:
                        accepted_close = True
                        blocked_since = None
                if action is not None and action_filter is not None:
                    action = action_filter(action, now)
                if blocked_since is not None and now-blocked_since>MAX_WAIT_S:
                    controller.fault("Geometric closure gate did not recover")
                    action = None
                row = {"tick":tick,"sim_s":float(sim.data.time),"capture_to_step_s":time.monotonic()-snap["captured"],
                       "tcp":tcp.tolist(),"truth":{c:p.tolist() for c,p in positions.items()},
                       "state":state.tolist(),"action":None if action is None else action.tolist(),
                       "controller":controller.state,"point_cloud":cloud}
                if diagnostics:
                    row.update(commanded=sim.last_target.tolist(), monotonic=now,
                               snapshot_sequence=snap["sequence"], snapshot_captured=snap["captured"],
                               chunk_sequence=controller.buffer.sequence, chunk_phase=controller.buffer.phase,
                               metrics=dict(controller.metrics))
                if timing_v2 and not compact:
                    row.update(loop_gap_s=loop_gap, deadline_lateness_s=now-deadline,
                               controller_s=control_finished-control_started,
                               render_queue_s=snap.get("render_started",snap["captured"])-snap["captured"],
                               render_s=snap.get("render_finished",snap["captured"])-snap.get("render_started",snap["captured"]))
                    if len(buffered_rows) >= row_limit:
                        controller.fault("Bounded diagnostic trace capacity exceeded")
                        break
                    buffered_rows.append(row)
                elif not compact:
                    log.write(json.dumps(row)+"\n")
                if capture_hook is not None:
                    capture_hook(sim,layout,color,row)
                if controller.state=="FAULT":
                    break
                physics_started = time.monotonic()
                sim.hold() if action is None else sim.step(action)
                if timing_v2:
                    row["physics_s"] = time.monotonic()-physics_started
                    row["target_contacts_after"] = sorted(sim.contacts_for(color))
                    row["target_height_after_m"] = float(sim.data.xpos[sim.ids[color],2]-layout["support_m"])
                    row["tcp_rotation_after"] = sim.data.site_xmat[sim.tcp_id].reshape(3,3).tolist()
                opening = sim.state()[6]
                if accepted_close and opening<.25 and not any(sim.contacts_for(c) for c in COLORS):
                    empty_grasp = empty_grasp or sim.data.site_xpos[sim.tcp_id,2] > layout["support_m"]+.065
                for name,obj_id in sim.ids.items():
                    height = sim.data.xpos[obj_id,2]-layout["support_m"]
                    held[name] = held[name]+1 if height>.075 and len(sim.contacts_for(name))==2 else 0
                    if held[name]>=sim.fps:
                        winner = name
                if winner is not None:
                    if winner==color:
                        controller.finish()
                    else:
                        controller.cancel("Grasped a different object than requested")
                    break
                tick += 1
                deadline = begin+tick/sim.fps
                sleep_started = time.monotonic()
                requested_sleep = max(0.,deadline-sleep_started)
                time.sleep(requested_sleep)
                if timing_v2:
                    row["sleep_overshoot_s"] = time.monotonic()-sleep_started-requested_sleep
        result = {"variant":variant,"layout":layout["group"],"support_m":layout["support_m"],
                  "target":color,"first_target":first_target,"first_preclose_xy_m":first_close,
                  "held":winner,"success":winner==color,"accepted_close":accepted_close,
                  "empty_grasp":bool(empty_grasp),"interventions":interventions,
                  "cloud":depth_traces,"controller":controller.state,"detail":controller.detail,
                  "metrics":dict(controller.metrics)}
        if not compact:
            (output/"result.json").write_text(json.dumps(result,indent=2))
        return result
    finally:
        # No serialization or disk flush on the real-time path in timing_v2.
        if timing_v2 and not compact:
            file.write_text("\n".join(json.dumps(r) for r in buffered_rows)+"\n")
        if compact:
            if "result" in locals():
                result["loop_events"] = loop_events
        else:
            (output/"loop_events.json").write_text(json.dumps(loop_events,indent=2))
        controller.close()
        if diagnostics:
            client.save()
        if camera_request is not None:
            camera_request.result(timeout=5.)


def evaluate(root, checkpoint, output, mode, calibration, seconds, count, diagnostics=False,
             timing_v2=False, handoff_mode="legacy"):
    output.mkdir(parents=True,exist_ok=False)
    layouts = json.loads((root/"test.json").read_text())[:count]
    variants = ["baseline"] if mode=="language" else ["shadow","feedback"]
    sim = SpatialSimulation(root/"scene.xml")
    camera = CameraWorker(sim.model,sim.image_size)
    sensor = RGBD(sim,calibration) if mode=="ab" else None
    results = []
    (output/"experiment.json").write_text(json.dumps({
        "checkpoint":str(checkpoint.resolve()),"scene":str((root/"scene.xml").resolve()),
        "layouts":layouts,"variants":variants,"task_timeout_s":seconds,"inference_seed":42,
        "calibration":str(calibration.resolve()) if calibration is not None else None,
        "diagnostics":diagnostics, "timing_v2":timing_v2, "handoff_mode":handoff_mode,
        "feedback_limits":{"xy_m":MAX_XY_M,"dz_m":[MIN_DZ_M,MAX_DZ_M],"max_wait_s":MAX_WAIT_S},
    },indent=2))
    try:
        for variant in variants:
            with socket.socket() as listener:
                listener.bind(("127.0.0.1",0))
                port = listener.getsockname()[1]
            server_log = output/f"{variant}_server.log"
            with server_log.open("w") as log:
                server = subprocess.Popen([sys.executable,"-m","episode_vla.server","--checkpoint",
                                           str(checkpoint),"--port",str(port),"--seed","42"],
                                          stdout=log,stderr=subprocess.STDOUT,env=os.environ.copy())
                try:
                    until = time.monotonic()+180
                    while "VLA policy ready" not in server_log.read_text(errors="replace"):
                        if server.poll() is not None or time.monotonic()>until:
                            raise RuntimeError(f"Policy failed to start; inspect {server_log}")
                        time.sleep(.25)
                    for i, layout in enumerate(layouts):
                        order = tuple(PROMPTS)
                        for color in (order if i % 2 == 0 else order[::-1]):
                            trial = output/f"{variant}_{layout['group']}_{color}"
                            trial.mkdir()
                            result = run_trial(sim,camera,sensor,f"ws://127.0.0.1:{port}",layout,color,variant,seconds,trial,diagnostics,
                                               timing_v2=timing_v2,handoff_mode=handoff_mode)
                            results.append(result)
                            (output/"summary.json").write_text(json.dumps(results,indent=2))
                            print({k:v for k,v in result.items() if k not in {"cloud","metrics"}},flush=True)
                finally:
                    server.terminate()
                    try:
                        server.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        server.kill()
                        server.wait()
    finally:
        if sensor is not None:
            sensor.close()
        camera.close()
        sim.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root",type=Path)
    p.add_argument("checkpoint",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--mode",choices=("language","ab"),default="language")
    p.add_argument("--calibration",type=Path)
    p.add_argument("--seconds",type=float,default=20.)
    p.add_argument("--diagnostics",action="store_true")
    p.add_argument("--timing-v2",action="store_true",help="Bounded in-memory traces and acquisition-based camera scheduling")
    p.add_argument("--handoff-mode",choices=("legacy","pick_hold"),default="legacy")
    p.add_argument("--count",type=int,default=6)
    a = p.parse_args()
    if a.mode=="ab" and a.calibration is None:
        p.error("A/B requires calibrated K/D and T_base_camera")
    evaluate(a.root,a.checkpoint,a.output,a.mode,a.calibration,a.seconds,a.count,a.diagnostics,a.timing_v2,a.handoff_mode)


if __name__ == "__main__":
    main()
