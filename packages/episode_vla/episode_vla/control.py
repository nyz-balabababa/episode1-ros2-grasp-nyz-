"""One in-flight inference, latest chunk only, monotonic deadline and task fencing."""
from concurrent.futures import ThreadPoolExecutor
import math
import time
import uuid
import numpy as np
from websockets.sync.client import connect
from .protocol import request, validate_response, dumps, MAX_MESSAGE, PROTOCOL
from .simulation import SCHEMA
import json


class PolicyClient:
    def __init__(self, url, timeout=5.):
        self.url, self.timeout, self.socket = url, timeout, None
        self.metadata = None

    def infer(self, observation):
        # Called by one dedicated worker only. Failed requests are not retried implicitly.
        try:
            if self.socket is None:
                self.socket = connect(self.url, open_timeout=self.timeout, close_timeout=1, max_size=MAX_MESSAGE)
                self.metadata = json.loads(self.socket.recv(timeout=self.timeout))
                if self.metadata.get("protocol") != PROTOCOL or self.metadata.get("schema") != SCHEMA:
                    raise ValueError("Policy server is incompatible")
            self.socket.send(dumps(observation))
            return validate_response(json.loads(self.socket.recv(timeout=self.timeout)), observation)
        except Exception:
            self.close()
            raise

    def close(self):
        if self.socket is not None:
            self.socket.close()
            self.socket = None


class ChunkBuffer:
    def __init__(self, fps=30):
        self.fps = fps
        self.clear()

    def clear(self):
        self.actions, self.start, self.sequence = None, 0., -1

    def replace(self, actions, observation_time, sequence, now):
        if sequence <= self.sequence:
            return False
        elapsed = max(0, math.floor((now - observation_time) * self.fps))
        if elapsed >= len(actions):
            return False
        self.actions, self.start, self.sequence = actions.copy(), observation_time, sequence
        return True

    def sample(self, now):
        if self.actions is None:
            return None
        index = max(0, math.floor((now - self.start) * self.fps))
        return self.actions[index].copy() if index < len(self.actions) else None

    def remaining(self, now):
        return 0 if self.actions is None else max(0., len(self.actions) / self.fps - (now - self.start))


class ContinuousController:
    """No ROS Action-per-waypoint. Tick independently of the inference worker.

    Camera snapshots must carry a monotonic acquisition timestamp. A new task UUID
    prevents a late result from a cancelled/previous task being used after restart.
    """
    def __init__(self, client, lower, upper, fps=30, clock=time.monotonic, task_timeout=30.):
        self.client, self.fps, self.clock = client, fps, clock
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)
        self.task_timeout = task_timeout
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="vla-policy")
        self.pending = None
        self.buffer = ChunkBuffer(fps)
        self.session = None
        self.state, self.detail = "IDLE", "No active instruction"
        self.sequence, self.last_observation_sequence = 0, -1
        self.latency = .3
        self.metrics = {"accepted_chunks": 0, "expired_chunks": 0, "inference_failures": 0, "hold_ticks": 0}

    def start(self, prompt):
        if self.state in {"WAITING", "RUNNING"}:
            raise ValueError("A task is already active; cancel first")
        if not isinstance(prompt, str) or not prompt.strip() or len(prompt) > 500:
            raise ValueError("Provide a nonempty language instruction of at most 500 characters")
        self.session, self.prompt = str(uuid.uuid4()), prompt
        self.buffer.clear()
        self.state, self.detail = "WAITING", "Waiting for first policy chunk"
        self.started, self.last_action = self.clock(), self.clock()
        self.last_observation_sequence = -1

    def cancel(self, reason="Cancelled by user"):
        self.session = None
        self.buffer.clear()
        self.state, self.detail = "CANCELLED", reason

    def finish(self):
        self.session = None
        self.buffer.clear()
        self.state, self.detail = "SUCCEEDED", "Object lift and bilateral contact sustained for one second"

    def fault(self, reason):
        self.session = None
        self.buffer.clear()
        self.state, self.detail = "FAULT", reason

    def tick(self, snapshot):
        now = self.clock()
        if self.pending is not None and self.pending.done():
            future, self.pending = self.pending, None
            session, seq, captured, submitted = self.inflight
            try:
                actions = future.result()
                if session == self.session:
                    self.latency = max(.02, now - submitted)
                    if np.any(actions[:, :6] < self.lower) or np.any(actions[:, :6] > self.upper) or np.any((actions[:, 6] < 0) | (actions[:, 6] > 1)):
                        raise ValueError("Policy output outside joint/gripper limits")
                    if self.buffer.replace(actions, captured, seq, now):
                        self.metrics["accepted_chunks"] += 1
                    else:
                        self.metrics["expired_chunks"] += 1
            except Exception as error:
                self.metrics["inference_failures"] += 1
                if session == self.session:
                    self.fault(f"Policy failed: {error}")
        if self.session is None:
            self.metrics["hold_ticks"] += 1
            return None
        if now - self.started > self.task_timeout:
            self.fault("Task deadline exceeded; measured-position hold latched")
            return None
        if snapshot is None or not 0 <= now - snapshot["captured"] <= .25:
            self.fault("Camera/state observation is missing, stale or from an incompatible clock")
            return None
        if self.pending is None and self.buffer.remaining(now) <= self.latency + .20 and snapshot["sequence"] > self.last_observation_sequence:
            self.sequence += 1
            obs = request(self.session, self.sequence, snapshot["state"], snapshot["images"], self.prompt, self.fps)
            self.last_observation_sequence = snapshot["sequence"]
            self.inflight = (self.session, self.sequence, snapshot["captured"], now)
            self.pending = self.pool.submit(self.client.infer, obs)
        action = self.buffer.sample(now)
        if action is None:
            self.metrics["hold_ticks"] += 1
            if now - self.last_action > (5. if self.state == "WAITING" else .35):
                self.fault("Action stream underrun; measured-position hold latched")
            return None
        self.state, self.detail = "RUNNING", "Continuous joint servo from policy chunks"
        self.last_action = now
        return action

    def close(self):
        self.cancel("Controller closed")
        # The network client has bounded timeouts; never leave an unbounded worker.
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.client.close()
