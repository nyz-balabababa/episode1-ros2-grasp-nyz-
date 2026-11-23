"""One in-flight inference, latest chunk only, monotonic deadline and task fencing."""
from concurrent.futures import ThreadPoolExecutor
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


from .progress import ChunkBuffer


def _infer_snapshot(client, session, sequence, snapshot, prompt, fps):
    obs = request(session, sequence, snapshot["state"], snapshot["images"], prompt, fps)
    return client.infer(obs)


class ContinuousController:
    """No ROS Action-per-waypoint. Tick independently of the inference worker.

    Camera snapshots must carry a monotonic acquisition timestamp. A new task UUID
    prevents a late result from a cancelled/previous task being used after restart.
    """
    def __init__(self, client, lower, upper, fps=30, clock=time.monotonic, task_timeout=30., handoff_mode="legacy"):
        self.client, self.fps, self.clock = client, fps, clock
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)
        self.task_timeout = task_timeout
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="vla-policy")
        self.pending = None
        self.buffer = ChunkBuffer(fps, handoff_mode=handoff_mode)
        self.session = None
        self.state, self.detail = "IDLE", "No active instruction"
        self.sequence, self.last_observation_sequence = 0, -1
        self.latency_budget = .45
        self.last_stage_change = float("-inf")
        self.metrics = {"accepted_chunks": 0, "expired_chunks": 0, "inference_failures": 0, "hold_ticks": 0, "rejected_chunks": 0, "slow_ticks": 0, "replans": 0}

    def start(self, prompt):
        if self.state in {"WAITING", "RUNNING"}:
            raise ValueError("A task is already active; cancel first")
        if not isinstance(prompt, str) or not prompt.strip() or len(prompt) > 500:
            raise ValueError("Provide a nonempty language instruction of at most 500 characters")
        self.session, self.prompt = str(uuid.uuid4()), prompt
        self.buffer.reset()
        self.replan_needed, self.stalls = False, 0
        self.latency_budget = .45
        self.last_stage_change = float("-inf")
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

    def tick(self, snapshot, measured, commanded):
        now = self.clock()
        try:
            previous_revision = self.buffer.revision
            self.buffer.observe(measured, commanded)
            if self.buffer.revision != previous_revision:
                self.last_stage_change = now
        except ValueError as error:
            self.fault(str(error))
            return None
        if self.pending is not None and self.pending.done():
            future, self.pending = self.pending, None
            session, seq, captured, submitted = self.inflight
            try:
                actions = future.result()
                if session == self.session:
                    self.latency_budget = min(1., max(.35, now - submitted, .9 * self.latency_budget))
                    if np.any(actions[:, :6] < self.lower) or np.any(actions[:, :6] > self.upper) or np.any((actions[:, 6] < 0) | (actions[:, 6] > 1)):
                        raise ValueError("Policy output outside joint/gripper limits")
                    result = self.buffer.replace(actions, captured, seq, now,
                        self.request_origin, self.request_command, self.request_revision)
                    self.metrics[{"accepted": "accepted_chunks", "expired": "expired_chunks",
                                  "rejected": "rejected_chunks"}[result]] += 1
                    self.metrics["last_admission"] = dict(self.buffer.last_admission)
                    self.replan_needed = result != "accepted"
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
        action = self.buffer.sample(now)
        self.metrics["slow_ticks"] += int(self.buffer.slowed)
        self.metrics["tracking_error_rad"] = self.buffer.tracking_error
        self.metrics["limit_gap_rad"] = self.buffer.limit_gap
        self.metrics["action_index"] = int(self.buffer.phase)
        if self.buffer.replan:
            self.replan_needed = True
            self.metrics["replans"] += 1
            # Only a tracking stall requires a post-stall observation.
            if self.buffer.stalled:
                self.buffer.revision += 1
                self.last_stage_change = now
                self.stalls += 1
                if self.stalls >= 3:
                    self.fault("Repeated execution stalls; measured-position hold latched")
                    return None
        if self.pending is None and (self.replan_needed or self.buffer.remaining(now) <= self.latency_budget + .25) and snapshot["sequence"] > self.last_observation_sequence and snapshot["captured"] >= self.last_stage_change:
            self.sequence += 1
            self.last_observation_sequence = snapshot["sequence"]
            self.inflight = (self.session, self.sequence, snapshot["captured"], now)
            self.request_origin = np.asarray(snapshot["state"]).copy()
            self.request_command = np.asarray(commanded).copy()
            self.request_revision = self.buffer.revision
            self.replan_needed = False
            self.pending = self.pool.submit(_infer_snapshot, self.client, self.session,
                                            self.sequence, snapshot, self.prompt, self.fps)
        if action is None:
            self.metrics["hold_ticks"] += 1
            recovery_s = min(1.5, max(.9, 2. * self.latency_budget + .2))
            if now - self.last_action > (5. if self.state == "WAITING" else recovery_s):
                self.fault("Action stream underrun; measured-position hold latched")
            return None
        self.state, self.detail = "RUNNING", "Feedback-governed continuous joint servo"
        self.last_action = now
        return action

    def reject_proposed_action(self):
        """Fence older plans when external feedback refuses the proposed action."""
        self.buffer.clear()
        self.buffer.revision += 1
        self.last_stage_change = self.clock()
        self.replan_needed = True

    def close(self):
        self.cancel("Controller closed")
        # The network client has bounded timeouts; never leave an unbounded worker.
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.client.close()
