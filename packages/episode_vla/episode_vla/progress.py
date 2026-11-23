"""Feedback-governed chunk playback. Thresholds are simulation tuning, not hardware limits."""
import math
import numpy as np


class ChunkBuffer:
    def __init__(self, fps=30, handoff_mode="legacy", feedback_prefix_match=False, serial_grip_join=False):
        if handoff_mode not in {"legacy", "pick_hold"}:
            raise ValueError("Unknown handoff mode")
        self.feedback_prefix_match = bool(feedback_prefix_match)
        self.serial_grip_join = bool(serial_grip_join)
        self.handoff_mode = handoff_mode
        self.fps = fps
        self.reset()

    def reset(self):
        self.revision = 0
        self.closed_gap_ticks = 0
        self.last_admission = {}
        self.grip_phase = None
        self.measured = self.commanded = self.previous = None
        self.motion = np.zeros(6)
        self.clear()

    def clear(self):
        self.actions = None
        self.join_grip_hold = False
        self.sequence = -1
        self.phase = 0.
        self.fresh = False
        self.slowed = self.replan = False
        self.stalled = False
        self.tracking_error = self.limit_gap = 0.

    def observe(self, measured, commanded):
        measured, commanded = np.asarray(measured, float), np.asarray(commanded, float)
        if measured.shape != (7,) or commanded.shape != (7,) or not np.isfinite([measured, commanded]).all():
            raise ValueError("Missing or nonfinite execution feedback")
        phase = 1 if commanded[6] >= .65 else 0 if commanded[6] <= .35 else self.grip_phase
        if self.grip_phase is not None and phase != self.grip_phase:
            self.revision += 1
        self.grip_phase = phase
        self.motion = np.zeros(6) if self.previous is None else measured[:6] - self.previous[:6]
        self.previous = measured.copy()
        self.measured, self.commanded = measured.copy(), commanded.copy()
        gap = commanded[6] <= .35 and measured[6] - commanded[6] >= .12
        self.closed_gap_ticks = self.closed_gap_ticks + 1 if gap else 0

    def replace(self, actions, observation_time, sequence, now, origin, request_command, revision):
        self.last_admission = dict(sequence=int(sequence), mode=self.handoff_mode)
        def outcome(result, reason, **details):
            self.last_admission.update(result=result, reason=reason, **details)
            return result
        if sequence <= self.sequence or now < observation_time or now - observation_time >= len(actions) / self.fps:
            return outcome("expired", "age_or_sequence")
        if revision != self.revision:
            return outcome("rejected", "phase_revision")
        actions = np.asarray(actions, float).copy()
        preserved_close = False
        # Opt-in PICK-AND-HOLD contract only. A sustained command/readback gap is
        # NOT labelled as contact. Keep closing effort when a new chunk starts
        # partially open but predicts continued closure, never an explicit reopen.
        if (self.handoff_mode == "pick_hold" and self.closed_gap_ticks >= 6
            and self.commanded[6] <= .35
            and np.max(actions[:, 6]) < .65
            and np.median(actions[-10:, 6]) <= .35):
            actions[:, 6] = np.minimum(actions[:, 6], self.commanded[6])
            preserved_close = True
        age_index = int((now - observation_time) * self.fps)
        center = 0 if np.max(np.abs(self.measured[:6] - origin[:6])) < .02 else min(age_index, 12)
        hi = min(len(actions) - 1, center + 3)
        for j in range(hi):
            if abs(actions[j, 6] - request_command[6]) > .15:
                hi = j
                break
        lo = 0 if self.feedback_prefix_match else max(0, center - 3)
        prefix_recovery = hi < lo and self.handoff_mode == "pick_hold"
        if hi < lo:
            if not prefix_recovery:
                return outcome("rejected", "unexecuted_grip_prefix", lo=lo, hi=hi)
            # Replay the prefix; do not jump over an unexecuted closure.
            lo = 0
        best, score, bridge = None, float("inf"), False
        failures = {"joint_join": 0, "coupled_grip_join": 0, "reverse_motion": 0}
        for i in range(lo, hi + 1):
            delta = actions[i, :6] - self.measured[:6]
            command_delta = actions[i, :6] - self.commanded[:6]
            max_delta, max_command = np.max(np.abs(delta)), np.max(np.abs(command_delta))
            grip = abs(actions[i, 6] - self.commanded[6])
            if (max_delta > .20 or max_command > .16
                or (prefix_recovery and max(max_delta, max_command) > .08)):
                failures["joint_join"] += 1
                continue
            coupled = grip > .25 and max_delta > .04
            serial_close = ((self.handoff_mode == "pick_hold" or self.serial_grip_join) and coupled
                            and actions[i, 6] < self.commanded[6]
                            and max(max_delta, max_command) <= .08)
            if coupled and not serial_close:
                failures["coupled_grip_join"] += 1
                continue
            norms = np.linalg.norm(self.motion) * np.linalg.norm(delta)
            if np.linalg.norm(self.motion) > .002 and np.linalg.norm(delta) > .01 and np.dot(self.motion, delta) < -.25 * norms:
                failures["reverse_motion"] += 1
                continue
            cost = float(delta @ delta + .5 * (command_delta @ command_delta) + .02 * grip**2 + (.00001 if self.feedback_prefix_match else .001) * abs(i-center))
            if cost < score:
                best, score, bridge = i, cost, serial_close
        if best is None:
            return outcome("rejected", "no_safe_join", failures=failures, lo=lo, hi=hi,
                           preserved_close=preserved_close)
        self.actions = actions
        self.start, self.sequence, self.phase = observation_time, sequence, float(best)
        self.last_tick = self.last_progress = now
        self.fresh = True
        self.replan = False
        self.join_grip_hold = bridge
        return outcome("accepted", "bounded_join" if bridge or prefix_recovery or preserved_close else "direct",
                       preserved_close=preserved_close, serial_close=bool(bridge),
                       prefix_recovery=prefix_recovery, index=best)

    @staticmethod
    def _rate(error, soft, hard):
        return float(np.clip((hard-error)/(hard-soft), 0., 1.))

    def sample(self, now):
        self.slowed = self.replan = self.stalled = False
        if self.actions is None:
            return None
        if now - self.start >= len(self.actions) / self.fps + .5:
            self.clear()
            self.replan = True
            return None
        index = min(int(self.phase), len(self.actions)-1)
        target = self.actions[index]
        if self.join_grip_hold:
            if np.max(np.abs(target[:6] - self.measured[:6])) > .04:
                # First align the nearby joint target while retaining the current
                # gripper command. Existing age/stall limits remain in force.
                if now - self.last_progress > .5:
                    self.clear()
                    self.replan = self.stalled = True
                    return None
                held = target.copy()
                held[6] = self.commanded[6]
                self.last_tick = now
                self.slowed = True
                return held
            self.join_grip_hold = False
        self.tracking_error = float(np.max(np.abs(self.commanded[:6] - self.measured[:6])))
        self.limit_gap = float(np.max(np.abs(target[:6] - self.commanded[:6])))
        rate = min(self._rate(self.tracking_error, .02, .12), self._rate(self.limit_gap, .02, .08))
        # Use applied gripper COMMAND, not measured opening: contact may prevent full closure.
        if abs(target[6] - self.commanded[6]) > .10:
            rate = 0.
        if index + 1 < len(self.actions) and abs(self.actions[index+1, 6] - target[6]) > .15:
            if max(self.tracking_error, self.limit_gap) > .04:
                rate = 0.
        self.slowed = rate < .999
        if not self.fresh:
            advance = min(max(0., now-self.last_tick)*self.fps, 1.) * rate
            self.phase += advance
            if advance > 1e-6:
                self.last_progress = now
        self.fresh = False
        self.last_tick = now
        if now - self.last_progress > .75:
            self.clear()
            self.stalled = self.replan = True
            return None
        if self.phase >= len(self.actions):
            self.actions = None
            return None
        return self.actions[int(self.phase)].copy()

    def remaining(self, now):
        if self.actions is None:
            return 0.
        return max(0., min((len(self.actions)-self.phase)/self.fps,
                           len(self.actions)/self.fps + .5 - (now-self.start)))
