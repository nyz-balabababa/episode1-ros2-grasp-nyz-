from concurrent.futures import Future
import numpy as np
import pytest
from episode_vla.control import ChunkBuffer, ContinuousController


class Clock:
    now = 100.
    def __call__(self):
        return self.now


class Client:
    def infer(self, obs):
        return np.zeros((50, 7))
    def close(self):
        pass


def snapshot(clock, seq=1):
    return {"sequence": seq, "captured": clock(), "state": np.zeros(7),
            "images": {k: np.zeros((16, 16, 3), np.uint8) for k in ("front", "wrist")}}


def test_cancel_fences_late_result_even_after_new_task():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("first")
    old = c.session
    c.pending = Future()
    c.inflight = (old, 1, clock(), clock())
    c.cancel()
    c.start("second")
    c.pending.set_result(np.ones((50, 7)) * .5)
    assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
    assert c.metrics["accepted_chunks"] == 0
    c.close()


@pytest.mark.parametrize("kind", ["stale", "future", "missing"])
def test_bad_observation_latches_fault(kind):
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("pick cube")
    obs = snapshot(clock)
    if kind == "stale": obs["captured"] -= .3
    elif kind == "future": obs["captured"] += 1
    else: obs = None
    assert c.tick(obs, np.zeros(7), np.zeros(7)) is None
    assert c.state == "FAULT"
    assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
    c.close()


def test_invalid_model_target_stops_instead_of_clipping_joints():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("pick")
    c.pending = Future()
    c.inflight = (c.session, 1, clock(), clock())
    c.pending.set_result(np.ones((50, 7)) * 2)
    assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
    assert c.state == "FAULT"
    c.close()


def test_no_action_stream_holds_then_faults():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("pick")
    c.pending = Future()
    c.inflight = (c.session, 1, clock(), clock())
    clock.now += 5.1
    assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
    assert c.state == "FAULT"
    c.pending.cancel()
    c.close()


def test_busy_worker_does_not_accumulate_observation_requests():
    import threading
    class BlockingClient(Client):
        calls = 0
        entered = threading.Event()
        release = threading.Event()
        def infer(self, obs):
            self.calls += 1
            self.entered.set()
            assert self.release.wait(timeout=3)
            return np.zeros((50, 7))
    clock, client = Clock(), BlockingClient()
    c = ContinuousController(client, [-1] * 6, [1] * 6, clock=clock)
    c.start("pick")
    try:
        c.tick(snapshot(clock, 1), np.zeros(7), np.zeros(7))
        assert client.entered.wait(timeout=1)
        for seq in range(2, 30):
            clock.now += .03
            c.tick(snapshot(clock, seq), np.zeros(7), np.zeros(7))
        assert client.calls == 1
    finally:
        client.release.set()
        c.close()


def test_task_timeout_fences_pending_result():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock, task_timeout=1)
    c.start("pick")
    clock.now += 1.1
    assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
    assert c.state == "FAULT"
    assert "deadline" in c.detail
    c.close()


def test_feedback_uses_current_servo_state_not_cached_camera_state():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    c.pending = Future()
    c.inflight = (c.session, 1, clock(), clock())
    c.request_origin = c.request_command = np.zeros(7)
    c.request_revision = 0
    c.pending.set_result(np.tile([.10, 0, 0, 0, 0, 0, 0], (50, 1)))
    obs = snapshot(clock)
    actual = np.array([.1, 0, 0, 0, 0, 0, 0])
    assert c.tick(obs, actual, actual) is not None
    assert c.metrics["tracking_error_rad"] == 0
    c.close()


def test_stage_change_waits_for_new_camera_snapshot():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    opened = np.array([0,0,0,0,0,0,1.])
    c.buffer.observe(opened, opened)
    old = snapshot(clock)
    clock.now += .03
    assert c.tick(old, np.zeros(7), np.zeros(7)) is None
    assert c.pending is None
    c.tick(snapshot(clock, 2), np.zeros(7), np.zeros(7))
    assert c.pending is not None
    c.close()


def test_stall_fences_already_inflight_result():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    command = np.array([.14,0,0,0,0,0,0])
    c.buffer.observe(np.zeros(7), command)
    rows = np.tile(command, (50,1))
    assert c.buffer.replace(rows, clock(), 1, clock(), np.zeros(7), command, 0) == "accepted"
    c.buffer.sample(clock())
    c.pending = Future()
    c.inflight = (c.session, 2, clock(), clock())
    c.request_origin, c.request_command, c.request_revision = np.zeros(7), command, 0
    clock.now += .8
    assert c.tick(snapshot(clock, 2), np.zeros(7), command) is None
    assert c.metrics["replans"] == 1
    c.pending.set_result(rows)
    clock.now += .01
    # Old result is in the same task but predates the execution stall.
    c.tick(snapshot(clock, 3), np.zeros(7), command)
    assert c.metrics["accepted_chunks"] == 0
    assert c.metrics["rejected_chunks"] == 1
    c.close()


def test_nonfinite_feedback_faults_without_sending_action():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    assert c.tick(snapshot(clock), np.full(7, np.nan), np.zeros(7)) is None
    assert c.state == "FAULT"
    c.close()



def test_expired_playback_accepts_compatible_inflight_result_after_short_hold():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    pose = np.zeros(7)
    rows = np.tile(pose, (50, 1))
    c.buffer.observe(pose, pose)
    assert c.buffer.replace(rows, clock(), 1, clock(), pose, pose, 0) == "accepted"
    assert c.buffer.sample(clock()) is not None
    c.state = "RUNNING"
    clock.now += 2.
    c.last_action = clock()
    c.pending = Future()
    c.inflight = (c.session, 2, clock(), clock())
    c.request_origin, c.request_command, c.request_revision = pose, pose, 0
    try:
        clock.now += .4
        assert c.tick(snapshot(clock, 2), pose, pose) is None
        assert c.state == "RUNNING" and c.metrics["replans"] == 1
        c.pending.set_result(rows)
        clock.now += .05
        assert c.tick(snapshot(clock, 3), pose, pose) is not None
        assert c.metrics["accepted_chunks"] == 1
    finally:
        c.close()


def test_running_recovery_wait_has_a_deadline():
    clock = Clock()
    c = ContinuousController(Client(), [-1]*6, [1]*6, clock=clock)
    c.start("pick")
    c.state = "RUNNING"
    c.pending = Future()
    try:
        clock.now += 1.6
        assert c.tick(snapshot(clock), np.zeros(7), np.zeros(7)) is None
        assert c.state == "FAULT"
        assert "underrun" in c.detail
    finally:
        c.pending.cancel()
        c.close()


def test_external_feedback_requires_a_new_observation():
    clock = Clock()
    controller = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    pose = np.zeros(7)
    rows = np.tile(pose, (50, 1))
    try:
        controller.start("pick")
        old_snapshot = snapshot(clock, 1)
        controller.pending = Future()
        controller.inflight = (controller.session, 1, clock(), clock())
        controller.request_origin, controller.request_command, controller.request_revision = pose, pose, 0
        clock.now += .05
        controller.reject_proposed_action()
        controller.pending.set_result(rows)
        assert controller.tick(old_snapshot, pose, pose) is None
        assert controller.metrics["rejected_chunks"] == 1
        assert controller.pending is None
        clock.now += .01
        assert controller.tick(snapshot(clock, 2), pose, pose) is None
        assert controller.inflight[2] >= controller.last_stage_change
    finally:
        controller.close()
