from concurrent.futures import Future
import numpy as np
import pytest
from episode_vla.control import ChunkBuffer, ContinuousController


def test_delayed_chunk_skips_elapsed_actions_and_expires():
    buffer = ChunkBuffer(10)
    actions = np.arange(70).reshape(10, 7)
    assert buffer.replace(actions, 10., 1, 10.31)
    np.testing.assert_array_equal(buffer.sample(10.31), actions[3])
    assert buffer.sample(11.01) is None
    assert not buffer.replace(actions, 10., 2, 11.1)
    assert not buffer.replace(actions, 11., 1, 11.1)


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
    assert c.tick(snapshot(clock)) is None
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
    assert c.tick(obs) is None
    assert c.state == "FAULT"
    assert c.tick(snapshot(clock)) is None
    c.close()


def test_invalid_model_target_stops_instead_of_clipping_joints():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("pick")
    c.pending = Future()
    c.inflight = (c.session, 1, clock(), clock())
    c.pending.set_result(np.ones((50, 7)) * 2)
    assert c.tick(snapshot(clock)) is None
    assert c.state == "FAULT"
    c.close()


def test_no_action_stream_holds_then_faults():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock)
    c.start("pick")
    c.pending = Future()
    c.inflight = (c.session, 1, clock(), clock())
    clock.now += 5.1
    assert c.tick(snapshot(clock)) is None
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
        c.tick(snapshot(clock, 1))
        assert client.entered.wait(timeout=1)
        for seq in range(2, 30):
            clock.now += .03
            c.tick(snapshot(clock, seq))
        assert client.calls == 1
    finally:
        client.release.set()
        c.close()


def test_task_timeout_fences_pending_result():
    clock = Clock()
    c = ContinuousController(Client(), [-1] * 6, [1] * 6, clock=clock, task_timeout=1)
    c.start("pick")
    clock.now += 1.1
    assert c.tick(snapshot(clock)) is None
    assert c.state == "FAULT"
    assert "deadline" in c.detail
    c.close()
