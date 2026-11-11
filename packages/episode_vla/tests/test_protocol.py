import json
import threading
import numpy as np
import pytest
from websockets.sync.server import serve
from episode_vla.control import PolicyClient
from episode_vla.protocol import request, validate_request, validate_response
from episode_vla.server import handler


def observation():
    return request("session", 4, np.arange(7) / 10,
                   {k: np.zeros((32, 32, 3), np.uint8) for k in ("front", "wrist")}, "pick red cube", 30)


def test_rgb_and_state_roundtrip():
    state, images = validate_request(observation())
    assert state.shape == (7,)
    assert images["wrist"].shape == (32, 32, 3)


def test_missing_camera_is_not_silently_filled():
    obs = observation()
    del obs["images"]["wrist"]
    with pytest.raises(ValueError): validate_request(obs)


@pytest.mark.parametrize("fault", ["schema", "session", "sequence", "fps", "nan", "shape"])
def test_response_contract_rejects_mismatches(fault):
    obs = observation()
    response = {**obs, "actions": np.zeros((50, 7)).tolist()}
    if fault == "nan": response["actions"][0][0] = float("nan")
    elif fault == "shape": response["actions"] = [[0] * 6] * 50
    else: response[fault] = "wrong"
    with pytest.raises(ValueError): validate_response(response, obs)


def test_real_websocket_transport_and_server_error():
    class Policy:
        def infer(self, state, images, prompt):
            if prompt == "fail": raise RuntimeError("injected failure")
            return np.tile(state, (50, 1))
    lock = threading.Lock()
    with serve(lambda ws: handler(Policy(), lock, ws), "127.0.0.1", 0) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        client = PolicyClient(f"ws://127.0.0.1:{server.socket.getsockname()[1]}")
        try:
            actions = client.infer(observation())
            np.testing.assert_allclose(actions[0], np.arange(7) / 10)
            obs = observation()
            obs["prompt"] = "fail"
            with pytest.raises(RuntimeError, match="injected failure"): client.infer(obs)
        finally:
            client.close()
            server.shutdown()
            thread.join(timeout=2)
