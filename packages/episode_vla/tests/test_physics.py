import os
from pathlib import Path
import numpy as np
import pytest
from episode_vla.simulation import Simulation, expert_trajectory


@pytest.fixture
def sim():
    scene = os.environ.get("EPISODE_VLA_SCENE")
    if not scene:
        pytest.skip("Set EPISODE_VLA_SCENE to run manufacturer-model physics checks")
    s = Simulation(scene)
    yield s
    s.close()


def test_ik_matches_manufacturer_forward_kinematics(sim):
    import mujoco
    for target in ([.23, 0, .03], [.25, -.03, .14]):
        q = sim.ik(target)
        sim.data.qpos[:6] = q
        mujoco.mj_forward(sim.model, sim.data)
        np.testing.assert_allclose(sim.data.site_xpos[sim.tcp_id], target, atol=1e-4)


def test_imported_frames_match_independent_urdf_chain(sim):
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation
    import mujoco
    urdf = Path(os.environ["EPISODE_VLA_SCENE"]).parent / "episode1.urdf"
    root = ET.parse(urdf).getroot()
    for angles in (np.zeros(6), np.array([.2, -.3, .4, 1., -.2, .8])):
        transform = np.eye(4)
        for index, joint in enumerate(root.findall("joint")):
            origin = joint.find("origin")
            fixed = np.eye(4)
            fixed[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
            fixed[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
            motion = np.eye(4)
            axis = np.fromstring(joint.find("axis").get("xyz"), sep=" ")
            motion[:3, :3] = Rotation.from_rotvec(axis * angles[index]).as_matrix()
            transform = transform @ fixed @ motion
        tip = transform @ np.array([0, 0, .093, 1])
        sim.data.qpos[:6] = angles
        mujoco.mj_forward(sim.model, sim.data)
        np.testing.assert_allclose(sim.data.site_xpos[sim.tcp_id], tip[:3], atol=1e-9)
        np.testing.assert_allclose(sim.data.site_xmat[sim.tcp_id].reshape(3, 3), transform[:3, :3], atol=1e-9)


def test_grasp_is_physical_not_welded(sim):
    import mujoco
    assert sim.model.neq == 0  # no grasp weld/equality attaching object to gripper
    for action in expert_trajectory(sim): sim.step(action)
    assert sim.success
    assert sim.finger_contacts() == {"left_pad", "right_pad"}
    height = sim.object_height
    for _ in range(60): sim.hold()
    assert sim.object_height > height - .005
    assert sim.finger_contacts() == {"left_pad", "right_pad"}
    target = sim.state()
    target[6] = 1.
    for _ in range(60): sim.step(target)
    assert sim.object_height < height - .06
    assert not sim.success


def test_servo_slew_rate_and_invalid_action(sim):
    start = sim.last_target.copy()
    target = start.copy()
    target[0] += .5
    sim.step(target)
    assert abs(sim.last_target[0] - start[0]) <= 1.2 / sim.fps + 1e-10
    with pytest.raises(ValueError): sim.step([float("nan")] * 7)
    with pytest.raises(ValueError): sim.step([100.] * 7)
