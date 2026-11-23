import numpy as np
import pytest


def test_differentiable_fk_matches_mujoco_and_excludes_gripper(tmp_path):
    torch = pytest.importorskip("torch")
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("pytorch_kinematics")
    from episode_vla.pose_supervision import TCPPoseSupervision
    xml = '<mujoco><worldbody><body name="base_link">'
    for i in range(1, 7):
        xml += (f'<body name="link{i}" pos=".08 0 .03">'
                f'<joint name="joint{i}" type="hinge" axis="0 0 1"/>'
                '<geom type="sphere" size=".01" mass=".1"/>')
    xml += '<site name="tcp" pos=".02 0 .01"/>' + '</body>' * 7 + '</worldbody></mujoco>'
    scene = tmp_path / "scene.xml"
    scene.write_text(xml)
    stats = {"action": {"mean": [0.] * 7, "std": [1.] * 7}}
    pose = TCPPoseSupervision(scene, stats, "cpu")
    rng = np.random.default_rng(45)
    q = torch.tensor(rng.uniform(-1., 1., (8, 7)), dtype=torch.float32, requires_grad=True)
    result = pose.transforms(q)
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    for i, row in enumerate(q.detach().numpy()):
        data.qpos[:] = row[:6]
        mujoco.mj_kinematics(model, data)
        np.testing.assert_allclose(result[i, :3, 3].detach(), data.site("tcp").xpos, atol=2e-7)
        np.testing.assert_allclose(result[i, :3, :3].detach(), data.site("tcp").xmat.reshape(3, 3), atol=5e-7)
    assert pose(q, q.detach()).item() == pytest.approx(0.)
    loss = pose(q + .1, q.detach())
    loss.backward()
    assert torch.isfinite(q.grad).all()
    assert q.grad[:, :6].abs().sum() > 0
    assert torch.equal(q.grad[:, 6], torch.zeros(8))
