from pathlib import Path
import runpy

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
VALIDATE = runpy.run_path(str(ROOT / "launch/display.launch.py"))["validate_model_mapping"]
URDF = ROOT / "urdf/demo_six_dof.urdf"
MAPPING = ROOT / "config/demo_joint_mapping.yaml"


def test_teaching_model_matches_six_mapped_rotational_joints():
    description, root = VALIDATE(URDF, MAPPING)
    assert root == "demo_base_link"
    assert 'teaching_six_dof_arm' in description
    assert 'demo_tool_link' in description


def test_unknown_target_joint_fails_before_nodes_start(tmp_path):
    config = yaml.safe_load(MAPPING.read_text())
    config["/**"]["ros__parameters"]["target_joint_names"][0] = "does_not_exist"
    path = tmp_path / "bad_mapping.yaml"
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="not found"):
        VALIDATE(URDF, path)


def test_duplicate_target_names_are_rejected(tmp_path):
    config = yaml.safe_load(MAPPING.read_text())
    names = config["/**"]["ros__parameters"]["target_joint_names"]
    names[1] = names[0]
    path = tmp_path / "bad_mapping.yaml"
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="distinct"):
        VALIDATE(URDF, path)


def test_model_is_explicitly_teaching_geometry():
    assert "NOT the real Episode1" in URDF.read_text()
