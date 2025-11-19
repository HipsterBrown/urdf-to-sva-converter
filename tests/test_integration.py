"""Integration tests using real UR20 URDF."""
import pytest
import json
from pathlib import Path
from urdf_to_sva.parser import parse_urdf
from urdf_to_sva.converter import convert_urdf_to_sva


@pytest.fixture
def ur20_urdf():
    """Load UR20 URDF content."""
    urdf_path = Path(__file__).parent.parent / "ur20.urdf"
    return urdf_path.read_text()


@pytest.fixture
def ur20_expected():
    """Load expected UR20 JSON output."""
    json_path = Path(__file__).parent.parent / "ur20.json"
    return json.loads(json_path.read_text())


def test_ur20_conversion_structure(ur20_urdf, ur20_expected):
    """Test that UR20 conversion produces correct structure."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    # Check top-level structure
    assert result["name"] == ur20_expected["name"]
    assert result["kinematic_param_type"] == ur20_expected["kinematic_param_type"]

    # Check same number of joints
    assert len(result["joints"]) == len(ur20_expected["joints"]), \
        f"Expected {len(ur20_expected['joints'])} joints, got {len(result['joints'])}"

    # Check joint names match
    result_joint_names = {j["id"] for j in result["joints"]}
    expected_joint_names = {j["id"] for j in ur20_expected["joints"]}
    assert result_joint_names == expected_joint_names, \
        f"Joint names mismatch. Missing: {expected_joint_names - result_joint_names}, Extra: {result_joint_names - expected_joint_names}"


def test_ur20_joint_properties(ur20_urdf, ur20_expected):
    """Test that UR20 joints have correct properties."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    result_joints = {j["id"]: j for j in result["joints"]}
    expected_joints = {j["id"]: j for j in ur20_expected["joints"]}

    for name, expected in expected_joints.items():
        actual = result_joints[name]

        # Check type
        assert actual["type"] == expected["type"], f"Joint {name} type mismatch"

        # Check parent
        assert actual["parent"] == expected["parent"], \
            f"Joint {name} parent mismatch: expected {expected['parent']}, got {actual['parent']}"

        # Check axis
        assert actual["axis"] == expected["axis"], f"Joint {name} axis mismatch"

        # Check limits (with tolerance for floating point)
        if "min" in expected:
            assert actual["min"] == pytest.approx(expected["min"], abs=0.1), \
                f"Joint {name} min limit mismatch: expected {expected['min']}, got {actual['min']}"
        if "max" in expected:
            assert actual["max"] == pytest.approx(expected["max"], abs=0.1), \
                f"Joint {name} max limit mismatch: expected {expected['max']}, got {actual['max']}"


def test_ur20_link_count(ur20_urdf, ur20_expected):
    """Test that UR20 conversion produces correct number of links."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    # Should have same number of links
    assert len(result["links"]) == len(ur20_expected["links"]), \
        f"Expected {len(ur20_expected['links'])} links, got {len(result['links'])}"


def test_ur20_link_names(ur20_urdf, ur20_expected):
    """Test that UR20 conversion produces correct link names."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    result_link_names = {l["id"] for l in result["links"]}
    expected_link_names = {l["id"] for l in ur20_expected["links"]}

    assert result_link_names == expected_link_names, \
        f"Link names mismatch. Missing: {expected_link_names - result_link_names}, Extra: {result_link_names - expected_link_names}"


def test_ur20_link_parents(ur20_urdf, ur20_expected):
    """Test that UR20 links have correct parent references."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    result_links = {l["id"]: l for l in result["links"]}
    expected_links = {l["id"]: l for l in ur20_expected["links"]}

    for name, expected in expected_links.items():
        if name not in result_links:
            pytest.fail(f"Link {name} not found in result")

        actual = result_links[name]
        assert actual["parent"] == expected["parent"], \
            f"Link {name} parent mismatch: expected {expected['parent']}, got {actual['parent']}"


def test_ur20_link_translations(ur20_urdf, ur20_expected):
    """Test that UR20 links have correct translations."""
    robot = parse_urdf(ur20_urdf)
    result = convert_urdf_to_sva(robot)

    result_links = {l["id"]: l for l in result["links"]}
    expected_links = {l["id"]: l for l in ur20_expected["links"]}

    for name, expected in expected_links.items():
        actual = result_links[name]

        if "translation" in expected:
            assert "translation" in actual, f"Link {name} missing translation"

            exp_trans = expected["translation"]
            act_trans = actual["translation"]

            assert act_trans["x"] == pytest.approx(exp_trans["x"], abs=0.1), \
                f"Link {name} translation x mismatch: expected {exp_trans['x']}, got {act_trans['x']}"
            assert act_trans["y"] == pytest.approx(exp_trans["y"], abs=0.1), \
                f"Link {name} translation y mismatch: expected {exp_trans['y']}, got {act_trans['y']}"
            assert act_trans["z"] == pytest.approx(exp_trans["z"], abs=0.1), \
                f"Link {name} translation z mismatch: expected {exp_trans['z']}, got {act_trans['z']}"
