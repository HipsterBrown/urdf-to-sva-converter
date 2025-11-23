"""Tests for URDF to SVA converter."""
import pytest
import json
from urdf_to_sva.converter import convert_urdf_to_sva
from urdf_to_sva.parser import parse_urdf


SIMPLE_CHAIN_URDF = """<?xml version="1.0"?>
<robot name="simple">
  <link name="world"/>
  <link name="base_link"/>
  <link name="link1"/>

  <joint name="base_joint" type="fixed">
    <parent link="world"/>
    <child link="base_link"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
  </joint>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14159" upper="3.14159"/>
  </joint>
</robot>
"""

URDF_WITH_GEOMETRY = """<?xml version="1.0"?>
<robot name="with_geom">
  <link name="world"/>
  <link name="link1">
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="world"/>
    <child link="link1"/>
    <origin xyz="0 0 1" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14159" upper="3.14159"/>
  </joint>
</robot>
"""


def test_convert_simple_chain():
    robot = parse_urdf(SIMPLE_CHAIN_URDF)
    result = convert_urdf_to_sva(robot)

    assert result["name"] == "SIMPLE"
    assert result["kinematic_param_type"] == "SVA"

    # Should have 2 links: base_link (with accumulated transform) and link1
    links = result["links"]
    assert len(links) == 2

    # First link should be base_link with combined translation
    base_link = next(l for l in links if l["id"] == "base_link")
    assert base_link["parent"] == "world"
    # Translation should be 0.1m = 100mm from fixed joint
    # plus 0.5m = 500mm from joint1 = 600mm total on base_link
    assert base_link["translation"]["z"] == pytest.approx(600.0)

    # Joints
    joints = result["joints"]
    assert len(joints) == 1

    joint = joints[0]
    assert joint["id"] == "joint1"
    assert joint["type"] == "revolute"
    assert joint["parent"] == "base_link"
    # Limits converted from radians to degrees
    assert joint["min"] == pytest.approx(-180.0, abs=0.1)
    assert joint["max"] == pytest.approx(180.0, abs=0.1)


def test_convert_with_geometry():
    robot = parse_urdf(URDF_WITH_GEOMETRY)
    result = convert_urdf_to_sva(robot)

    links = result["links"]
    link1 = next(l for l in links if l["id"] == "link1")

    assert "geometry" in link1
    geom = link1["geometry"]
    assert geom["type"] == "box"
    # Size converted to mm
    assert geom["x"] == pytest.approx(100.0)
    assert geom["y"] == pytest.approx(200.0)
    assert geom["z"] == pytest.approx(300.0)
    # Translation converted to mm
    assert geom["translation"]["z"] == pytest.approx(100.0)


def test_convert_continuous_joint():
    urdf = """<?xml version="1.0"?>
    <robot name="continuous">
      <link name="world"/>
      <link name="link1"/>
      <joint name="joint1" type="continuous">
        <parent link="world"/>
        <child link="link1"/>
        <axis xyz="0 0 1"/>
      </joint>
    </robot>
    """
    robot = parse_urdf(urdf)
    result = convert_urdf_to_sva(robot)

    joint = result["joints"][0]
    assert joint["type"] == "continuous"
    # Continuous joints have no limits
    assert "min" not in joint
    assert "max" not in joint


def test_convert_prismatic_joint():
    urdf = """<?xml version="1.0"?>
    <robot name="prismatic">
      <link name="world"/>
      <link name="link1"/>
      <joint name="joint1" type="prismatic">
        <parent link="world"/>
        <child link="link1"/>
        <axis xyz="0 0 1"/>
        <limit lower="-0.5" upper="0.5"/>
      </joint>
    </robot>
    """
    robot = parse_urdf(urdf)
    result = convert_urdf_to_sva(robot)

    joint = result["joints"][0]
    assert joint["type"] == "prismatic"
    # Prismatic limits in mm (not degrees)
    assert joint["min"] == pytest.approx(-500.0)
    assert joint["max"] == pytest.approx(500.0)


def test_convert_mesh_geometry_creates_default_box():
    """Test that mesh geometry gets replaced with default 100mm cube."""
    urdf = """<?xml version="1.0"?>
    <robot name="mesh_robot">
      <link name="world"/>
      <link name="link1">
        <collision>
          <origin xyz="0 0 0" rpy="0 0 0"/>
          <geometry>
            <mesh filename="package://robot/meshes/link1.stl"/>
          </geometry>
        </collision>
      </link>
      <joint name="joint1" type="revolute">
        <parent link="world"/>
        <child link="link1"/>
        <axis xyz="0 0 1"/>
      </joint>
    </robot>
    """
    robot = parse_urdf(urdf)
    result = convert_urdf_to_sva(robot)

    links = result["links"]
    link1 = next(l for l in links if l["id"] == "link1")

    # Should have default geometry
    assert "geometry" in link1
    geom = link1["geometry"]
    assert geom["type"] == "box"
    assert geom["x"] == 100.0
    assert geom["y"] == 100.0
    assert geom["z"] == 100.0

    # Should have ov_degrees orientation with x=0, y=0, z=1, th=0
    assert "orientation" in geom
    assert geom["orientation"]["type"] == "ov_degrees"
    assert geom["orientation"]["value"]["x"] == 0
    assert geom["orientation"]["value"]["y"] == 0
    assert geom["orientation"]["value"]["z"] == 1
    assert geom["orientation"]["value"]["th"] == 0

    # Should not have translation (no translation means default)
    assert "translation" not in geom


def test_box_geometry_not_replaced():
    """Test that explicit box geometry is not replaced with default."""
    urdf = """<?xml version="1.0"?>
    <robot name="box_robot">
      <link name="world"/>
      <link name="link1">
        <collision>
          <origin xyz="0.1 0.2 0.3" rpy="0 0 0"/>
          <geometry>
            <box size="0.5 0.6 0.7"/>
          </geometry>
        </collision>
      </link>
      <joint name="joint1" type="revolute">
        <parent link="world"/>
        <child link="link1"/>
        <axis xyz="0 0 1"/>
      </joint>
    </robot>
    """
    robot = parse_urdf(urdf)
    result = convert_urdf_to_sva(robot)

    links = result["links"]
    link1 = next(l for l in links if l["id"] == "link1")

    # Should have original box geometry, not default
    assert "geometry" in link1
    geom = link1["geometry"]
    assert geom["type"] == "box"
    assert geom["x"] == pytest.approx(500.0)  # 0.5m = 500mm
    assert geom["y"] == pytest.approx(600.0)  # 0.6m = 600mm
    assert geom["z"] == pytest.approx(700.0)  # 0.7m = 700mm

    # Should have translation from collision origin
    assert "translation" in geom
    assert geom["translation"]["x"] == pytest.approx(100.0)

    # Should NOT have ov_degrees orientation
    assert "orientation" not in geom or geom["orientation"]["type"] != "ov_degrees"
