"""Tests for URDF parser."""
import pytest
from urdf_to_sva.parser import parse_urdf, URDFParseError


MINIMAL_URDF = """<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base_link"/>
  <link name="link1"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>
</robot>
"""

URDF_WITH_COLLISION = """<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base_link">
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry>
        <box size="0.1 0.2 0.3"/>
      </geometry>
    </collision>
  </link>
</robot>
"""

URDF_WITH_FIXED_JOINT = """<?xml version="1.0"?>
<robot name="test_robot">
  <link name="base_link"/>
  <link name="link1"/>
  <joint name="fixed_joint" type="fixed">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 1" rpy="0 0 0"/>
  </joint>
</robot>
"""


def test_parse_minimal_urdf():
    robot = parse_urdf(MINIMAL_URDF)

    assert robot.name == "test_robot"
    assert len(robot.links) == 2
    assert len(robot.joints) == 1

    joint = robot.joints[0]
    assert joint.name == "joint1"
    assert joint.joint_type == "revolute"
    assert joint.parent == "base_link"
    assert joint.child == "link1"
    assert joint.origin_xyz.z == 0.5
    assert joint.axis.z == 1
    assert joint.limit_lower == -3.14
    assert joint.limit_upper == 3.14


def test_parse_link_with_collision():
    robot = parse_urdf(URDF_WITH_COLLISION)

    link = robot.links[0]
    assert link.name == "base_link"
    assert link.collision_origin_xyz.z == 0.1
    assert link.collision_box_size.x == 0.1
    assert link.collision_box_size.y == 0.2
    assert link.collision_box_size.z == 0.3


def test_parse_fixed_joint():
    robot = parse_urdf(URDF_WITH_FIXED_JOINT)

    joint = robot.joints[0]
    assert joint.joint_type == "fixed"
    assert joint.origin_xyz.z == 1.0


def test_parse_missing_joint_name_strict():
    bad_urdf = """<?xml version="1.0"?>
    <robot name="test">
      <link name="base"/>
      <link name="link1"/>
      <joint type="revolute">
        <parent link="base"/>
        <child link="link1"/>
      </joint>
    </robot>
    """
    with pytest.raises(URDFParseError, match="missing.*name"):
        parse_urdf(bad_urdf, strict=True)


def test_parse_unknown_joint_type_strict():
    bad_urdf = """<?xml version="1.0"?>
    <robot name="test">
      <link name="base"/>
      <link name="link1"/>
      <joint name="j1" type="unknown">
        <parent link="base"/>
        <child link="link1"/>
      </joint>
    </robot>
    """
    with pytest.raises(URDFParseError, match="Unknown joint type"):
        parse_urdf(bad_urdf, strict=True)


def test_parse_link_with_mesh_geometry():
    """Test that links with mesh geometry are flagged correctly."""
    urdf_with_mesh = """<?xml version="1.0"?>
    <robot name="test_robot">
      <link name="base_link">
        <collision>
          <origin xyz="0 0 0.1" rpy="0 0 0"/>
          <geometry>
            <mesh filename="package://robot/meshes/base.stl"/>
          </geometry>
        </collision>
      </link>
    </robot>
    """
    robot = parse_urdf(urdf_with_mesh)

    link = robot.links[0]
    assert link.name == "base_link"
    assert link.has_mesh_geometry is True
    assert link.collision_box_size is None  # No box geometry


def test_parse_link_with_box_geometry_not_flagged_as_mesh():
    """Test that links with box geometry are not flagged as mesh."""
    robot = parse_urdf(URDF_WITH_COLLISION)

    link = robot.links[0]
    assert link.name == "base_link"
    assert link.has_mesh_geometry is False
    assert link.collision_box_size is not None  # Has box geometry
