"""Tests for data models."""
import pytest
from urdf_to_sva.models import URDFJoint, URDFLink, SVAJoint, SVALink, Vector3, EulerAngles


def test_vector3_creation():
    v = Vector3(x=1.0, y=2.0, z=3.0)
    assert v.x == 1.0
    assert v.y == 2.0
    assert v.z == 3.0


def test_euler_angles_creation():
    e = EulerAngles(roll=0.1, pitch=0.2, yaw=0.3)
    assert e.roll == 0.1
    assert e.pitch == 0.2
    assert e.yaw == 0.3


def test_urdf_joint_creation():
    joint = URDFJoint(
        name="test_joint",
        joint_type="revolute",
        parent="link1",
        child="link2",
        origin_xyz=Vector3(0, 0, 1),
        origin_rpy=Vector3(0, 0, 0),
        axis=Vector3(0, 0, 1),
        limit_lower=-3.14,
        limit_upper=3.14,
    )
    assert joint.name == "test_joint"
    assert joint.joint_type == "revolute"


def test_urdf_link_creation():
    link = URDFLink(
        name="test_link",
        collision_origin_xyz=Vector3(0, 0, 0),
        collision_origin_rpy=Vector3(0, 0, 0),
        collision_box_size=Vector3(0.1, 0.1, 0.2),
    )
    assert link.name == "test_link"
    assert link.collision_box_size.z == 0.2


def test_sva_joint_creation():
    joint = SVAJoint(
        id="test_joint",
        joint_type="revolute",
        parent="link1",
        axis=Vector3(0, 0, 1),
        min_limit=-180,
        max_limit=180,
    )
    assert joint.id == "test_joint"
    assert joint.min_limit == -180


def test_sva_link_creation():
    link = SVALink(
        id="test_link",
        parent="test_joint",
        translation=Vector3(0, 0, 100),
        orientation=EulerAngles(0, 0, 0),
    )
    assert link.id == "test_link"
    assert link.translation.z == 100
