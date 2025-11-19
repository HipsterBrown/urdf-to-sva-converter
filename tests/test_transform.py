"""Tests for coordinate transform utilities."""
import pytest
import math
from urdf_to_sva.transform import (
    meters_to_mm,
    radians_to_degrees,
    rpy_to_euler_angles,
    rpy_to_quaternion,
    compose_transforms,
)
from urdf_to_sva.models import Vector3, EulerAngles, Quaternion


def test_meters_to_mm():
    assert meters_to_mm(1.0) == 1000.0
    assert meters_to_mm(0.2363) == 236.3
    assert meters_to_mm(0.0) == 0.0


def test_radians_to_degrees():
    assert radians_to_degrees(math.pi) == pytest.approx(180.0)
    assert radians_to_degrees(2 * math.pi) == pytest.approx(360.0)
    assert radians_to_degrees(-math.pi) == pytest.approx(-180.0)


def test_rpy_to_euler_angles():
    rpy = Vector3(x=1.5707, y=0.0, z=0.0)  # roll=1.5707
    euler = rpy_to_euler_angles(rpy)
    assert euler.roll == pytest.approx(1.5707)
    assert euler.pitch == pytest.approx(0.0)
    assert euler.yaw == pytest.approx(0.0)


def test_rpy_to_quaternion_identity():
    rpy = Vector3(0, 0, 0)
    q = rpy_to_quaternion(rpy)
    assert q.w == pytest.approx(1.0)
    assert q.x == pytest.approx(0.0)
    assert q.y == pytest.approx(0.0)
    assert q.z == pytest.approx(0.0)


def test_rpy_to_quaternion_90deg_z():
    rpy = Vector3(0, 0, math.pi / 2)  # 90 degrees around Z
    q = rpy_to_quaternion(rpy)
    assert q.w == pytest.approx(0.7071, abs=0.001)
    assert q.x == pytest.approx(0.0, abs=0.001)
    assert q.y == pytest.approx(0.0, abs=0.001)
    assert q.z == pytest.approx(0.7071, abs=0.001)


def test_compose_transforms_identity():
    xyz1 = Vector3(1, 2, 3)
    rpy1 = Vector3(0, 0, 0)
    xyz2 = Vector3(4, 5, 6)
    rpy2 = Vector3(0, 0, 0)

    result_xyz, result_rpy = compose_transforms(xyz1, rpy1, xyz2, rpy2)

    assert result_xyz.x == pytest.approx(5.0)
    assert result_xyz.y == pytest.approx(7.0)
    assert result_xyz.z == pytest.approx(9.0)


def test_compose_transforms_with_rotation():
    # First transform: translate to (0, 0, 1)
    xyz1 = Vector3(0, 0, 1)
    rpy1 = Vector3(0, 0, math.pi / 2)  # Rotate 90 deg around Z
    # Second transform: translate (1, 0, 0) in rotated frame
    xyz2 = Vector3(1, 0, 0)
    rpy2 = Vector3(0, 0, 0)

    result_xyz, result_rpy = compose_transforms(xyz1, rpy1, xyz2, rpy2)

    # After rotation, X becomes Y
    assert result_xyz.x == pytest.approx(0.0, abs=0.001)
    assert result_xyz.y == pytest.approx(1.0, abs=0.001)
    assert result_xyz.z == pytest.approx(1.0, abs=0.001)
