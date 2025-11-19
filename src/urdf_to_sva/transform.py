"""Coordinate transformation utilities."""
import math
import numpy as np
from urdf_to_sva.models import Vector3, EulerAngles, Quaternion


def meters_to_mm(meters: float) -> float:
    """Convert meters to millimeters."""
    return meters * 1000.0


def radians_to_degrees(radians: float) -> float:
    """Convert radians to degrees."""
    return radians * 180.0 / math.pi


def rpy_to_euler_angles(rpy: Vector3) -> EulerAngles:
    """Convert URDF rpy (roll-pitch-yaw) to EulerAngles.

    URDF uses: roll (X), pitch (Y), yaw (Z) in fixed frame.
    """
    return EulerAngles(roll=rpy.x, pitch=rpy.y, yaw=rpy.z)


def rpy_to_quaternion(rpy: Vector3) -> Quaternion:
    """Convert roll-pitch-yaw to quaternion.

    Uses ZYX Euler angle convention (yaw-pitch-roll).
    """
    roll, pitch, yaw = rpy.x, rpy.y, rpy.z

    cr = math.cos(roll / 2)
    sr = math.sin(roll / 2)
    cp = math.cos(pitch / 2)
    sp = math.sin(pitch / 2)
    cy = math.cos(yaw / 2)
    sy = math.sin(yaw / 2)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    return Quaternion(w=w, x=x, y=y, z=z)


def rpy_to_rotation_matrix(rpy: Vector3) -> np.ndarray:
    """Convert roll-pitch-yaw to 3x3 rotation matrix."""
    roll, pitch, yaw = rpy.x, rpy.y, rpy.z

    # Rotation matrices for each axis
    Rx = np.array([
        [1, 0, 0],
        [0, math.cos(roll), -math.sin(roll)],
        [0, math.sin(roll), math.cos(roll)]
    ])

    Ry = np.array([
        [math.cos(pitch), 0, math.sin(pitch)],
        [0, 1, 0],
        [-math.sin(pitch), 0, math.cos(pitch)]
    ])

    Rz = np.array([
        [math.cos(yaw), -math.sin(yaw), 0],
        [math.sin(yaw), math.cos(yaw), 0],
        [0, 0, 1]
    ])

    # Combined rotation: R = Rz * Ry * Rx
    return Rz @ Ry @ Rx


def rotation_matrix_to_rpy(R: np.ndarray) -> Vector3:
    """Convert rotation matrix to roll-pitch-yaw."""
    sy = math.sqrt(R[0, 0] ** 2 + R[1, 0] ** 2)

    if sy > 1e-6:
        roll = math.atan2(R[2, 1], R[2, 2])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = math.atan2(R[1, 0], R[0, 0])
    else:
        roll = math.atan2(-R[1, 2], R[1, 1])
        pitch = math.atan2(-R[2, 0], sy)
        yaw = 0

    return Vector3(x=roll, y=pitch, z=yaw)


def compose_transforms(
    xyz1: Vector3, rpy1: Vector3,
    xyz2: Vector3, rpy2: Vector3
) -> tuple[Vector3, Vector3]:
    """Compose two transforms: T1 * T2.

    Returns the combined translation and rotation.
    """
    # Convert to rotation matrices
    R1 = rpy_to_rotation_matrix(rpy1)
    R2 = rpy_to_rotation_matrix(rpy2)

    # Compose rotations
    R_combined = R1 @ R2

    # Compose translations: t_combined = t1 + R1 * t2
    t1 = np.array([xyz1.x, xyz1.y, xyz1.z])
    t2 = np.array([xyz2.x, xyz2.y, xyz2.z])
    t_combined = t1 + R1 @ t2

    # Convert back
    result_xyz = Vector3(x=t_combined[0], y=t_combined[1], z=t_combined[2])
    result_rpy = rotation_matrix_to_rpy(R_combined)

    return result_xyz, result_rpy
