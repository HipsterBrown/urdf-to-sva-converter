"""Data models for URDF and SVA representations."""
from dataclasses import dataclass, field
from typing import Optional


@dataclass
class Vector3:
    """3D vector for positions and axes."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class EulerAngles:
    """Euler angles in roll-pitch-yaw convention."""
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0


@dataclass
class Quaternion:
    """Quaternion for 3D rotations."""
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class URDFJoint:
    """Represents a joint parsed from URDF."""
    name: str
    joint_type: str  # revolute, prismatic, continuous, fixed
    parent: str
    child: str
    origin_xyz: Vector3 = field(default_factory=Vector3)
    origin_rpy: Vector3 = field(default_factory=Vector3)
    axis: Vector3 = field(default_factory=lambda: Vector3(0, 0, 1))
    limit_lower: Optional[float] = None
    limit_upper: Optional[float] = None


@dataclass
class URDFLink:
    """Represents a link parsed from URDF."""
    name: str
    collision_origin_xyz: Optional[Vector3] = None
    collision_origin_rpy: Optional[Vector3] = None
    collision_box_size: Optional[Vector3] = None
    has_mesh_geometry: bool = False  # True if collision uses mesh geometry


@dataclass
class BoxGeometry:
    """Box geometry for SVA output."""
    type: str = "box"
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    translation: Optional[Vector3] = None
    orientation: Optional[Quaternion] = None


@dataclass
class SVAJoint:
    """Represents a joint in SVA format."""
    id: str
    joint_type: str
    parent: str
    axis: Vector3
    min_limit: Optional[float] = None
    max_limit: Optional[float] = None


@dataclass
class SVALink:
    """Represents a link in SVA format."""
    id: str
    parent: str
    translation: Optional[Vector3] = None
    orientation: Optional[EulerAngles] = None
    geometry: Optional[BoxGeometry] = None
