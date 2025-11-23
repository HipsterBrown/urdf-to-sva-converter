"""URDF XML parser."""
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from typing import Optional
import warnings

from urdf_to_sva.models import URDFJoint, URDFLink, Vector3


class URDFParseError(Exception):
    """Error during URDF parsing."""
    pass


@dataclass
class URDFRobot:
    """Parsed URDF robot."""
    name: str
    links: list[URDFLink]
    joints: list[URDFJoint]


SUPPORTED_JOINT_TYPES = {"revolute", "prismatic", "continuous", "fixed"}


def parse_vector3(text: str) -> Vector3:
    """Parse space-separated xyz values."""
    parts = text.split()
    return Vector3(
        x=float(parts[0]),
        y=float(parts[1]),
        z=float(parts[2])
    )


def parse_urdf(xml_content: str, strict: bool = True) -> URDFRobot:
    """Parse URDF XML content into URDFRobot.

    Args:
        xml_content: URDF XML string
        strict: If True, raise on errors; if False, warn and continue

    Returns:
        URDFRobot with parsed links and joints

    Raises:
        URDFParseError: On parse errors in strict mode
    """
    try:
        root = ET.fromstring(xml_content)
    except ET.ParseError as e:
        raise URDFParseError(f"Invalid XML: {e}")

    if root.tag != "robot":
        raise URDFParseError(f"Expected <robot> root element, got <{root.tag}>")

    robot_name = root.get("name", "unnamed")

    # Parse links
    links = []
    for link_elem in root.findall("link"):
        link = parse_link(link_elem, strict)
        if link:
            links.append(link)

    # Parse joints
    joints = []
    for joint_elem in root.findall("joint"):
        joint = parse_joint(joint_elem, strict)
        if joint:
            joints.append(joint)

    return URDFRobot(name=robot_name, links=links, joints=joints)


def parse_link(elem: ET.Element, strict: bool) -> Optional[URDFLink]:
    """Parse a <link> element."""
    name = elem.get("name")
    if not name:
        msg = "Link element missing 'name' attribute"
        if strict:
            raise URDFParseError(msg)
        warnings.warn(msg)
        return None

    collision_origin_xyz = None
    collision_origin_rpy = None
    collision_box_size = None
    has_mesh_geometry = False

    collision = elem.find("collision")
    if collision is not None:
        origin = collision.find("origin")
        if origin is not None:
            xyz = origin.get("xyz", "0 0 0")
            rpy = origin.get("rpy", "0 0 0")
            collision_origin_xyz = parse_vector3(xyz)
            collision_origin_rpy = parse_vector3(rpy)

        geometry = collision.find("geometry")
        if geometry is not None:
            box = geometry.find("box")
            if box is not None:
                size = box.get("size", "0 0 0")
                collision_box_size = parse_vector3(size)

            # Check if mesh geometry is used
            mesh = geometry.find("mesh")
            if mesh is not None:
                has_mesh_geometry = True

    return URDFLink(
        name=name,
        collision_origin_xyz=collision_origin_xyz,
        collision_origin_rpy=collision_origin_rpy,
        collision_box_size=collision_box_size,
        has_mesh_geometry=has_mesh_geometry
    )


def parse_joint(elem: ET.Element, strict: bool) -> Optional[URDFJoint]:
    """Parse a <joint> element."""
    name = elem.get("name")
    if not name:
        msg = "Joint element missing 'name' attribute"
        if strict:
            raise URDFParseError(msg)
        warnings.warn(msg)
        return None

    joint_type = elem.get("type")
    if not joint_type:
        msg = f"Joint '{name}' missing 'type' attribute"
        if strict:
            raise URDFParseError(msg)
        warnings.warn(msg)
        return None

    if joint_type not in SUPPORTED_JOINT_TYPES:
        msg = f"Unknown joint type '{joint_type}' in joint '{name}'"
        if strict:
            raise URDFParseError(msg)
        warnings.warn(msg)
        return None

    # Parent and child
    parent_elem = elem.find("parent")
    child_elem = elem.find("child")

    if parent_elem is None or child_elem is None:
        msg = f"Joint '{name}' missing parent or child element"
        if strict:
            raise URDFParseError(msg)
        warnings.warn(msg)
        return None

    parent = parent_elem.get("link")
    child = child_elem.get("link")

    # Origin
    origin_xyz = Vector3()
    origin_rpy = Vector3()
    origin = elem.find("origin")
    if origin is not None:
        xyz = origin.get("xyz", "0 0 0")
        rpy = origin.get("rpy", "0 0 0")
        origin_xyz = parse_vector3(xyz)
        origin_rpy = parse_vector3(rpy)

    # Axis (default is Z)
    axis = Vector3(0, 0, 1)
    axis_elem = elem.find("axis")
    if axis_elem is not None:
        axis = parse_vector3(axis_elem.get("xyz", "0 0 1"))

    # Limits
    limit_lower = None
    limit_upper = None
    limit_elem = elem.find("limit")
    if limit_elem is not None:
        lower = limit_elem.get("lower")
        upper = limit_elem.get("upper")
        if lower:
            limit_lower = float(lower)
        if upper:
            limit_upper = float(upper)

    return URDFJoint(
        name=name,
        joint_type=joint_type,
        parent=parent,
        child=child,
        origin_xyz=origin_xyz,
        origin_rpy=origin_rpy,
        axis=axis,
        limit_lower=limit_lower,
        limit_upper=limit_upper
    )
