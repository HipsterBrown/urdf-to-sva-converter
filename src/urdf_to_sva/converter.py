"""URDF to SVA converter core logic."""
from typing import Any
from urdf_to_sva.parser import URDFRobot
from urdf_to_sva.models import URDFJoint, URDFLink, Vector3
from urdf_to_sva.transform import (
    meters_to_mm,
    radians_to_degrees,
    rpy_to_euler_angles,
    rpy_to_quaternion,
    compose_transforms,
)


def convert_urdf_to_sva(robot: URDFRobot) -> dict[str, Any]:
    """Convert parsed URDF to SVA JSON structure.

    Args:
        robot: Parsed URDFRobot

    Returns:
        Dictionary in SVA JSON format
    """
    # Build lookup tables
    links_by_name = {link.name: link for link in robot.links}
    joints_by_parent = {}
    for joint in robot.joints:
        if joint.parent not in joints_by_parent:
            joints_by_parent[joint.parent] = []
        joints_by_parent[joint.parent].append(joint)

    # Find root link (not a child of any joint)
    child_links = {joint.child for joint in robot.joints}
    root_links = [link.name for link in robot.links if link.name not in child_links]

    # Process kinematic chain
    sva_links = []
    sva_joints = []

    def process_chain(link_name: str, parent_ref: str, acc_xyz: Vector3, acc_rpy: Vector3, collapsed_link_name: str = None):
        """Recursively process kinematic chain.

        Args:
            link_name: Current link being processed
            parent_ref: Parent reference (joint name or "world")
            acc_xyz: Accumulated translation from fixed joints
            acc_rpy: Accumulated rotation from fixed joints
            collapsed_link_name: Name of the first link in a collapsed fixed joint chain
        """
        link = links_by_name.get(link_name)

        # Get joints from this link
        child_joints = joints_by_parent.get(link_name, [])

        for joint in child_joints:
            # Compose accumulated transform with joint transform
            combined_xyz, combined_rpy = compose_transforms(
                acc_xyz, acc_rpy,
                joint.origin_xyz, joint.origin_rpy
            )

            if joint.joint_type == "fixed":
                # Collapse fixed joint - pass accumulated transform to child
                # Keep track of the original link name for the collapsed chain
                # Exception: if the current link is "world", use the child link name instead
                if collapsed_link_name:
                    original_name = collapsed_link_name
                elif link_name == "world":
                    original_name = joint.child
                else:
                    original_name = link_name
                process_chain(joint.child, parent_ref, combined_xyz, combined_rpy, original_name)
            else:
                # Movable joint - emit link and joint
                child_link = links_by_name.get(joint.child)

                # Determine the output link name (use collapsed name if we're in a chain)
                output_link_name = collapsed_link_name if collapsed_link_name else link_name
                output_link = links_by_name.get(output_link_name, link)

                # Create SVA link for the link before this joint
                # (with accumulated transform)
                if output_link_name not in [l["id"] for l in sva_links]:
                    sva_link = create_sva_link(
                        output_link, parent_ref, combined_xyz, combined_rpy, output_link_name
                    )
                    sva_links.append(sva_link)

                # Create SVA joint with the collapsed link as parent
                sva_joint = create_sva_joint(joint, output_link_name)
                sva_joints.append(sva_joint)

                # Process child with this joint as parent, reset accumulated transform
                process_chain(
                    joint.child,
                    joint.name,
                    Vector3(),
                    Vector3(),
                    None  # Reset collapsed link name
                )

    # Start processing from root links
    for root in root_links:
        # Check if root has outgoing joints
        if root in joints_by_parent:
            process_chain(root, "world", Vector3(), Vector3(), None)

    # Handle leaf links (links that are children of movable joints but have no children)
    for joint in robot.joints:
        if joint.joint_type != "fixed":
            child_name = joint.child
            if child_name not in [l["id"] for l in sva_links]:
                child_link = links_by_name.get(child_name)
                if child_link:
                    # Check if this link has any child joints
                    child_joints = joints_by_parent.get(child_name, [])
                    if child_joints:
                        # Has children, get transform from next joint
                        next_joint = child_joints[0]
                        sva_link = create_sva_link(
                            child_link, joint.name,
                            next_joint.origin_xyz, next_joint.origin_rpy
                        )
                    else:
                        # Leaf link, no transform
                        sva_link = create_sva_link(
                            child_link, joint.name,
                            Vector3(), Vector3()
                        )
                    sva_links.append(sva_link)

    return {
        "name": robot.name.upper(),
        "kinematic_param_type": "SVA",
        "links": sva_links,
        "joints": sva_joints
    }


def create_sva_link(
    link: URDFLink,
    parent: str,
    xyz: Vector3,
    rpy: Vector3,
    override_name: str = None
) -> dict[str, Any]:
    """Create SVA link dictionary."""
    result = {
        "id": override_name if override_name else link.name,
        "parent": parent,
    }

    # Add translation if non-zero
    if xyz.x != 0 or xyz.y != 0 or xyz.z != 0:
        result["translation"] = {
            "x": meters_to_mm(xyz.x),
            "y": meters_to_mm(xyz.y),
            "z": meters_to_mm(xyz.z)
        }

    # Add orientation if non-zero
    euler = rpy_to_euler_angles(rpy)
    if euler.roll != 0 or euler.pitch != 0 or euler.yaw != 0:
        result["orientation"] = {
            "type": "euler_angles",
            "value": {
                "pitch": euler.pitch,
                "roll": euler.roll,
                "yaw": euler.yaw
            }
        }

    # Add geometry if present
    if link.collision_box_size:
        geom = {
            "type": "box",
            "x": meters_to_mm(link.collision_box_size.x),
            "y": meters_to_mm(link.collision_box_size.y),
            "z": meters_to_mm(link.collision_box_size.z),
        }

        if link.collision_origin_xyz:
            geom["translation"] = {
                "x": meters_to_mm(link.collision_origin_xyz.x),
                "y": meters_to_mm(link.collision_origin_xyz.y),
                "z": meters_to_mm(link.collision_origin_xyz.z)
            }

        if link.collision_origin_rpy:
            rpy_vec = link.collision_origin_rpy
            if rpy_vec.x != 0 or rpy_vec.y != 0 or rpy_vec.z != 0:
                q = rpy_to_quaternion(rpy_vec)
                geom["orientation"] = {
                    "type": "quaternion",
                    "value": {
                        "W": q.w,
                        "X": q.x,
                        "Y": q.y,
                        "Z": q.z
                    }
                }

        result["geometry"] = geom
    elif link.has_mesh_geometry:
        # Default geometry for mesh-based collision: 100mm cube
        geom = {
            "type": "box",
            "x": 100.0,
            "y": 100.0,
            "z": 100.0,
            "orientation": {
                "type": "ov_degrees",
                "value": {
                    "x": 0,
                    "y": 0,
                    "z": 1,
                    "th": 0
                }
            }
        }
        result["geometry"] = geom

    return result


def create_sva_joint(joint: URDFJoint, parent_link: str) -> dict[str, Any]:
    """Create SVA joint dictionary."""
    result = {
        "id": joint.name,
        "type": joint.joint_type,
        "parent": parent_link,
        "axis": {
            "x": joint.axis.x,
            "y": joint.axis.y,
            "z": joint.axis.z
        }
    }

    # Add limits (convert based on joint type)
    if joint.limit_lower is not None and joint.limit_upper is not None:
        if joint.joint_type == "prismatic":
            # Prismatic: meters to mm
            result["min"] = meters_to_mm(joint.limit_lower)
            result["max"] = meters_to_mm(joint.limit_upper)
        else:
            # Revolute/continuous: radians to degrees
            result["min"] = radians_to_degrees(joint.limit_lower)
            result["max"] = radians_to_degrees(joint.limit_upper)

    return result
