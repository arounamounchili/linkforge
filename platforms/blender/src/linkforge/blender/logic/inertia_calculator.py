"""Shared link inertia and Center of Gravity calculation for Blender objects.

Provides a single code path used by both the Blender UI ("Calculate Inertia"
operator and Auto-Calculate toggle) and the URDF/XACRO export translator so
that viewport/UI values and exported inertial blocks always match.
"""

from __future__ import annotations

import typing
from typing import Any

import bpy

from ..adapters.geometry_extractor import (
    detect_primitive_type,
    extract_mesh_triangles,
)
from ..constants import (
    PROP_GEOM,
    PROP_LINK,
    SUFFIX_COLLISION,
    SUFFIX_VISUAL,
)
from ..core import (
    Box,
    Cylinder,
    InertiaTensor,
    RobotPhysicsError,
    Sphere,
    Transform,
    Vector3,
    get_logger,
)
from ..core.constants import (
    GEOM_BOX,
    GEOM_CYLINDER,
    GEOM_SPHERE,
)
from ..core.physics import (
    InertialPart,
    calculate_geometry_mass_properties,
    calculate_mesh_mass_properties_from_triangles,
    combine_inertias,
)
from ..utils.transform_utils import live_world_matrix, matrix_to_transform

if typing.TYPE_CHECKING:
    from ..properties.link_props import LinkPropertyGroup

logger = get_logger(__name__)


def _get_inertial_source_children(link_obj: Any) -> list[Any]:
    """Return collision mesh children for a link, falling back to visual children."""
    collision_children = [
        child
        for child in link_obj.children
        if child.type == "MESH" and SUFFIX_COLLISION in child.name.lower()
    ]
    if collision_children:
        return collision_children

    return [
        child
        for child in link_obj.children
        if child.type == "MESH" and SUFFIX_VISUAL in child.name.lower()
    ]


def _extract_part_mass_properties(
    link_obj: Any,
    child: Any,
    depsgraph: Any | None = None,
) -> InertialPart | None:
    """Extract volume, local CoM, and unit-mass inertia for a single child mesh."""
    rel_mat = live_world_matrix(link_obj).inverted() @ live_world_matrix(child)
    origin = matrix_to_transform(rel_mat)

    geom_props = getattr(child, PROP_GEOM, None)
    if geom_props and getattr(geom_props, "geometry_type", None) in (
        GEOM_BOX,
        GEOM_CYLINDER,
        GEOM_SPHERE,
    ):
        prim_type = geom_props.geometry_type
    else:
        prim_type = detect_primitive_type(child)

    dims = child.dimensions

    if prim_type == GEOM_BOX:
        box = Box(size=Vector3(max(dims.x, 1e-6), max(dims.y, 1e-6), max(dims.z, 1e-6)))
        vol, local_com, unit_inertia = calculate_geometry_mass_properties(box, mass=1.0)
        return InertialPart(
            volume=vol, origin=origin, local_com=local_com, unit_inertia=unit_inertia
        )

    if prim_type == GEOM_SPHERE:
        radius = max(dims[0], dims[1], dims[2], 1e-6) / 2.0
        sphere = Sphere(radius=radius)
        vol, local_com, unit_inertia = calculate_geometry_mass_properties(sphere, mass=1.0)
        return InertialPart(
            volume=vol, origin=origin, local_com=local_com, unit_inertia=unit_inertia
        )

    if prim_type == GEOM_CYLINDER:
        radius = max(dims[0], dims[1], 1e-6) / 2.0
        length = max(dims[2], 1e-6)
        cylinder = Cylinder(radius=radius, length=length)
        vol, local_com, unit_inertia = calculate_geometry_mass_properties(cylinder, mass=1.0)
        return InertialPart(
            volume=vol, origin=origin, local_com=local_com, unit_inertia=unit_inertia
        )

    # Mesh geometry: integrate exact triangles, falling back to bounding box on open/invalid meshes
    res = extract_mesh_triangles(child, depsgraph=depsgraph, as_numpy=False)
    if not res or not res[0] or not res[1]:
        logger.warning(
            "Skipping inertia calculation for child '%s' of link '%s': mesh has no geometry.",
            child.name,
            link_obj.name,
        )
        return None

    verts, faces = res
    try:
        vol, local_com, unit_inertia = calculate_mesh_mass_properties_from_triangles(
            verts, faces, mass=1.0
        )
        return InertialPart(
            volume=vol,
            origin=origin,
            local_com=local_com,
            unit_inertia=unit_inertia,
        )
    except RobotPhysicsError as err:
        logger.warning(
            "Mesh '%s' on link '%s' failed exact inertia integration (%s); "
            "falling back to bounding-box approximation.",
            child.name,
            link_obj.name,
            err,
        )
        bbox = Box(size=Vector3(max(dims.x, 1e-6), max(dims.y, 1e-6), max(dims.z, 1e-6)))
        vol, local_com, unit_inertia = calculate_geometry_mass_properties(bbox, mass=1.0)
        return InertialPart(
            volume=vol,
            origin=origin,
            local_com=local_com,
            unit_inertia=unit_inertia,
        )


def compute_link_inertial(
    link_obj: Any,
    mass: float,
    depsgraph: Any | None = None,
) -> tuple[Transform, InertiaTensor] | None:
    """Compute combined inertial origin (CoG) and inertia tensor for a Blender link.

    Combines all collision children (or all visual children if no collisions exist)
    using volume-weighted Center of Gravity and the parallel-axis theorem.

    Args:
        link_obj: The Blender link Empty object.
        mass: Total link mass in kg.
        depsgraph: Optional evaluated dependency graph.

    Returns:
        Tuple of ``(inertial_origin, inertia_tensor)`` in the link frame, or
        ``None`` if the link has no valid geometry children.
    """
    target_children = _get_inertial_source_children(link_obj)
    if not target_children:
        return None

    parts: list[InertialPart] = []
    for child in target_children:
        part = _extract_part_mass_properties(link_obj, child, depsgraph=depsgraph)
        if part is not None:
            parts.append(part)

    if not parts:
        return None

    return combine_inertias(parts, mass)


def populate_link_inertia_properties(
    link_obj: bpy.types.Object,
    depsgraph: Any | None = None,
    default_mass_if_zero: float | None = 1.0,
) -> bool:
    """Calculate combined inertia & CoG for a link and write to its Blender properties.

    Args:
        link_obj: The link object (Empty).
        depsgraph: Optional evaluated dependency graph.
        default_mass_if_zero: Fallback mass when ``lf.mass <= 0`` (or ``None`` to skip).

    Returns:
        True if properties were updated, False otherwise.
    """
    if (
        not link_obj
        or not hasattr(link_obj, PROP_LINK)
        or not typing.cast("LinkPropertyGroup", getattr(link_obj, PROP_LINK)).is_robot_link
    ):
        return False

    lf = typing.cast("LinkPropertyGroup", getattr(link_obj, PROP_LINK))
    mass = lf.mass
    if mass <= 0.0:
        if default_mass_if_zero is None:
            return False
        mass = default_mass_if_zero

    try:
        result = compute_link_inertial(link_obj, mass, depsgraph=depsgraph)
        if result is None:
            return False

        origin, tensor = result
        lf.inertia_ixx = float(tensor.ixx)
        lf.inertia_iyy = float(tensor.iyy)
        lf.inertia_izz = float(tensor.izz)
        lf.inertia_ixy = float(tensor.ixy)
        lf.inertia_ixz = float(tensor.ixz)
        lf.inertia_iyz = float(tensor.iyz)
        lf.inertia_origin_xyz = (float(origin.xyz.x), float(origin.xyz.y), float(origin.xyz.z))
        lf.inertia_origin_rpy = (float(origin.rpy.x), float(origin.rpy.y), float(origin.rpy.z))
        return True
    except Exception as e:
        logger.error("Error calculating inertia for %s: %s", link_obj.name, e, exc_info=True)
        return False
