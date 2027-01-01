"""MJCF (MuJoCo XML) generation from LinkForge robot models.

Compiles the platform-independent LinkForge Intermediate Representation (IR)
into MuJoCo XML (MJCF), preserving rigid-body inertia tensors, kinematic tree
topology, joint limits and dynamics, mimic equality constraints, actuators,
sensors, collision exclusions, and named keyframes.
"""

from __future__ import annotations

__all__ = ["MJCFGenerator"]

import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from .._utils.math_utils import (
    format_float,
    orthonormal_basis_from_normal,
    rotate_inertia_tensor,
    rpy_to_quaternion,
    rpy_to_rotation_matrix,
)
from .._utils.path_utils import get_export_path, normalize_uri_to_path
from .._utils.string_utils import sanitize_name
from .._utils.xml_utils import create_xml_element, serialize_xml
from ..constants import (
    COMMENT_ACTUATORS,
    COMMENT_ASSETS,
    COMMENT_CONTACT,
    COMMENT_DEFAULTS,
    COMMENT_EQUALITY,
    COMMENT_KEYFRAMES,
    COMMENT_SENSORS,
    COMMENT_TENDONS,
    COMMENT_WORLDBODY,
    DEFAULT_FRICTION_MU,
    EPSILON,
    HW_IF_EFFORT,
    HW_IF_POSITION,
    HW_IF_VELOCITY,
    MJCF_DEFAULT_COLLISION_CLASS,
    MJCF_DEFAULT_POSITION_KP,
    MJCF_DEFAULT_VELOCITY_KV,
    MJCF_DEFAULT_VISUAL_CLASS,
    SRDF_VJOIN_FLOATING,
    SRDF_VJOIN_PLANAR,
)
from ..exceptions import RobotGeneratorError, RobotValidationError
from ..logging_config import get_logger
from ..models.geometry import Box, Cylinder, Geometry, Mesh, Sphere, Transform
from ..models.joint import Joint, JointType
from ..models.link import Collision, Inertial, Link, Visual
from ..models.material import Material
from ..models.robot import Robot
from ..models.sensor import Sensor, SensorType
from ..models.transmission import Transmission, TransmissionType
from ..validation import RobotValidator
from .xml_base import RobotXMLGenerator

logger = get_logger(__name__)


def _normalize_interface(interface: str) -> str:
    """Normalize ROS 2 / ROS 1 hardware interface names to short form."""
    if "/" in interface:
        interface = interface.split("/")[-1]
    lower = interface.lower()
    if "position" in lower:
        return HW_IF_POSITION
    if "velocity" in lower:
        return HW_IF_VELOCITY
    if "effort" in lower:
        return HW_IF_EFFORT
    return lower


class MJCFGenerator(RobotXMLGenerator):
    """MuJoCo XML (MJCF) compiler for LinkForge robot models."""

    def __init__(
        self,
        pretty_print: bool = True,
        output_path: Path | None = None,
        include_actuators: bool = True,
        include_sensors: bool = True,
        floating_base: bool = False,
        meshdir: str | None = None,
    ) -> None:
        """Initialize the MJCF generator.

        Args:
            pretty_print: Format XML with readable indentation (default: True).
            output_path: Destination MJCF path used for computing relative asset paths.
            include_actuators: Emit ``<actuator>`` elements from transmissions and ros2_control.
            include_sensors: Emit ``<camera>``, ``<site>``, and ``<sensor>`` elements.
            floating_base: Add a ``<freejoint>`` to the root body even without a floating
                virtual joint in SRDF.
            meshdir: Optional MuJoCo ``<compiler meshdir="..."/>`` attribute.
        """
        super().__init__(pretty_print=pretty_print, output_path=output_path)
        self.include_actuators = include_actuators
        self.include_sensors = include_sensors
        self.floating_base = floating_base
        self.meshdir = meshdir

    def generate(self, robot: Robot, validate: bool = True, **kwargs: Any) -> str:
        """Generate an MJCF XML string from a Robot model.

        Args:
            robot: Robot model (LinkForge IR).
            validate: Validate robot topology and physics before compilation (default: True).
            **kwargs: Optional ``version`` string for the XML header comment.

        Returns:
            Formatted MJCF XML string.

        Raises:
            RobotGeneratorError: If validation fails or kinematic tree has no unique root.
        """
        version = kwargs.get("version")
        unused_keys = [k for k in kwargs if k != "version"]
        if unused_keys:
            logger.debug(f"MJCFGenerator: unused generation options: {unused_keys}")

        root = self.generate_mjcf_element(robot, validate=validate)
        return serialize_xml(root, pretty_print=self.pretty_print, version=version)

    def generate_mjcf_element(self, robot: Robot, validate: bool = True) -> ET.Element:
        """Compile a Robot model into an MJCF ``<mujoco>`` Element tree.

        Args:
            robot: Robot model (LinkForge IR).
            validate: Run full RobotValidator checks prior to generation (default: True).

        Returns:
            Root ``<mujoco>`` XML element.

        Raises:
            RobotGeneratorError: If validation or root resolution fails.
        """
        if validate:
            result = RobotValidator().validate(robot)
            if not result.is_valid:
                error_msgs = [str(issue) for issue in result.errors]
                raise RobotGeneratorError("Robot validation failed:\n" + "\n".join(error_msgs))

        try:
            root_link = robot.get_root_link()
        except RobotValidationError as exc:
            msg = f"Cannot determine kinematic tree root: {exc}"
            raise RobotGeneratorError(msg) from exc

        root = ET.Element("mujoco", model=robot.name)

        # Compiler directives: radians everywhere (except camera fovy which MuJoCo always reads in deg)
        create_xml_element(
            root,
            "compiler",
            angle="radian",
            autolimits="true",
            meshdir=self.meshdir,
        )

        # Defaults for clean visual vs collision separation
        has_visuals = any(link.visuals for link in robot.links)
        has_collisions = any(link.collisions for link in robot.links)
        if has_visuals or has_collisions:
            root.append(ET.Comment(COMMENT_DEFAULTS))
            self._add_defaults_section(root, has_visuals=has_visuals, has_collisions=has_collisions)

        # Collect assets (textures, materials, meshes) deterministically
        global_materials = self._collect_materials(robot)
        mesh_assets = self._collect_mesh_assets(robot)
        if global_materials or mesh_assets:
            root.append(ET.Comment(COMMENT_ASSETS))
            self._add_asset_section(root, global_materials, mesh_assets)

        # Index sensors by link for site/camera placement inside bodies
        sensors_by_link: dict[str, list[Sensor]] = {}
        if self.include_sensors:
            for sensor in sorted(robot.sensors, key=lambda s: s.name):
                sensors_by_link.setdefault(sensor.link_name, []).append(sensor)

        # Build nested kinematic tree in <worldbody> while recording exact qpos ordering
        root.append(ET.Comment(COMMENT_WORLDBODY))
        worldbody = ET.SubElement(root, "worldbody")
        used_geom_names: set[str] = set()
        used_site_names: set[str] = set()
        sensor_sites: dict[str, str] = {}
        qpos_entries: list[tuple[str, int]] = []

        self._build_body_recursive(
            parent_elem=worldbody,
            robot=robot,
            link=root_link,
            parent_joint=None,
            global_materials=global_materials,
            mesh_assets=mesh_assets,
            sensors_by_link=sensors_by_link,
            used_geom_names=used_geom_names,
            used_site_names=used_site_names,
            sensor_sites=sensor_sites,
            qpos_entries=qpos_entries,
        )

        # Contact exclusions from SRDF disabled_collisions
        if robot.semantic.disabled_collisions:
            self._add_contact_section(root, robot)

        # Mimic joint equality constraints
        mimic_joints = sorted(
            (j for j in robot.joints if j.mimic is not None and j.type != JointType.FIXED),
            key=lambda j: j.name,
        )
        if mimic_joints:
            self._add_equality_section(root, mimic_joints)

        # Tendons and actuators from transmissions & ros2_control
        if self.include_actuators:
            self._add_tendons_and_actuators(root, robot)

        # Sensors referencing body sites
        if self.include_sensors and sensor_sites:
            self._add_sensors_section(root, robot, sensor_sites)

        # Keyframes from SRDF group_states
        if robot.semantic.group_states and qpos_entries:
            self._add_keyframes_section(root, robot, qpos_entries)

        return root

    def _add_defaults_section(
        self, parent: ET.Element, *, has_visuals: bool, has_collisions: bool
    ) -> None:
        """Emit standard MuJoCo visual/collision default classes."""
        defaults = ET.SubElement(parent, "default")
        if has_visuals:
            vis_default = ET.SubElement(defaults, "default", {"class": MJCF_DEFAULT_VISUAL_CLASS})
            ET.SubElement(vis_default, "geom", contype="0", conaffinity="0", group="2")
        if has_collisions:
            col_default = ET.SubElement(
                defaults, "default", {"class": MJCF_DEFAULT_COLLISION_CLASS}
            )
            ET.SubElement(col_default, "geom", contype="1", conaffinity="1", group="3")

    def _collect_materials(self, robot: Robot) -> dict[str, Material]:
        """Collect consistent named materials across global definitions and link visuals."""
        materials_by_name: dict[str, list[Material]] = {}
        for name, mat in robot.materials.items():
            materials_by_name.setdefault(name, []).append(mat)
        for link in robot.links:
            for visual in link.visuals:
                if visual.material and visual.material.name:
                    materials_by_name.setdefault(visual.material.name, []).append(visual.material)

        consistent: dict[str, Material] = {}
        for mat_name, mat_list in materials_by_name.items():
            first = mat_list[0]
            if all(m.color == first.color and m.texture == first.texture for m in mat_list):
                consistent[mat_name] = first
        return consistent

    def _resolve_mjcf_resource_path(self, resource: str) -> str:
        """Format a resource path for MJCF asset ``file`` attributes."""
        output_dir = self.output_path.parent if self.output_path else None
        export_path = get_export_path(resource, relative_to=output_dir)
        if export_path.startswith("file://"):
            return str(normalize_uri_to_path(export_path))
        return export_path

    def _collect_mesh_assets(
        self, robot: Robot
    ) -> dict[tuple[str, tuple[float, float, float]], str]:
        """Deduplicate all mesh geometries into deterministic MJCF asset names."""
        mesh_keys: list[tuple[str, tuple[float, float, float]]] = []
        seen: set[tuple[str, tuple[float, float, float]]] = set()

        for link in sorted(robot.links, key=lambda lnk: lnk.name):
            geoms: list[Geometry] = [v.geometry for v in link.visuals] + [
                c.geometry for c in link.collisions
            ]
            for geom in geoms:
                if isinstance(geom, Mesh):
                    file_path = self._resolve_mjcf_resource_path(geom.resource)
                    scale = (geom.scale.x, geom.scale.y, geom.scale.z)
                    key = (file_path, scale)
                    if key not in seen:
                        seen.add(key)
                        mesh_keys.append(key)

        assets: dict[tuple[str, tuple[float, float, float]], str] = {}
        used_names: set[str] = set()
        for file_path, scale in sorted(mesh_keys):
            base = sanitize_name(Path(file_path).stem) or "mesh"
            candidate = base
            idx = 1
            while candidate in used_names:
                candidate = f"{base}_{idx}"
                idx += 1
            used_names.add(candidate)
            assets[(file_path, scale)] = candidate

        return assets

    def _add_asset_section(
        self,
        parent: ET.Element,
        materials: dict[str, Material],
        mesh_assets: dict[tuple[str, tuple[float, float, float]], str],
    ) -> None:
        """Emit ``<asset>`` entries for textures, materials, and meshes."""
        asset_elem = ET.SubElement(parent, "asset")

        # Textures and materials
        for mat_name in sorted(materials.keys()):
            mat = materials[mat_name]
            tex_name: str | None = None
            if mat.texture:
                tex_name = f"{mat_name}_tex"
                tex_file = self._resolve_mjcf_resource_path(mat.texture)
                ET.SubElement(asset_elem, "texture", type="2d", name=tex_name, file=tex_file)

            rgba_str: str | None = None
            if mat.color:
                rgba_str = (
                    f"{format_float(mat.color.r)} {format_float(mat.color.g)} "
                    f"{format_float(mat.color.b)} {format_float(mat.color.a)}"
                )
            create_xml_element(
                asset_elem, "material", name=mat_name, texture=tex_name, rgba=rgba_str
            )

        # Meshes
        for (file_path, scale), asset_name in sorted(mesh_assets.items(), key=lambda kv: kv[1]):
            scale_str = (
                self._format_vector(scale[0], scale[1], scale[2])
                if scale != (1.0, 1.0, 1.0)
                else None
            )
            create_xml_element(asset_elem, "mesh", name=asset_name, file=file_path, scale=scale_str)

    def _set_pose_attributes(self, elem: ET.Element, transform: Transform) -> None:
        """Attach ``pos`` and canonical ``quat`` attributes to an MJCF element when non-identity."""
        xyz = transform.xyz
        rpy = transform.rpy
        if abs(xyz.x) > EPSILON or abs(xyz.y) > EPSILON or abs(xyz.z) > EPSILON:
            elem.set("pos", self._format_vector(xyz.x, xyz.y, xyz.z))
        if abs(rpy.x) > EPSILON or abs(rpy.y) > EPSILON or abs(rpy.z) > EPSILON:
            w, x, y, z = rpy_to_quaternion(rpy.x, rpy.y, rpy.z)
            elem.set(
                "quat",
                f"{format_float(w)} {format_float(x)} {format_float(y)} {format_float(z)}",
            )

    def _build_body_recursive(
        self,
        parent_elem: ET.Element,
        robot: Robot,
        link: Link,
        parent_joint: Joint | None,
        global_materials: dict[str, Material],
        mesh_assets: dict[tuple[str, tuple[float, float, float]], str],
        sensors_by_link: dict[str, list[Sensor]],
        used_geom_names: set[str],
        used_site_names: set[str],
        sensor_sites: dict[str, str],
        qpos_entries: list[tuple[str, int]],
    ) -> None:
        """Recursively construct nested ``<body>`` elements from the kinematic tree."""
        body_elem = ET.SubElement(parent_elem, "body", name=link.name)
        if parent_joint is not None:
            self._set_pose_attributes(body_elem, parent_joint.origin)

        # Inertial properties
        if link.inertial is not None and link.inertial.mass > 0.0:
            self._add_mjcf_inertial(body_elem, link.inertial)

        # Joint(s) on this body
        if parent_joint is None:
            self._add_root_virtual_joint(body_elem, robot, link, qpos_entries)
        else:
            self._add_mjcf_joint(body_elem, parent_joint, qpos_entries)

        # Visual geoms
        for visual in link.visuals:
            self._add_mjcf_visual_geom(
                body_elem, visual, global_materials, mesh_assets, used_geom_names
            )

        # Collision geoms
        for collision in link.collisions:
            self._add_mjcf_collision_geom(body_elem, collision, link, mesh_assets, used_geom_names)

        # Cameras and sensor sites attached to this link
        for sensor in sensors_by_link.get(link.name, ()):
            self._add_mjcf_sensor_attachment(body_elem, sensor, used_site_names, sensor_sites)

        # Recurse into child links in deterministic joint-name order
        for child_joint in sorted(robot.get_child_joints(link.name), key=lambda j: j.name):
            child_link = robot.get_link(child_joint.child)
            if child_link is not None:
                self._build_body_recursive(
                    parent_elem=body_elem,
                    robot=robot,
                    link=child_link,
                    parent_joint=child_joint,
                    global_materials=global_materials,
                    mesh_assets=mesh_assets,
                    sensors_by_link=sensors_by_link,
                    used_geom_names=used_geom_names,
                    used_site_names=used_site_names,
                    sensor_sites=sensor_sites,
                    qpos_entries=qpos_entries,
                )

    def _add_root_virtual_joint(
        self,
        body_elem: ET.Element,
        robot: Robot,
        root_link: Link,
        qpos_entries: list[tuple[str, int]],
    ) -> None:
        """Emit root ``<freejoint>`` or planar joints if configured via SRDF or ``floating_base``."""
        root_vjoints = [
            vj for vj in robot.semantic.virtual_joints if vj.child_link == root_link.name
        ]
        if root_vjoints:
            vj = root_vjoints[0]
            if vj.type == SRDF_VJOIN_FLOATING:
                ET.SubElement(body_elem, "freejoint", name=vj.name)
                qpos_entries.append((vj.name, 7))
                return
            if vj.type == SRDF_VJOIN_PLANAR:
                for suffix, jtype, axis in (
                    ("_x", "slide", "1 0 0"),
                    ("_y", "slide", "0 1 0"),
                    ("_yaw", "hinge", "0 0 1"),
                ):
                    jname = f"{vj.name}{suffix}"
                    ET.SubElement(body_elem, "joint", name=jname, type=jtype, axis=axis)
                    qpos_entries.append((jname, 1))
                return

        if self.floating_base:
            fj_name = f"{root_link.name}_freejoint"
            ET.SubElement(body_elem, "freejoint", name=fj_name)
            qpos_entries.append((fj_name, 7))

    def _add_mjcf_inertial(self, body_elem: ET.Element, inertial: Inertial) -> None:
        """Add ``<inertial>`` using ``diaginertia`` or body-frame ``fullinertia``."""
        xyz = inertial.origin.xyz
        rpy = inertial.origin.rpy
        inertia = inertial.inertia

        attrib: dict[str, str] = {
            "pos": self._format_vector(xyz.x, xyz.y, xyz.z),
            "mass": format_float(inertial.mass),
        }

        has_off_diag = (
            abs(inertia.ixy) > EPSILON or abs(inertia.ixz) > EPSILON or abs(inertia.iyz) > EPSILON
        )
        has_rot = abs(rpy.x) > EPSILON or abs(rpy.y) > EPSILON or abs(rpy.z) > EPSILON

        if not has_off_diag:
            if has_rot:
                w, x, y, z = rpy_to_quaternion(rpy.x, rpy.y, rpy.z)
                attrib["quat"] = (
                    f"{format_float(w)} {format_float(x)} {format_float(y)} {format_float(z)}"
                )
            attrib["diaginertia"] = self._format_vector(inertia.ixx, inertia.iyy, inertia.izz)
        else:
            # MuJoCo forbids combining `quat` with `fullinertia`; rotate I into body frame if needed
            if has_rot:
                rot = rpy_to_rotation_matrix(rpy.x, rpy.y, rpy.z)
                ixx, iyy, izz, ixy, ixz, iyz = rotate_inertia_tensor(
                    inertia.ixx,
                    inertia.iyy,
                    inertia.izz,
                    inertia.ixy,
                    inertia.ixz,
                    inertia.iyz,
                    rot,
                )
            else:
                ixx, iyy, izz = inertia.ixx, inertia.iyy, inertia.izz
                ixy, ixz, iyz = inertia.ixy, inertia.ixz, inertia.iyz

            attrib["fullinertia"] = (
                f"{format_float(ixx)} {format_float(iyy)} {format_float(izz)} "
                f"{format_float(ixy)} {format_float(ixz)} {format_float(iyz)}"
            )

        ET.SubElement(body_elem, "inertial", attrib)

    def _add_mjcf_joint(
        self,
        body_elem: ET.Element,
        joint: Joint,
        qpos_entries: list[tuple[str, int]],
    ) -> None:
        """Emit MuJoCo joint element(s) for a LinkForge Joint."""
        if joint.type == JointType.FIXED:
            return

        if joint.type == JointType.FLOATING:
            ET.SubElement(body_elem, "freejoint", name=joint.name)
            qpos_entries.append((joint.name, 7))
            return

        if joint.type == JointType.PLANAR:
            ax = joint.axis
            nx, ny, nz = (ax.x, ax.y, ax.z) if ax is not None else (0.0, 0.0, 1.0)
            t1, t2 = orthonormal_basis_from_normal(nx, ny, nz)
            for suffix, vec in (("_x", t1), ("_y", t2)):
                jname = f"{joint.name}{suffix}"
                attrib = self._build_1dof_joint_attrib(
                    name=jname,
                    mjcf_type="slide",
                    axis_xyz=vec,
                    joint=joint,
                )
                ET.SubElement(body_elem, "joint", attrib)
                qpos_entries.append((jname, 1))
            return

        mjcf_type = "slide" if joint.type == JointType.PRISMATIC else "hinge"
        ax = joint.axis
        axis_xyz = (ax.x, ax.y, ax.z) if ax is not None else (0.0, 0.0, 1.0)
        attrib = self._build_1dof_joint_attrib(
            name=joint.name,
            mjcf_type=mjcf_type,
            axis_xyz=axis_xyz,
            joint=joint,
        )
        ET.SubElement(body_elem, "joint", attrib)
        qpos_entries.append((joint.name, 1))

    def _build_1dof_joint_attrib(
        self,
        name: str,
        mjcf_type: str,
        axis_xyz: tuple[float, float, float],
        joint: Joint,
    ) -> dict[str, str]:
        """Build XML attributes for a 1-DOF MJCF ``hinge`` or ``slide`` joint."""
        attrib: dict[str, str] = {
            "name": name,
            "type": mjcf_type,
            "axis": self._format_vector(*axis_xyz),
        }

        if joint.limits is not None:
            if joint.limits.lower is not None and joint.limits.upper is not None:
                attrib["limited"] = "true"
                attrib["range"] = (
                    f"{format_float(joint.limits.lower)} {format_float(joint.limits.upper)}"
                )
            elif joint.type == JointType.CONTINUOUS:
                attrib["limited"] = "false"

            if joint.limits.effort > 0.0:
                effort = format_float(joint.limits.effort)
                attrib["actuatorfrcrange"] = f"-{effort} {effort}"
        elif joint.type == JointType.CONTINUOUS:
            attrib["limited"] = "false"

        if joint.dynamics is not None:
            if joint.dynamics.damping > 0.0:
                attrib["damping"] = format_float(joint.dynamics.damping)
            if joint.dynamics.friction > 0.0:
                attrib["frictionloss"] = format_float(joint.dynamics.friction)

        return attrib

    def _unique_name(self, base: str, used: set[str]) -> str:
        """Return a unique name within ``used`` and register it."""
        candidate = base
        idx = 1
        while candidate in used:
            candidate = f"{base}_{idx}"
            idx += 1
        used.add(candidate)
        return candidate

    def _populate_geom_shape(
        self,
        geom_elem: ET.Element,
        geometry: Geometry,
        mesh_assets: dict[tuple[str, tuple[float, float, float]], str],
    ) -> None:
        """Populate MJCF ``type`` and ``size`` / ``mesh`` attributes (using half-extents)."""
        if isinstance(geometry, Box):
            geom_elem.set("type", "box")
            geom_elem.set(
                "size",
                self._format_vector(
                    geometry.size.x * 0.5,
                    geometry.size.y * 0.5,
                    geometry.size.z * 0.5,
                ),
            )
        elif isinstance(geometry, Cylinder):
            geom_elem.set("type", "cylinder")
            geom_elem.set(
                "size",
                f"{format_float(geometry.radius)} {format_float(geometry.length * 0.5)}",
            )
        elif isinstance(geometry, Sphere):
            geom_elem.set("type", "sphere")
            geom_elem.set("size", format_float(geometry.radius))
        elif isinstance(geometry, Mesh):
            file_path = self._resolve_mjcf_resource_path(geometry.resource)
            scale = (geometry.scale.x, geometry.scale.y, geometry.scale.z)
            asset_name = mesh_assets[(file_path, scale)]
            geom_elem.set("type", "mesh")
            geom_elem.set("mesh", asset_name)

    def _add_mjcf_visual_geom(
        self,
        body_elem: ET.Element,
        visual: Visual,
        global_materials: dict[str, Material],
        mesh_assets: dict[tuple[str, tuple[float, float, float]], str],
        used_geom_names: set[str],
    ) -> None:
        """Emit a non-colliding visual ``<geom>``."""
        geom_elem = ET.SubElement(body_elem, "geom", {"class": MJCF_DEFAULT_VISUAL_CLASS})
        if visual.name:
            geom_elem.set("name", self._unique_name(visual.name, used_geom_names))

        self._set_pose_attributes(geom_elem, visual.origin)
        self._populate_geom_shape(geom_elem, visual.geometry, mesh_assets)

        if visual.material is not None:
            mat = visual.material
            is_global = (
                bool(mat.name)
                and mat.name in global_materials
                and global_materials[mat.name] == mat
            )
            if is_global:
                geom_elem.set("material", mat.name)
            elif mat.color is not None:
                geom_elem.set(
                    "rgba",
                    f"{format_float(mat.color.r)} {format_float(mat.color.g)} "
                    f"{format_float(mat.color.b)} {format_float(mat.color.a)}",
                )

    def _add_mjcf_collision_geom(
        self,
        body_elem: ET.Element,
        collision: Collision,
        link: Link,
        mesh_assets: dict[tuple[str, tuple[float, float, float]], str],
        used_geom_names: set[str],
    ) -> None:
        """Emit a colliding ``<geom>`` with optional surface friction from LinkPhysics."""
        geom_elem = ET.SubElement(body_elem, "geom", {"class": MJCF_DEFAULT_COLLISION_CLASS})
        if collision.name:
            geom_elem.set("name", self._unique_name(collision.name, used_geom_names))

        self._set_pose_attributes(geom_elem, collision.origin)
        self._populate_geom_shape(geom_elem, collision.geometry, mesh_assets)

        if abs(link.physics.mu - DEFAULT_FRICTION_MU) > EPSILON:
            geom_elem.set("friction", f"{format_float(link.physics.mu)} 0.005 0.0001")

    def _add_mjcf_sensor_attachment(
        self,
        body_elem: ET.Element,
        sensor: Sensor,
        used_site_names: set[str],
        sensor_sites: dict[str, str],
    ) -> None:
        """Attach ``<camera>`` or ``<site>`` inside the sensor's parent ``<body>``."""
        if sensor.type in (SensorType.CAMERA, SensorType.DEPTH_CAMERA) and sensor.camera_info:
            cam_info = sensor.camera_info
            # MuJoCo camera fovy is always in degrees regardless of <compiler angle="radian"/>
            fovy_rad = 2.0 * math.atan(
                math.tan(cam_info.horizontal_fov * 0.5) * (cam_info.height / cam_info.width)
            )
            fovy_deg = math.degrees(fovy_rad)
            cam_elem = ET.SubElement(
                body_elem,
                "camera",
                name=sensor.name,
                fovy=format_float(fovy_deg),
                resolution=f"{cam_info.width} {cam_info.height}",
            )
            self._set_pose_attributes(cam_elem, sensor.origin)
            return

        site_name = self._unique_name(f"{sensor.name}_site", used_site_names)
        site_elem = ET.SubElement(body_elem, "site", name=site_name, size="0.01")
        self._set_pose_attributes(site_elem, sensor.origin)
        sensor_sites[sensor.name] = site_name

    def _add_contact_section(self, parent: ET.Element, robot: Robot) -> None:
        """Emit ``<contact><exclude>`` pairs from SRDF disabled collisions."""
        pairs = sorted(
            {
                (min(p.link1, p.link2), max(p.link1, p.link2))
                for p in robot.semantic.disabled_collisions
            }
        )
        if not pairs:
            return
        parent.append(ET.Comment(COMMENT_CONTACT))
        contact_elem = ET.SubElement(parent, "contact")
        for body1, body2 in pairs:
            ET.SubElement(contact_elem, "exclude", body1=body1, body2=body2)

    def _add_equality_section(self, parent: ET.Element, mimic_joints: list[Joint]) -> None:
        """Emit ``<equality><joint>`` constraints for mimic joints."""
        parent.append(ET.Comment(COMMENT_EQUALITY))
        eq_elem = ET.SubElement(parent, "equality")
        for joint in mimic_joints:
            assert joint.mimic is not None
            polycoef = (
                f"{format_float(joint.mimic.offset)} {format_float(joint.mimic.multiplier)} 0 0 0"
            )
            ET.SubElement(
                eq_elem,
                "joint",
                name=f"{joint.name}_mimic",
                joint1=joint.name,
                joint2=joint.mimic.joint,
                polycoef=polycoef,
            )

    def _add_tendons_and_actuators(self, parent: ET.Element, robot: Robot) -> None:
        """Emit ``<tendon>`` and ``<actuator>`` sections from transmissions and ros2_control."""
        tendon_specs: list[tuple[str, list[tuple[str, float]]]] = []
        actuator_specs: list[tuple[str, dict[str, str]]] = []
        actuated_joints: set[str] = set()
        used_actuator_names: set[str] = set()

        # 1. Explicit transmissions
        for trans in sorted(robot.transmissions, key=lambda t: t.name):
            if trans.type == TransmissionType.DIFFERENTIAL.value and len(trans.joints) == 2:
                self._collect_differential_transmission(
                    trans, robot, tendon_specs, actuator_specs, actuated_joints, used_actuator_names
                )
            else:
                self._collect_simple_transmission(
                    trans, robot, actuator_specs, actuated_joints, used_actuator_names
                )

        # 2. Fallback actuators from ros2_control command interfaces for unactuated joints
        for rc in sorted(robot.ros2_controls, key=lambda r: r.name):
            for ctrl_joint in sorted(rc.joints, key=lambda j: j.name):
                if not ctrl_joint.command_interfaces or ctrl_joint.name in actuated_joints:
                    continue
                joint = robot.get_joint(ctrl_joint.name)
                if joint is None or joint.type in (
                    JointType.FIXED,
                    JointType.FLOATING,
                    JointType.PLANAR,
                ):
                    continue
                tag, attrib = self._build_joint_actuator_spec(
                    name=self._unique_name(f"{joint.name}_actuator", used_actuator_names),
                    joint=joint,
                    interfaces=list(ctrl_joint.command_interfaces),
                    gear=1.0,
                )
                actuator_specs.append((tag, attrib))
                actuated_joints.add(joint.name)

        if tendon_specs:
            parent.append(ET.Comment(COMMENT_TENDONS))
            tendon_elem = ET.SubElement(parent, "tendon")
            for tendon_name, couplings in tendon_specs:
                fixed_elem = ET.SubElement(tendon_elem, "fixed", name=tendon_name)
                for jname, coef in couplings:
                    ET.SubElement(fixed_elem, "joint", joint=jname, coef=format_float(coef))

        if actuator_specs:
            parent.append(ET.Comment(COMMENT_ACTUATORS))
            actuator_elem = ET.SubElement(parent, "actuator")
            for tag, attrib in actuator_specs:
                ET.SubElement(actuator_elem, tag, attrib)

    def _collect_simple_transmission(
        self,
        trans: Transmission,
        robot: Robot,
        actuator_specs: list[tuple[str, dict[str, str]]],
        actuated_joints: set[str],
        used_actuator_names: set[str],
    ) -> None:
        """Convert 1-to-1 transmission pairs into MJCF joint actuators."""
        for idx, trans_joint in enumerate(trans.joints):
            joint = robot.get_joint(trans_joint.name)
            if joint is None or joint.type in (
                JointType.FIXED,
                JointType.FLOATING,
                JointType.PLANAR,
            ):
                continue

            trans_act = trans.actuators[idx] if idx < len(trans.actuators) else None
            raw_name = trans_act.name if trans_act is not None else f"{trans_joint.name}_motor"
            act_name = self._unique_name(raw_name, used_actuator_names)

            j_red = trans_joint.mechanical_reduction if trans_joint.mechanical_reduction else 1.0
            a_red = (
                trans_act.mechanical_reduction
                if trans_act is not None and trans_act.mechanical_reduction
                else 1.0
            )
            gear = j_red * a_red

            interfaces = list(trans_joint.hardware_interfaces)

            tag, attrib = self._build_joint_actuator_spec(
                name=act_name,
                joint=joint,
                interfaces=interfaces,
                gear=gear,
            )
            actuator_specs.append((tag, attrib))
            actuated_joints.add(joint.name)

    def _collect_differential_transmission(
        self,
        trans: Transmission,
        robot: Robot,
        tendon_specs: list[tuple[str, list[tuple[str, float]]]],
        actuator_specs: list[tuple[str, dict[str, str]]],
        actuated_joints: set[str],
        used_actuator_names: set[str],
    ) -> None:
        """Compile a 2-DOF differential transmission into fixed tendons and tendon actuators."""
        j1 = robot.get_joint(trans.joints[0].name)
        j2 = robot.get_joint(trans.joints[1].name)
        if j1 is None or j2 is None:
            return
        if any(j.type in (JointType.FIXED, JointType.FLOATING, JointType.PLANAR) for j in (j1, j2)):
            return

        sum_tendon = f"{trans.name}_sum"
        diff_tendon = f"{trans.name}_diff"
        tendon_specs.append((sum_tendon, [(j1.name, 0.5), (j2.name, 0.5)]))
        tendon_specs.append((diff_tendon, [(j1.name, 0.5), (j2.name, -0.5)]))

        for idx, tendon_name in enumerate((sum_tendon, diff_tendon)):
            trans_joint = trans.joints[idx]
            trans_act = trans.actuators[idx]
            act_name = self._unique_name(trans_act.name, used_actuator_names)
            j_red = trans_joint.mechanical_reduction if trans_joint.mechanical_reduction else 1.0
            a_red = trans_act.mechanical_reduction if trans_act.mechanical_reduction else 1.0
            gear = j_red * a_red

            tag = self._select_actuator_tag(list(trans_joint.hardware_interfaces))
            attrib: dict[str, str] = {"name": act_name, "tendon": tendon_name}
            if abs(gear - 1.0) > EPSILON:
                attrib["gear"] = format_float(gear)
            if tag == "position":
                attrib["kp"] = format_float(MJCF_DEFAULT_POSITION_KP)
            elif tag == "velocity":
                attrib["kv"] = format_float(MJCF_DEFAULT_VELOCITY_KV)
            actuator_specs.append((tag, attrib))

        actuated_joints.add(j1.name)
        actuated_joints.add(j2.name)

    def _select_actuator_tag(self, interfaces: list[str]) -> str:
        """Choose MJCF actuator element tag from hardware interface declarations."""
        norm = {_normalize_interface(iface) for iface in interfaces}
        if HW_IF_EFFORT in norm and HW_IF_POSITION not in norm and HW_IF_VELOCITY not in norm:
            return "motor"
        if HW_IF_POSITION in norm:
            return "position"
        if HW_IF_VELOCITY in norm:
            return "velocity"
        return "motor"

    def _build_joint_actuator_spec(
        self,
        name: str,
        joint: Joint,
        interfaces: list[str],
        gear: float,
    ) -> tuple[str, dict[str, str]]:
        """Build MJCF actuator tag and attribute dictionary for a 1-DOF joint."""
        tag = self._select_actuator_tag(interfaces)
        attrib: dict[str, str] = {"name": name, "joint": joint.name}
        if abs(gear - 1.0) > EPSILON:
            attrib["gear"] = format_float(gear)

        if tag == "position":
            kp = (
                joint.safety_controller.k_position
                if joint.safety_controller and joint.safety_controller.k_position is not None
                else MJCF_DEFAULT_POSITION_KP
            )
            attrib["kp"] = format_float(kp)
            if joint.limits:
                if joint.limits.lower is not None and joint.limits.upper is not None:
                    attrib["ctrlrange"] = (
                        f"{format_float(joint.limits.lower)} {format_float(joint.limits.upper)}"
                    )
                if joint.limits.effort > 0.0:
                    eff = format_float(joint.limits.effort)
                    attrib["forcerange"] = f"-{eff} {eff}"
        elif tag == "velocity":
            kv = (
                joint.safety_controller.k_velocity
                if joint.safety_controller and joint.safety_controller.k_velocity > 0.0
                else MJCF_DEFAULT_VELOCITY_KV
            )
            attrib["kv"] = format_float(kv)
            if joint.limits:
                if joint.limits.velocity > 0.0:
                    vel = format_float(joint.limits.velocity)
                    attrib["ctrlrange"] = f"-{vel} {vel}"
                if joint.limits.effort > 0.0:
                    eff = format_float(joint.limits.effort)
                    attrib["forcerange"] = f"-{eff} {eff}"
        else:
            # Effort / direct torque motor
            if joint.limits and joint.limits.effort > 0.0:
                eff = format_float(joint.limits.effort)
                attrib["ctrlrange"] = f"-{eff} {eff}"

        return tag, attrib

    def _add_sensors_section(
        self,
        parent: ET.Element,
        robot: Robot,
        sensor_sites: dict[str, str],
    ) -> None:
        """Emit ``<sensor>`` entries referencing body ``<site>`` elements."""
        parent.append(ET.Comment(COMMENT_SENSORS))
        sensor_root = ET.SubElement(parent, "sensor")

        for sensor in sorted(robot.sensors, key=lambda s: s.name):
            site_name = sensor_sites.get(sensor.name)
            if site_name is None:
                continue

            if sensor.type == SensorType.IMU and sensor.imu_info:
                gyro_attrib = {"name": f"{sensor.name}_gyro", "site": site_name}
                if (
                    sensor.imu_info.angular_velocity_noise
                    and sensor.imu_info.angular_velocity_noise.stddev > 0.0
                ):
                    gyro_attrib["noise"] = format_float(
                        sensor.imu_info.angular_velocity_noise.stddev
                    )
                ET.SubElement(sensor_root, "gyro", gyro_attrib)

                accel_attrib = {"name": f"{sensor.name}_accel", "site": site_name}
                if (
                    sensor.imu_info.linear_acceleration_noise
                    and sensor.imu_info.linear_acceleration_noise.stddev > 0.0
                ):
                    accel_attrib["noise"] = format_float(
                        sensor.imu_info.linear_acceleration_noise.stddev
                    )
                ET.SubElement(sensor_root, "accelerometer", accel_attrib)
                ET.SubElement(
                    sensor_root,
                    "framequat",
                    name=f"{sensor.name}_quat",
                    objtype="site",
                    objname=site_name,
                )
            elif sensor.type == SensorType.FORCE_TORQUE and sensor.force_torque_info:
                noise_str = (
                    format_float(sensor.force_torque_info.noise.stddev)
                    if sensor.force_torque_info.noise
                    and sensor.force_torque_info.noise.stddev > 0.0
                    else None
                )
                create_xml_element(
                    sensor_root,
                    "force",
                    name=f"{sensor.name}_force",
                    site=site_name,
                    noise=noise_str,
                )
                create_xml_element(
                    sensor_root,
                    "torque",
                    name=f"{sensor.name}_torque",
                    site=site_name,
                    noise=noise_str,
                )
            elif sensor.type == SensorType.CONTACT and sensor.contact_info:
                noise_str = (
                    format_float(sensor.contact_info.noise.stddev)
                    if sensor.contact_info.noise and sensor.contact_info.noise.stddev > 0.0
                    else None
                )
                create_xml_element(
                    sensor_root, "touch", name=sensor.name, site=site_name, noise=noise_str
                )
            elif sensor.type == SensorType.GPS and sensor.gps_info:
                pos_noise = (
                    format_float(sensor.gps_info.position_sensing_horizontal_noise.stddev)
                    if sensor.gps_info.position_sensing_horizontal_noise
                    and sensor.gps_info.position_sensing_horizontal_noise.stddev > 0.0
                    else None
                )
                vel_noise = (
                    format_float(sensor.gps_info.velocity_sensing_horizontal_noise.stddev)
                    if sensor.gps_info.velocity_sensing_horizontal_noise
                    and sensor.gps_info.velocity_sensing_horizontal_noise.stddev > 0.0
                    else None
                )
                create_xml_element(
                    sensor_root,
                    "framepos",
                    name=f"{sensor.name}_pos",
                    objtype="site",
                    objname=site_name,
                    noise=pos_noise,
                )
                create_xml_element(
                    sensor_root,
                    "framelinvel",
                    name=f"{sensor.name}_vel",
                    objtype="site",
                    objname=site_name,
                    noise=vel_noise,
                )
            elif sensor.type in (
                SensorType.LIDAR,
                SensorType.RAY,
                SensorType.GPU_LIDAR,
            ):
                cutoff = format_float(sensor.lidar_info.range_max) if sensor.lidar_info else None
                noise_str = (
                    format_float(sensor.lidar_info.noise.stddev)
                    if sensor.lidar_info
                    and sensor.lidar_info.noise
                    and sensor.lidar_info.noise.stddev > 0.0
                    else None
                )
                create_xml_element(
                    sensor_root,
                    "rangefinder",
                    name=sensor.name,
                    site=site_name,
                    cutoff=cutoff,
                    noise=noise_str,
                )

    def _add_keyframes_section(
        self,
        parent: ET.Element,
        robot: Robot,
        qpos_entries: list[tuple[str, int]],
    ) -> None:
        """Emit ``<keyframe><key>`` poses from SRDF ``group_states`` in exact qpos order."""
        parent.append(ET.Comment(COMMENT_KEYFRAMES))
        kf_elem = ET.SubElement(parent, "keyframe")
        used_key_names: set[str] = set()

        for state in sorted(robot.semantic.group_states, key=lambda s: (s.name, s.group)):
            qpos_vals: list[str] = []
            for jname, nq in qpos_entries:
                raw = state.joint_values.get(jname)
                if nq == 7:
                    if raw is not None and len(raw) == 7:
                        qpos_vals.extend(format_float(float(v)) for v in raw)
                    else:
                        qpos_vals.extend(["0", "0", "0", "1", "0", "0", "0"])
                else:
                    val = float(raw[0]) if raw else 0.0
                    qpos_vals.append(format_float(val))

            key_name = self._unique_name(state.name, used_key_names)
            ET.SubElement(kf_elem, "key", name=key_name, qpos=" ".join(qpos_vals))
