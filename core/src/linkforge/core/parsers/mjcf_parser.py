"""MJCF (MuJoCo XML) parser to import robot models into LinkForge IR.

Transforms MuJoCo XML descriptions into LinkForge ``Robot`` models with full
support for nested ``<body>`` hierarchies, ``<compiler>`` directives,
``<default>`` class inheritance, ``<asset>`` meshes/materials, ``<inertial>``
(``diaginertia`` and ``fullinertia``), all orientation conventions
(``quat``, ``euler``, ``axisangle``, ``xyaxes``, ``zaxis``), ``<equality>``
mimic constraints, ``<contact><exclude>``, ``<actuator>``, ``<sensor>``, and
``<keyframe>`` poses.
"""

from __future__ import annotations

__all__ = ["MJCFParser"]

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

from .._utils.math_utils import (
    axisangle_to_rotation_matrix,
    euler_to_rotation_matrix,
    normalize_vector,
    quaternion_to_rpy,
    rotation_matrix_to_rpy,
    xyaxes_to_rotation_matrix,
    zaxis_to_rotation_matrix,
)
from .._utils.string_utils import is_valid_name, sanitize_name
from .._utils.xml_utils import (
    parse_float,
    parse_vector3,
    strip_xml_namespace,
    validate_xml_depth,
)
from ..base import IResourceResolver
from ..constants import (
    DEFAULT_CAMERA_HEIGHT,
    DEFAULT_CAMERA_WIDTH,
    DEFAULT_JOINT_EFFORT,
    DEFAULT_ROBOT_NAME,
    EPSILON,
    HW_IF_EFFORT,
    HW_IF_POSITION,
    HW_IF_VELOCITY,
    MAX_FILE_SIZE,
    MJCF_DEFAULT_COLLISION_CLASS,
    MJCF_DEFAULT_VISUAL_CLASS,
    SRDF_REASON_NEVER,
    SRDF_VJOIN_FLOATING,
)
from ..exceptions import (
    RobotModelError,
    RobotParserError,
    RobotParserUnexpectedError,
    RobotParserXMLRootError,
)
from ..logging_config import get_logger
from ..models import (
    Box,
    CameraInfo,
    Collision,
    CollisionPair,
    Color,
    ContactInfo,
    Cylinder,
    ForceTorqueInfo,
    Geometry,
    GPSInfo,
    GroupState,
    IMUInfo,
    Inertial,
    InertiaTensor,
    Joint,
    JointDynamics,
    JointLimits,
    JointMimic,
    JointType,
    LidarInfo,
    Link,
    LinkPhysics,
    Material,
    Mesh,
    PlanningGroup,
    Robot,
    Sensor,
    SensorNoise,
    SensorType,
    Sphere,
    Transform,
    Transmission,
    TransmissionActuator,
    TransmissionJoint,
    TransmissionType,
    Vector3,
    VirtualJoint,
    Visual,
)
from ..validation import validate_mesh_path, validate_package_uri
from .xml_base import RobotXMLParser

logger = get_logger(__name__)


@dataclass
class _CompilerConfig:
    """Resolved MuJoCo ``<compiler>`` settings."""

    angle_in_degrees: bool = True  # MuJoCo XML default is degree
    eulerseq: str = "xyz"
    autolimits: bool = True
    meshdir: str = ""
    texturedir: str = ""

    def to_radians(self, value: float) -> float:
        """Convert an angle value to radians based on compiler angle setting."""
        return math.radians(value) if self.angle_in_degrees else value


@dataclass
class _DefaultClass:
    """Inherited MuJoCo ``<default>`` attributes per element tag."""

    attrs: dict[str, dict[str, str]] = field(default_factory=dict)

    def merged_with(self, tag: str, elem_attrib: dict[str, str]) -> dict[str, str]:
        """Merge inherited default attributes with explicit element attributes."""
        merged = dict(self.attrs.get(tag, {}))
        merged.update(elem_attrib)
        return merged


@dataclass
class _MeshAsset:
    """Resolved ``<asset><mesh>`` entry."""

    name: str
    resource: str
    scale: Vector3


@dataclass
class _SiteInfo:
    """Site attached to a body (used to resolve ``<sensor>`` entries)."""

    name: str
    link_name: str
    origin: Transform


class MJCFParser(RobotXMLParser[Robot]):
    """MuJoCo XML (MJCF) parser converting ``<mujoco>`` trees into LinkForge IR."""

    def __init__(
        self,
        max_file_size: int = MAX_FILE_SIZE,
        sandbox_root: Path | None = None,
        resource_resolver: IResourceResolver | None = None,
    ) -> None:
        """Initialize MJCF parser with LinkForge security guardrails."""
        super().__init__(
            max_file_size=max_file_size,
            sandbox_root=sandbox_root,
            resource_resolver=resource_resolver,
        )

    def parse(self, filepath: Path, **kwargs: Any) -> Robot:
        """Parse an MJCF XML file into a Robot model.

        Args:
            filepath: Path to the ``.xml`` MJCF file.
            **kwargs: Unused additional parser options.

        Returns:
            Parsed LinkForge ``Robot`` model.
        """
        self._validate_file(filepath)
        content = filepath.read_text(encoding="utf-8")
        return self.parse_string(content, source_directory=filepath.parent, **kwargs)

    def parse_string(
        self,
        content: str,
        source_directory: Path | None = None,
        **_kwargs: Any,
    ) -> Robot:
        """Parse an MJCF XML string into a Robot model.

        Args:
            content: Raw MJCF XML string.
            source_directory: Optional base directory for relative mesh/texture resolution.

        Returns:
            Parsed LinkForge ``Robot`` model.

        Raises:
            RobotParserXMLRootError: If XML root element is not ``<mujoco>``.
            RobotParserError: If XML is malformed or cannot be parsed.
        """
        self._validate_content(content)
        try:
            root = ET.fromstring(content)
        except ET.ParseError as exc:
            raise RobotParserUnexpectedError(source_area="MJCF XML", original_error=exc) from exc

        validate_xml_depth(root)

        root_tag = strip_xml_namespace(root.tag)
        if root_tag != "mujoco":
            raise RobotParserXMLRootError(actual_tag=root_tag, expected_tag="mujoco")

        try:
            return self._parse_mujoco_root(root, source_directory=source_directory)
        except (RobotParserError, RobotModelError):
            raise
        except Exception as exc:
            raise RobotParserUnexpectedError("MJCFParser", exc) from exc

    def _safe_name(self, raw: str | None, fallback: str) -> str:
        """Return a valid LinkForge identifier from a raw MJCF name."""
        if not raw:
            return fallback
        if is_valid_name(raw):
            return raw
        sanitized = sanitize_name(raw)
        return sanitized if sanitized and is_valid_name(sanitized) else fallback

    def _unique_name(self, base: str, used: set[str]) -> str:
        """Ensure uniqueness of an identifier within ``used``."""
        candidate = base
        idx = 1
        while candidate in used:
            candidate = f"{base}_{idx}"
            idx += 1
        used.add(candidate)
        return candidate

    def _parse_compiler(self, root: ET.Element) -> _CompilerConfig:
        """Parse ``<compiler>`` directives."""
        config = _CompilerConfig()
        compiler = root.find("{*}compiler")
        if compiler is None:
            return config

        angle = compiler.get("angle", "degree").strip().lower()
        config.angle_in_degrees = angle != "radian"

        eulerseq = compiler.get("eulerseq", "xyz").strip()
        if len(eulerseq) == 3 and all(ch.lower() in "xyz" for ch in eulerseq):
            config.eulerseq = eulerseq

        autolimits = compiler.get("autolimits")
        if autolimits is not None:
            config.autolimits = autolimits.strip().lower() != "false"

        config.meshdir = compiler.get("meshdir", "").strip()
        config.texturedir = compiler.get("texturedir", "").strip()
        return config

    def _parse_defaults(self, root: ET.Element) -> dict[str, _DefaultClass]:
        """Recursively parse ``<default>`` class inheritance trees."""
        classes: dict[str, _DefaultClass] = {"": _DefaultClass()}

        def walk_default(elem: ET.Element, parent: _DefaultClass) -> None:
            cls_name = elem.get("class", "").strip()
            inherited = {tag: dict(attrs) for tag, attrs in parent.attrs.items()}
            for child in elem:
                ctag = strip_xml_namespace(child.tag)
                if ctag == "default":
                    continue
                target = inherited.setdefault(ctag, {})
                target.update(child.attrib)

            current = _DefaultClass(attrs=inherited)
            if cls_name:
                classes[cls_name] = current
            elif not cls_name and parent is classes[""]:
                classes[""] = current

            for child in elem:
                if strip_xml_namespace(child.tag) == "default":
                    walk_default(child, current)

        for default_elem in root.findall("{*}default"):
            walk_default(default_elem, classes[""])

        return classes

    def _resolve_defaults(
        self,
        defaults: dict[str, _DefaultClass],
        class_name: str | None,
        tag: str,
        attrib: dict[str, str],
    ) -> dict[str, str]:
        """Resolve effective attributes for an element given its ``class`` or inherited class."""
        cls = defaults.get(class_name or "", defaults[""])
        return cls.merged_with(tag, attrib)

    def _parse_rgba(self, text: str | None) -> Color | None:
        """Parse a 3- or 4-component RGBA color string."""
        if not text:
            return None
        parts = text.strip().split()
        if len(parts) not in (3, 4):
            return None
        try:
            r = max(0.0, min(1.0, parse_float(parts[0], "r")))
            g = max(0.0, min(1.0, parse_float(parts[1], "g")))
            b = max(0.0, min(1.0, parse_float(parts[2], "b")))
            a = max(0.0, min(1.0, parse_float(parts[3], "a"))) if len(parts) == 4 else 1.0
            return Color(r=r, g=g, b=b, a=a)
        except (RobotModelError, ValueError):
            logger.warning(f"Invalid MJCF rgba '{text}' ignored")
            return None

    def _parse_assets(
        self,
        root: ET.Element,
        compiler: _CompilerConfig,
        defaults: dict[str, _DefaultClass],
        source_directory: Path | None,
    ) -> tuple[dict[str, Material], dict[str, _MeshAsset]]:
        """Parse ``<asset>`` textures, materials, and meshes."""
        textures: dict[str, str] = {}
        materials: dict[str, Material] = {}
        meshes: dict[str, _MeshAsset] = {}

        for asset_elem in root.findall("{*}asset"):
            for tex_elem in asset_elem.findall("{*}texture"):
                tname = tex_elem.get("name", "").strip()
                tfile = tex_elem.get("file", "").strip()
                if tname and tfile:
                    full_tex = (
                        str(Path(compiler.texturedir) / tfile) if compiler.texturedir else tfile
                    )
                    textures[tname] = full_tex

            for mat_elem in asset_elem.findall("{*}material"):
                attrs = self._resolve_defaults(
                    defaults, mat_elem.get("class"), "material", mat_elem.attrib
                )
                mname = attrs.get("name", "").strip()
                if not mname:
                    continue
                color = self._parse_rgba(attrs.get("rgba"))
                tex_ref = attrs.get("texture", "").strip()
                texture = textures.get(tex_ref) if tex_ref else None
                if color is None and texture is None:
                    color = Color.grey()
                try:
                    materials[mname] = Material(name=mname, color=color, texture=texture)
                except RobotModelError as exc:
                    logger.warning(f"Skipping invalid MJCF material '{mname}': {exc}")

            for mesh_elem in asset_elem.findall("{*}mesh"):
                attrs = self._resolve_defaults(
                    defaults, mesh_elem.get("class"), "mesh", mesh_elem.attrib
                )
                file_attr = attrs.get("file", "").strip()
                if not file_attr:
                    continue
                mesh_name = attrs.get("name", "").strip() or Path(file_attr).stem
                resource = self._validate_and_resolve_asset_path(
                    file_attr, compiler.meshdir, source_directory
                )
                scale_text = attrs.get("scale", "1 1 1")
                try:
                    scale = parse_vector3(scale_text)
                except RobotModelError:
                    scale = Vector3(1.0, 1.0, 1.0)
                meshes[mesh_name] = _MeshAsset(name=mesh_name, resource=resource, scale=scale)

        return materials, meshes

    def _validate_and_resolve_asset_path(
        self, file_attr: str, asset_dir: str, source_directory: Path | None
    ) -> str:
        """Apply LinkForge mesh-path security validation to MJCF asset file references."""
        if file_attr.startswith("package://"):
            validate_package_uri(file_attr)
            return file_attr

        rel_path = (
            Path(asset_dir) / file_attr
            if asset_dir and not Path(file_attr).is_absolute()
            else Path(file_attr)
        )
        if source_directory is not None:
            validate_mesh_path(
                rel_path,
                source_directory,
                sandbox_root=self.sandbox_root,
                allow_absolute=rel_path.is_absolute(),
            )
        return str(rel_path)

    def _parse_pose(self, attrs: dict[str, str], compiler: _CompilerConfig) -> Transform:
        """Parse MuJoCo position and orientation attributes into a LinkForge Transform."""
        pos_text = attrs.get("pos")
        xyz = parse_vector3(pos_text) if pos_text else Vector3(0.0, 0.0, 0.0)

        rpy = Vector3(0.0, 0.0, 0.0)
        if "quat" in attrs:
            parts = attrs["quat"].strip().split()
            if len(parts) == 4:
                w = parse_float(parts[0], "quat.w")
                x = parse_float(parts[1], "quat.x")
                y = parse_float(parts[2], "quat.y")
                z = parse_float(parts[3], "quat.z")
                rpy = Vector3(*quaternion_to_rpy(w, x, y, z))
        elif "euler" in attrs:
            e = parse_vector3(attrs["euler"])
            rot = euler_to_rotation_matrix(
                compiler.to_radians(e.x),
                compiler.to_radians(e.y),
                compiler.to_radians(e.z),
                seq=compiler.eulerseq,
            )
            rpy = Vector3(*rotation_matrix_to_rpy(rot))
        elif "axisangle" in attrs:
            parts = attrs["axisangle"].strip().split()
            if len(parts) == 4:
                ax = parse_float(parts[0], "axisangle.x")
                ay = parse_float(parts[1], "axisangle.y")
                az = parse_float(parts[2], "axisangle.z")
                ang = compiler.to_radians(parse_float(parts[3], "axisangle.angle"))
                rpy = Vector3(
                    *rotation_matrix_to_rpy(axisangle_to_rotation_matrix(ax, ay, az, ang))
                )
        elif "xyaxes" in attrs:
            parts = attrs["xyaxes"].strip().split()
            if len(parts) == 6:
                vals = [parse_float(p, f"xyaxes[{i}]") for i, p in enumerate(parts)]
                rot = xyaxes_to_rotation_matrix(
                    vals[0], vals[1], vals[2], vals[3], vals[4], vals[5]
                )
                rpy = Vector3(*rotation_matrix_to_rpy(rot))
        elif "zaxis" in attrs:
            zv = parse_vector3(attrs["zaxis"])
            rpy = Vector3(*rotation_matrix_to_rpy(zaxis_to_rotation_matrix(zv.x, zv.y, zv.z)))

        return Transform(xyz=xyz, rpy=rpy)

    def _parse_inertial(
        self, inertial_elem: ET.Element | None, compiler: _CompilerConfig
    ) -> Inertial | None:
        """Parse an MJCF ``<inertial>`` element (``diaginertia`` or ``fullinertia``)."""
        if inertial_elem is None:
            return None

        origin = self._parse_pose(inertial_elem.attrib, compiler)
        mass = parse_float(inertial_elem.get("mass"), "inertial.mass", default=0.0)

        inertia = InertiaTensor.stability_floor()
        if "fullinertia" in inertial_elem.attrib:
            parts = inertial_elem.attrib["fullinertia"].strip().split()
            if len(parts) == 6:
                vals = [parse_float(p, f"fullinertia[{i}]") for i, p in enumerate(parts)]
                try:
                    inertia = InertiaTensor(
                        ixx=vals[0],
                        iyy=vals[1],
                        izz=vals[2],
                        ixy=vals[3],
                        ixz=vals[4],
                        iyz=vals[5],
                    )
                except RobotModelError as exc:
                    logger.warning(f"Unphysical fullinertia replaced with stability floor: {exc}")
        elif "diaginertia" in inertial_elem.attrib:
            diag = parse_vector3(inertial_elem.attrib["diaginertia"])
            try:
                inertia = InertiaTensor(ixx=diag.x, iyy=diag.y, izz=diag.z)
            except RobotModelError as exc:
                logger.warning(f"Unphysical diaginertia replaced with stability floor: {exc}")

        return Inertial(mass=max(0.0, mass), origin=origin, inertia=inertia)

    def _parse_geom(
        self,
        geom_elem: ET.Element,
        childclass: str | None,
        compiler: _CompilerConfig,
        defaults: dict[str, _DefaultClass],
        materials: dict[str, Material],
        meshes: dict[str, _MeshAsset],
    ) -> tuple[Visual | None, Collision | None, float | None] | None:
        """Parse an MJCF ``<geom>`` into Visual and/or Collision objects.

        Follows MuJoCo conventions:
        - ``class="visual"`` or ``contype="0" conaffinity="0"`` -> Visual only.
        - ``class="collision"`` or ``group >= 3`` -> Collision only.
        - Default colliding geoms in visible groups (0-2) -> Both Visual and Collision.
        """
        cls_name = geom_elem.get("class") or childclass
        attrs = self._resolve_defaults(defaults, cls_name, "geom", geom_elem.attrib)
        geom_type = attrs.get("type", "sphere").strip().lower()

        if geom_type == "plane":
            return None

        origin = self._parse_pose(attrs, compiler)
        geometry: Geometry | None = None

        # Handle two-point `fromto` shorthand for cylinder/capsule/box
        if "fromto" in attrs and geom_type in ("cylinder", "capsule", "box"):
            geometry, origin = self._parse_fromto_geom(attrs, geom_type)
        elif geom_type == "box":
            size_text = attrs.get("size", "")
            parts = size_text.strip().split()
            if len(parts) == 3:
                hx = parse_float(parts[0], "box.size.x")
                hy = parse_float(parts[1], "box.size.y")
                hz = parse_float(parts[2], "box.size.z")
                geometry = Box(size=Vector3(hx * 2.0, hy * 2.0, hz * 2.0))
        elif geom_type in ("cylinder", "capsule"):
            size_text = attrs.get("size", "")
            parts = size_text.strip().split()
            if len(parts) >= 2:
                radius = parse_float(parts[0], f"{geom_type}.radius")
                half_len = parse_float(parts[1], f"{geom_type}.half_length")
                if geom_type == "capsule":
                    logger.debug("Approximating MJCF capsule geom as Cylinder in LinkForge IR")
                geometry = Cylinder(radius=radius, length=half_len * 2.0)
        elif geom_type == "sphere":
            size_text = attrs.get("size", "")
            parts = size_text.strip().split()
            if parts:
                radius = parse_float(parts[0], "sphere.radius")
                geometry = Sphere(radius=radius)
        elif geom_type == "mesh":
            mesh_ref = attrs.get("mesh", "").strip()
            asset = meshes.get(mesh_ref)
            if asset is not None:
                geometry = Mesh(resource=asset.resource, scale=asset.scale)
            else:
                logger.warning(f"Referenced MJCF mesh asset '{mesh_ref}' not found in <asset>")

        if geometry is None:
            return None

        # Classify visual vs collision based on class, contype/conaffinity, and MuJoCo group
        contype = attrs.get("contype", "1").strip()
        conaffinity = attrs.get("conaffinity", "1").strip()
        group_val = int(parse_float(attrs.get("group"), "geom.group", default=0.0))

        is_visual_only = (cls_name == MJCF_DEFAULT_VISUAL_CLASS) or (
            contype == "0" and conaffinity == "0"
        )
        is_collision_only = (not is_visual_only) and (
            cls_name == MJCF_DEFAULT_COLLISION_CLASS or group_val >= 3
        )
        geom_name = attrs.get("name")

        visual_obj: Visual | None = None
        if is_visual_only or not is_collision_only:
            mat: Material | None = None
            mat_ref = attrs.get("material", "").strip()
            if mat_ref and mat_ref in materials:
                mat = materials[mat_ref]
            elif "rgba" in attrs:
                color = self._parse_rgba(attrs.get("rgba"))
                if color is not None:
                    mat = Material(name=geom_name or "inline_material", color=color)
            visual_obj = Visual(geometry=geometry, origin=origin, material=mat, name=geom_name)

        collision_obj: Collision | None = None
        friction_mu: float | None = None
        if not is_visual_only:
            if "friction" in attrs:
                fparts = attrs["friction"].strip().split()
                if fparts:
                    friction_mu = parse_float(fparts[0], "geom.friction")
            collision_obj = Collision(geometry=geometry, origin=origin, name=geom_name)

        return (visual_obj, collision_obj, friction_mu)

    def _parse_fromto_geom(
        self, attrs: dict[str, str], geom_type: str
    ) -> tuple[Geometry | None, Transform]:
        """Parse MuJoCo ``fromto="x1 y1 z1 x2 y2 z2"`` geometry into pose + primitive."""
        parts = attrs["fromto"].strip().split()
        if len(parts) != 6:
            return None, Transform.identity()
        vals = [parse_float(p, f"fromto[{i}]") for i, p in enumerate(parts)]
        dx, dy, dz = vals[3] - vals[0], vals[4] - vals[1], vals[5] - vals[2]
        length = math.sqrt(dx * dx + dy * dy + dz * dz)
        if length < EPSILON:
            return None, Transform.identity()

        mid = Vector3(
            (vals[0] + vals[3]) * 0.5, (vals[1] + vals[4]) * 0.5, (vals[2] + vals[5]) * 0.5
        )
        rpy = Vector3(*rotation_matrix_to_rpy(zaxis_to_rotation_matrix(dx, dy, dz)))
        origin = Transform(xyz=mid, rpy=rpy)

        size_parts = attrs.get("size", "").strip().split()
        if not size_parts:
            return None, origin
        radius = parse_float(size_parts[0], f"{geom_type}.size")
        if geom_type == "box":
            return Box(size=Vector3(radius * 2.0, radius * 2.0, length)), origin
        return Cylinder(radius=radius, length=length), origin

    def _parse_joint_element(
        self,
        joint_elem: ET.Element,
        parent_link_name: str,
        child_link_name: str,
        origin: Transform,
        childclass: str | None,
        compiler: _CompilerConfig,
        defaults: dict[str, _DefaultClass],
        used_joint_names: set[str],
    ) -> tuple[Joint, int]:
        """Parse an MJCF ``<joint>`` or ``<freejoint>`` into a LinkForge Joint and qpos count."""
        tag = strip_xml_namespace(joint_elem.tag)
        if tag == "freejoint":
            jname = self._unique_name(
                self._safe_name(joint_elem.get("name"), f"{child_link_name}_freejoint"),
                used_joint_names,
            )
            return (
                Joint(
                    name=jname,
                    type=JointType.FLOATING,
                    parent=parent_link_name,
                    child=child_link_name,
                    origin=origin,
                ),
                7,
            )

        cls_name = joint_elem.get("class") or childclass
        attrs = self._resolve_defaults(defaults, cls_name, "joint", joint_elem.attrib)
        raw_type = attrs.get("type", "hinge").strip().lower()
        jname = self._unique_name(
            self._safe_name(attrs.get("name"), f"{parent_link_name}_to_{child_link_name}"),
            used_joint_names,
        )

        if raw_type == "free":
            return (
                Joint(
                    name=jname,
                    type=JointType.FLOATING,
                    parent=parent_link_name,
                    child=child_link_name,
                    origin=origin,
                ),
                7,
            )

        axis_vec = parse_vector3(attrs.get("axis", "0 0 1"))
        nx, ny, nz = normalize_vector(axis_vec.x, axis_vec.y, axis_vec.z)
        unit_axis = Vector3(nx, ny, nz) if (nx or ny or nz) else Vector3(0.0, 0.0, 1.0)

        # Range & limits
        limited_attr = attrs.get("limited")
        range_attr = attrs.get("range")
        is_limited = (
            limited_attr.strip().lower() == "true"
            if limited_attr is not None
            else (range_attr is not None and compiler.autolimits)
        )

        effort = DEFAULT_JOINT_EFFORT
        if "actuatorfrcrange" in attrs:
            fr_parts = attrs["actuatorfrcrange"].strip().split()
            if len(fr_parts) == 2:
                effort = max(
                    abs(parse_float(fr_parts[0], "actuatorfrcrange.low")),
                    abs(parse_float(fr_parts[1], "actuatorfrcrange.high")),
                )

        lower: float | None = None
        upper: float | None = None
        if range_attr is not None:
            rparts = range_attr.strip().split()
            if len(rparts) == 2:
                lo = parse_float(rparts[0], "joint.range.lower")
                hi = parse_float(rparts[1], "joint.range.upper")
                if raw_type == "hinge":
                    lo = compiler.to_radians(lo)
                    hi = compiler.to_radians(hi)
                lower, upper = (lo, hi) if lo <= hi else (hi, lo)

        if raw_type == "slide":
            jtype = JointType.PRISMATIC
            limits: JointLimits | None = JointLimits(
                lower=lower if is_limited and lower is not None else -1.0,
                upper=upper if is_limited and upper is not None else 1.0,
                effort=effort,
            )
        else:
            if is_limited and lower is not None and upper is not None:
                jtype = JointType.REVOLUTE
                limits = JointLimits(lower=lower, upper=upper, effort=effort)
            else:
                jtype = JointType.CONTINUOUS
                limits = JointLimits(effort=effort) if "actuatorfrcrange" in attrs else None

        # Dynamics
        damping = parse_float(attrs.get("damping"), "joint.damping", default=0.0)
        friction = parse_float(attrs.get("frictionloss"), "joint.frictionloss", default=0.0)
        dynamics = (
            JointDynamics(damping=max(0.0, damping), friction=max(0.0, friction))
            if (damping > 0.0 or friction > 0.0)
            else None
        )

        return (
            Joint(
                name=jname,
                type=jtype,
                parent=parent_link_name,
                child=child_link_name,
                origin=origin,
                axis=unit_axis,
                limits=limits,
                dynamics=dynamics,
            ),
            1,
        )

    def _parse_mujoco_root(self, root: ET.Element, source_directory: Path | None) -> Robot:
        """Orchestrate full MJCF XML parsing into a LinkForge Robot."""
        robot_name = self._safe_name(root.get("model"), DEFAULT_ROBOT_NAME)
        compiler = self._parse_compiler(root)
        defaults = self._parse_defaults(root)
        materials, meshes = self._parse_assets(root, compiler, defaults, source_directory)

        worldbody = root.find("{*}worldbody")
        if worldbody is None:
            msg = "MJCF document is missing required <worldbody> element"
            raise RobotParserError(msg)

        links: list[Link] = []
        joints: list[Joint] = []
        cameras: list[Sensor] = []
        sites: dict[str, _SiteInfo] = {}
        virtual_joints: list[VirtualJoint] = []
        qpos_entries: list[tuple[str, int]] = []

        used_link_names: set[str] = set()
        used_joint_names: set[str] = set()
        used_sensor_names: set[str] = set()

        top_bodies = worldbody.findall("{*}body")
        if not top_bodies:
            # Create a single world link if worldbody has only geoms or is empty
            links.append(Link(name="world"))
        else:
            synthetic_parent: str | None = None
            if len(top_bodies) > 1:
                synthetic_parent = self._unique_name("world", used_link_names)
                links.append(Link(name=synthetic_parent))

            for body_elem in top_bodies:
                self._walk_body(
                    body_elem=body_elem,
                    parent_link_name=synthetic_parent,
                    inherited_childclass=None,
                    compiler=compiler,
                    defaults=defaults,
                    materials=materials,
                    meshes=meshes,
                    links=links,
                    joints=joints,
                    cameras=cameras,
                    sites=sites,
                    virtual_joints=virtual_joints,
                    qpos_entries=qpos_entries,
                    used_link_names=used_link_names,
                    used_joint_names=used_joint_names,
                    used_sensor_names=used_sensor_names,
                )

        # Apply mimic equality constraints before building Robot
        joints = self._apply_equality_mimics(root, joints)

        robot = Robot(
            name=robot_name,
            materials=dict(materials),
            links=links,
            joints=joints,
        )

        # Add SRDF virtual joints
        if virtual_joints:
            robot.semantic = replace(
                robot.semantic,
                virtual_joints=tuple(robot.semantic.virtual_joints) + tuple(virtual_joints),
            )

        # Contact exclusions -> SRDF disabled_collisions
        self._parse_contacts(root, robot)

        # Actuators -> Transmissions
        self._parse_actuators(root, robot, defaults)

        # Cameras + <sensor> -> Sensors
        for cam in cameras:
            if not robot.has_sensor(cam.name):
                robot.add_sensor(cam)
        self._parse_sensors(root, robot, sites, used_sensor_names)

        # Keyframes -> SRDF group_states
        self._parse_keyframes(root, robot, qpos_entries)

        return robot

    def _walk_body(
        self,
        body_elem: ET.Element,
        parent_link_name: str | None,
        inherited_childclass: str | None,
        compiler: _CompilerConfig,
        defaults: dict[str, _DefaultClass],
        materials: dict[str, Material],
        meshes: dict[str, _MeshAsset],
        links: list[Link],
        joints: list[Joint],
        cameras: list[Sensor],
        sites: dict[str, _SiteInfo],
        virtual_joints: list[VirtualJoint],
        qpos_entries: list[tuple[str, int]],
        used_link_names: set[str],
        used_joint_names: set[str],
        used_sensor_names: set[str],
    ) -> None:
        """Recursively convert an MJCF ``<body>`` subtree into LinkForge Links and Joints."""
        link_name = self._unique_name(
            self._safe_name(body_elem.get("name"), "body"), used_link_names
        )
        childclass = body_elem.get("childclass") or inherited_childclass
        body_origin = self._parse_pose(body_elem.attrib, compiler)

        # Parse inertial
        inertial = self._parse_inertial(body_elem.find("{*}inertial"), compiler)

        # Parse visuals and collisions
        visuals: list[Visual] = []
        collisions: list[Collision] = []
        friction_mu: float | None = None
        for geom_elem in body_elem.findall("{*}geom"):
            parsed = self._parse_geom(geom_elem, childclass, compiler, defaults, materials, meshes)
            if parsed is None:
                continue
            vis_obj, col_obj, mu = parsed
            if vis_obj is not None:
                visuals.append(vis_obj)
            if col_obj is not None:
                collisions.append(col_obj)
                if mu is not None and friction_mu is None:
                    friction_mu = mu

        physics = LinkPhysics(mu=friction_mu) if friction_mu is not None else LinkPhysics()
        links.append(
            Link(
                name=link_name,
                inertial=inertial,
                physics=physics,
                visuals=visuals,
                collisions=collisions,
            )
        )

        # Parse joints belonging to this body
        body_joints = [
            child for child in body_elem if strip_xml_namespace(child.tag) in ("joint", "freejoint")
        ]

        if parent_link_name is None:
            # Root body: map freejoint to SRDF floating virtual joint
            for jelem in body_joints:
                jtag = strip_xml_namespace(jelem.tag)
                jtype_attr = jelem.get("type", "hinge").strip().lower()
                if jtag == "freejoint" or jtype_attr == "free":
                    vj_name = self._safe_name(jelem.get("name"), f"{link_name}_freejoint")
                    virtual_joints.append(
                        VirtualJoint(
                            name=vj_name,
                            type=SRDF_VJOIN_FLOATING,
                            parent_frame="world",
                            child_link=link_name,
                        )
                    )
                    qpos_entries.append((vj_name, 7))
                else:
                    qpos_entries.append((self._safe_name(jelem.get("name"), "root_joint"), 1))
        elif not body_joints:
            jname = self._unique_name(f"{parent_link_name}_to_{link_name}", used_joint_names)
            joints.append(
                Joint(
                    name=jname,
                    type=JointType.FIXED,
                    parent=parent_link_name,
                    child=link_name,
                    origin=body_origin,
                )
            )
        elif len(body_joints) == 1:
            joint_obj, nq = self._parse_joint_element(
                body_joints[0],
                parent_link_name,
                link_name,
                body_origin,
                childclass,
                compiler,
                defaults,
                used_joint_names,
            )
            joints.append(joint_obj)
            qpos_entries.append((joint_obj.name, nq))
        else:
            # Multi-joint body: chain via massless intermediate links to preserve full kinematics
            prev_link = parent_link_name
            for idx, jelem in enumerate(body_joints):
                is_last = idx == len(body_joints) - 1
                next_link = (
                    link_name
                    if is_last
                    else self._unique_name(f"{link_name}_dof_{idx}", used_link_names)
                )
                if not is_last:
                    links.append(Link(name=next_link))
                seg_origin = body_origin if idx == 0 else Transform.identity()
                joint_obj, nq = self._parse_joint_element(
                    jelem,
                    prev_link,
                    next_link,
                    seg_origin,
                    childclass,
                    compiler,
                    defaults,
                    used_joint_names,
                )
                joints.append(joint_obj)
                qpos_entries.append((joint_obj.name, nq))
                prev_link = next_link

        # Cameras on this body
        for cam_elem in body_elem.findall("{*}camera"):
            attrs = self._resolve_defaults(
                defaults, cam_elem.get("class") or childclass, "camera", cam_elem.attrib
            )
            cname = self._unique_name(
                self._safe_name(attrs.get("name"), f"{link_name}_camera"), used_sensor_names
            )
            width, height = DEFAULT_CAMERA_WIDTH, DEFAULT_CAMERA_HEIGHT
            if "resolution" in attrs:
                rparts = attrs["resolution"].strip().split()
                if len(rparts) == 2:
                    width = max(1, int(round(parse_float(rparts[0], "camera.width"))))
                    height = max(1, int(round(parse_float(rparts[1], "camera.height"))))
            fovy_deg = parse_float(attrs.get("fovy"), "camera.fovy", default=45.0)
            fovy_rad = math.radians(max(1.0, min(179.0, fovy_deg)))
            hfov = 2.0 * math.atan(math.tan(fovy_rad * 0.5) * (width / height))
            hfov = max(1e-3, min(math.pi - 1e-4, hfov))
            cameras.append(
                Sensor(
                    name=cname,
                    type=SensorType.CAMERA,
                    link_name=link_name,
                    origin=self._parse_pose(attrs, compiler),
                    camera_info=CameraInfo(horizontal_fov=hfov, width=width, height=height),
                )
            )

        # Sites on this body
        for site_elem in body_elem.findall("{*}site"):
            attrs = self._resolve_defaults(
                defaults, site_elem.get("class") or childclass, "site", site_elem.attrib
            )
            sname = attrs.get("name", "").strip()
            if sname:
                sites[sname] = _SiteInfo(
                    name=sname,
                    link_name=link_name,
                    origin=self._parse_pose(attrs, compiler),
                )

        # Recurse into child bodies
        for child_body in body_elem.findall("{*}body"):
            self._walk_body(
                body_elem=child_body,
                parent_link_name=link_name,
                inherited_childclass=childclass,
                compiler=compiler,
                defaults=defaults,
                materials=materials,
                meshes=meshes,
                links=links,
                joints=joints,
                cameras=cameras,
                sites=sites,
                virtual_joints=virtual_joints,
                qpos_entries=qpos_entries,
                used_link_names=used_link_names,
                used_joint_names=used_joint_names,
                used_sensor_names=used_sensor_names,
            )

    def _apply_equality_mimics(self, root: ET.Element, joints: list[Joint]) -> list[Joint]:
        """Map ``<equality><joint>`` linear constraints back to ``JointMimic``."""
        joint_names = {j.name for j in joints}
        mimics: dict[str, JointMimic] = {}

        for eq_elem in root.findall("{*}equality"):
            for jeq in eq_elem.findall("{*}joint"):
                j1 = jeq.get("joint1", "").strip()
                j2 = jeq.get("joint2", "").strip()
                if j1 not in joint_names or j2 not in joint_names or j1 == j2:
                    continue
                offset = 0.0
                multiplier = 1.0
                poly = jeq.get("polycoef")
                if poly:
                    parts = poly.strip().split()
                    if len(parts) >= 1:
                        offset = parse_float(parts[0], "polycoef[0]", default=0.0)
                    if len(parts) >= 2:
                        multiplier = parse_float(parts[1], "polycoef[1]", default=1.0)
                mimics[j1] = JointMimic(joint=j2, multiplier=multiplier, offset=offset)

        if not mimics:
            return joints
        return [replace(j, mimic=mimics[j.name]) if j.name in mimics else j for j in joints]

    def _parse_contacts(self, root: ET.Element, robot: Robot) -> None:
        """Map ``<contact><exclude>`` pairs into SRDF ``disabled_collisions``."""
        pairs: list[CollisionPair] = []
        for contact_elem in root.findall("{*}contact"):
            for excl in contact_elem.findall("{*}exclude"):
                b1 = excl.get("body1", "").strip()
                b2 = excl.get("body2", "").strip()
                if b1 and b2 and b1 != b2 and robot.has_link(b1) and robot.has_link(b2):
                    pairs.append(CollisionPair(link1=b1, link2=b2, reason=SRDF_REASON_NEVER))
        if pairs:
            robot.semantic = replace(
                robot.semantic,
                disabled_collisions=tuple(robot.semantic.disabled_collisions) + tuple(pairs),
            )

    def _parse_actuators(
        self,
        root: ET.Element,
        robot: Robot,
        defaults: dict[str, _DefaultClass],
    ) -> None:
        """Parse ``<actuator>`` elements into LinkForge ``Transmission`` objects."""
        used_trans_names: set[str] = set()
        tag_to_interface = {
            "motor": HW_IF_EFFORT,
            "position": HW_IF_POSITION,
            "velocity": HW_IF_VELOCITY,
            "general": HW_IF_EFFORT,
        }

        for act_root in root.findall("{*}actuator"):
            for act_elem in act_root:
                tag = strip_xml_namespace(act_elem.tag)
                if tag not in tag_to_interface:
                    continue
                attrs = self._resolve_defaults(
                    defaults, act_elem.get("class"), tag, act_elem.attrib
                )
                joint_name = attrs.get("joint", "").strip()
                if not joint_name or not robot.has_joint(joint_name):
                    continue

                act_name = self._safe_name(attrs.get("name"), f"{joint_name}_motor")
                trans_name = self._unique_name(f"{act_name}_trans", used_trans_names)

                gear = 1.0
                if "gear" in attrs:
                    gparts = attrs["gear"].strip().split()
                    if gparts:
                        parsed_gear = parse_float(gparts[0], "actuator.gear", default=1.0)
                        if abs(parsed_gear) > EPSILON:
                            gear = parsed_gear

                iface = tag_to_interface[tag]
                trans = Transmission(
                    name=trans_name,
                    type=TransmissionType.SIMPLE.value,
                    joints=(
                        TransmissionJoint(
                            name=joint_name,
                            hardware_interfaces=(iface,),
                            mechanical_reduction=gear,
                        ),
                    ),
                    actuators=(
                        TransmissionActuator(
                            name=act_name,
                            hardware_interfaces=(iface,),
                            mechanical_reduction=1.0,
                        ),
                    ),
                )
                robot.add_transmission(trans)

    def _parse_sensors(
        self,
        root: ET.Element,
        robot: Robot,
        sites: dict[str, _SiteInfo],
        used_sensor_names: set[str],
    ) -> None:
        """Parse ``<sensor>`` elements back into LinkForge ``Sensor`` models."""
        imu_by_site: dict[str, tuple[str, SensorNoise | None, SensorNoise | None]] = {}
        ft_by_site: dict[str, tuple[str, SensorNoise | None]] = {}
        gps_by_site: dict[str, tuple[str, SensorNoise | None, SensorNoise | None]] = {}

        for sensor_root in root.findall("{*}sensor"):
            for elem in sensor_root:
                tag = strip_xml_namespace(elem.tag)
                site_name = elem.get("site") or (
                    elem.get("objname") if elem.get("objtype") == "site" else None
                )
                if not site_name or site_name not in sites:
                    continue

                raw_name = elem.get("name", "").strip()
                noise_val = parse_float(elem.get("noise"), "sensor.noise", default=0.0)
                noise = SensorNoise(stddev=noise_val) if noise_val > 0.0 else None

                if tag == "gyro":
                    base = raw_name.removesuffix("_gyro") or site_name.removesuffix("_site")
                    _, _, prev_acc = imu_by_site.get(site_name, (base, None, None))
                    imu_by_site[site_name] = (base, noise, prev_acc)
                elif tag == "accelerometer":
                    base = raw_name.removesuffix("_accel") or site_name.removesuffix("_site")
                    prev_name, prev_gyro, _ = imu_by_site.get(site_name, (base, None, None))
                    imu_by_site[site_name] = (prev_name, prev_gyro, noise)
                elif tag in ("force", "torque"):
                    base = raw_name.removesuffix("_force").removesuffix(
                        "_torque"
                    ) or site_name.removesuffix("_site")
                    prev_name, prev_noise = ft_by_site.get(site_name, (base, None))
                    ft_by_site[site_name] = (prev_name, noise or prev_noise)
                elif tag == "framepos":
                    base = raw_name.removesuffix("_pos") or site_name.removesuffix("_site")
                    _, _, prev_vel = gps_by_site.get(site_name, (base, None, None))
                    gps_by_site[site_name] = (base, noise, prev_vel)
                elif tag == "framelinvel":
                    base = raw_name.removesuffix("_vel") or site_name.removesuffix("_site")
                    prev_name, prev_pos, _ = gps_by_site.get(site_name, (base, None, None))
                    gps_by_site[site_name] = (prev_name, prev_pos, noise)
                elif tag == "touch":
                    site = sites[site_name]
                    sname = self._unique_name(
                        self._safe_name(raw_name, f"{site.link_name}_touch"), used_sensor_names
                    )
                    robot.add_sensor(
                        Sensor(
                            name=sname,
                            type=SensorType.CONTACT,
                            link_name=site.link_name,
                            origin=site.origin,
                            contact_info=ContactInfo(collision=site.link_name, noise=noise),
                        )
                    )
                elif tag == "rangefinder":
                    site = sites[site_name]
                    sname = self._unique_name(
                        self._safe_name(raw_name, f"{site.link_name}_lidar"), used_sensor_names
                    )
                    cutoff = parse_float(elem.get("cutoff"), "rangefinder.cutoff", default=10.0)
                    range_max = max(0.2, cutoff)
                    robot.add_sensor(
                        Sensor(
                            name=sname,
                            type=SensorType.LIDAR,
                            link_name=site.link_name,
                            origin=site.origin,
                            lidar_info=LidarInfo(range_max=range_max, noise=noise),
                        )
                    )

        for site_name, (base, gyro_noise, accel_noise) in imu_by_site.items():
            site = sites[site_name]
            sname = self._unique_name(
                self._safe_name(base, f"{site.link_name}_imu"), used_sensor_names
            )
            robot.add_sensor(
                Sensor(
                    name=sname,
                    type=SensorType.IMU,
                    link_name=site.link_name,
                    origin=site.origin,
                    imu_info=IMUInfo(
                        angular_velocity_noise=gyro_noise,
                        linear_acceleration_noise=accel_noise,
                    ),
                )
            )

        for site_name, (base, ft_noise) in ft_by_site.items():
            site = sites[site_name]
            sname = self._unique_name(
                self._safe_name(base, f"{site.link_name}_ft"), used_sensor_names
            )
            robot.add_sensor(
                Sensor(
                    name=sname,
                    type=SensorType.FORCE_TORQUE,
                    link_name=site.link_name,
                    origin=site.origin,
                    force_torque_info=ForceTorqueInfo(noise=ft_noise),
                )
            )

        for site_name, (base, pos_noise, vel_noise) in gps_by_site.items():
            site = sites[site_name]
            sname = self._unique_name(
                self._safe_name(base, f"{site.link_name}_gps"), used_sensor_names
            )
            robot.add_sensor(
                Sensor(
                    name=sname,
                    type=SensorType.GPS,
                    link_name=site.link_name,
                    origin=site.origin,
                    gps_info=GPSInfo(
                        position_sensing_horizontal_noise=pos_noise,
                        velocity_sensing_horizontal_noise=vel_noise,
                    ),
                )
            )

    def _parse_keyframes(
        self,
        root: ET.Element,
        robot: Robot,
        qpos_entries: list[tuple[str, int]],
    ) -> None:
        """Parse ``<keyframe><key>`` entries into SRDF ``group_states``."""
        expected_nq = sum(nq for _, nq in qpos_entries)
        if expected_nq == 0:
            return

        states: list[GroupState] = []
        valid_joint_names = {j.name for j in robot.joints}
        keyframe_joints: list[str] = []
        for kf_root in root.findall("{*}keyframe"):
            for key_elem in kf_root.findall("{*}key"):
                kname = key_elem.get("name", "").strip()
                qpos_text = key_elem.get("qpos", "").strip()
                if not kname or not qpos_text:
                    continue
                parts = qpos_text.split()
                if len(parts) != expected_nq:
                    logger.warning(
                        f"Skipping keyframe '{kname}': expected {expected_nq} qpos values, got {len(parts)}"
                    )
                    continue
                joint_values: dict[str, Any] = {}
                offset = 0
                for jname, nq in qpos_entries:
                    vals = tuple(
                        parse_float(parts[offset + i], f"keyframe.{kname}.qpos[{offset + i}]")
                        for i in range(nq)
                    )
                    offset += nq
                    if jname in valid_joint_names:
                        joint_values[jname] = vals
                        if jname not in keyframe_joints:
                            keyframe_joints.append(jname)
                if joint_values:
                    states.append(GroupState(name=kname, group="all", joint_values=joint_values))

        if states:
            existing_groups = list(robot.semantic.groups)
            if not any(g.name == "all" for g in existing_groups):
                existing_groups.append(PlanningGroup(name="all", joints=tuple(keyframe_joints)))
            robot.semantic = replace(
                robot.semantic,
                groups=tuple(existing_groups),
                group_states=tuple(robot.semantic.group_states) + tuple(states),
            )
