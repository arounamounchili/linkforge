"""Shared parsing, validation, and summary helpers for the LinkForge CLI.

Core Components:
    - Exit code constants: ``EXIT_OK``, ``EXIT_VALIDATION_ERROR``, ``EXIT_ERROR``.
    - ``parse_xacro_args``: Parses ``key=val`` and ROS-style ``key:=val`` mappings.
    - ``load_robot``: Loads URDF/XACRO (and optional SRDF) with package and sandbox support.
    - ``build_validator``: Builds a ``RobotValidator`` honoring ``--check``/``--skip``/``--check-meshes``.
    - ``collect_robot_summary``: Extracts structured metadata from a ``Robot`` model.
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from ..base import FileSystemResolver, IResourceResolver
from ..constants import EXT_URDF_XACRO, EXT_XACRO
from ..models.robot import Robot
from ..parsers import SRDFParser, URDFParser
from ..validation import (
    DuplicateNameCheck,
    GeometryCheck,
    HasLinksCheck,
    JointReferenceCheck,
    MassPropertiesCheck,
    MeshPathCheck,
    MimicChainCheck,
    RobotValidator,
    Ros2ControlCheck,
    SemanticCheck,
    SemanticConsistencyCheck,
    TreeStructureCheck,
    ValidationCheck,
    ValidationIssue,
)

EXIT_OK = 0
EXIT_VALIDATION_ERROR = 1
EXIT_ERROR = 2

CHECK_REGISTRY: dict[str, type[ValidationCheck]] = {
    "has_links": HasLinksCheck,
    "duplicates": DuplicateNameCheck,
    "joints": JointReferenceCheck,
    "tree": TreeStructureCheck,
    "mass": MassPropertiesCheck,
    "geometry": GeometryCheck,
    "ros2_control": Ros2ControlCheck,
    "mimic": MimicChainCheck,
    "semantic": SemanticCheck,
    "consistency": SemanticConsistencyCheck,
}


def is_xacro_file(path: Path) -> bool:
    """Return True if *path* has a XACRO extension (``.xacro`` or ``.urdf.xacro``)."""
    name = path.name.lower()
    return path.suffix.lower() == EXT_XACRO or name.endswith(EXT_URDF_XACRO)


class _CLIArgumentError(ValueError):
    """Raised when a CLI option value fails validation."""


def parse_xacro_args(items: Sequence[str] | None) -> dict[str, str]:
    """Parse CLI XACRO argument mappings in ``key=val`` or ROS-style ``key:=val`` format.

    Args:
        items: Sequence of raw argument strings.

    Returns:
        Dictionary mapping argument names to raw string values.

    Raises:
        ValueError: If an entry does not contain a non-empty key and separator.
    """
    parsed: dict[str, str] = {}
    if not items:
        return parsed

    for item in items:
        if ":=" in item:
            key, value = item.split(":=", 1)
        elif "=" in item:
            key, value = item.split("=", 1)
        else:
            msg = f"Invalid --arg '{item}': expected 'key=value' or 'key:=value'"
            raise _CLIArgumentError(msg)

        key = key.strip()
        if not key:
            msg = f"Invalid --arg '{item}': argument name cannot be empty"
            raise _CLIArgumentError(msg)
        parsed[key] = value

    return parsed


def add_common_input_args(parser: argparse.ArgumentParser) -> None:
    """Register shared input/resolution options on a subcommand parser."""
    group = parser.add_argument_group("input options")
    group.add_argument(
        "--srdf",
        type=Path,
        default=None,
        metavar="PATH",
        help="Optional SRDF file to include.",
    )
    group.add_argument(
        "--arg",
        dest="xacro_args",
        action="append",
        default=[],
        metavar="KEY=VALUE",
        help="XACRO $(arg) substitution (supports KEY=VALUE or KEY:=VALUE; repeatable).",
    )
    group.add_argument(
        "--package-path",
        dest="package_paths",
        action="append",
        type=Path,
        default=[],
        metavar="DIR",
        help="Additional directory to search for package:// URIs (repeatable).",
    )
    group.add_argument(
        "--sandbox-root",
        type=Path,
        default=None,
        metavar="DIR",
        help="Restrict file and mesh resolution to this directory.",
    )


def make_resolver(package_paths: Sequence[Path]) -> FileSystemResolver:
    """Create a ``FileSystemResolver`` configured with optional search paths."""
    paths = [p.resolve() for p in package_paths] if package_paths else None
    return FileSystemResolver(additional_search_paths=paths)


def load_robot(
    path: Path,
    *,
    srdf_path: Path | None = None,
    xacro_args: dict[str, str] | None = None,
    package_paths: Sequence[Path] = (),
    sandbox_root: Path | None = None,
) -> tuple[Robot, IResourceResolver, list[ValidationIssue]]:
    """Load a URDF or XACRO file (plus optional SRDF) into a ``Robot`` IR model.

    Args:
        path: Path to the ``.urdf`` or ``.xacro`` file.
        srdf_path: Optional path to an associated ``.srdf`` file.
        xacro_args: Optional XACRO ``$(arg)`` substitutions.
        package_paths: Extra search paths for ``package://`` URI resolution.
        sandbox_root: Optional security sandbox directory.

    Returns:
        Tuple of ``(robot, resource_resolver, parse_issues)``.
    """
    resolved_paths = [p.resolve() for p in package_paths]
    resolver = make_resolver(resolved_paths)
    resolved_sandbox = sandbox_root.resolve() if sandbox_root is not None else None

    parser = URDFParser(
        sandbox_root=resolved_sandbox,
        resource_resolver=resolver,
    )

    if is_xacro_file(path):
        kwargs: dict[str, Any] = {
            "search_paths": resolved_paths or None,
            "start_dir": path.parent,
        }
        if xacro_args:
            kwargs.update(xacro_args)
        robot = parser.parse_xacro(path, **kwargs)
    else:
        robot = parser.parse(path)

    robot.resource_resolver = resolver
    parse_issues = parser.parse_issues

    if srdf_path is not None:
        srdf_parser = SRDFParser(
            sandbox_root=resolved_sandbox,
            resource_resolver=resolver,
        )
        robot.semantic = srdf_parser.parse(srdf_path, robot=robot)

    return robot, resolver, parse_issues


def _expand_check_names(items: Sequence[str]) -> list[str]:
    """Expand repeatable and comma-separated check aliases."""
    return [part.strip() for item in items for part in item.split(",") if part.strip()]


def build_validator(
    *,
    only: Sequence[str] = (),
    skip: Sequence[str] = (),
    check_meshes: bool = False,
    resource_resolver: IResourceResolver | None = None,
    base_dir: Path | None = None,
) -> RobotValidator:
    """Build a ``RobotValidator`` filtered by CLI check names.

    Args:
        only: If non-empty, run only these check aliases (supports comma-separated values).
        skip: Check aliases to exclude from the selected checks (supports comma-separated values).
        check_meshes: If True, append the opt-in :class:`MeshPathCheck`.
        resource_resolver: Resolver passed to :class:`MeshPathCheck`.
        base_dir: Base directory for relative mesh paths in :class:`MeshPathCheck`.

    Returns:
        Configured :class:`RobotValidator`.

    Raises:
        ValueError: If an unknown check alias is supplied.
    """
    valid_names = [*CHECK_REGISTRY.keys(), "mesh_paths"]
    only_names = _expand_check_names(only)
    skip_names = _expand_check_names(skip)

    for name in (*only_names, *skip_names):
        if name not in valid_names:
            choices = ", ".join(valid_names)
            msg = f"Unknown validation check '{name}'. Valid checks: {choices}"
            raise _CLIArgumentError(msg)

    selected_names = only_names if only_names else list(CHECK_REGISTRY.keys())
    if check_meshes and "mesh_paths" not in selected_names:
        selected_names.append("mesh_paths")

    skip_set = set(skip_names)
    checks: list[ValidationCheck] = []
    for name in selected_names:
        if name in skip_set:
            continue
        if name == "mesh_paths":
            checks.append(MeshPathCheck(resource_resolver=resource_resolver, base_dir=base_dir))
        else:
            checks.append(CHECK_REGISTRY[name]())

    return RobotValidator(checks=checks)


def collect_robot_summary(robot: Robot) -> dict[str, Any]:
    """Collect a structured, JSON-serializable summary of *robot*."""
    root_name: str | None
    try:
        roots = robot.graph.get_root_links()
        root_name = roots[0] if len(roots) == 1 else (f"{len(roots)} roots" if roots else None)
    except Exception:
        root_name = None

    try:
        has_cycle = robot.has_cycle
    except Exception:
        has_cycle = False

    joint_types = Counter(joint.type.value for joint in robot.joints)
    semantic = robot.semantic

    return {
        "name": robot.name,
        "root_link": root_name,
        "has_cycle": has_cycle,
        "link_count": len(robot.links),
        "joint_count": len(robot.joints),
        "joint_types": dict(sorted(joint_types.items())),
        "degrees_of_freedom": robot.degrees_of_freedom,
        "total_mass": round(robot.total_mass, 6),
        "sensor_count": len(robot.sensors),
        "transmission_count": len(robot.transmissions),
        "ros2_control_count": len(robot.ros2_controls),
        "gazebo_element_count": len(robot.gazebo_elements),
        "semantic": {
            "group_count": len(semantic.groups),
            "group_names": [g.name for g in semantic.groups],
            "end_effector_count": len(semantic.end_effectors),
            "group_state_count": len(semantic.group_states),
            "disabled_collision_count": len(semantic.disabled_collisions),
        },
    }
