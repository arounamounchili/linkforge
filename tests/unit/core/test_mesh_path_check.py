"""Unit tests for MeshPathCheck and XacroResolver package search path forwarding."""

from __future__ import annotations

from pathlib import Path

from linkforge.core import (
    Box,
    Collision,
    FileSystemResolver,
    Link,
    Mesh,
    Robot,
    RobotValidator,
    ValidationErrorCode,
    Vector3,
    Visual,
)
from linkforge.core.parsers.xacro_parser import XacroResolver
from linkforge.core.validation import MeshPathCheck, ValidationResult


def test_mesh_path_check_not_in_default_checks() -> None:
    """MeshPathCheck must remain opt-in so synthetic in-memory models stay valid."""
    assert MeshPathCheck not in RobotValidator.DEFAULT_CHECKS


def test_mesh_path_check_resolves_relative_and_reports_missing(tmp_path: Path) -> None:
    """Existing relative meshes pass; missing meshes emit NOT_FOUND errors."""
    existing_mesh = tmp_path / "meshes" / "base.stl"
    existing_mesh.parent.mkdir(parents=True)
    existing_mesh.write_bytes(b"solid test")

    robot = Robot(name="mesh_bot")
    robot.add_link(
        Link(
            name="base_link",
            visuals=[Visual(geometry=Mesh(resource="meshes/base.stl"))],
            collisions=[Collision(geometry=Mesh(resource="meshes/missing.stl"))],
        )
    )
    robot.add_link(
        Link(
            name="box_link",
            visuals=[Visual(geometry=Box(size=Vector3(1.0, 1.0, 1.0)))],
        )
    )

    result = ValidationResult(robot_name=robot.name)
    MeshPathCheck(base_dir=tmp_path).run(robot, result)

    assert result.error_count == 1
    issue = result.errors[0]
    assert issue.code == ValidationErrorCode.NOT_FOUND
    assert issue.affected_objects == ["base_link"]
    assert "meshes/missing.stl" in issue.message


def test_mesh_path_check_uses_additional_search_paths(tmp_path: Path) -> None:
    """MeshPathCheck resolves package:// URIs using configured FileSystemResolver."""
    pkg_dir = tmp_path / "my_robot_pkg"
    mesh_file = pkg_dir / "meshes" / "wheel.dae"
    mesh_file.parent.mkdir(parents=True)
    mesh_file.write_text("dummy", encoding="utf-8")

    robot = Robot(name="pkg_bot")
    robot.add_link(
        Link(
            name="wheel_link",
            visuals=[Visual(geometry=Mesh(resource="package://my_robot_pkg/meshes/wheel.dae"))],
        )
    )

    resolver = FileSystemResolver(additional_search_paths=[tmp_path])
    result = ValidationResult(robot_name=robot.name)
    MeshPathCheck(resource_resolver=resolver, base_dir=tmp_path).run(robot, result)

    assert result.is_valid
    assert result.error_count == 0


def test_xacro_resolver_forwards_search_paths_for_package_uri(tmp_path: Path) -> None:
    """XacroResolver resolves package:// includes using its configured search_paths."""
    pkg_dir = tmp_path / "external_pkg" / "urdf"
    pkg_dir.mkdir(parents=True)
    included = pkg_dir / "common.xacro"
    included.write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="inc">'
        '  <link name="included_link"/>'
        "</robot>",
        encoding="utf-8",
    )

    root_dir = tmp_path / "other_workspace"
    root_dir.mkdir()
    main_xacro = root_dir / "robot.xacro"
    main_xacro.write_text(
        '<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="main">'
        '  <xacro:include filename="package://external_pkg/urdf/common.xacro"/>'
        "</robot>",
        encoding="utf-8",
    )

    resolver = XacroResolver(search_paths=[tmp_path], start_dir=root_dir)
    resolved_xml = resolver.resolve_file(main_xacro)
    assert "included_link" in resolved_xml
