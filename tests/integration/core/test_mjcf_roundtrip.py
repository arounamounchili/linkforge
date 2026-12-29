"""End-to-end integration and round-trip tests for MuJoCo MJCF compilation and parsing."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from linkforge.core import (
    CollisionPair,
    GroupState,
    JointType,
    MJCFGenerator,
    MJCFParser,
    PlanningGroup,
    RobotBuilder,
    SemanticRobotDescription,
    URDFParser,
    box,
    cylinder,
    read_mjcf,
    sphere,
    validate_robot,
    write_mjcf,
)


@pytest.mark.parametrize(
    "urdf_filename",
    [
        "diff_drive_robot.urdf",
        "mobile_robot.urdf",
        "quadruped_robot.urdf",
    ],
)
def test_example_urdf_to_mjcf_roundtrip(examples_dir: Path, urdf_filename: str) -> None:
    """Every upstream example URDF survives URDF -> IR -> MJCF -> IR with physical fidelity."""
    urdf_path = examples_dir / "urdf" / urdf_filename
    assert urdf_path.exists()

    original = URDFParser().parse(urdf_path)
    mjcf_xml = MJCFGenerator().generate(original)
    reimported = MJCFParser().parse_string(mjcf_xml)

    # Validation passes on re-imported robot
    result = validate_robot(reimported)
    assert result.is_valid, f"Validation errors for {urdf_filename}: {result.errors}"

    # Structure and total mass preserved
    assert reimported.name == original.name
    assert len(reimported.links) == len(original.links)
    assert len(reimported.joints) == len(original.joints)
    assert abs(reimported.total_mass - original.total_mass) < 1e-4

    # Link names, masses, and inertia diagonals preserved
    orig_links = {lnk.name: lnk for lnk in original.links}
    for lnk in reimported.links:
        assert lnk.name in orig_links
        orig = orig_links[lnk.name]
        assert abs(lnk.mass - orig.mass) < 1e-5
        if orig.inertial is not None and lnk.inertial is not None:
            assert abs(lnk.inertial.inertia.ixx - orig.inertial.inertia.ixx) < 1e-4
            assert abs(lnk.inertial.inertia.iyy - orig.inertial.inertia.iyy) < 1e-4
            assert abs(lnk.inertial.inertia.izz - orig.inertial.inertia.izz) < 1e-4

    # Non-fixed joint names, parent/child links, types, and limits preserved
    orig_joints = {j.name: j for j in original.joints if j.type != JointType.FIXED}
    reimp_joints = {j.name: j for j in reimported.joints if j.type != JointType.FIXED}
    assert set(reimp_joints.keys()) == set(orig_joints.keys())
    for jname, orig_j in orig_joints.items():
        rt_j = reimp_joints[jname]
        assert rt_j.parent == orig_j.parent
        assert rt_j.child == orig_j.child
        assert rt_j.type == orig_j.type
        if orig_j.limits is not None and rt_j.limits is not None:
            if orig_j.limits.lower is not None and rt_j.limits.lower is not None:
                assert abs(rt_j.limits.lower - orig_j.limits.lower) < 1e-4
            if orig_j.limits.upper is not None and rt_j.limits.upper is not None:
                assert abs(rt_j.limits.upper - orig_j.limits.upper) < 1e-4


def test_robot_builder_and_io_shortcuts_mjcf_roundtrip(tmp_path: Path) -> None:
    """Test RobotBuilder.export_mjcf(), write_mjcf(), and read_mjcf() end-to-end."""
    builder = RobotBuilder("composer_arm")
    builder.link("base_link").visual(box(0.3, 0.3, 0.1)).collision(box(0.3, 0.3, 0.1)).mass(
        4.0
    ).root()
    (
        builder.link("upper_arm", parent="base_link")
        .visual(cylinder(0.04, 0.4))
        .collision(cylinder(0.04, 0.4))
        .mass(1.5)
        .revolute(
            name="shoulder_joint",
            axis=(0.0, 1.0, 0.0),
            xyz=(0.0, 0.0, 0.15),
            limits=(-math.pi / 2, math.pi / 2),
            effort=40.0,
            velocity=2.0,
        )
        .commit()
    )
    (
        builder.link("end_effector", parent="upper_arm")
        .visual(sphere(0.05))
        .mass(0.5)
        .fixed(name="ee_fixed", xyz=(0.0, 0.0, 0.4))
        .commit()
    )
    robot = builder.build()
    robot.semantic = SemanticRobotDescription(
        groups=(PlanningGroup(name="arm", joints=("shoulder_joint",)),),
        disabled_collisions=(
            CollisionPair(link1="base_link", link2="end_effector", reason="Never"),
        ),
        group_states=(
            GroupState(name="ready", group="arm", joint_values={"shoulder_joint": 0.42}),
        ),
    )

    xml_str = builder.export_mjcf(floating_base=True)
    out_file = tmp_path / "composer_arm.xml"
    write_mjcf(robot, out_file, floating_base=True)
    assert out_file.exists()

    parsed_from_str = read_mjcf(xml_str)
    parsed_from_file = read_mjcf(out_file)

    for parsed in (parsed_from_str, parsed_from_file):
        assert validate_robot(parsed).is_valid
        assert parsed.name == "composer_arm"
        assert abs(parsed.total_mass - 6.0) < 1e-5
        assert len(parsed.semantic.virtual_joints) == 1
        assert parsed.semantic.virtual_joints[0].type == "floating"
        assert len(parsed.semantic.disabled_collisions) == 1
        assert len(parsed.semantic.group_states) == 1
        assert abs(parsed.semantic.group_states[0].joint_values["shoulder_joint"][0] - 0.42) < 1e-5
