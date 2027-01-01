"""Unit tests for MuJoCo MJCF parser."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from linkforge.core import (
    Box,
    Cylinder,
    JointType,
    Mesh,
    MJCFParser,
    SensorType,
)
from linkforge.core.exceptions import (
    RobotParserError,
    RobotParserIOError,
    RobotParserXMLRootError,
    RobotSecurityError,
)


def test_parse_compiler_degrees_vs_radians_and_orientations() -> None:
    """Test default degree angle handling, custom eulerseq, and all 5 MuJoCo orientations."""
    xml = """<mujoco model="orient_bot">
  <compiler eulerseq="XYZ"/>
  <worldbody>
    <body name="base">
      <inertial pos="0 0 0" mass="2" diaginertia="0.1 0.2 0.3"/>
      <body name="b_quat" pos="1 0 0" quat="0.70710678 0 0 0.70710678">
        <joint name="j_quat" type="hinge" axis="0 0 1" range="-90 90"/>
        <geom type="box" size="0.1 0.2 0.3"/>
      </body>
      <body name="b_euler" pos="0 1 0" euler="0 0 90">
        <joint name="j_euler" type="slide" axis="1 0 0" range="-0.5 0.5"/>
        <geom type="sphere" size="0.15"/>
      </body>
      <body name="b_axisangle" pos="0 0 1" axisangle="0 0 1 90">
        <geom type="cylinder" size="0.05 0.2"/>
      </body>
      <body name="b_xyaxes" xyaxes="0 1 0 -1 0 0">
        <geom type="capsule" fromto="0 0 0 0 0 0.4" size="0.04"/>
      </body>
      <body name="b_zaxis" zaxis="1 0 0">
        <geom type="box" size="0.05 0.05 0.05"/>
      </body>
    </body>
  </worldbody>
</mujoco>"""
    robot = MJCFParser().parse_string(xml)
    assert robot.name == "orient_bot"
    assert len(robot.links) == 6

    j_quat = robot.get_joint("j_quat")
    assert j_quat is not None
    assert j_quat.type == JointType.REVOLUTE
    # Default compiler angle is degrees -> +/-90 deg == +/-pi/2 rad
    assert j_quat.limits is not None
    assert j_quat.limits.lower is not None and j_quat.limits.upper is not None
    assert abs(j_quat.limits.lower - (-math.pi / 2)) < 1e-5
    assert abs(j_quat.limits.upper - (math.pi / 2)) < 1e-5
    assert abs(j_quat.origin.rpy.z - (math.pi / 2)) < 1e-5

    # Slide range stays in meters (not converted from degrees!)
    j_euler = robot.get_joint("j_euler")
    assert j_euler is not None and j_euler.type == JointType.PRISMATIC
    assert j_euler.limits is not None and j_euler.limits.lower is not None
    assert abs(j_euler.limits.lower - (-0.5)) < 1e-6
    assert abs(j_euler.origin.rpy.z - (math.pi / 2)) < 1e-5

    # Box half-extents -> full extents
    b_quat = robot.get_link("b_quat")
    assert b_quat is not None and b_quat.visuals
    assert isinstance(b_quat.visuals[0].geometry, Box)
    assert abs(b_quat.visuals[0].geometry.size.x - 0.2) < 1e-6
    assert abs(b_quat.visuals[0].geometry.size.y - 0.4) < 1e-6
    assert abs(b_quat.visuals[0].geometry.size.z - 0.6) < 1e-6

    # Cylinder half-length -> full length
    b_aa = robot.get_link("b_axisangle")
    assert b_aa is not None and b_aa.visuals
    assert isinstance(b_aa.visuals[0].geometry, Cylinder)
    assert abs(b_aa.visuals[0].geometry.length - 0.4) < 1e-6

    # Capsule with fromto -> Cylinder centered at midpoint (0, 0, 0.2) with length 0.4
    b_xy = robot.get_link("b_xyaxes")
    assert b_xy is not None and b_xy.visuals
    assert isinstance(b_xy.visuals[0].geometry, Cylinder)
    assert abs(b_xy.visuals[0].origin.xyz.z - 0.2) < 1e-6
    assert abs(b_xy.visuals[0].geometry.length - 0.4) < 1e-6


def test_parse_defaults_inheritance_and_assets(tmp_path: Path) -> None:
    """Test nested <default> class inheritance and <asset> mesh/material/texture resolution."""
    mesh_dir = tmp_path / "meshes"
    mesh_dir.mkdir()
    mesh_file = mesh_dir / "arm.stl"
    mesh_file.write_text("solid arm\nendsolid arm\n")

    mjcf_path = tmp_path / "robot.xml"
    mjcf_path.write_text(
        """<mujoco model="defaults_bot">
  <compiler angle="radian" meshdir="meshes"/>
  <default>
    <joint damping="0.2" frictionloss="0.05"/>
    <geom friction="0.7 0.005 0.0001"/>
    <default class="visual">
      <geom contype="0" conaffinity="0"/>
    </default>
    <default class="collision">
      <geom group="3" rgba="0.5 0.5 0.5 1"/>
    </default>
    <default class="arm_joint">
      <joint damping="0.8"/>
    </default>
  </default>
  <asset>
    <texture name="tex1" type="2d" file="meshes/arm.stl"/>
    <material name="blue" rgba="0.1 0.2 0.9 1" texture="tex1"/>
    <mesh name="arm_mesh" file="arm.stl" scale="0.5 0.5 0.5"/>
  </asset>
  <worldbody>
    <body name="base">
      <inertial pos="0 0 0" mass="3" fullinertia="0.2 0.25 0.3 0.01 0.02 0.03"/>
      <geom name="v1" class="visual" type="mesh" mesh="arm_mesh" material="blue"/>
      <geom name="c1" class="collision" type="box" size="0.1 0.1 0.1"/>
      <body name="arm" pos="0 0 0.2">
        <joint name="shoulder" class="arm_joint" type="hinge" axis="0 1 0"/>
        <geom name="arm_g" type="sphere" size="0.05"/>
      </body>
    </body>
  </worldbody>
</mujoco>"""
    )

    robot = MJCFParser(sandbox_root=tmp_path).parse(mjcf_path)
    base = robot.get_link("base")
    assert base is not None
    assert base.inertial is not None
    assert abs(base.inertial.inertia.ixy - 0.01) < 1e-6
    assert abs(base.inertial.inertia.ixz - 0.02) < 1e-6
    assert abs(base.inertial.inertia.iyz - 0.03) < 1e-6

    # Visual class geom only in visuals; collision group=3 only in collisions
    assert len(base.visuals) == 1
    assert isinstance(base.visuals[0].geometry, Mesh)
    assert abs(base.visuals[0].geometry.scale.x - 0.5) < 1e-6
    assert base.visuals[0].material is not None
    assert base.visuals[0].material.name == "blue"
    assert len(base.collisions) == 1
    assert base.physics is not None and abs(base.physics.mu - 0.7) < 1e-6

    # Nested default inheritance: arm_joint overrides damping to 0.8 while inheriting frictionloss 0.05
    shoulder = robot.get_joint("shoulder")
    assert shoulder is not None and shoulder.dynamics is not None
    assert abs(shoulder.dynamics.damping - 0.8) < 1e-6
    assert abs(shoulder.dynamics.friction - 0.05) < 1e-6


def test_parse_multi_joint_body_and_multi_root_worldbody() -> None:
    """Test bodies with multiple joints (virtual links) and multiple top-level bodies (world root)."""
    xml = """<mujoco model="multi_bot">
  <compiler angle="radian"/>
  <worldbody>
    <body name="body_a" pos="0 0 1">
      <freejoint name="root_free"/>
      <geom type="sphere" size="0.1"/>
      <body name="multi_child" pos="0 0 0.5">
        <joint name="j_slide" type="slide" axis="1 0 0" range="-1 1"/>
        <joint name="j_hinge" type="hinge" axis="0 0 1" range="-2 2"/>
        <geom type="box" size="0.05 0.05 0.05"/>
      </body>
    </body>
    <body name="body_b" pos="2 0 0">
      <geom type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
</mujoco>"""
    robot = MJCFParser().parse_string(xml)
    # Two top-level bodies -> synthetic "world" root link connects both
    assert robot.get_root_link().name == "world"
    assert robot.get_link("body_a") is not None
    assert robot.get_link("body_b") is not None
    assert robot.get_joint("j_slide") is not None
    assert robot.get_joint("j_hinge") is not None
    # Virtual intermediate link connects j_slide -> j_hinge -> multi_child
    j_slide = robot.get_joint("j_slide")
    j_hinge = robot.get_joint("j_hinge")
    assert j_slide is not None and j_hinge is not None
    assert j_slide.child == j_hinge.parent
    assert j_hinge.child == "multi_child"


def test_parse_equality_contacts_actuators_sensors_keyframes() -> None:
    """Test parsing of equality mimics, contact excludes, actuators, sensors, and keyframes."""
    xml = """<mujoco model="rich_bot">
  <compiler angle="radian"/>
  <worldbody>
    <body name="base">
      <freejoint name="base_free"/>
      <inertial pos="0 0 0" mass="5" diaginertia="0.1 0.1 0.1"/>
      <camera name="cam0" pos="0.1 0 0.2" fovy="60"/>
      <site name="imu_site" pos="0 0 0.05"/>
      <site name="ft_site" pos="0.1 0 0"/>
      <site name="touch_site" pos="0 -0.1 0"/>
      <site name="gps_site" pos="0 0 0.2"/>
      <site name="lidar_site" pos="0.2 0 0.1"/>
      <body name="link1" pos="0 0 0.3">
        <joint name="j1" type="hinge" axis="0 0 1" range="-1.5 1.5"/>
        <geom type="box" size="0.05 0.05 0.1"/>
        <body name="link2" pos="0 0 0.2">
          <joint name="j2" type="hinge" axis="0 0 1" range="-1.5 1.5"/>
          <geom type="box" size="0.05 0.05 0.1"/>
        </body>
      </body>
    </body>
  </worldbody>
  <contact>
    <exclude body1="base" body2="link2"/>
  </contact>
  <equality>
    <joint joint1="j2" joint2="j1" polycoef="0.1 0.5 0 0 0"/>
  </equality>
  <actuator>
    <position name="pos_j1" joint="j1" kp="100" gear="2"/>
    <velocity name="vel_j2" joint="j2" kv="5"/>
    <motor name="mot_j1" joint="j1" gear="1.5"/>
    <general name="gen_j2" joint="j2"/>
  </actuator>
  <sensor>
    <gyro name="imu0_gyro" site="imu_site" noise="0.01"/>
    <accelerometer name="imu0_accel" site="imu_site" noise="0.02"/>
    <framequat name="imu0_quat" objtype="site" objname="imu_site"/>
    <force name="ft0_force" site="ft_site" noise="0.05"/>
    <torque name="ft0_torque" site="ft_site"/>
    <touch name="touch0" site="touch_site" noise="0.001"/>
    <framepos name="gps0_pos" objtype="site" objname="gps_site" noise="0.1"/>
    <framelinvel name="gps0_vel" objtype="site" objname="gps_site" noise="0.05"/>
    <rangefinder name="lidar0" site="lidar_site" cutoff="12" noise="0.02"/>
  </sensor>
  <keyframe>
    <key name="stand" qpos="0 0 0.5 1 0 0 0 0.4 -0.2"/>
  </keyframe>
</mujoco>"""
    robot = MJCFParser().parse_string(xml)

    # Freejoint on single top-level body -> SRDF floating virtual joint
    assert len(robot.semantic.virtual_joints) == 1
    assert robot.semantic.virtual_joints[0].type == "floating"

    # Mimic on j2
    j2 = robot.get_joint("j2")
    assert j2 is not None and j2.mimic is not None
    assert j2.mimic.joint == "j1"
    assert abs(j2.mimic.multiplier - 0.5) < 1e-6
    assert abs(j2.mimic.offset - 0.1) < 1e-6

    # Contact exclude
    assert len(robot.semantic.disabled_collisions) == 1
    assert robot.semantic.disabled_collisions[0].link1 == "base"
    assert robot.semantic.disabled_collisions[0].link2 == "link2"

    # Actuators -> Transmissions
    assert len(robot.transmissions) == 4
    iface_by_act = {
        t.actuators[0].name: t.joints[0].hardware_interfaces[0] for t in robot.transmissions
    }
    assert iface_by_act["pos_j1"] == "position"
    assert iface_by_act["vel_j2"] == "velocity"
    assert iface_by_act["mot_j1"] == "effort"
    assert iface_by_act["gen_j2"] == "effort"

    # Sensors grouped properly (camera, imu, force_torque, contact, gps, lidar)
    sensor_types = {s.type for s in robot.sensors}
    assert {
        SensorType.CAMERA,
        SensorType.IMU,
        SensorType.FORCE_TORQUE,
        SensorType.CONTACT,
        SensorType.GPS,
        SensorType.LIDAR,
    } <= sensor_types

    # Keyframe skips 7 freejoint coords and maps j1=0.4, j2=-0.2
    assert len(robot.semantic.group_states) == 1
    gs = robot.semantic.group_states[0]
    assert gs.name == "stand"
    assert abs(gs.joint_values["j1"][0] - 0.4) < 1e-6
    assert abs(gs.joint_values["j2"][0] - (-0.2)) < 1e-6


def test_parser_security_and_error_handling(tmp_path: Path) -> None:
    """Test invalid root, syntax errors, missing worldbody, file size limit, and path traversal."""
    parser = MJCFParser()

    with pytest.raises(RobotParserXMLRootError):
        parser.parse_string("<robot name='not_mjcf'/>")

    with pytest.raises(RobotParserError):
        parser.parse_string("<mujoco><broken")

    with pytest.raises(RobotParserError):
        parser.parse_string("<mujoco model='no_world'/>")

    with pytest.raises(RobotParserIOError):
        parser.parse(tmp_path / "does_not_exist.xml")

    tiny_parser = MJCFParser(max_file_size=10)
    with pytest.raises(RobotParserIOError):
        tiny_parser.parse_string("<mujoco model='too_big'><worldbody/></mujoco>")

    # Path traversal outside sandbox raises RobotSecurityError
    sandbox = tmp_path / "sandbox"
    sandbox.mkdir()
    outside_mesh = tmp_path / "secret.stl"
    outside_mesh.write_text("solid secret\nendsolid secret\n")
    xml_escape = """<mujoco model="escape">
  <asset><mesh name="bad" file="../secret.stl"/></asset>
  <worldbody><body name="b"><geom type="mesh" mesh="bad"/></body></worldbody>
</mujoco>"""
    mjcf_file = sandbox / "bad.xml"
    mjcf_file.write_text(xml_escape)
    with pytest.raises(RobotSecurityError):
        MJCFParser(sandbox_root=sandbox).parse(mjcf_file)

    # Unphysical fullinertia logs warning and falls back cleanly without crashing
    bad_inertia_xml = """<mujoco model="bad_inertia">
  <worldbody>
    <body name="b">
      <inertial pos="0 0 0" mass="1" fullinertia="1 1 1 5 5 5"/>
      <geom type="sphere" size="0.1"/>
    </body>
  </worldbody>
</mujoco>"""
    robot = parser.parse_string(bad_inertia_xml)
    b = robot.get_link("b")
    assert b is not None and b.inertial is not None
    assert b.inertial.inertia.ixy == 0.0


def test_parser_resilience_edge_cases() -> None:
    """Cover plane geoms, fromto box, malformed attrs, joint type=free, empty worldbody, bad keyframes."""
    parser = MJCFParser()

    # Empty worldbody yields a single default root link
    empty_robot = parser.parse_string("<mujoco model='empty_w'><worldbody/></mujoco>")
    assert len(empty_robot.links) == 1

    # Rich edge-case XML exercising resilient fallbacks
    xml = """<mujoco model="resilient_bot">
  <compiler angle="radian" texturedir="tex" meshdir="m"/>
  <asset>
    <texture name="t1" file="wood.png"/>
    <material name="default_grey"/>
    <material name="bad_rgba" rgba="not a color"/>
    <material name="rgb3" rgba="0.1 0.2 0.3"/>
    <material name=""/>
    <mesh name="pkg_m" file="package://demo/a.stl" scale="bad"/>
    <mesh name="no_file"/>
  </asset>
  <worldbody>
    <geom type="plane" size="5 5 0.1"/>
    <body name="base">
      <inertial pos="0 0 0" mass="1" diaginertia="0.1 0.1 0.1"/>
      <geom type="plane" size="1 1 0.1"/>
      <geom type="box" fromto="0 0 0 0 0 0.4" size="0.05"/>
      <geom type="box" fromto="0 0 0 0 0 0" size="0.05"/>
      <geom type="box" fromto="0 0 0" size="0.05"/>
      <geom type="mesh" mesh="missing_mesh"/>
      <geom type="mesh" mesh="pkg_m" material="rgb3"/>
      <geom type="capsule" size="0.05 0.2" class="visual" rgba="1 0 0"/>
      <body name="free_child" pos="0 0 0.5">
        <joint name="j_free" type="free"/>
        <geom type="sphere" size="0.05"/>
      </body>
      <body name="hinge_child" pos="0 0 1">
        <joint name="j_h" type="hinge" axis="0 0 1" limited="false"/>
        <geom type="box" size="0.05 0.05 0.05"/>
      </body>
    </body>
  </worldbody>
  <equality>
    <joint joint1="missing" joint2="j_h" polycoef="0 1"/>
  </equality>
  <actuator>
    <motor name="bad_act" joint="missing_joint"/>
    <unknown_tag joint="j_h"/>
  </actuator>
  <sensor>
    <gyro name="orphan_gyro" site="no_such_site"/>
  </sensor>
  <keyframe>
    <key name="bad_len" qpos="0.1"/>
    <key name="" qpos="0 0 0 1 0 0 0 0.2"/>
  </keyframe>
</mujoco>"""
    robot = parser.parse_string(xml)
    assert robot.get_link("base") is not None
    assert robot.get_joint("j_free") is not None
    assert robot.get_joint("j_free").type == JointType.FLOATING
    assert robot.get_joint("j_h") is not None
    assert robot.get_joint("j_h").type == JointType.CONTINUOUS
    # Invalid keyframe skipped cleanly without raising
    assert len(robot.semantic.group_states) == 0
