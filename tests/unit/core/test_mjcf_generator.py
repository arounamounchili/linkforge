"""Unit tests for MuJoCo MJCF generation."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from linkforge.core import (
    Box,
    CameraInfo,
    Collision,
    CollisionPair,
    Color,
    ContactInfo,
    Cylinder,
    ForceTorqueInfo,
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
    MJCFGenerator,
    PlanningGroup,
    Robot,
    Ros2Control,
    Ros2ControlJoint,
    SemanticRobotDescription,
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
from linkforge.core.exceptions import RobotGeneratorError


def _simple_inertial(mass: float = 1.0) -> Inertial:
    return Inertial(mass=mass, inertia=InertiaTensor(ixx=0.01, iyy=0.02, izz=0.03))


def test_minimal_robot_structure_and_compiler() -> None:
    """Test minimal single-link MJCF generation, compiler directive, and header."""
    robot = Robot(name="minimal_bot")
    robot.add_link(
        Link(
            name="base_link",
            visuals=[Visual(geometry=Box(size=Vector3(0.4, 0.2, 0.1)))],
            collisions=[Collision(geometry=Box(size=Vector3(0.4, 0.2, 0.1)))],
            inertial=_simple_inertial(2.0),
        )
    )

    xml_str = MJCFGenerator().generate(robot)
    assert "Robot: minimal_bot" in xml_str

    root = ET.fromstring(xml_str)
    assert root.tag == "mujoco"
    assert root.get("model") == "minimal_bot"

    compiler = root.find("compiler")
    assert compiler is not None
    assert compiler.get("angle") == "radian"
    assert compiler.get("autolimits") == "true"

    default_elem = root.find("default")
    assert default_elem is not None
    classes = {d.get("class"): d for d in default_elem.findall("default")}
    assert "visual" in classes and "collision" in classes
    vis_geom = classes["visual"].find("geom")
    col_geom = classes["collision"].find("geom")
    assert vis_geom is not None and vis_geom.get("contype") == "0"
    assert col_geom is not None and col_geom.get("group") == "3"

    worldbody = root.find("worldbody")
    assert worldbody is not None
    body = worldbody.find("body")
    assert body is not None and body.get("name") == "base_link"

    # Box sizes are converted to half-extents in MJCF
    geoms = body.findall("geom")
    assert len(geoms) == 2
    assert geoms[0].get("type") == "box"
    assert geoms[0].get("size") == "0.2 0.1 0.05"
    assert geoms[0].get("class") == "visual"
    assert geoms[1].get("class") == "collision"

    inertial = body.find("inertial")
    assert inertial is not None
    assert inertial.get("mass") == "2"
    assert inertial.get("diaginertia") == "0.01 0.02 0.03"


def test_geometry_types_assets_and_meshdir(tmp_path: Path) -> None:
    """Test Box, Cylinder, Sphere, Mesh deduplication, materials, textures, and meshdir."""
    mesh_file = tmp_path / "meshes" / "part.stl"
    mesh_file.parent.mkdir(parents=True)
    mesh_file.write_text("solid part\nendsolid part\n")
    tex_file = tmp_path / "textures" / "albedo.png"
    tex_file.parent.mkdir(parents=True)
    tex_file.write_bytes(b"\x89PNG")

    mat_tex = Material(name="textured", texture=str(tex_file), color=Color(0.8, 0.7, 0.6, 1.0))
    mat_inline_conflict = Material(name="shared_mat", color=Color(1.0, 0.0, 0.0, 1.0))
    mat_inline_conflict2 = Material(name="shared_mat", color=Color(0.0, 1.0, 0.0, 1.0))

    robot = Robot(name="geom_bot")
    robot.add_link(
        Link(
            name="base",
            visuals=[
                Visual(
                    name="cyl_vis",
                    geometry=Cylinder(radius=0.1, length=0.5),
                    material=mat_tex,
                ),
                Visual(
                    name="sph_vis",
                    geometry=Sphere(radius=0.25),
                    material=mat_inline_conflict,
                ),
                Visual(
                    name="mesh_vis_1",
                    geometry=Mesh(resource=str(mesh_file), scale=Vector3(1.0, 1.0, 1.0)),
                    material=mat_inline_conflict2,
                ),
                Visual(
                    name="mesh_vis_2",
                    geometry=Mesh(resource=str(mesh_file), scale=Vector3(2.0, 2.0, 2.0)),
                ),
                Visual(
                    name="mesh_vis_dup",
                    geometry=Mesh(resource=str(mesh_file), scale=Vector3(1.0, 1.0, 1.0)),
                ),
            ],
            collisions=[
                Collision(
                    name="col_box",
                    geometry=Box(size=Vector3(0.2, 0.2, 0.2)),
                )
            ],
            physics=LinkPhysics(mu=0.8, mu2=0.6),
            inertial=_simple_inertial(),
        )
    )

    out_path = tmp_path / "robot.xml"
    gen = MJCFGenerator(output_path=out_path, meshdir="meshes")
    xml_str = gen.generate(robot)
    root = ET.fromstring(xml_str)

    compiler = root.find("compiler")
    assert compiler is not None and compiler.get("meshdir") == "meshes"

    asset = root.find("asset")
    assert asset is not None
    # Deduplicated: 2 distinct (path, scale) meshes, not 3
    mesh_elems = asset.findall("mesh")
    assert len(mesh_elems) == 2
    assert any(m.get("scale") == "2 2 2" for m in mesh_elems)
    # Texture and materials
    assert len(asset.findall("texture")) == 1
    mat_elems = {m.get("name"): m for m in asset.findall("material")}
    assert "textured" in mat_elems
    assert mat_elems["textured"].get("texture") is not None

    body = root.find("worldbody/body")
    assert body is not None
    geoms = {g.get("name"): g for g in body.findall("geom")}
    # Cylinder half-length: 0.5 / 2 = 0.25
    assert geoms["cyl_vis"].get("type") == "cylinder"
    assert geoms["cyl_vis"].get("size") == "0.1 0.25"
    assert geoms["sph_vis"].get("type") == "sphere"
    assert geoms["sph_vis"].get("size") == "0.25"
    # Second conflicting same-name material falls back to inline rgba
    assert geoms["mesh_vis_1"].get("rgba") == "0 1 0 1"
    # Collision friction from LinkPhysics
    assert geoms["col_box"].get("friction") is not None
    assert geoms["col_box"].get("friction", "").startswith("0.8 ")


def test_inertial_rotated_fullinertia_never_combines_quat() -> None:
    """Off-diagonal inertia with non-identity origin.rpy rotates into body frame without quat."""
    robot = Robot(name="inertia_bot")
    # 90-degree Z rotation of inertia with off-diagonal ixy
    rot_origin = Transform(xyz=Vector3(0.1, 0.2, 0.3), rpy=Vector3(0.0, 0.0, math.pi / 2))
    robot.add_link(
        Link(
            name="base",
            inertial=Inertial(
                mass=3.0,
                origin=rot_origin,
                inertia=InertiaTensor(ixx=1.0, ixy=0.2, ixz=0.0, iyy=2.0, iyz=0.0, izz=3.0),
            ),
        )
    )
    # Also test diagonal inertia with non-identity origin.rpy (emits diaginertia + quat)
    robot.add_link(
        Link(
            name="child",
            inertial=Inertial(
                mass=1.0,
                origin=Transform(xyz=Vector3(0.0, 0.0, 0.0), rpy=Vector3(0.3, 0.0, 0.0)),
                inertia=InertiaTensor(ixx=0.5, iyy=0.6, izz=0.7),
            ),
        )
    )
    robot.add_joint(Joint(name="j1", type=JointType.FIXED, parent="base", child="child"))

    root = ET.fromstring(MJCFGenerator().generate(robot))
    base_body = root.find("worldbody/body")
    assert base_body is not None
    base_inertial = base_body.find("inertial")
    assert base_inertial is not None
    # MuJoCo forbids combining fullinertia and quat!
    assert base_inertial.get("fullinertia") is not None
    assert base_inertial.get("quat") is None
    vals = [float(v) for v in (base_inertial.get("fullinertia") or "").split()]
    # R_z(90) swaps ixx(1) and iyy(2), negates ixy(0.2 -> -0.2)
    assert abs(vals[0] - 2.0) < 1e-5
    assert abs(vals[1] - 1.0) < 1e-5
    assert abs(vals[2] - 3.0) < 1e-5
    assert abs(vals[3] - (-0.2)) < 1e-5

    child_body = base_body.find("body")
    assert child_body is not None
    child_inertial = child_body.find("inertial")
    assert child_inertial is not None
    assert child_inertial.get("diaginertia") == "0.5 0.6 0.7"
    assert child_inertial.get("quat") is not None


def test_all_joint_types_and_floating_base() -> None:
    """Test FIXED, REVOLUTE, CONTINUOUS, PRISMATIC, FLOATING, PLANAR joints and SRDF virtual joints."""
    robot = Robot(name="all_joints")
    for name in ("base", "l_rev", "l_cont", "l_pris", "l_fix", "l_float", "l_planar"):
        robot.add_link(Link(name=name, inertial=_simple_inertial()))

    robot.add_joint(
        Joint(
            name="j_rev",
            type=JointType.REVOLUTE,
            parent="base",
            child="l_rev",
            origin=Transform(xyz=Vector3(0.1, 0.0, 0.0), rpy=Vector3(0.0, 0.2, 0.0)),
            axis=Vector3(0, 1, 0),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=50.0, velocity=2.0),
            dynamics=JointDynamics(damping=0.5, friction=0.1),
        )
    )
    robot.add_joint(
        Joint(
            name="j_cont",
            type=JointType.CONTINUOUS,
            parent="base",
            child="l_cont",
            axis=Vector3(0, 0, 1),
        )
    )
    robot.add_joint(
        Joint(
            name="j_pris",
            type=JointType.PRISMATIC,
            parent="base",
            child="l_pris",
            axis=Vector3(1, 0, 0),
            limits=JointLimits(lower=0.0, upper=0.5, effort=20.0, velocity=1.0),
        )
    )
    robot.add_joint(Joint(name="j_fix", type=JointType.FIXED, parent="base", child="l_fix"))
    robot.add_joint(Joint(name="j_float", type=JointType.FLOATING, parent="base", child="l_float"))
    robot.add_joint(
        Joint(
            name="j_planar",
            type=JointType.PLANAR,
            parent="base",
            child="l_planar",
            axis=Vector3(0, 0, 1),
        )
    )

    xml_str = MJCFGenerator(floating_base=True).generate(robot)
    root = ET.fromstring(xml_str)
    base_body = root.find("worldbody/body")
    assert base_body is not None
    # Root floating base freejoint
    assert base_body.find("freejoint") is not None

    children = {b.get("name"): b for b in base_body.findall("body")}
    # Revolute -> hinge with range, damping, frictionloss
    j_rev = children["l_rev"].find("joint")
    assert j_rev is not None
    assert j_rev.get("type") == "hinge"
    assert j_rev.get("limited") == "true"
    assert j_rev.get("range") == "-1 1"
    assert j_rev.get("damping") == "0.5"
    assert j_rev.get("frictionloss") == "0.1"
    # Continuous -> unlimited hinge
    j_cont = children["l_cont"].find("joint")
    assert j_cont is not None and j_cont.get("type") == "hinge" and j_cont.get("limited") == "false"
    # Prismatic -> slide
    j_pris = children["l_pris"].find("joint")
    assert j_pris is not None and j_pris.get("type") == "slide" and j_pris.get("range") == "0 0.5"
    # Fixed -> no joint element
    assert children["l_fix"].find("joint") is None
    # Floating -> freejoint
    assert children["l_float"].find("freejoint") is not None
    # Planar -> 2 orthogonal slide joints (matching URDF 2-DOF planar joint)
    planar_joints = children["l_planar"].findall("joint")
    assert len(planar_joints) == 2
    assert [j.get("type") for j in planar_joints] == ["slide", "slide"]

    # Also test SRDF planar virtual joint on root
    robot2 = Robot(name="planar_root")
    robot2.add_link(Link(name="base", inertial=_simple_inertial()))
    robot2.semantic = SemanticRobotDescription(
        virtual_joints=(
            VirtualJoint(
                name="world_planar", type="planar", parent_frame="world", child_link="base"
            ),
        )
    )
    root2 = ET.fromstring(MJCFGenerator().generate(robot2))
    base2 = root2.find("worldbody/body")
    assert base2 is not None
    assert [j.get("type") for j in base2.findall("joint")] == ["slide", "slide", "hinge"]


def test_mimics_contacts_actuators_tendons_sensors_keyframes() -> None:
    """Test mimic equality, contact exclusions, simple & differential actuators, all sensors, keyframes."""
    robot = Robot(name="full_robot")
    for name in ("base", "arm1", "arm2", "wrist1", "wrist2"):
        robot.add_link(Link(name=name, inertial=_simple_inertial()))

    robot.add_joint(
        Joint(
            name="j1",
            type=JointType.REVOLUTE,
            parent="base",
            child="arm1",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.5, upper=1.5, effort=80.0, velocity=3.0),
        )
    )
    robot.add_joint(
        Joint(
            name="j2",
            type=JointType.REVOLUTE,
            parent="arm1",
            child="arm2",
            axis=Vector3(0, 1, 0),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=40.0, velocity=2.0),
            mimic=JointMimic(joint="j1", multiplier=0.5, offset=0.1),
        )
    )
    robot.add_joint(
        Joint(
            name="j3",
            type=JointType.REVOLUTE,
            parent="arm2",
            child="wrist1",
            axis=Vector3(1, 0, 0),
            limits=JointLimits(lower=-2.0, upper=2.0, effort=20.0, velocity=4.0),
        )
    )
    robot.add_joint(
        Joint(
            name="j4",
            type=JointType.REVOLUTE,
            parent="wrist1",
            child="wrist2",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-2.0, upper=2.0, effort=20.0, velocity=4.0),
        )
    )

    # Simple position transmission + differential transmission + ros2_control fallback
    robot.add_transmission(
        Transmission(
            name="t_pos",
            type=TransmissionType.SIMPLE.value,
            joints=[
                TransmissionJoint(
                    name="j1", hardware_interfaces=["hardware_interface/PositionJointInterface"]
                )
            ],
            actuators=[TransmissionActuator(name="a_j1", mechanical_reduction=2.0)],
        )
    )
    robot.add_transmission(
        Transmission(
            name="t_diff",
            type=TransmissionType.DIFFERENTIAL.value,
            joints=[
                TransmissionJoint(name="j3", hardware_interfaces=["effort"]),
                TransmissionJoint(name="j4", hardware_interfaces=["effort"]),
            ],
            actuators=[
                TransmissionActuator(name="diff_a1", mechanical_reduction=1.5),
                TransmissionActuator(name="diff_a2", mechanical_reduction=1.5),
            ],
        )
    )
    robot.add_ros2_control(
        Ros2Control(
            name="ctrl",
            hardware_plugin="mock",
            joints=[Ros2ControlJoint(name="j2", command_interfaces=["velocity"])],
        )
    )

    # All sensor types
    robot.add_sensor(
        Sensor(
            name="rgb_cam",
            type=SensorType.CAMERA,
            link_name="base",
            origin=Transform(xyz=Vector3(0.2, 0.0, 0.1)),
            camera_info=CameraInfo(horizontal_fov=1.047198, width=640, height=480),
        )
    )
    robot.add_sensor(
        Sensor(
            name="imu0",
            type=SensorType.IMU,
            link_name="base",
            imu_info=IMUInfo(
                angular_velocity_noise=SensorNoise(stddev=0.01),
                linear_acceleration_noise=SensorNoise(stddev=0.02),
            ),
        )
    )
    robot.add_sensor(
        Sensor(
            name="ft0",
            type=SensorType.FORCE_TORQUE,
            link_name="arm1",
            force_torque_info=ForceTorqueInfo(noise=SensorNoise(stddev=0.05)),
        )
    )
    robot.add_sensor(
        Sensor(
            name="touch0",
            type=SensorType.CONTACT,
            link_name="arm2",
            contact_info=ContactInfo(collision="arm2_col", noise=SensorNoise(stddev=0.001)),
        )
    )
    robot.add_sensor(
        Sensor(
            name="gps0",
            type=SensorType.GPS,
            link_name="base",
            gps_info=GPSInfo(
                position_sensing_horizontal_noise=SensorNoise(stddev=0.1),
                velocity_sensing_horizontal_noise=SensorNoise(stddev=0.05),
            ),
        )
    )
    robot.add_sensor(
        Sensor(
            name="lidar0",
            type=SensorType.LIDAR,
            link_name="base",
            lidar_info=LidarInfo(range_max=15.0, noise=SensorNoise(stddev=0.01)),
        )
    )

    # Semantic: collision exclusion, floating virtual joint, group states
    robot.semantic = SemanticRobotDescription(
        groups=(PlanningGroup(name="arm", joints=("j1", "j2")),),
        disabled_collisions=(CollisionPair(link1="base", link2="arm2", reason="Never"),),
        virtual_joints=(
            VirtualJoint(
                name="root_free", type="floating", parent_frame="world", child_link="base"
            ),
        ),
        group_states=(GroupState(name="home", group="arm", joint_values={"j1": 0.5, "j2": 0.35}),),
    )

    xml_str = MJCFGenerator().generate(robot)
    root = ET.fromstring(xml_str)

    # Contact exclude (canonical sorted pair: "arm2" < "base")
    excludes = root.findall("contact/exclude")
    assert len(excludes) == 1
    assert excludes[0].get("body1") == "arm2" and excludes[0].get("body2") == "base"

    # Mimic equality constraint: polycoef = "offset multiplier 0 0 0"
    eq_joints = root.findall("equality/joint")
    assert len(eq_joints) == 1
    assert eq_joints[0].get("joint1") == "j2"
    assert eq_joints[0].get("joint2") == "j1"
    assert eq_joints[0].get("polycoef") == "0.1 0.5 0 0 0"

    # Differential tendons
    fixed_tendons = root.findall("tendon/fixed")
    assert len(fixed_tendons) == 2

    # Actuators: 1 position (j1), 2 differential motors (tendon), 1 velocity (j2 from ros2_control)
    actuator = root.find("actuator")
    assert actuator is not None
    assert actuator.find("position") is not None
    assert actuator.find("velocity") is not None
    assert len(actuator.findall("motor")) == 2

    # Sensors + camera
    base_body = root.find("worldbody/body")
    assert base_body is not None
    cam = base_body.find("camera")
    assert cam is not None and cam.get("name") == "rgb_cam"
    # Vertical fovy in degrees: 2*atan(tan(1.047198/2)/(640/480)) ~= 46.826 deg
    fovy = float(cam.get("fovy") or "0")
    assert 45.0 < fovy < 48.0

    sensor_elem = root.find("sensor")
    assert sensor_elem is not None
    tags = {child.tag for child in sensor_elem}
    assert {
        "gyro",
        "accelerometer",
        "framequat",
        "force",
        "torque",
        "touch",
        "framepos",
        "framelinvel",
        "rangefinder",
    } <= tags

    # Keyframe: 7 (freejoint) + 4 (j1..j4) = 11 qpos entries
    key = root.find("keyframe/key")
    assert key is not None and key.get("name") == "home"
    qpos = [float(v) for v in (key.get("qpos") or "").split()]
    assert len(qpos) == 11
    assert qpos[:7] == [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
    assert abs(qpos[7] - 0.5) < 1e-6
    assert abs(qpos[8] - 0.35) < 1e-6


def test_generator_validation_and_options() -> None:
    """Test generator validation errors, deterministic output, and toggle flags."""
    invalid_robot = Robot(name="empty")
    with pytest.raises(RobotGeneratorError):
        MJCFGenerator().generate(invalid_robot, validate=True)
    with pytest.raises(RobotGeneratorError):
        MJCFGenerator().generate(invalid_robot, validate=False)

    # Toggle include_actuators=False, include_sensors=False, pretty_print=False
    robot = Robot(name="opt_bot")
    robot.add_link(Link(name="base", inertial=_simple_inertial()))
    robot.add_link(Link(name="arm", inertial=_simple_inertial()))
    robot.add_joint(
        Joint(
            name="j1",
            type=JointType.REVOLUTE,
            parent="base",
            child="arm",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=10.0, velocity=1.0),
        )
    )
    robot.add_transmission(Transmission.create_simple("t1", "j1", hardware_interfaces=["effort"]))
    robot.add_sensor(Sensor(name="s1", type=SensorType.IMU, link_name="base", imu_info=IMUInfo()))

    xml1 = MJCFGenerator(
        include_actuators=False, include_sensors=False, pretty_print=False
    ).generate(robot)
    xml2 = MJCFGenerator(
        include_actuators=False, include_sensors=False, pretty_print=False
    ).generate(robot)
    root = ET.fromstring(xml1)
    assert root.find("actuator") is None
    assert root.find("sensor") is None
    # Deterministic body content (ignoring date comment line)
    assert ET.canonicalize(xml1) == ET.canonicalize(xml2)

    # Robot.export_mjcf() shortcut
    exported = robot.export_mjcf(floating_base=True)
    assert ET.fromstring(exported).find("worldbody/body/freejoint") is not None


def test_generator_edge_cases_and_safety_gains() -> None:
    """Cover package:// URIs, duplicate names, safety gains, and differential position/velocity."""
    from linkforge.core import JointSafetyController

    robot = Robot(name="edge_bot")
    robot.add_link(
        Link(
            name="base",
            visuals=[
                Visual(
                    name="dup_geom",
                    geometry=Mesh(resource="package://my_pkg/meshes/base.stl"),
                ),
                Visual(
                    name="dup_geom",
                    geometry=Box(size=Vector3(0.1, 0.1, 0.1)),
                    material=Material(name="", color=Color(0.2, 0.3, 0.4, 1.0)),
                ),
            ],
            inertial=_simple_inertial(),
        )
    )
    for nm in ("l1", "l2", "l3", "l4"):
        robot.add_link(Link(name=nm, inertial=_simple_inertial()))

    robot.add_joint(
        Joint(
            name="j_pos",
            type=JointType.REVOLUTE,
            parent="base",
            child="l1",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=15.0, velocity=2.0),
            safety_controller=JointSafetyController(
                soft_lower_limit=-0.9, soft_upper_limit=0.9, k_position=250.0, k_velocity=12.0
            ),
        )
    )
    robot.add_joint(
        Joint(
            name="j_vel",
            type=JointType.REVOLUTE,
            parent="l1",
            child="l2",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=15.0, velocity=3.0),
            safety_controller=JointSafetyController(
                soft_lower_limit=-0.9, soft_upper_limit=0.9, k_position=50.0, k_velocity=8.0
            ),
        )
    )
    robot.add_joint(
        Joint(
            name="j_d1",
            type=JointType.REVOLUTE,
            parent="l2",
            child="l3",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=10.0, velocity=2.0),
        )
    )
    robot.add_joint(
        Joint(
            name="j_d2",
            type=JointType.REVOLUTE,
            parent="l3",
            child="l4",
            axis=Vector3(0, 0, 1),
            limits=JointLimits(lower=-1.0, upper=1.0, effort=10.0, velocity=2.0),
        )
    )

    robot.add_transmission(
        Transmission(
            name="t_p",
            type=TransmissionType.SIMPLE.value,
            joints=[TransmissionJoint(name="j_pos", hardware_interfaces=["position"])],
            actuators=[TransmissionActuator(name="same_act")],
        )
    )
    robot.add_transmission(
        Transmission(
            name="t_v",
            type=TransmissionType.SIMPLE.value,
            joints=[TransmissionJoint(name="j_vel", hardware_interfaces=["velocity"])],
            actuators=[TransmissionActuator(name="same_act")],
        )
    )
    robot.add_transmission(
        Transmission(
            name="t_diff_pv",
            type=TransmissionType.DIFFERENTIAL.value,
            joints=[
                TransmissionJoint(name="j_d1", hardware_interfaces=["position"]),
                TransmissionJoint(name="j_d2", hardware_interfaces=["velocity"]),
            ],
            actuators=[
                TransmissionActuator(name="da_p"),
                TransmissionActuator(name="da_v"),
            ],
        )
    )
    robot.add_ros2_control(
        Ros2Control(
            name="rc_custom",
            hardware_plugin="mock",
            joints=[Ros2ControlJoint(name="j_pos", command_interfaces=["custom"])],
        )
    )

    xml_str = MJCFGenerator().generate(robot, version="2.0.0")
    assert "v2.0.0" in xml_str
    root = ET.fromstring(xml_str)
    # Package mesh preserved cleanly
    mesh_elem = root.find("asset/mesh")
    assert mesh_elem is not None and mesh_elem.get("file") == "package://my_pkg/meshes/base.stl"
    # Duplicate geom name disambiguated
    body = root.find("worldbody/body")
    assert body is not None
    geom_names = [g.get("name") for g in body.findall("geom")]
    assert "dup_geom" in geom_names and "dup_geom_1" in geom_names
    # Safety controller gains propagated to position/velocity actuators
    pos_acts = {a.get("name"): a for a in root.findall("actuator/position")}
    vel_acts = {a.get("name"): a for a in root.findall("actuator/velocity")}
    assert pos_acts["same_act"].get("kp") == "250"
    assert vel_acts["same_act_1"].get("kv") == "8"
    assert pos_acts["da_p"].get("tendon") is not None
    assert vel_acts["da_v"].get("tendon") is not None
