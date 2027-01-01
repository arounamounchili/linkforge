# Generators

URDF, XACRO, SRDF, and MJCF generators for converting Python objects to files.

## Base XML Engine

All XML-based generators in LinkForge inherit from a shared base engine that handles common geometry, inertial, and origin logic.

```{eval-rst}
.. autoclass:: linkforge.core.RobotXMLGenerator
   :members:
   :undoc-members:
   :show-inheritance:
```

## Abstract Generators

```{eval-rst}
.. autoclass:: linkforge.core.base.RobotGenerator
   :members:
   :undoc-members:
   :show-inheritance:

.. autoclass:: linkforge.core.base.IResourceResolver
   :members:
   :undoc-members:
   :show-inheritance:
```

## URDF Generator

```{eval-rst}
.. autoclass:: linkforge.core.URDFGenerator
   :members:
   :undoc-members:
   :show-inheritance:
```

## XACRO Generator

```{eval-rst}
.. autoclass:: linkforge.core.XACROGenerator
   :members:
   :undoc-members:
   :show-inheritance:
```

## SRDF Generator

The SRDF generator is documented with the rest of the SRDF layer (models, parser, generator)
on the dedicated [SRDF reference page](srdf.md).

## MJCF Generator

The `MJCFGenerator` compiles LinkForge IR models into MuJoCo XML (MJCF), including
nested body hierarchies, rotated inertia tensors, joints, actuators, sensors, contact
exclusions, mimic equality constraints, and keyframes.

```{eval-rst}
.. autoclass:: linkforge.core.MJCFGenerator
   :members:
   :undoc-members:
   :show-inheritance:
```

## Usage Examples

### Generate URDF

```python
from linkforge.core import Robot, Link, Inertial, InertiaTensor, URDFGenerator

# Create robot
robot = Robot(
    name="my_robot",
    links=[
        Link(
            name="base_link",
            inertial=Inertial(
                mass=10.0,
                inertia=InertiaTensor(ixx=1.0, iyy=1.0, izz=1.0)
            )
        )
    ]
)

# Generate URDF
generator = URDFGenerator(pretty_print=True)
urdf_string = generator.generate(robot)

# Save to file
with open("robot.urdf", "w") as f:
    f.write(urdf_string)
```

### Generate XACRO

```python
from linkforge.core import XACROGenerator
from pathlib import Path

# Generate XACRO with split files
generator = XACROGenerator(
    split_files=True,
    output_dir=Path("robot_description")
)

files = generator.generate(robot)
# Creates:
# - robot.xacro (main assembly)
# - robot_properties.xacro (materials & dimensions)
# - robot_macros.xacro (reusable geometries)
# - robot_ros2_control.xacro (hardware plugins & interfaces)
```

### Generate MJCF

```python
from linkforge.core import MJCFGenerator, write_mjcf

# Compile to MuJoCo XML string
mjcf_xml = MJCFGenerator(floating_base=False).generate(robot)

# Or write directly to a file with relative mesh asset paths
write_mjcf(robot, "robot.xml")
```

### Export Options

```python
# Compact output (no pretty printing)
generator = URDFGenerator(pretty_print=False)
compact_urdf = generator.generate(robot)

# With custom URDF path (for relative mesh paths)
generator = URDFGenerator(urdf_path=Path("robots/my_robot.urdf"))
urdf = generator.generate(robot)
# Mesh paths will be relative to robots/ directory
```

### Round-Trip Verification

```python
from linkforge.core import URDFParser

# Original robot
robot1 = create_robot()

# Export to URDF
generator = URDFGenerator()
urdf = generator.generate(robot1)

# Re-import
robot2 = URDFParser().parse_string(urdf)

# Verify fidelity
assert robot2.name == robot1.name
assert len(robot2.links) == len(robot1.links)
assert len(robot2.joints) == len(robot1.joints)
```
