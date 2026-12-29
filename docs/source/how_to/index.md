# Overview


These guides provide specific recipes to help you solve a particular problem or complete a specific task.

::::{grid} 2
:gutter: 3

:::{grid-item-card} Best Practices
:link: best_practices
:link-type: doc

Guidelines for cross-platform compatibility and efficient robot modeling.
:::

:::{grid-item-card} Adding Sensors
:link: add_sensors
:link-type: doc

How to attach and configure LiDAR, Cameras, and IMU sensors.
:::

:::{grid-item-card} Control Dashboard
:link: control_dashboard
:link-type: doc

Actuate your robot with ros2_control interfaces (Position, Velocity, Effort).
:::

:::{grid-item-card} Collision Geometry
:link: collision_geometry
:link-type: doc

Optimize simulation performance with simplified collision primitives.
:::

:::{grid-item-card} Joint Visualization
:link: joint_viz
:link-type: doc

Debug your robot topology with visual axis and limit indicators.
:::

:::{grid-item-card} Troubleshooting
:link: troubleshooting
:link-type: doc

Solutions for common import/export issues and validation errors.
:::

:::{grid-item-card} Physics & Inertia
:link: physics
:link-type: doc

Configure mass, inertia tensors, and manual Center of Mass offsets.
:::

:::{grid-item-card} Build Robots in Python
:link: ../reference/api/composer
:link-type: doc

Programmatically assemble robots, attach sub-models, and export URDF and SRDF using the Composer API.
:::

:::{grid-item-card} Semantic Data (SRDF)
:link: srdf
:link-type: doc

Define planning groups, named poses, and collision filters for MoveIt.
:::

:::{grid-item-card} Gazebo Integration
:link: gazebo
:link-type: doc

Configure Gazebo physics plugins.
:::

:::{grid-item-card} Xacro Macros
:link: xacro
:link-type: doc

Configure Xacro properties and mathematical expressions.
:::

:::{grid-item-card} CLI & GitHub Actions
:link: cli_and_ci
:link-type: doc

Validate and compile robot descriptions headlessly in terminals and CI pipelines.
:::

::::

```{toctree}
:maxdepth: 1
:hidden:

best_practices
add_sensors
control_dashboard
collision_geometry
joint_viz
physics
srdf
gazebo
xacro
cli_and_ci
troubleshooting
```
