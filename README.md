<div align="center">
  <img src="docs/assets/linkforge_logo.png" width="300px" alt="LinkForge Logo"/>
</div>

# LinkForge

**The Programmable Robot Description Engine**

[![Latest Release](https://img.shields.io/github/v/release/arounamounchili/linkforge)](https://github.com/arounamounchili/linkforge/releases/latest)
[![CI](https://github.com/arounamounchili/linkforge/actions/workflows/ci.yml/badge.svg)](https://github.com/arounamounchili/linkforge/actions)
[![Documentation](https://app.readthedocs.org/projects/linkforge/badge/?version=latest)](https://linkforge.readthedocs.io/en/latest/)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)
[![Blender](https://img.shields.io/badge/Blender-4.2%2B-orange.svg)](https://www.blender.org/download/)
[![Conventional Commits](https://img.shields.io/badge/Conventional%20Commits-1.0.0-yellow.svg)](https://www.conventionalcommits.org)

Writing and maintaining robot descriptions in URDF or SRDF is fragile by design. Inertia values are guessed by hand, collision geometries drift from visual meshes, and physics bugs are discovered only after export (or worse, on physical hardware).

**LinkForge treats your robot as source code, not a static document.**

Define it programmatically, validate rigid-body physics before export, and compile safely to any standard target. Whether you are building a single prototype in Blender or generating thousands of variants in a headless RL training loop, LinkForge is the validation layer between your design intent and your simulation.

## Why LinkForge?

| Feature | Legacy Exporters | LinkForge |
| :--- | :--- | :--- |
| **Architecture** | Monolithic / Tied to one CAD tool | **Hexagonal / Multi-Host & Multi-Target** |
| **Validation** | Post-Export (Fail in Sim) | **Automated Linting (Fail in Editor / CI)** |
| **Physics** | "Close Enough" Mesh Export | **Scientific Inertia & Mass Integrity** |
| **Composition** | Manual URDF merging | **Safe Programmatic Assembly with Namespace Resolution** |
| **Control** | Manual `ros2_control` XML | **Centralized Dashboard with auto-generation** |
| **Fidelity** | One-way export | **Round-Trip Precision (Import → Edit → Export)** |
| **ML Integration** | GUI-dependent tooling | **Headless `linkforge-core` for cluster / RL pipelines** |

> [!TIP]
> For a deep dive into our long-term technical strategy and the IR philosophy, see **[VISION.md](VISION.md)**.

## Quick Start

### Headless Core (CI / ML Pipelines / Scripting)

```bash
pip install linkforge-core
```

```python
from linkforge.core import RobotBuilder, box, cylinder

# 1. Build a robot programmatically
builder = RobotBuilder("my_arm")

builder.link("base_link") \
    .visual(box(0.5, 0.5, 0.1)) \
    .collision() \
    .mass(5.0) \
    .root()

builder.link("arm_link", parent="base_link") \
    .visual(cylinder(radius=0.05, length=0.4), xyz=(0, 0, 0.2)) \
    .collision() \
    .mass(1.0) \
    .revolute(axis=(0, 0, 1), xyz=(0, 0, 0.05), limits=(-3.14, 3.14)) \
    .commit()

# 2. Validate: catches disconnected links, kinematic loops, non-physical inertias
robot = builder.build(validate=True)

# 3. Compile to standard targets
urdf_xml = builder.export_urdf()
srdf_xml = builder.export_srdf()
```

### Modular Assembly

Compose validated sub-assemblies from reusable robot components:

```python
from linkforge.core import RobotBuilder, read_urdf

base_builder  = RobotBuilder(robot=read_urdf("mobile_base.urdf"))
arm_builder   = RobotBuilder(robot=read_urdf("manipulator.urdf"))

# Attach arm onto the base, auto-resolving naming conflicts
base_builder.attach(
    arm_builder,
    at_link="top_plate",
    prefix="left_arm_",
    xyz=(0, 0, 0.1),
)

# Add a MoveIt 2 planning group for the combined assembly
base_builder.semantic.group(
    "arm_chain",
    base_link="top_plate",
    tip_link="left_arm_end_effector",
)

robot = base_builder.build(validate=True)
urdf_xml = base_builder.export_urdf()
srdf_xml = base_builder.export_srdf()
```

### CLI & GitHub Actions

Validate and compile robot descriptions in any terminal or CI pipeline without installing ROS:

```bash
linkforge validate robot.xacro --srdf robot.srdf --package-path . --check-meshes --strict
linkforge export robot.xacro -o robot.urdf --check-diff
linkforge inspect robot.urdf
```

```yaml
# .github/workflows/robot-ci.yml
- uses: arounamounchili/linkforge@v1.7.0
  with:
    files: "urdf/robot.xacro"
    srdf: "config/robot.srdf"
    check-meshes: "true"
    strict: "true"
```

### Blender Visual Designer (Full Platform)

Design robots visually in Blender - all physics validation and export pipelines are backed by the same `linkforge-core` engine. See the **[Installation](#installation)** section below to set it up.

## Technical Specifications

| Feature | Support | Details |
| :--- | :--- | :--- |
| **Links** | ✅ Full | Visual/Collision Geometry, Materials, Automatic Physics |
| **Joints** | ✅ Full | All 6 types (Fixed, Revolute, Prismatic, etc.) + **Mimic Joints** |
| **Sensors** | ✅ Full | Camera, LiDAR, IMU, GPS, **Contact**, **Force/Torque** |
| **Control** | ✅ Full | `ros2_control` Dashboard & Gazebo Plugin Integration |
| **Planning** | ✅ Full | MoveIt 2 SRDF Panel (Virtual Joint, Planning Groups, End Effectors, Group States, Collision Matrix) |
| **Validation** | ✅ Pro | Kinematic linter catches topology errors, disconnected links, non-physical inertias |
| **Fidelity** | ✅ Pro | **Round-Trip Precision** for concrete URDF & SRDF (preserves geometry, limits, and vendor tags) |
| **Formats** | ✅ Full | URDF 1.0 (lossless round-trip), XACRO (evaluated & compiled), **SRDF (MoveIt 2)**, Meshes (`OBJ`, `STL`, `GLB`) |
| **Headless** | ✅ Full | Lightweight pure-Python `linkforge-core` (only PyYAML) with built-in CLI & GitHub Action for CI/CD, HPC clusters, and RL training loops |
| **Composition** | ✅ Full | Modular assembly via `attach()` with automatic prefix-based namespace resolution |
| **Physics** | ✅ Full | Scientifically accurate inertia tensor calculation for primitives and arbitrary meshes |

## Installation

### Headless Python Core

**Requirements**: Python 3.11+

```bash
pip install linkforge-core
```

No Blender, no GUI dependencies. Full Composer API, parsers, generators, validators, and physics engine.

### Blender Visual Designer

**Requirements**: Blender 4.2 or later

#### Method 1: Blender Extensions (Recommended)
1. Open Blender → **Edit › Preferences › Get Extensions**
2. Search for **"LinkForge"**
3. Click **Install**

#### Method 2: Split-Platform ZIP (Current Stable)
1. Download the `.zip` for your specific platform (e.g., `linkforge-blender-x.x.x-macos_arm64.zip`) from [Latest Releases](https://github.com/arounamounchili/linkforge/releases/latest).
2. Open Blender → **Edit › Preferences › Extensions**.
3. Click the arrow icon (⌄) in the top right → **Install from Disk**.
4. Select the downloaded `.zip` file and click **Install**.
5. Enable the extension in the list.

#### Method 3: Development Mode (For Contributors)
```bash
git clone https://github.com/arounamounchili/linkforge.git
cd linkforge
just install
just develop  # Links workspace into Blender for live development
```

## Using the Blender Visual Designer

### Creating a Robot from Scratch

1. **Create Links**: Select a mesh → **Forge** panel → **Create Link**. Configure mass, inertia, and collision geometry in the **Physics** section.
2. **Connect with Joints**: Select child link → **Forge** panel → **Create Joint**. Set type, limits, axis, and dynamics.
3. **Add Sensors** *(Optional)*: Select a link → **Perceive** panel → **Add Sensor**.
4. **Configure Control** *(Optional)*: Go to **Control** panel → Enable **Use ROS2 Control** → configure command/state interfaces.
5. **Configure Planning** *(Optional)*: Go to **Planning** panel → define MoveIt 2 planning groups, end effectors, group states, and disabled collisions.
6. **Validate & Export**: **Validate & Export** panel → click **Validate Robot** → choose URDF or XACRO (and optionally **Include SRDF**) → click **Export**.

### Importing Existing URDF

1. Open the **LinkForge** sidebar tab (N-panel in 3D Viewport).
2. In the **Forge** panel, click **Import URDF/XACRO**.
3. Select your file and edit the robot structure normally.
4. Export back via the **Validate & Export** panel.

## Documentation

- **[User Guide](https://linkforge.readthedocs.io/en/latest/tutorials/index.html)** - Tutorials and getting started.
- **[CLI & GitHub Actions](https://linkforge.readthedocs.io/en/latest/how_to/cli_and_ci.html)** - Headless validation, export, and CI workflows.
- **[API Reference](https://linkforge.readthedocs.io/en/latest/reference/api/index.html)** - Technical reference for `linkforge-core`.
- **[Architecture Guide](https://linkforge.readthedocs.io/en/latest/explanation/ARCHITECTURE.html)** - System design, Hexagonal Core, and data flow.
- **[Example Robots](examples/)** - Sample URDF and XACRO files for testing imports.
- **[CHANGELOG](CHANGELOG.md)** - Version history.

## Roadmap

### Phase 1: Professional Foundation (Current)
- [x] **v1.0 - v1.2**: Core URDF/XACRO export, Sensors, `ros2_control`, and Hexagonal Architecture.
- [x] **v1.3.0**: Performance & Control (Depsgraph evaluation, ROS 2 Control enhancements).
- [x] **v1.4.0**: Headless core decoupling, Composer API, Namespaced Merging, and MoveIt 2 SRDF generation.
- [x] **v1.5.x**: Multi-Geometry Management (Multiple Visuals/Collisions per link, UILists, Primitive Controls & Realtime Viewport Sync).
- [x] **v1.6.0**: SRDF Configuration Panel (Expose MoveIt 2 planning logic directly in Blender UI).
- [ ] **v1.7.0**: LinkForge CLI & GitHub Actions (Headless verification and export in CI pipelines).

### Phase 2: Multi-Physics Interoperability (Upcoming v2.x)
- [ ] **v2.0.0**: The **`.lf` Intermediate Representation (IR)** (Typed JSON/YAML schema, lossless URDF bidirectional migration, Blender support).
- [ ] **v2.x Target**: Native MuJoCo / MJCF compilation (Kinematics, actuators, sites, and contact dynamics).
- [ ] **v2.x Target**: Native NVIDIA Isaac Sim / OpenUSD target (Zero-dependency ASCII USDA with `UsdPhysics` and `PhysxSchema`).

## Contributing

We welcome contributions! LinkForge is a community-driven project.
- Review our [Contributing Guide](CONTRIBUTING.md) for development setup (`just install`, `just develop`), testing, and linting.
- Check our [Architecture](ARCHITECTURE.md) to understand the internals.
- Join the conversation on [GitHub Discussions](https://github.com/arounamounchili/linkforge/discussions).

## Citing LinkForge

If you use LinkForge in academic research, please cite it using the provided `CITATION.cff` file. You can find the citation format in the "Cite this repository" button on GitHub's sidebar.

## License

LinkForge is an open-source project using:

- **`linkforge-core`**: [Apache License 2.0](core/LICENSE) - Permissive license for maximum flexibility in research, personal, and commercial projects.
- **`platforms/blender`**: [GNU General Public License v3.0](LICENSE) - Standard for the Blender ecosystem, ensuring the add-on remains free and open-source.

For third-party component licenses, see [THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).

## Our Contributors

Thanks goes to these wonderful people ([emoji key](https://allcontributors.org/en/reference/emoji-key/)):

<!-- ALL-CONTRIBUTORS-LIST:START - Do not remove or modify this section -->
<!-- prettier-ignore-start -->
<!-- markdownlint-disable -->
<table>
  <tbody>
    <tr>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/arounamounchili"><img src="https://avatars.githubusercontent.com/u/55673269?v=4&size=64" width="64px" height="64px" alt="arounamounchili"/><br /><sub><b>arounamounchili</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/commits?author=arounamounchili" title="Code">💻</a> <a href="#design-arounamounchili" title="Design">🎨</a> <a href="#ideas-arounamounchili" title="Ideas, Planning, & Feedback">🤔</a> <a href="#maintenance-arounamounchili" title="Maintenance">🚧</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/MagnusHanses"><img src="https://avatars.githubusercontent.com/u/115026407?v=4&size=64" width="64px" height="64px" alt="MagnusHanses"/><br /><sub><b>MagnusHanses</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3AMagnusHanses" title="Bug reports">🐛</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/GeorgeKugler"><img src="https://avatars.githubusercontent.com/u/35666712?v=4&size=64" width="64px" height="64px" alt="GeKo-8"/><br /><sub><b>GeKo-8</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3AGeorgeKugler" title="Bug reports">🐛</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/andreas-loeffler"><img src="https://avatars.githubusercontent.com/u/73336148?v=4&size=64" width="64px" height="64px" alt="Andreas Loeffler"/><br /><sub><b>Andreas Loeffler</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/commits?author=andreas-loeffler" title="Code">💻</a> <a href="https://github.com/arounamounchili/linkforge/commits?author=andreas-loeffler" title="Tests">⚠️</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://www.mec.ed.tum.de/en/iwb/staff/research-team-assembly-technology-and-robotics/mueller-julian/"><img src="https://avatars.githubusercontent.com/u/32650678?v=4&size=64" width="64px" height="64px" alt="Julian Müller"/><br /><sub><b>Julian Müller</b></sub></a><br /><a href="#ideas-julianmueller" title="Ideas, Planning, & Feedback">🤔</a> <a href="https://github.com/arounamounchili/linkforge/commits?author=julianmueller" title="Tests">⚠️</a> <a href="https://github.com/arounamounchili/linkforge/pulls?q=is%3Apr+reviewed-by%3Ajulianmueller" title="Reviewed Pull Requests">👀</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://cmp.felk.cvut.cz/~peckama2/"><img src="https://avatars.githubusercontent.com/u/182533?v=4&size=64" width="64px" height="64px" alt="Martin Pecka"/><br /><sub><b>Martin Pecka</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3Apeci1" title="Bug reports">🐛</a> <a href="#ideas-peci1" title="Ideas, Planning, & Feedback">🤔</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/nulcode-lab"><img src="https://avatars.githubusercontent.com/u/50703745?v=4&size=64" width="64px" height="64px" alt="Lionel Fung"/><br /><sub><b>Lionel Fung</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3Anulcode-lab" title="Bug reports">🐛</a></td>
    </tr>
    <tr>
      <td align="center" valign="top" width="14.28%"><a href="https://linktr.ee/razcore.rad"><img src="https://avatars.githubusercontent.com/u/1177508?v=4&size=64" width="64px" height="64px" alt="Răzvan C. Rădulescu"/><br /><sub><b>Răzvan C. Rădulescu</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3Arazcore-rad" title="Bug reports">🐛</a> <a href="https://github.com/arounamounchili/linkforge/commits?author=razcore-rad" title="Tests">⚠️</a> <a href="#ideas-razcore-rad" title="Ideas, Planning, & Feedback">🤔</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/ebgenius"><img src="https://avatars.githubusercontent.com/u/19688353?v=4&size=64" width="64px" height="64px" alt="Eugenio Bernardi"/><br /><sub><b>Eugenio Bernardi</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3Aebgenius" title="Bug reports">🐛</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/IliTheButterfly"><img src="https://avatars.githubusercontent.com/u/29800847?v=4&size=64" width="64px" height="64px" alt="IliTheButterfly"/><br /><sub><b>IliTheButterfly</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/commits?author=IliTheButterfly" title="Code">💻</a> <a href="https://github.com/arounamounchili/linkforge/issues?q=author%3AIliTheButterfly" title="Bug reports">🐛</a> <a href="https://github.com/arounamounchili/linkforge/commits?author=IliTheButterfly" title="Tests">⚠️</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/Armmy2530"><img src="https://avatars.githubusercontent.com/u/42490759?v=4&size=64" width="64px" height="64px" alt="Sutthikan panla"/><br /><sub><b>Sutthikan panla</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3AArmmy2530" title="Bug reports">🐛</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/vssinghh"><img src="https://avatars.githubusercontent.com/u/11586143?v=4&size=64" width="64px" height="64px" alt="vssingh"/><br /><sub><b>vssingh</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/commits?author=vssinghh" title="Code">💻</a></td>
      <td align="center" valign="top" width="14.28%"><a href="https://github.com/Numero7-Mojeangering"><img src="https://avatars.githubusercontent.com/u/46758135?v=4&size=64" width="64px" height="64px" alt="Valentin ISOARD"/><br /><sub><b>Valentin ISOARD</b></sub></a><br /><a href="https://github.com/arounamounchili/linkforge/issues?q=author%3ANumero7-Mojeangering" title="Bug reports">🐛</a></td>
    </tr>
  </tbody>
</table>

<!-- markdownlint-restore -->
<!-- prettier-ignore-end -->

<!-- ALL-CONTRIBUTORS-LIST:END -->

This project follows the [all-contributors](https://github.com/all-contributors/allcontributors.org) specification. Contributions of any kind welcome!
