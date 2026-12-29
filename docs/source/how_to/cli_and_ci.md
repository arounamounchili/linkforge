# CLI & GitHub Actions

LinkForge ships a zero-ROS, pure-Python command-line interface (`linkforge`) inside `linkforge-core` along with a reusable GitHub Action for automated CI validation and compilation.

## Installation

```bash
pip install linkforge-core
```

You can also invoke the module directly without relying on shell `PATH`:

```bash
python -m linkforge.core.cli --version
```

## CLI Commands

### `linkforge validate`

Runs kinematic, physical, interface, and semantic checks on a `.urdf` or `.xacro` file (and optional `.srdf` for cross-layer checks):

```bash
linkforge validate robots/arm.xacro \
  --srdf config/arm.srdf \
  --arg gripper:=2f85 \
  --package-path ./src \
  --check-meshes \
  --strict
```

| Flag | Description |
| :--- | :--- |
| `--srdf <path>` | Attach an SRDF file and run cross-layer `SemanticConsistencyCheck` |
| `--arg KEY=VALUE` | XACRO `$(arg)` substitution (supports both `=` and ROS-style `:=`; repeatable) |
| `--package-path <dir>` | Extra search directory for `package://` URIs (repeatable) |
| `--sandbox-root <dir>` | Restrict file and mesh resolution to this directory |
| `--check <name>` | Run only the specified check(s) |
| `--skip <name>` | Skip the specified check(s) |
| `--check-meshes` | Opt-in check verifying referenced mesh files exist on disk |
| `--strict` | Fail on warnings as well as errors (exit code `1`) |
| `--format text\|json\|github` | Output format (default: `text`) |
| `--summary-file <path>` | Append a Markdown summary table (e.g. `$GITHUB_STEP_SUMMARY`) |

Available check names: `has_links`, `duplicates`, `joints`, `tree`, `mass`, `geometry`, `ros2_control`, `mimic`, `semantic`, `consistency`, and opt-in `mesh_paths`.

```{note}
Any invalid element skipped during URDF parsing (such as a joint referencing a missing child link, an invalid link, transmission, sensor, `ros2_control`, or Gazebo block) is automatically surfaced as a blocking `ERROR` by both `linkforge validate` and `linkforge export` (unless `--no-validate` is passed).
```

### `linkforge export`

Deterministically compiles `.xacro` → `.urdf`, `.urdf` → `.xacro`, normalizes `.urdf`, or exports `.srdf`:

```bash
# Compile XACRO to URDF
linkforge export robots/arm.xacro -o build/arm.urdf --arg gripper:=2f85

# CI drift check: fail with exit code 1 if committed URDF is stale
linkforge export robots/arm.xacro -o robots/arm.urdf --check-diff

# Write XML to stdout
linkforge export robots/arm.urdf
```

Additional flags: `--to urdf|xacro|srdf`, `--no-validate`, `--no-ros2-control`, `--macros`, `--split-files`.

### `linkforge inspect`

Prints a summary of link/joint counts, joint types, degrees of freedom, total mass, sensors, transmissions, `ros2_control` blocks, and SRDF metadata:

```bash
linkforge inspect examples/urdf/quadruped_robot.urdf
linkforge inspect examples/urdf/quadruped_robot.urdf --format json
```

## Exit Codes

| Code | Meaning |
| :--- | :--- |
| `0` | Success (valid robot, clean export, no drift) |
| `1` | Validation failed, warnings under `--strict`, or `--check-diff` drift detected |
| `2` | Operational error (missing file, malformed XML, XACRO/security error, invalid flags) |

## Reusable GitHub Action

Use the root `action.yml` in any repository to validate and optionally compile robot descriptions on every pull request with inline PR annotations and a Markdown Job Summary:

```yaml
name: Robot Description CI
on: [pull_request]

jobs:
  validate:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - uses: arounamounchili/linkforge@v1.7.0
        with:
          files: "urdf/robot.xacro"
          srdf: "config/robot.srdf"
          xacro-args: "gripper:=2f85 sim=true"
          package-paths: "."
          check-meshes: "true"
          strict: "true"
          export-output: "urdf/robot.urdf"
          check-diff: "true"
```

### Action Outputs

- `valid`: `"true"` or `"false"`
- `error-count`: Total validation errors across all checked files
- `warning-count`: Total validation warnings across all checked files
- `output-path`: Export path when `export-output` is set
