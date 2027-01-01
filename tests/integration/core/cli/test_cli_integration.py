"""Integration tests for the LinkForge CLI using real example robot descriptions."""

from __future__ import annotations

import json
import logging
import runpy
import subprocess
import sys
from collections.abc import Iterator
from pathlib import Path
from unittest.mock import patch

import pytest
from linkforge.core.cli import main
from linkforge.core.cli._parsing import EXIT_ERROR, EXIT_OK, EXIT_VALIDATION_ERROR


@pytest.fixture(autouse=True)
def _restore_linkforge_logger() -> Iterator[None]:
    """Prevent CLI setup_logging() calls from breaking caplog in subsequent tests."""
    logger = logging.getLogger("linkforge")
    old_level = logger.level
    old_handlers = list(logger.handlers)
    old_propagate = logger.propagate
    yield
    logger.setLevel(old_level)
    logger.handlers = old_handlers
    logger.propagate = old_propagate


def test_validate_example_urdf_and_summary(
    examples_dir: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Validate an example URDF and emit JSON, GitHub, and Markdown summary outputs."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"
    summary_file = tmp_path / "summary.md"

    code = main(["validate", str(urdf_path), "--summary-file", str(summary_file)])
    assert code == EXIT_OK
    assert "PASSED" in capsys.readouterr().out
    assert summary_file.exists()
    assert "PASS" in summary_file.read_text(encoding="utf-8")

    code_json = main(["validate", str(urdf_path), "--format", "json"])
    assert code_json == EXIT_OK
    data = json.loads(capsys.readouterr().out)
    assert data["valid"] is True
    assert data["error_count"] == 0

    code_gh = main(["validate", str(urdf_path), "--format", "github"])
    assert code_gh == EXIT_OK
    assert "LinkForge: PASSED" in capsys.readouterr().out


def test_validate_invalid_urdf_and_strict_mode(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Skipped invalid joints, broken kinematics, and --strict warnings return 1; missing file returns 2."""
    # Joint referencing a missing child link -> parser records blocking ERROR
    bad_joint = tmp_path / "bad_joint.urdf"
    bad_joint.write_text(
        '<robot name="broken">'
        '  <link name="a"/>'
        '  <joint name="j" type="fixed"><parent link="a"/><child link="missing"/></joint>'
        "</robot>",
        encoding="utf-8",
    )
    assert main(["validate", str(bad_joint)]) == EXIT_VALIDATION_ERROR
    out = capsys.readouterr().out
    assert "FAILED" in out
    assert "Skipped invalid joint 'j'" in out

    # Export with validation enabled must also reject skipped-joint URDFs
    assert main(["export", str(bad_joint)]) == EXIT_VALIDATION_ERROR
    assert "Skipped invalid joint 'j'" in capsys.readouterr().err

    # Multiple roots / disconnected links -> blocking validation ERROR
    disconnected = tmp_path / "disconnected.urdf"
    disconnected.write_text(
        '<robot name="disconnected"><link name="a"/><link name="b"/></robot>',
        encoding="utf-8",
    )
    assert main(["validate", str(disconnected)]) == EXIT_VALIDATION_ERROR
    assert "FAILED" in capsys.readouterr().out

    # Minimal valid link with warnings only (no inertial/visual/collision)
    warn_only = tmp_path / "warn_only.urdf"
    warn_only.write_text(
        '<robot name="warn_only"><link name="base_link"/></robot>', encoding="utf-8"
    )
    assert main(["validate", str(warn_only)]) == EXIT_OK
    assert "PASSED" in capsys.readouterr().out
    assert main(["validate", str(warn_only), "--strict"]) == EXIT_VALIDATION_ERROR
    assert "FAILED" in capsys.readouterr().out

    assert main(["validate", str(tmp_path / "nope.urdf")]) == EXIT_ERROR
    assert "Error:" in capsys.readouterr().err


def test_validate_summary_file_write_error(
    examples_dir: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Passing a directory as --summary-file exits 2 with a clear error."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"
    bad_summary = tmp_path / "is_a_dir"
    bad_summary.mkdir()
    assert main(["validate", str(urdf_path), "--summary-file", str(bad_summary)]) == EXIT_ERROR
    assert "Failed to write summary file" in capsys.readouterr().err


def test_validate_srdf_cross_layer_error(
    examples_dir: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Cross-layer SRDF mismatch referencing a missing link fails validation."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"
    srdf_path = tmp_path / "bad.srdf"
    srdf_path.write_text(
        '<robot name="diff_drive_robot">'
        '  <group name="ghost"><link name="does_not_exist"/></group>'
        "</robot>",
        encoding="utf-8",
    )

    code = main(["validate", str(urdf_path), "--srdf", str(srdf_path)])
    assert code == EXIT_VALIDATION_ERROR
    assert "does_not_exist" in capsys.readouterr().out


def test_export_xacro_to_urdf_and_check_diff(
    examples_dir: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Exporting XACRO to URDF is deterministic and --check-diff catches drift."""
    xacro_path = examples_dir / "xacro" / "diff_drive_robot.xacro"
    out_urdf = tmp_path / "compiled.urdf"

    assert main(["export", str(xacro_path), "-o", str(out_urdf)]) == EXIT_OK
    assert out_urdf.exists()
    capsys.readouterr()

    # Exact match passes --check-diff
    assert main(["export", str(xacro_path), "-o", str(out_urdf), "--check-diff"]) == EXIT_OK
    assert "Up to date" in capsys.readouterr().out

    # Modify file to trigger drift detection
    original = out_urdf.read_text(encoding="utf-8")
    out_urdf.write_text(original + "<!-- drift -->\n", encoding="utf-8")
    assert (
        main(["export", str(xacro_path), "-o", str(out_urdf), "--check-diff"])
        == EXIT_VALIDATION_ERROR
    )
    err = capsys.readouterr().err
    assert "\nDrift detected:" in err
    assert "<!-- drift -->" in err

    # Also ensure diff ending with a newline doesn't add an extra blank line
    out_urdf.write_text("<!-- top drift -->\n" + original, encoding="utf-8")
    assert (
        main(["export", str(xacro_path), "-o", str(out_urdf), "--check-diff"])
        == EXIT_VALIDATION_ERROR
    )
    err_top = capsys.readouterr().err
    assert "\nDrift detected:" in err_top
    assert "\n\nDrift detected:" not in err_top


def test_export_stdout_and_check_diff_validation(
    examples_dir: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Export without -o writes XML to stdout; --check-diff without -o exits 2."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"

    assert main(["export", str(urdf_path)]) == EXIT_OK
    assert "<robot" in capsys.readouterr().out

    assert main(["export", str(urdf_path), "--check-diff"]) == EXIT_ERROR
    assert "--check-diff requires --output" in capsys.readouterr().err


def test_inspect_text_and_json(examples_dir: Path, capsys: pytest.CaptureFixture[str]) -> None:
    """Inspect command reports link/joint stats in both text and JSON formats."""
    urdf_path = examples_dir / "urdf" / "quadruped_robot.urdf"

    assert main(["inspect", str(urdf_path)]) == EXIT_OK
    text = capsys.readouterr().out
    assert "Robot:" in text
    assert "Links:" in text
    assert "Degrees of Freedom:" in text

    assert main(["inspect", str(urdf_path), "--format", "json"]) == EXIT_OK
    data = json.loads(capsys.readouterr().out)
    assert data["link_count"] > 0
    assert data["joint_count"] > 0
    assert isinstance(data["total_mass"], float)


def test_export_formats_flags_and_error_paths(
    examples_dir: Path, tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    """Cover xacro/srdf export, --arg forwarding, --split-files guards, and IO error paths."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"
    xacro_path = examples_dir / "xacro" / "diff_drive_robot.xacro"

    # Explicit --to and extension-inferred formats (xacro, srdf)
    out_xacro = tmp_path / "robot.urdf.xacro"
    assert main(["export", str(urdf_path), "-o", str(out_xacro)]) == EXIT_OK
    assert out_xacro.exists()
    capsys.readouterr()

    out_srdf = tmp_path / "robot.srdf"
    assert main(["export", str(urdf_path), "-o", str(out_srdf)]) == EXIT_OK
    assert out_srdf.exists()
    capsys.readouterr()

    # --to override and stdout newline handling
    assert main(["export", str(xacro_path), "--to", "urdf", "--arg", "foo=bar"]) == EXIT_OK
    assert "<robot" in capsys.readouterr().out

    # --split-files guards
    assert (
        main(["export", str(urdf_path), "--split-files", "-o", str(tmp_path / "a.urdf")])
        == EXIT_ERROR
    )
    capsys.readouterr()
    assert main(["export", str(urdf_path), "--to", "xacro", "--split-files"]) == EXIT_ERROR
    capsys.readouterr()
    assert (
        main(
            [
                "export",
                str(urdf_path),
                "--to",
                "xacro",
                "--split-files",
                "--check-diff",
                "-o",
                str(tmp_path / "s.xacro"),
            ]
        )
        == EXIT_ERROR
    )
    capsys.readouterr()

    # --split-files write succeeds
    split_out = tmp_path / "split" / "robot.xacro"
    assert (
        main(["export", str(urdf_path), "--to", "xacro", "--split-files", "-o", str(split_out)])
        == EXIT_OK
    )
    assert split_out.exists()
    capsys.readouterr()

    # Missing file load error in export & inspect
    assert main(["export", str(tmp_path / "missing.urdf")]) == EXIT_ERROR
    capsys.readouterr()
    assert main(["inspect", str(tmp_path / "missing.urdf")]) == EXIT_ERROR
    capsys.readouterr()

    # --check-diff against missing file -> exit 1; against directory -> exit 2
    assert (
        main(["export", str(urdf_path), "-o", str(tmp_path / "never_created.urdf"), "--check-diff"])
        == EXIT_VALIDATION_ERROR
    )
    capsys.readouterr()
    dir_target = tmp_path / "dir_out"
    dir_target.mkdir()
    assert main(["export", str(urdf_path), "-o", str(dir_target), "--check-diff"]) == EXIT_ERROR
    capsys.readouterr()

    # Write failure when output path is a directory -> exit 2
    assert main(["export", str(urdf_path), "-o", str(dir_target)]) == EXIT_ERROR
    capsys.readouterr()

    # Stdout without and with trailing newline both emit cleanly
    with patch("linkforge.core.generators.URDFGenerator.generate", return_value="<robot/>"):
        assert main(["export", str(urdf_path)]) == EXIT_OK
        assert capsys.readouterr().out == "<robot/>\n"
    with patch("linkforge.core.generators.URDFGenerator.generate", return_value="<robot/>\n"):
        assert main(["export", str(urdf_path)]) == EXIT_OK
        assert capsys.readouterr().out == "<robot/>\n"


def test_python_module_invocation(examples_dir: Path) -> None:
    """CLI works end-to-end via `python -m linkforge.core.cli` and runpy."""
    urdf_path = examples_dir / "urdf" / "diff_drive_robot.urdf"
    proc = subprocess.run(
        [sys.executable, "-m", "linkforge.core.cli", "validate", str(urdf_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    assert proc.returncode == EXIT_OK
    assert "PASSED" in proc.stdout

    # Exercise __main__.py in-process for coverage
    with (
        patch.object(sys, "argv", ["linkforge", "--version"]),
        pytest.raises(SystemExit) as exc_info,
    ):
        runpy.run_module("linkforge.core.cli", run_name="__main__")
    assert exc_info.value.code == EXIT_OK
