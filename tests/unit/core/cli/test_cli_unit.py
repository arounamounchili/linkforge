"""Unit tests for the LinkForge CLI helpers, argument parsing, and formatters."""

from __future__ import annotations

import json
import logging
from collections.abc import Iterator
from pathlib import Path
from unittest.mock import patch

import pytest
from linkforge.core import __version__
from linkforge.core.cli import main
from linkforge.core.cli._parsing import (
    EXIT_ERROR,
    EXIT_OK,
    build_validator,
    collect_robot_summary,
    parse_xacro_args,
)
from linkforge.core.cli.formatters import (
    format_inspect_json,
    format_inspect_text,
    format_summary_markdown,
    format_validation_github,
    format_validation_json,
    format_validation_text,
)
from linkforge.core.exceptions import ValidationErrorCode
from linkforge.core.models import Robot
from linkforge.core.validation import ValidationResult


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


def test_parse_xacro_args_supports_equals_and_ros_syntax() -> None:
    """Both key=value and ROS-style key:=value pairs are parsed."""
    assert parse_xacro_args(["a=1", "b:=true", "path=foo=bar"]) == {
        "a": "1",
        "b": "true",
        "path": "foo=bar",
    }
    assert parse_xacro_args([]) == {}
    assert parse_xacro_args(None) == {}


@pytest.mark.parametrize("bad_item", ["missing_sep", "=no_key", ":=empty"])
def test_parse_xacro_args_rejects_invalid_entries(bad_item: str) -> None:
    """Malformed --arg entries raise ValueError."""
    with pytest.raises(ValueError, match="Invalid --arg"):
        parse_xacro_args([bad_item])


def test_build_validator_filtering_and_errors() -> None:
    """build_validator honors only/skip/check_meshes (including commas) and rejects unknown names."""
    validator = build_validator(only=["has_links, tree"], check_meshes=True)
    assert len(validator._checks) == 3

    validator_skipped = build_validator(skip=["semantic,consistency"])
    assert len(validator_skipped._checks) == 8

    with pytest.raises(ValueError, match="Unknown validation check"):
        build_validator(only=["does_not_exist"])


def test_format_validation_outputs() -> None:
    """Text, JSON, GitHub, and Markdown formatters render expected structure."""
    result = ValidationResult(robot_name="demo_bot")
    result.add_error(
        title="Bad inertia",
        message="Line 1\nLine 2 | 100%",
        affected_objects=["arm_link"],
        suggestion="Fix inertia",
        code=ValidationErrorCode.PHYSICS_VIOLATION,
    )
    result.add_warning(
        title="Low mass",
        message="Mass is very small",
        affected_objects=["tip_link"],
        code=ValidationErrorCode.OUT_OF_RANGE,
    )
    source = Path("urdf/demo.urdf")

    text = format_validation_text(result, source, strict=False, use_color=False)
    assert "ERROR [PHYSICS_VIOLATION] [arm_link]" in text
    assert "Suggestion: Fix inertia" in text
    assert "Result: FAILED (1 error(s), 1 warning(s))" in text

    payload = json.loads(format_validation_json(result, source, strict=False))
    assert payload["robot_name"] == "demo_bot"
    assert payload["valid"] is False
    assert payload["error_count"] == 1
    assert payload["warning_count"] == 1
    assert payload["issues"][0]["code"] == "physics_violation"

    gh = format_validation_github(result, source, strict=True)
    assert "::error file=urdf/demo.urdf" in gh
    assert "%0A" in gh
    assert "%25" in gh

    summary = {
        "name": "demo_bot",
        "root_link": "base_link",
        "has_cycle": False,
        "link_count": 2,
        "joint_count": 1,
        "joint_types": {"revolute": 1},
        "degrees_of_freedom": 1,
        "total_mass": 3.5,
        "sensor_count": 0,
        "transmission_count": 0,
        "ros2_control_count": 0,
        "gazebo_element_count": 0,
        "semantic": {
            "group_count": 1,
            "group_names": ["arm"],
            "end_effector_count": 0,
            "group_state_count": 0,
            "disabled_collision_count": 0,
        },
    }
    md = format_summary_markdown(result, source, summary, strict=False)
    assert "### LinkForge Validation: `urdf/demo.urdf` — **FAIL**" in md
    assert "\\|" in md

    inspect_text = format_inspect_text(summary)
    assert "Robot: demo_bot" in inspect_text
    assert "Planning Groups:     1 (arm)" in inspect_text
    assert json.loads(format_inspect_json(summary))["total_mass"] == 3.5


def test_cli_version_and_invalid_invocation(capsys: pytest.CaptureFixture[str]) -> None:
    """--version exits 0 with version string; invalid arguments exit 2."""
    code = main(["--version"])
    assert code == EXIT_OK
    assert __version__ in capsys.readouterr().out

    assert main(["nonexistent-command"]) == EXIT_ERROR


def test_cli_verbosity_and_missing_handler(capsys: pytest.CaptureFixture[str]) -> None:
    """Cover --verbose, --quiet, and fallback when parsed args have no handler."""
    assert main(["-v", "--version"]) == EXIT_OK
    capsys.readouterr()

    with patch("argparse.ArgumentParser.parse_args") as mock_parse:
        mock_parse.return_value = type(
            "Args", (), {"verbose": True, "quiet": False, "handler": None}
        )()
        assert main([]) == EXIT_ERROR
        capsys.readouterr()

        mock_parse.return_value = type(
            "Args", (), {"verbose": False, "quiet": True, "handler": None}
        )()
        assert main([]) == EXIT_ERROR
        capsys.readouterr()


def test_formatters_color_and_minimal_issues() -> None:
    """Cover ANSI color branches, issues without metadata, and empty semantic summary."""
    result = ValidationResult(robot_name="minimal_bot")
    result.add_error(title="Plain error", message="No code or suggestion")
    result.add_warning(title="Plain warn", message="Warning detail")
    source = Path("robot.urdf")

    colored = format_validation_text(result, source, strict=False, use_color=True)
    assert "\033[31mERROR\033[0m" in colored
    assert "\033[33mWARNING\033[0m" in colored
    assert "\033[31mFAILED\033[0m" in colored

    ok_result = ValidationResult(robot_name="ok_bot")
    ok_colored = format_validation_text(ok_result, source, strict=False, use_color=True)
    assert "\033[32mPASSED\033[0m" in ok_colored

    gh = format_validation_github(result, source, strict=False)
    assert "::error file=robot.urdf,title=Plain error::No code or suggestion" in gh
    assert "::warning file=robot.urdf,title=Plain warn::Warning detail" in gh

    summary = collect_robot_summary(Robot(name="empty"))
    md = format_summary_markdown(result, source, summary, strict=False)
    assert "| ERROR | - | - | No code or suggestion |" in md

    md_clean = format_summary_markdown(ok_result, source, summary, strict=False)
    assert "| Severity |" not in md_clean

    inspect_text = format_inspect_text(summary)
    assert "SRDF Semantic:" not in inspect_text


def test_collect_robot_summary_handles_graph_exceptions() -> None:
    """collect_robot_summary gracefully degrades if graph or cycle checks raise."""
    robot = Robot(name="broken_graph")
    with (
        patch.object(
            Robot, "graph", property(lambda _self: (_ for _ in ()).throw(RuntimeError("x")))
        ),
        patch.object(
            Robot, "has_cycle", property(lambda _self: (_ for _ in ()).throw(RuntimeError("y")))
        ),
    ):
        summary = collect_robot_summary(robot)
    assert summary["root_link"] is None
    assert summary["has_cycle"] is False
