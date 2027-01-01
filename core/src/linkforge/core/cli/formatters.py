"""Output formatters for the LinkForge CLI.

Core Components:
    - ``format_validation_text``: Human-readable validation report (optional ANSI color).
    - ``format_validation_json``: Stable machine-readable JSON validation report.
    - ``format_validation_github``: GitHub Actions workflow annotation output.
    - ``format_summary_markdown``: Markdown summary table for ``$GITHUB_STEP_SUMMARY``.
    - ``format_inspect_text`` / ``format_inspect_json``: Robot summary formatters.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from ..validation import ValidationIssue, ValidationResult

_ANSI_RESET = "\033[0m"
_ANSI_RED = "\033[31m"
_ANSI_YELLOW = "\033[33m"
_ANSI_GREEN = "\033[32m"
_ANSI_BOLD = "\033[1m"


def _escape_github_property(value: str) -> str:
    """Escape a GitHub Actions workflow command property value."""
    return (
        value.replace("%", "%25")
        .replace("\r", "%0D")
        .replace("\n", "%0A")
        .replace(":", "%3A")
        .replace(",", "%2C")
    )


def _escape_github_message(value: str) -> str:
    """Escape a GitHub Actions workflow command message body."""
    return value.replace("%", "%25").replace("\r", "%0D").replace("\n", "%0A")


def _issue_to_dict(issue: ValidationIssue) -> dict[str, Any]:
    """Serialize a ``ValidationIssue`` to a plain dictionary."""
    return {
        "severity": issue.severity.value,
        "code": issue.code.value if issue.code else None,
        "title": issue.title,
        "message": issue.message,
        "affected_objects": list(issue.affected_objects),
        "suggestion": issue.suggestion,
    }


def validation_passed(result: ValidationResult, *, strict: bool = False) -> bool:
    """Return True if *result* passes under the given *strict* policy."""
    if not result.is_valid:
        return False
    return not (strict and result.has_warnings)


def format_validation_text(
    result: ValidationResult,
    source: Path,
    *,
    strict: bool = False,
    use_color: bool = False,
) -> str:
    """Format a validation result as human-readable text."""
    passed = validation_passed(result, strict=strict)
    header = f"Validating '{result.robot_name}' ({source})"
    lines = [f"{_ANSI_BOLD}{header}{_ANSI_RESET}" if use_color else header]

    for issue in result.issues:
        level = "ERROR" if issue.is_error else "WARNING"
        if use_color:
            color = _ANSI_RED if issue.is_error else _ANSI_YELLOW
            level_str = f"{color}{level}{_ANSI_RESET}"
        else:
            level_str = level

        code_str = f" [{issue.code.name}]" if issue.code else ""
        objects_str = f" [{', '.join(issue.affected_objects)}]" if issue.affected_objects else ""
        lines.append(f"  {level_str}{code_str}{objects_str} - {issue.message}")
        if issue.suggestion:
            lines.append(f"    Suggestion: {issue.suggestion}")

    status = "PASSED" if passed else "FAILED"
    if use_color:
        status_color = _ANSI_GREEN if passed else _ANSI_RED
        status = f"{status_color}{status}{_ANSI_RESET}"

    lines.append(
        f"Result: {status} ({result.error_count} error(s), {result.warning_count} warning(s))"
    )
    return "\n".join(lines)


def format_validation_json(
    result: ValidationResult,
    source: Path,
    *,
    strict: bool = False,
) -> str:
    """Format a validation result as indented JSON."""
    payload: dict[str, Any] = {
        "file": str(source),
        "robot_name": result.robot_name,
        "valid": validation_passed(result, strict=strict),
        "strict": strict,
        "error_count": result.error_count,
        "warning_count": result.warning_count,
        "issues": [_issue_to_dict(issue) for issue in result.issues],
    }
    return json.dumps(payload, indent=2)


def format_validation_github(
    result: ValidationResult,
    source: Path,
    *,
    strict: bool = False,
) -> str:
    """Format a validation result using GitHub Actions workflow commands."""
    lines: list[str] = []
    escaped_file = _escape_github_property(str(source))

    for issue in result.issues:
        command = "error" if (issue.is_error or strict) else "warning"
        title_parts = [issue.title]
        if issue.code:
            title_parts.append(f"[{issue.code.name}]")
        escaped_title = _escape_github_property(" ".join(title_parts))

        msg_parts = [issue.message]
        if issue.affected_objects:
            msg_parts.append(f"(affected: {', '.join(issue.affected_objects)})")
        if issue.suggestion:
            msg_parts.append(f"Suggestion: {issue.suggestion}")
        escaped_msg = _escape_github_message(" ".join(msg_parts))

        lines.append(f"::{command} file={escaped_file},title={escaped_title}::{escaped_msg}")

    passed = validation_passed(result, strict=strict)
    status = "PASSED" if passed else "FAILED"
    lines.append(
        f"LinkForge: {status} '{result.robot_name}' ({source}) "
        f"- {result.error_count} error(s), {result.warning_count} warning(s)"
    )
    return "\n".join(lines)


def format_summary_markdown(
    result: ValidationResult,
    source: Path,
    summary: dict[str, Any],
    *,
    strict: bool = False,
) -> str:
    """Format a concise Markdown summary suitable for ``$GITHUB_STEP_SUMMARY``."""
    passed = validation_passed(result, strict=strict)
    badge = "PASS" if passed else "FAIL"
    lines = [
        f"### LinkForge Validation: `{source}` — **{badge}**",
        "",
        "| Metric | Value |",
        "| :--- | :--- |",
        f"| Robot | `{result.robot_name}` |",
        f"| Root Link | `{summary.get('root_link') or 'N/A'}` |",
        f"| Links / Joints | {summary['link_count']} / {summary['joint_count']} |",
        f"| Degrees of Freedom | {summary['degrees_of_freedom']} |",
        f"| Total Mass | {summary['total_mass']} kg |",
        f"| Errors / Warnings | {result.error_count} / {result.warning_count} |",
        "",
    ]

    if result.issues:
        lines.extend(
            [
                "| Severity | Code | Affected | Message |",
                "| :--- | :--- | :--- | :--- |",
            ]
        )
        for issue in result.issues:
            severity = "ERROR" if issue.is_error else "WARNING"
            code = f"`{issue.code.name}`" if issue.code else "-"
            affected = ", ".join(f"`{obj}`" for obj in issue.affected_objects) or "-"
            safe_msg = issue.message.replace("|", "\\|").replace("\n", " ")
            lines.append(f"| {severity} | {code} | {affected} | {safe_msg} |")
        lines.append("")

    return "\n".join(lines)


def format_inspect_text(summary: dict[str, Any]) -> str:
    """Format a robot summary dictionary as human-readable text."""
    joint_breakdown = ", ".join(
        f"{count} {jtype}" for jtype, count in summary["joint_types"].items()
    )
    joint_line = f"{summary['joint_count']}" + (f" ({joint_breakdown})" if joint_breakdown else "")

    lines = [
        f"Robot: {summary['name']}",
        f"  Root Link:          {summary['root_link'] or 'Unknown'}",
        f"  Cycle Detected:     {'Yes' if summary['has_cycle'] else 'No'}",
        f"  Links:              {summary['link_count']}",
        f"  Joints:             {joint_line}",
        f"  Degrees of Freedom: {summary['degrees_of_freedom']}",
        f"  Total Mass:         {summary['total_mass']} kg",
        f"  Sensors:            {summary['sensor_count']}",
        f"  Transmissions:      {summary['transmission_count']}",
        f"  ros2_control:       {summary['ros2_control_count']}",
        f"  Gazebo Elements:    {summary['gazebo_element_count']}",
    ]

    sem = summary["semantic"]
    if (
        sem["group_count"]
        or sem["end_effector_count"]
        or sem["group_state_count"]
        or sem["disabled_collision_count"]
    ):
        groups_str = f" ({', '.join(sem['group_names'])})" if sem["group_names"] else ""
        lines.extend(
            [
                "  SRDF Semantic:",
                f"    Planning Groups:     {sem['group_count']}{groups_str}",
                f"    End Effectors:       {sem['end_effector_count']}",
                f"    Group States:        {sem['group_state_count']}",
                f"    Disabled Collisions: {sem['disabled_collision_count']}",
            ]
        )

    return "\n".join(lines)


def format_inspect_json(summary: dict[str, Any]) -> str:
    """Format a robot summary dictionary as indented JSON."""
    return json.dumps(summary, indent=2)
