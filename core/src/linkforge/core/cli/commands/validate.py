"""``linkforge validate`` subcommand implementation.

Core Components:
    - ``register_parser``: Registers CLI arguments for ``validate``.
    - ``run``: Loads, validates, formats output, and returns a POSIX exit code.
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

from ...exceptions import LinkForgeError
from .._parsing import (
    CHECK_REGISTRY,
    EXIT_ERROR,
    EXIT_OK,
    EXIT_VALIDATION_ERROR,
    add_common_input_args,
    build_validator,
    collect_robot_summary,
    load_robot,
    parse_xacro_args,
)
from ..formatters import (
    format_summary_markdown,
    format_validation_github,
    format_validation_json,
    format_validation_text,
    validation_passed,
)


def register_parser(
    subparsers: argparse._SubParsersAction[argparse.ArgumentParser],
) -> argparse.ArgumentParser:
    """Register the ``validate`` subcommand."""
    available = ", ".join([*CHECK_REGISTRY.keys(), "mesh_paths"])
    parser = subparsers.add_parser(
        "validate",
        help="Validate a URDF or XACRO robot description (and optional SRDF).",
        description="Run kinematic, physical, interface, and semantic validation checks.",
        epilog=(
            "examples:\n"
            "  linkforge validate robot.urdf\n"
            "  linkforge validate robot.xacro --srdf robot.srdf --package-path . --check-meshes\n"
            "  linkforge validate robot.urdf --check mass,tree --strict --format json"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "file",
        type=Path,
        help="Path to the .urdf or .xacro file to validate.",
    )
    add_common_input_args(parser)

    checks_group = parser.add_argument_group("validation options")
    checks_group.add_argument(
        "--check",
        dest="checks",
        action="append",
        default=[],
        metavar="NAME",
        help=f"Run only the specified check(s) (comma-separated or repeatable). Available: {available}.",
    )
    checks_group.add_argument(
        "--skip",
        dest="skips",
        action="append",
        default=[],
        metavar="NAME",
        help="Skip the specified check(s) (comma-separated or repeatable).",
    )
    checks_group.add_argument(
        "--check-meshes",
        action="store_true",
        help="Verify referenced mesh files exist on disk (opt-in).",
    )
    checks_group.add_argument(
        "--strict",
        action="store_true",
        help="Treat validation warnings as errors (exit code 1).",
    )

    output_group = parser.add_argument_group("output options")
    output_group.add_argument(
        "--format",
        dest="output_format",
        choices=("text", "json", "github"),
        default="text",
        help="Output format (default: text).",
    )
    output_group.add_argument(
        "--summary-file",
        type=Path,
        default=None,
        metavar="PATH",
        help="Append a Markdown summary table to this file (e.g. $GITHUB_STEP_SUMMARY).",
    )
    parser.set_defaults(handler=run)
    return parser


def run(args: argparse.Namespace) -> int:
    """Execute the ``validate`` subcommand."""
    source: Path = args.file
    try:
        xacro_args = parse_xacro_args(args.xacro_args)
        robot, resolver, parse_issues = load_robot(
            source,
            srdf_path=args.srdf,
            xacro_args=xacro_args,
            package_paths=args.package_paths,
            sandbox_root=args.sandbox_root,
        )
        validator = build_validator(
            only=args.checks,
            skip=args.skips,
            check_meshes=args.check_meshes,
            resource_resolver=resolver,
            base_dir=source.resolve().parent,
        )
    except (LinkForgeError, OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return EXIT_ERROR

    result = validator.validate(robot)
    if parse_issues:
        result.issues = [*parse_issues, *result.issues]
    strict: bool = args.strict

    if args.output_format == "json":
        print(format_validation_json(result, source, strict=strict))
    elif args.output_format == "github":
        print(format_validation_github(result, source, strict=strict))
    else:
        use_color = sys.stdout.isatty() and "NO_COLOR" not in os.environ
        print(format_validation_text(result, source, strict=strict, use_color=use_color))

    if args.summary_file is not None:
        try:
            summary = collect_robot_summary(robot)
            md = format_summary_markdown(result, source, summary, strict=strict)
            args.summary_file.parent.mkdir(parents=True, exist_ok=True)
            with args.summary_file.open("a", encoding="utf-8") as fh:
                fh.write(md + "\n")
        except OSError as exc:
            print(
                f"Error: Failed to write summary file '{args.summary_file}': {exc}", file=sys.stderr
            )
            return EXIT_ERROR

    return EXIT_OK if validation_passed(result, strict=strict) else EXIT_VALIDATION_ERROR
