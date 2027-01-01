"""``linkforge inspect`` subcommand implementation.

Core Components:
    - ``register_parser``: Registers CLI arguments for ``inspect``.
    - ``run``: Loads a robot model and prints a human or JSON summary.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

from ...exceptions import LinkForgeError
from .._parsing import (
    EXIT_ERROR,
    EXIT_OK,
    add_common_input_args,
    collect_robot_summary,
    load_robot,
    parse_xacro_args,
)
from ..formatters import format_inspect_json, format_inspect_text


def register_parser(
    subparsers: argparse._SubParsersAction[argparse.ArgumentParser],
) -> argparse.ArgumentParser:
    """Register the ``inspect`` subcommand."""
    parser = subparsers.add_parser(
        "inspect",
        help="Inspect summary statistics of a URDF or XACRO robot description.",
        description="Display link/joint counts, DOF, total mass, sensors, and SRDF summary.",
        epilog=(
            "examples:\n"
            "  linkforge inspect robot.urdf\n"
            "  linkforge inspect robot.xacro --srdf robot.srdf --format json"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "file",
        type=Path,
        help="Path to the .urdf or .xacro file to inspect.",
    )
    add_common_input_args(parser)

    output_group = parser.add_argument_group("output options")
    output_group.add_argument(
        "--format",
        dest="output_format",
        choices=("text", "json"),
        default="text",
        help="Output format (default: text).",
    )
    parser.set_defaults(handler=run)
    return parser


def run(args: argparse.Namespace) -> int:
    """Execute the ``inspect`` subcommand."""
    source: Path = args.file
    try:
        xacro_args = parse_xacro_args(args.xacro_args)
        robot, _, _ = load_robot(
            source,
            srdf_path=args.srdf,
            xacro_args=xacro_args,
            package_paths=args.package_paths,
            sandbox_root=args.sandbox_root,
        )
    except (LinkForgeError, OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return EXIT_ERROR

    summary = collect_robot_summary(robot)
    if args.output_format == "json":
        print(format_inspect_json(summary))
    else:
        print(format_inspect_text(summary))
    return EXIT_OK
