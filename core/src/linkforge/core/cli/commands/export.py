"""``linkforge export`` subcommand implementation.

Core Components:
    - ``register_parser``: Registers CLI arguments for ``export``.
    - ``run``: Compiles robot descriptions to URDF/XACRO/SRDF or performs drift checks.
"""

from __future__ import annotations

import argparse
import difflib
import sys
from pathlib import Path

from ...constants import EXT_SRDF, EXT_URDF_XACRO, EXT_XACRO
from ...exceptions import LinkForgeError
from ...generators import SRDFGenerator, URDFGenerator, XACROGenerator
from .._parsing import (
    EXIT_ERROR,
    EXIT_OK,
    EXIT_VALIDATION_ERROR,
    add_common_input_args,
    load_robot,
    parse_xacro_args,
)


def _infer_format(target_format: str | None, output_path: Path | None) -> str:
    """Resolve output format from explicit flag or output file extension."""
    if target_format is not None:
        return target_format
    if output_path is not None:
        name = output_path.name.lower()
        if name.endswith(EXT_URDF_XACRO) or output_path.suffix.lower() == EXT_XACRO:
            return "xacro"
        if output_path.suffix.lower() == EXT_SRDF:
            return "srdf"
    return "urdf"


def register_parser(
    subparsers: argparse._SubParsersAction[argparse.ArgumentParser],
) -> argparse.ArgumentParser:
    """Register the ``export`` subcommand."""
    parser = subparsers.add_parser(
        "export",
        help="Compile a robot description to URDF, XACRO, or SRDF.",
        description="Compile URDF/XACRO robot descriptions deterministically or check for drift.",
        epilog=(
            "examples:\n"
            "  linkforge export robot.xacro -o robot.urdf\n"
            "  linkforge export robot.xacro -o robot.urdf --check-diff\n"
            "  linkforge export robot.urdf --to xacro --macros -o robot.xacro"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "file",
        type=Path,
        help="Path to the input .urdf or .xacro file.",
    )
    add_common_input_args(parser)

    output_group = parser.add_argument_group("output options")
    output_group.add_argument(
        "-o",
        "--output",
        type=Path,
        default=None,
        metavar="PATH",
        help="Output file path. If omitted, writes generated XML to stdout.",
    )
    output_group.add_argument(
        "--to",
        dest="target_format",
        choices=("urdf", "xacro", "srdf"),
        default=None,
        help="Target output format (inferred from --output extension if omitted; defaults to urdf).",
    )
    output_group.add_argument(
        "--check-diff",
        action="store_true",
        help="Compare generated output against --output without overwriting; exit 1 on drift.",
    )

    gen_group = parser.add_argument_group("generation options")
    gen_group.add_argument(
        "--no-validate",
        action="store_true",
        help="Skip validation before generating output.",
    )
    gen_group.add_argument(
        "--no-ros2-control",
        action="store_true",
        help="Disable automatic ros2_control generation from transmissions.",
    )
    gen_group.add_argument(
        "--macros",
        action="store_true",
        help="Enable automatic macro generation when exporting XACRO.",
    )
    gen_group.add_argument(
        "--split-files",
        action="store_true",
        help="Split XACRO output into modular files (materials, macros, robot).",
    )
    parser.set_defaults(handler=run)
    return parser


def run(args: argparse.Namespace) -> int:
    """Execute the ``export`` subcommand."""
    source: Path = args.file
    output_path: Path | None = args.output
    target_format = _infer_format(args.target_format, output_path)
    do_validate = not args.no_validate
    use_ros2_control = not args.no_ros2_control

    if args.check_diff and output_path is None:
        print("Error: --check-diff requires --output <path>.", file=sys.stderr)
        return EXIT_ERROR

    if args.split_files and target_format != "xacro":
        print("Error: --split-files is only supported when exporting to xacro.", file=sys.stderr)
        return EXIT_ERROR

    if args.split_files and output_path is None:
        print("Error: --split-files requires --output <path>.", file=sys.stderr)
        return EXIT_ERROR

    if args.split_files and args.check_diff:
        print("Error: --check-diff cannot be combined with --split-files.", file=sys.stderr)
        return EXIT_ERROR

    try:
        xacro_args = parse_xacro_args(args.xacro_args)
        robot, _, parse_issues = load_robot(
            source,
            srdf_path=args.srdf,
            xacro_args=xacro_args,
            package_paths=args.package_paths,
            sandbox_root=args.sandbox_root,
        )

        if do_validate and parse_issues:
            for issue in parse_issues:
                print(f"Error: {issue.message}", file=sys.stderr)
            return EXIT_VALIDATION_ERROR

        if target_format == "urdf":
            generator: URDFGenerator | XACROGenerator | SRDFGenerator = URDFGenerator(
                output_path=output_path,
                use_ros2_control=use_ros2_control,
            )
        elif target_format == "xacro":
            generator = XACROGenerator(
                generate_macros=args.macros,
                split_files=args.split_files,
                output_path=output_path,
                use_ros2_control=use_ros2_control,
            )
        else:
            generator = SRDFGenerator()

        if args.split_files and output_path is not None:
            generator.write(robot, output_path, validate=do_validate)
            print(f"Exported {target_format.upper()} (split) to {output_path}")
            return EXIT_OK

        content = generator.generate(robot, validate=do_validate)
    except (LinkForgeError, OSError, ValueError) as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return EXIT_ERROR

    if output_path is None:
        sys.stdout.write(content)
        if not content.endswith("\n"):
            sys.stdout.write("\n")
        return EXIT_OK

    if args.check_diff:
        if not output_path.exists():
            print(f"Drift detected: '{output_path}' does not exist.", file=sys.stderr)
            return EXIT_VALIDATION_ERROR
        try:
            existing = output_path.read_text(encoding="utf-8")
        except OSError as exc:
            print(f"Error: Failed to read '{output_path}': {exc}", file=sys.stderr)
            return EXIT_ERROR

        if existing == content:
            print(f"Up to date: {output_path}")
            return EXIT_OK

        diff_text = "".join(
            difflib.unified_diff(
                existing.splitlines(keepends=True),
                content.splitlines(keepends=True),
                fromfile=str(output_path),
                tofile=f"{source} (generated {target_format})",
            )
        )
        sys.stderr.write(diff_text)
        if diff_text and not diff_text.endswith("\n"):
            sys.stderr.write("\n")
        print(f"Drift detected: '{output_path}' differs from generated output.", file=sys.stderr)
        return EXIT_VALIDATION_ERROR

    try:
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(content, encoding="utf-8")
    except OSError as exc:
        print(f"Error: Failed to write '{output_path}': {exc}", file=sys.stderr)
        return EXIT_ERROR

    print(f"Exported {target_format.upper()} to {output_path}")
    return EXIT_OK
