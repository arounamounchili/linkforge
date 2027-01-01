"""Command-line interface for LinkForge Core.

Core Components:
    - ``build_parser``: Constructs the top-level ``argparse`` parser.
    - ``main``: Entry point registered as the ``linkforge`` console script.
"""

from __future__ import annotations

import argparse
import logging
from collections.abc import Sequence

from .. import __version__
from ..logging_config import setup_logging
from ._parsing import EXIT_ERROR
from .commands import export, inspect, validate

__all__ = ["build_parser", "main"]


def build_parser() -> argparse.ArgumentParser:
    """Build the top-level LinkForge CLI argument parser."""
    parser = argparse.ArgumentParser(
        prog="linkforge",
        description="LinkForge: Validate, export, and inspect robot descriptions.",
        epilog=(
            "examples:\n"
            "  linkforge validate robot.urdf\n"
            "  linkforge validate robot.xacro --srdf robot.srdf --check-meshes --strict\n"
            "  linkforge export robot.xacro -o robot.urdf --check-diff\n"
            "  linkforge inspect robot.urdf --format json"
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "--version",
        action="version",
        version=f"linkforge {__version__}",
    )

    verbosity = parser.add_mutually_exclusive_group()
    verbosity.add_argument(
        "-q",
        "--quiet",
        action="store_true",
        help="Suppress non-essential log output.",
    )
    verbosity.add_argument(
        "-v",
        "--verbose",
        action="store_true",
        help="Enable debug logging output.",
    )

    subparsers = parser.add_subparsers(
        dest="command",
        title="commands",
        metavar="COMMAND",
        required=True,
    )
    validate.register_parser(subparsers)
    export.register_parser(subparsers)
    inspect.register_parser(subparsers)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    """Execute the LinkForge CLI and return a POSIX exit code."""
    parser = build_parser()
    try:
        args = parser.parse_args(argv)
    except SystemExit as exc:
        code = exc.code if isinstance(exc.code, int) else EXIT_ERROR
        return code if code == 0 else EXIT_ERROR

    if args.verbose:
        setup_logging(level=logging.DEBUG)
    elif args.quiet:
        setup_logging(level=logging.CRITICAL)
    else:
        setup_logging(level=logging.WARNING)

    handler = getattr(args, "handler", None)
    if handler is None:
        parser.print_help()
        return EXIT_ERROR

    result: int = handler(args)
    return result
