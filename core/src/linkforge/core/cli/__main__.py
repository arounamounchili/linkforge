"""Allow running the LinkForge CLI via ``python -m linkforge.core.cli``."""

from __future__ import annotations

from . import main

if __name__ == "__main__":
    raise SystemExit(main())
