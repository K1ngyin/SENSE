"""Compatibility entry point for the legacy vision tool."""

from .legacy.vision import main


if __name__ == "__main__":
    raise SystemExit(main())
