"""Compatibility entry point for the local SENSE simulator."""

from .legacy.__main__ import main


if __name__ == "__main__":
    raise SystemExit(main())
