"""Compatibility entry point for the legacy readonly_link tool."""

from .legacy.readonly_link import main


if __name__ == "__main__":
    raise SystemExit(main())
