"""Convenience launcher: ``py dummy_cli.py COM11``."""

from cli.main import main


if __name__ == "__main__":
    raise SystemExit(main())

