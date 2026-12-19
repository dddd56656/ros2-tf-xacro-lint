"""Allow running via `python -m ros2lint`."""

from .cli import main

if __name__ == "__main__":
    raise SystemExit(main())
