"""Compatibility launcher for the Urban Stairs comparison CLI."""

from pathlib import Path
import sys


if __name__ == "__main__":
    benchmark = Path(__file__).resolve().parent.parent / "stairs-benchmark"
    if not (benchmark / "compare_navigation.py").is_file():
        sys.exit(
            "Urban comparison requires stairs-benchmark. For a supplied grid use interfaces.navigation."
        )
    sys.path.insert(0, str(benchmark))
    from compare_navigation import main

    main()
