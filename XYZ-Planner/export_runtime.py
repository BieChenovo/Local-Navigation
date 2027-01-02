"""Export the in-process planner and its shared SCAN sources, without a simulator."""

import argparse
from pathlib import Path
import shutil


ROOT = Path(__file__).resolve().parent
MANAGE = Path("src/planner/plan_manage")
SCAN_FILES = (
    Path("LICENSE"),
    Path("tools/go2_navigation.launch"),
    MANAGE / "launch/advanced_param.xml",
    MANAGE / "include/plan_manage/closed_loop_tracking.h",
    MANAGE / "include/plan_manage/heading_hold.h",
    MANAGE / "include/plan_manage/planar_velocity.h",
)


def export(destination):
    """Preserve repository-relative paths; never overwrite an existing export."""
    files = [ROOT.parent / "SCAN-Planner" / rel for rel in SCAN_FILES]
    for module in ("planner", "mapping", "controller", "interfaces"):
        files.extend(
            path
            for path in (ROOT / module).iterdir()
            if path.suffix in {".py", ".cpp", ".h"} and path.name != "isaac.py"
        )
    files.append(ROOT / "test_runtime.py")
    for path in files:
        if not path.is_file():
            raise FileNotFoundError(path)
    destination.mkdir(parents=True, exist_ok=False)
    for path in files:
        target = destination / path.relative_to(ROOT.parent)
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(path, target)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path, help="new output directory")
    export(parser.parse_args().destination)
