"""Use the repository's integrated Go2 defaults without starting ROS."""

import math
from pathlib import Path
from xml.etree import ElementTree


def read_limits(scan):
    launch = ElementTree.parse(scan / "tools/go2_navigation.launch")
    advanced = ElementTree.parse(
        scan / "src/planner/plan_manage/launch/advanced_param.xml"
    )
    # go2_navigation passes max_vel through go2_hesai_mapping and run.launch.
    # The shared file's stand-alone max_vel is not the navigation default.
    args = {arg.get("name"): arg.get("default") for arg in advanced.findall("arg")}
    args["max_vel"] = launch.find("arg[@name='max_vel']").attrib["default"]

    def value(name):
        raw = advanced.find(f".//param[@name='{name}']").attrib["value"]
        return float(args[raw[6:-1]] if raw.startswith("$(arg ") else raw)

    settings = {
        "max_vel": value("manager/max_vel"),
        "max_acc": value("manager/max_acc"),
        "feasibility_tolerance": value("manager/feasibility_tolerance"),
        "vel_tolerance": value("optimization/vel_tolerance"),
        "acc_tolerance": value("optimization/acc_tolerance"),
    }
    for key, val in settings.items():
        if not math.isfinite(val) or val < 0:
            raise ValueError(f"invalid SCAN parameter {key}")
        if key.startswith("max_") and (val == 0 or val != value("optimization/" + key)):
            raise ValueError(f"inconsistent SCAN parameter {key}")
    return settings


LIMITS = read_limits(Path(__file__).resolve().parents[2] / "SCAN-Planner")
SPEED = LIMITS["max_vel"]
ACCEL = LIMITS["max_acc"]
SPEED_3D = SPEED + LIMITS["vel_tolerance"]
ACCEL_3D = ACCEL + LIMITS["acc_tolerance"]
# UniformBspline::checkFeasibility uses these before its refinement pass.
REFINE_SPEED = SPEED * (1 + LIMITS["feasibility_tolerance"]) + 1e-4
REFINE_ACCEL = ACCEL * (1 + LIMITS["feasibility_tolerance"]) + 1e-4

# Intermediate boundary condition in the paired simulation, not a speed cap.
THROUGH_SPEED = 0.32
