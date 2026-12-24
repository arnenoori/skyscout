"""Prints the flight patterns, templates and limits of the ROS packages as JSON,
for parity.test.ts. ROS itself is replaced with empty modules."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock

SRC = Path(__file__).resolve().parents[2] / "ros_ws" / "src"
for package in ("mission_planner", "llm_agent", "navigation_bridge"):
    sys.path.insert(0, str(SRC / package))

for name in ("rclpy", "std_msgs", "std_msgs.msg", "vision_msgs", "vision_msgs.msg"):
    sys.modules[name] = MagicMock()
sys.modules["rclpy.node"] = SimpleNamespace(Node=object)
sys.modules["geometry_msgs"] = MagicMock()
sys.modules["geometry_msgs.msg"] = SimpleNamespace(Point=SimpleNamespace)

from llm_agent.mission_templates import MissionTemplates  # noqa: E402
from mission_planner.node import MissionPlannerNode  # noqa: E402
from navigation_bridge.mock_drone import MockDrone  # noqa: E402

PATTERNS = ("grid", "spiral", "perimeter", "zigzag", "circle", "polygon")
RADII = (50, 100, 150, 200, 300)

planner = MissionPlannerNode.__new__(MissionPlannerNode)
drone = MockDrone()


def can_arm(percent):
    test_drone = MockDrone()
    test_drone.battery_percent = percent
    return test_drone.arm()


print(
    json.dumps(
        {
            "patterns": [
                {
                    "pattern": pattern,
                    "radius": radius,
                    "points": [
                        [point.x, point.y, point.z]
                        for point in getattr(planner, f"_generate_{pattern}_pattern")(
                            {"radius": radius}, 40
                        )
                    ],
                }
                for pattern in PATTERNS
                for radius in RADII
            ],
            "templates": {
                name: MissionTemplates.get_template(name)
                for name in MissionTemplates.list_templates()
            },
            "limits": {
                "maxAltitude": drone.geofence["max_altitude"],
                "maxDistance": drone.geofence["max_distance"],
                "minBatteryToArm": next(
                    percent for percent in range(101) if can_arm(percent)
                ),
                "batteryToFlyHome": drone.rtl_battery_threshold,
                "batteryDrainPerSecond": drone.battery_drain_rate,
                "climbSpeed": drone.climb_rate,
                "horizontalSpeed": drone.horizontal_speed,
            },
        }
    )
)
