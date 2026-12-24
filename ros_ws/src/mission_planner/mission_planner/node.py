#!/usr/bin/env python3

import enum
import json
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64, String
from vision_msgs.msg import Detection2DArray


class MissionState(enum.Enum):
    IDLE = 0
    PLANNING = 1
    ARMING = 2
    TAKEOFF = 3
    EXECUTING = 4
    LANDING = 5
    PAUSED = 6
    COMPLETED = 7
    ABORTED = 8


# Seconds without getting closer to the target before the mission is given up
STALL_LIMIT = 30


def _is_number(value, low: float, high: float) -> bool:
    """True for a real number in range. JSON can hold NaN, text and booleans."""
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and low <= value <= high
    )


def _point(x: float, y: float, z: float) -> Point:
    """Build a Point from any number. ROS rejects whole numbers sent as int."""
    return Point(x=float(x), y=float(y), z=float(z))


class MissionPlannerNode(Node):
    """
    ROS2 node that executes structured mission plans received from the LLM agent.
    Coordinates with navigation_bridge and perception nodes to execute missions.
    """

    def __init__(self):
        super().__init__("mission_planner_node")

        # State management
        self.current_state = MissionState.IDLE
        self.current_mission = None
        self.waypoints = []
        self.current_waypoint_index = 0
        self.detected_objects = []
        self.reached_count = 0
        self.position = None
        self.target = None  # Where the drone was last sent
        self.closest = math.inf
        self.stalled_for = 0
        self.drone_mode = None
        self.stopped_at = -math.inf

        # Create subscribers
        self.mission_subscriber = self.create_subscription(
            String, "mission_plan", self.mission_callback, 10
        )

        self.detection_subscriber = self.create_subscription(
            Detection2DArray, "detected_objects", self.detection_callback, 10
        )

        self.stop_subscriber = self.create_subscription(
            Float64, "emergency_stop", self.stop_callback, 10
        )

        self.status_subscriber = self.create_subscription(
            String, "navigation/status", self.navigation_status_callback, 10
        )

        self.position_subscriber = self.create_subscription(
            Point, "navigation/current_position", self.position_callback, 10
        )

        # Create publishers
        self.start_publisher = self.create_publisher(
            Float64, "navigation/start_mission", 10
        )

        self.waypoint_publisher = self.create_publisher(
            Point, "navigation/waypoint", 10
        )

        self.mission_status_publisher = self.create_publisher(
            String, "mission_status", 10
        )

        # Navigation control publishers
        self.arm_publisher = self.create_publisher(Bool, "navigation/arm", 10)
        self.takeoff_publisher = self.create_publisher(
            Float32, "navigation/takeoff", 10
        )
        self.land_publisher = self.create_publisher(Bool, "navigation/land", 10)
        self.rtl_publisher = self.create_publisher(Bool, "navigation/rtl", 10)

        # Create timer for mission execution
        self.execution_timer = self.create_timer(1.0, self.execute_mission_step)

        self.get_logger().info("Mission Planner Node initialized")

    def stop_callback(self, msg):
        """Drop the mission. The navigation bridge lands the drone.

        The message is the time of the stop. Plans carry the time their sentence
        was sent, so a slow plan for an older sentence cannot take off, whatever
        order the messages arrive in.
        """
        self.get_logger().warn("Emergency stop")
        self.stopped_at = msg.data
        self.end_mission(MissionState.ABORTED, "Emergency stop, landing now")

    def end_mission(self, state, message):
        """Forget the mission. Nothing more is sent to the drone."""
        self.current_state = state
        self.current_mission = None
        self.waypoints = []
        self.current_waypoint_index = 0
        self.target = None
        self.publish_status(message)

    def mission_callback(self, msg):
        """Process new mission plan from LLM agent."""
        try:
            mission_data = json.loads(msg.data)

            # Validate mission plan
            if not self.validate_mission_plan(mission_data):
                self.publish_status("Invalid mission plan received")
            elif mission_data.get("sent_at", 0.0) <= self.stopped_at:
                self.publish_status("Ignored a plan from before the emergency stop")
            else:
                self.get_logger().info(
                    f"Received mission plan: {mission_data['mission_type']}"
                )
                # The bridge compares this with the time of the last stop itself
                self.start_publisher.publish(
                    Float64(data=float(mission_data.get("sent_at", 0.0)))
                )
                self.current_mission = mission_data
                self.target = None
                self.current_state = MissionState.PLANNING
                self.publish_status("Mission accepted, beginning planning")

        except json.JSONDecodeError:
            self.get_logger().error("Failed to parse mission plan JSON")
            self.publish_status("Error: Invalid mission format")

    def detection_callback(self, msg):
        """Process detection results from perception node."""
        if self.current_state == MissionState.EXECUTING and self.current_mission:
            # Check if detected objects match mission targets
            for detection in msg.detections:
                for result in detection.results:
                    self.get_logger().info(
                        f"Detected: {result.id} with confidence {result.score}"
                    )
                    # TODO: Match against mission target_description

    def execute_mission_step(self):
        """Execute mission steps based on current state."""
        if self.current_state == MissionState.PLANNING:
            self.plan_mission()
        elif self.current_state == MissionState.ARMING:
            self.arm_drone()
        elif self.current_state == MissionState.TAKEOFF:
            self.takeoff()
        elif self.current_state == MissionState.EXECUTING:
            self.check_progress()
        elif self.current_state == MissionState.LANDING:
            self.land_drone()

    def plan_mission(self):
        """Plan mission execution based on mission type and parameters."""
        if not self.current_mission:
            return

        self.get_logger().info(
            f"Planning {self.current_mission['mission_type']} mission"
        )

        # Generate waypoints based on flight pattern
        params = self.current_mission["parameters"]
        altitude = params["altitude"]
        coverage_area = params["coverage_area"]

        if self.current_mission["flight_pattern"] == "grid":
            self.waypoints = self._generate_grid_pattern(coverage_area, altitude)
        elif self.current_mission["flight_pattern"] == "spiral":
            self.waypoints = self._generate_spiral_pattern(coverage_area, altitude)
        elif self.current_mission["flight_pattern"] == "perimeter":
            self.waypoints = self._generate_perimeter_pattern(coverage_area, altitude)
        elif self.current_mission["flight_pattern"] == "zigzag":
            self.waypoints = self._generate_zigzag_pattern(coverage_area, altitude)
        elif self.current_mission["flight_pattern"] == "circle":
            self.waypoints = self._generate_circle_pattern(coverage_area, altitude)
        elif self.current_mission["flight_pattern"] == "polygon":
            self.waypoints = self._generate_polygon_pattern(coverage_area, altitude)
        else:
            # Default to single point
            self.waypoints = [_point(x=0, y=0, z=altitude)]

        self.current_waypoint_index = 0
        self.reached_count = 0
        self.get_logger().info(f"Generated {len(self.waypoints)} waypoints")

        # Start execution
        self.current_state = MissionState.ARMING
        self.publish_status(
            f"Mission planned with {len(self.waypoints)} waypoints, arming drone"
        )

    def arm_drone(self):
        """Arm the drone for flight."""
        self.get_logger().info("Arming drone")
        arm_msg = Bool()
        arm_msg.data = True
        self.arm_publisher.publish(arm_msg)

        # The bridge reports arm_failed if this does not work
        self.current_state = MissionState.TAKEOFF
        self.publish_status("Arming, takeoff is next")

    def takeoff(self):
        """Command drone to takeoff, then wait for it to reach altitude."""
        if self.target:
            self.check_progress()
            return

        altitude = float(self.current_mission["parameters"]["altitude"])
        self.get_logger().info(f"Taking off to {altitude}m")
        self.watch(None, None, altitude)
        self.takeoff_publisher.publish(Float32(data=altitude))
        self.publish_status(f"Taking off to {altitude:g} m")

    def fly_to_next_waypoint(self):
        """Send the current waypoint, or start landing after the last one."""
        total = len(self.waypoints)
        if self.current_waypoint_index >= total:
            self.target = None
            self.current_state = MissionState.LANDING
            self.publish_status(
                f"Reached {self.reached_count} of {total} waypoints, landing"
            )
            return

        waypoint = self.waypoints[self.current_waypoint_index]
        self.watch(waypoint.x, waypoint.y, waypoint.z)
        self.waypoint_publisher.publish(waypoint)
        self.publish_status(
            f"Flying to waypoint {self.current_waypoint_index + 1} of {total}"
        )

    def land_drone(self):
        """Land the drone, then wait until it is down."""
        if self.target:
            self.check_progress()
            return

        self.get_logger().info("Landing drone")
        self.watch(None, None, 0.0)
        self.land_publisher.publish(Bool(data=True))

    def watch(self, x, y, z):
        """Remember where the drone is headed. None means straight up or down."""
        self.target = (x, y, z)
        self.closest = math.inf
        self.stalled_for = 0

    def check_progress(self):
        """Land if the drone has stopped getting closer to its target."""
        if self.position:
            distance = math.hypot(
                *(
                    now - goal
                    for now, goal in zip(self.position, self.target, strict=True)
                    if goal is not None
                )
            )
            if distance < self.closest - 0.5:
                self.closest = distance
                self.stalled_for = 0
                return

        self.stalled_for += 1
        if self.stalled_for >= STALL_LIMIT:
            self.land_publisher.publish(Bool(data=True))
            self.end_mission(
                MissionState.ABORTED, f"No progress for {STALL_LIMIT} s, landing here"
            )

    def position_callback(self, msg):
        """Keep the drone's position, to see whether it is getting anywhere."""
        self.position = (msg.x, msg.y, msg.z)

    def navigation_status_callback(self, msg):
        """Move the mission on when the bridge says what the drone did."""
        status = json.loads(msg.data)
        action = status.get("action")
        # A new sentence can arrive in the air, so planning and arming count too
        flying = self.current_state in (
            MissionState.PLANNING,
            MissionState.ARMING,
            MissionState.TAKEOFF,
            MissionState.EXECUTING,
        )

        if action == "mode_change":
            mode = self.drone_mode = status["mode"]
            if flying and mode == "RTL":
                message = "The drone is flying home by itself"
                if self.current_state == MissionState.EXECUTING:
                    total = len(self.waypoints)
                    message += f" after {self.reached_count} of {total} waypoints"
                self.end_mission(MissionState.ABORTED, message)
            elif flying and mode == "LAND":
                self.end_mission(MissionState.ABORTED, "The drone is landing by itself")
            elif self.current_state == MissionState.LANDING and mode == "MANUAL":
                self.end_mission(
                    MissionState.COMPLETED,
                    f"Landed. Reached {self.reached_count} of "
                    f"{len(self.waypoints)} waypoints",
                )
        elif flying and action in (
            "arm_failed",
            "arm_rejected",
            "takeoff_failed",
            "takeoff_rejected",
        ):
            reason = status["reason"].replace("_", " ")
            self.end_mission(MissionState.ABORTED, f"Could not take off: {reason}")
            # It may still be up there from the last mission
            if self.drone_mode not in ("LAND", "RTL"):
                self.land_publisher.publish(Bool(data=True))
        elif action == "takeoff_complete":
            if self.current_state == MissionState.TAKEOFF and self.target:
                self.current_state = MissionState.EXECUTING
                self.fly_to_next_waypoint()
        elif action in ("waypoint_reached", "waypoint_rejected"):
            self.waypoint_answered(status)

    def waypoint_answered(self, status):
        """Go to the next waypoint, unless this answer is about an older one."""
        position = status.get("position", {})
        if self.current_state != MissionState.EXECUTING or self.target != (
            position.get("x"),
            position.get("y"),
            position.get("z"),
        ):
            return

        if status["action"] == "waypoint_reached":
            self.reached_count += 1
        elif status["reason"] != "geofence_violation":
            self.land_publisher.publish(Bool(data=True))
            self.end_mission(
                MissionState.ABORTED, "The drone stopped taking waypoints, landing"
            )
            return
        # A waypoint outside the fence is skipped and shows up in the final count

        self.current_waypoint_index += 1
        self.fly_to_next_waypoint()

    def validate_mission_plan(self, mission_data):
        """Validate mission plan structure and safety parameters."""
        if not isinstance(mission_data, dict):
            self.get_logger().error("Mission plan is not an object")
            return False

        required_fields = [
            "mission_type",
            "target_description",
            "flight_pattern",
            "parameters",
            "safety",
        ]

        # Check required fields
        for field in required_fields:
            if field not in mission_data:
                self.get_logger().error(f"Missing required field: {field}")
                return False

        if not _is_number(mission_data.get("sent_at", 0.0), 0, 1e12):
            self.get_logger().error("Invalid sent_at")
            return False

        parameters = mission_data["parameters"]
        if not isinstance(parameters, dict):
            self.get_logger().error("Invalid parameters")
            return False

        # Validate altitude limits
        altitude = parameters.get("altitude")
        if not _is_number(altitude, 10, 120):
            self.get_logger().error(f"Invalid altitude: {altitude}")
            return False

        area = parameters.get("coverage_area")
        if not isinstance(area, dict) or not _is_number(
            area.get("radius", 100), 1, 500
        ):
            self.get_logger().error(f"Invalid coverage area: {area}")
            return False

        vertices = area.get("vertices", [])
        if not isinstance(vertices, list) or not all(
            isinstance(vertex, dict)
            and _is_number(vertex.get("x", 0), -10_000, 10_000)
            and _is_number(vertex.get("y", 0), -10_000, 10_000)
            for vertex in vertices
        ):
            self.get_logger().error(f"Invalid polygon corners: {vertices}")
            return False

        return True

    def publish_status(self, status_message):
        """Publish mission status update."""
        status_msg = String()
        status_msg.data = json.dumps(
            {"state": self.current_state.name, "message": status_message}
        )
        self.mission_status_publisher.publish(status_msg)

    def _generate_grid_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate grid pattern waypoints."""
        waypoints = []
        radius = coverage_area.get("radius", 100)

        # Simple grid with 20m spacing
        spacing = 20
        num_lines = max(1, int(radius * 2 / spacing))

        for i in range(num_lines):
            y = -radius + i * spacing
            if i % 2 == 0:
                # Left to right
                waypoints.append(_point(x=-radius, y=y, z=altitude))
                waypoints.append(_point(x=radius, y=y, z=altitude))
            else:
                # Right to left
                waypoints.append(_point(x=radius, y=y, z=altitude))
                waypoints.append(_point(x=-radius, y=y, z=altitude))

        return waypoints

    def _generate_spiral_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate spiral pattern waypoints."""
        waypoints = []
        radius = coverage_area.get("radius", 100)

        # Archimedean spiral
        num_points = 20
        for i in range(num_points):
            angle = i * 2 * math.pi / 5  # 5 revolutions
            r = (i / num_points) * radius
            x = r * math.cos(angle)
            y = r * math.sin(angle)
            waypoints.append(_point(x=x, y=y, z=altitude))

        return waypoints

    def _generate_perimeter_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate perimeter pattern waypoints."""
        waypoints = []
        radius = coverage_area.get("radius", 100)

        # Square perimeter
        waypoints.append(_point(x=-radius, y=-radius, z=altitude))
        waypoints.append(_point(x=radius, y=-radius, z=altitude))
        waypoints.append(_point(x=radius, y=radius, z=altitude))
        waypoints.append(_point(x=-radius, y=radius, z=altitude))
        waypoints.append(_point(x=-radius, y=-radius, z=altitude))  # Close the loop

        return waypoints

    def _generate_zigzag_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate zigzag pattern waypoints for efficient area coverage."""
        waypoints = []
        radius = coverage_area.get("radius", 100)

        # Zigzag with tighter spacing for thorough coverage
        spacing = 10  # 10m between lines
        num_lines = max(1, int(radius * 2 / spacing))
        # Intermediate points for smoother zigzag, 20m apart
        steps = [i * 20 for i in range(int(radius * 2 / 20) + 1)]

        for i in range(num_lines):
            y = -radius + i * spacing
            # Every other line runs in the reverse direction
            start, direction = (-radius, 1) if i % 2 == 0 else (radius, -1)
            for step in steps:
                waypoints.append(_point(x=start + direction * step, y=y, z=altitude))

        return waypoints

    def _generate_circle_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate circular orbit pattern for target inspection."""
        waypoints = []
        radius = coverage_area.get("radius", 50)  # Orbit radius

        # Generate 36 points for smooth circle (10-degree intervals)
        num_points = 36
        for i in range(num_points + 1):  # +1 to close the circle
            angle = (i * 2 * math.pi) / num_points
            x = radius * math.cos(angle)
            y = radius * math.sin(angle)
            waypoints.append(_point(x=x, y=y, z=altitude))

        return waypoints

    def _generate_polygon_pattern(self, coverage_area: dict, altitude: float) -> list:
        """Generate polygon pattern from user-defined vertices."""
        waypoints = []

        # Check if vertices are provided
        vertices = coverage_area.get("vertices", [])
        if not vertices:
            # Default to hexagon if no vertices provided
            radius = coverage_area.get("radius", 100)
            num_sides = 6
            for i in range(num_sides + 1):  # +1 to close the polygon
                angle = (i * 2 * math.pi) / num_sides
                x = radius * math.cos(angle)
                y = radius * math.sin(angle)
                waypoints.append(_point(x=x, y=y, z=altitude))
        else:
            # Use provided vertices
            for vertex in vertices:
                waypoints.append(
                    _point(x=vertex.get("x", 0), y=vertex.get("y", 0), z=altitude)
                )
            # Close the polygon
            if len(waypoints) > 0:
                waypoints.append(waypoints[0])

        return waypoints


def main(args=None):
    rclpy.init(args=args)
    node = MissionPlannerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
