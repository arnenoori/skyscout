#!/usr/bin/env python3

import json
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float64, String
from std_srvs.srv import SetBool

from .mock_drone import MockDrone


class NavigationBridgeNode(Node):
    """
    ROS2 node that bridges between mission planner and PX4/MAVLink.
    Handles low-level drone control commands and telemetry.
    """

    def __init__(self):
        super().__init__("navigation_bridge_node")

        # Declare parameters
        self.declare_parameter(
            "connection_string", "mock"
        )  # "mock" or real MAVLink connection
        self.declare_parameter("system_id", 1)
        self.declare_parameter("component_id", 1)
        self.declare_parameter("use_mock", True)  # Use mock drone by default

        # Get parameters
        self.connection_string = self.get_parameter("connection_string").value
        self.use_mock = self.get_parameter("use_mock").value

        # Initialize drone interface
        # TODO: Implement real MAVLink connection. Until then it is always the mock.
        if not self.use_mock:
            self.get_logger().warn("Real MAVLink not implemented yet, using mock")
            self.use_mock = True
        self.drone = MockDrone()
        self.last_mode = self.drone.mode
        # The status to publish once the drone reaches its current target
        self.arrival_status = None

        # Create subscribers
        self.waypoint_subscriber = self.create_subscription(
            Point, "navigation/waypoint", self.waypoint_callback, 10
        )

        self.arm_subscriber = self.create_subscription(
            Bool, "navigation/arm", self.arm_callback, 10
        )

        self.takeoff_subscriber = self.create_subscription(
            Float32, "navigation/takeoff", self.takeoff_callback, 10
        )

        self.land_subscriber = self.create_subscription(
            Bool, "navigation/land", self.land_callback, 10
        )

        self.rtl_subscriber = self.create_subscription(
            Bool, "navigation/rtl", self.rtl_callback, 10
        )

        self.simulate_subscriber = self.create_subscription(
            String, "navigation/simulate", self.simulate_callback, 10
        )

        # Both messages are times. A mission only clears an older stop.
        self.stopped = False
        self.stopped_at = -math.inf
        self.stop_subscriber = self.create_subscription(
            Float64, "emergency_stop", self.stop_callback, 10
        )
        self.start_subscriber = self.create_subscription(
            Float64, "navigation/start_mission", self.start_callback, 10
        )

        # Create publishers
        self.position_publisher = self.create_publisher(
            Point, "navigation/current_position", 10
        )

        self.battery_publisher = self.create_publisher(
            Float32, "navigation/battery_level", 10
        )

        self.status_publisher = self.create_publisher(String, "navigation/status", 10)

        self.armed_publisher = self.create_publisher(Bool, "navigation/armed", 10)

        # Create timer for telemetry updates
        self.telemetry_timer = self.create_timer(0.1, self.publish_telemetry)  # 10Hz

        # Create timer for mock drone updates
        self.update_timer = self.create_timer(0.05, self.update_drone)  # 20Hz

        # Create service for switching connection mode
        self.mode_service = self.create_service(
            SetBool, "set_connection_mode", self.set_connection_mode_callback
        )

        self.get_logger().info("Navigation Bridge initialized")

    def stop_callback(self, msg):
        """Land now and refuse flight commands until a newer mission starts."""
        self.get_logger().warn("Emergency stop, landing")
        self.stopped = True
        self.stopped_at = msg.data
        self.drone.land()
        self.publish_status({"action": "emergency_stop"})

    def start_callback(self, msg):
        """A new mission. The message is when its sentence was sent."""
        if msg.data > self.stopped_at:
            self.stopped = False

    def _refused(self, command):
        """Refuse a late command from the mission that was stopped."""
        if self.stopped:
            self.publish_status(
                {"action": f"{command}_rejected", "reason": "emergency_stop"}
            )
        return self.stopped

    def waypoint_callback(self, msg):
        """Handle waypoint navigation commands."""
        if self._refused("waypoint"):
            return

        self.get_logger().info(f"Received waypoint: x={msg.x}, y={msg.y}, z={msg.z}")

        # Convert local coordinates to GPS (simplified)
        # In real implementation, this would use proper coordinate transformation
        lat = self.drone.home_position["lat"] + (msg.y / 111111.0)
        lon = self.drone.home_position["lon"] + (msg.x / 111111.0)
        alt = msg.z

        # The planner matches answers to waypoints by position
        position = {"x": msg.x, "y": msg.y, "z": msg.z}

        if self.drone.goto(lat, lon, alt):
            self.arrival_status = {"action": "waypoint_reached", "position": position}
            self.publish_status({"action": "waypoint_accepted", "position": position})
        else:
            if not self.drone.is_armed:
                reason = "not_armed"
            elif self.drone.is_coming_down:
                reason = "coming_down"
            else:
                reason = "geofence_violation"
            self.publish_status(
                {"action": "waypoint_rejected", "position": position, "reason": reason}
            )

    def arm_callback(self, msg):
        """Handle arm/disarm commands."""
        if msg.data and self._refused("arm"):
            return

        if msg.data:
            self.get_logger().info("Arming drone")
            success = self.drone.arm()
            if success:
                self.publish_status({"action": "armed", "success": True})
            else:
                self.publish_status(
                    {
                        "action": "arm_failed",
                        "reason": "low_battery"
                        if self.drone.battery_percent < 25
                        else "unknown",
                    }
                )
        else:
            self.get_logger().info("Disarming drone")
            success = self.drone.disarm()
            if success:
                self.publish_status({"action": "disarmed", "success": True})
            else:
                self.publish_status(
                    {
                        "action": "disarm_failed",
                        "reason": "in_flight"
                        if self.drone.position["alt"] > 0.5
                        else "unknown",
                    }
                )

    def takeoff_callback(self, msg):
        """Handle takeoff command."""
        if self._refused("takeoff"):
            return

        altitude = msg.data
        self.get_logger().info(f"Taking off to {altitude}m")

        success = self.drone.takeoff(altitude)
        if success:
            self.arrival_status = {"action": "takeoff_complete"}
            self.publish_status(
                {"action": "takeoff_initiated", "target_altitude": altitude}
            )
        else:
            self.publish_status(
                {
                    "action": "takeoff_failed",
                    "reason": "not_armed" if not self.drone.is_armed else "unknown",
                }
            )

    def land_callback(self, msg):
        """Handle land command."""
        self.get_logger().info("Landing drone")
        success = self.drone.land()
        if success:
            self.publish_status({"action": "landing_initiated"})

    def rtl_callback(self, msg):
        """Handle return-to-launch command."""
        self.get_logger().info("Return to launch")
        success = self.drone.return_to_launch()
        if success:
            self.publish_status({"action": "rtl_initiated"})

    def publish_telemetry(self):
        """Publish current telemetry data."""
        telemetry = self.drone.get_telemetry()

        # Publish position
        position_msg = Point()
        # Convert GPS to local coordinates (simplified)
        position_msg.x = (
            telemetry["position"]["lon"] - self.drone.home_position["lon"]
        ) * 111111.0
        position_msg.y = (
            telemetry["position"]["lat"] - self.drone.home_position["lat"]
        ) * 111111.0
        position_msg.z = float(telemetry["position"]["alt"])
        self.position_publisher.publish(position_msg)

        # Publish battery
        battery_msg = Float32()
        battery_msg.data = float(telemetry["battery_percent"])
        self.battery_publisher.publish(battery_msg)

        # Publish armed status
        armed_msg = Bool()
        armed_msg.data = telemetry["armed"]
        self.armed_publisher.publish(armed_msg)

    def update_drone(self):
        """Update mock drone state and report what changed."""
        self.drone.update()

        if self.drone.mode != self.last_mode:
            self.last_mode = self.drone.mode
            self.get_logger().info(f"Mode changed to {self.last_mode.value}")
            self.publish_status({"action": "mode_change", "mode": self.last_mode.value})

        if self.drone.is_coming_down:
            self.arrival_status = None
        elif self.arrival_status and self.drone.target_reached:
            arrival, self.arrival_status = self.arrival_status, None
            self.publish_status(arrival)

    def publish_status(self, status_data):
        """Publish navigation status update."""
        status_msg = String()
        status_msg.data = json.dumps(status_data)
        self.status_publisher.publish(status_msg)

        # Also log the status
        self.get_logger().debug(f"Status: {status_data}")

    def set_connection_mode_callback(self, request, response):
        """Switch between the mock and a real drone. True asks for the mock.

        There is no MAVLink connection yet, so asking for the real drone is
        refused and the mock drone keeps flying as it was.
        """
        response.success = bool(request.data)
        if request.data:
            response.message = "Using the mock drone"
        else:
            response.message = (
                "No real drone is connected. MAVLink is not built yet, "
                "so this is still the mock drone."
            )
            self.get_logger().warn(response.message)
        return response

    def simulate_callback(self, msg):
        """Handle simulation commands for mock drone."""
        if not self.use_mock:
            self.get_logger().warn("Simulation commands only work in mock mode")
            return

        command = msg.data
        if command.startswith("SIMULATE:"):
            parts = command.split(":")
            if len(parts) >= 2:
                scenario = parts[1]
                value = parts[2] if len(parts) > 2 else None

                if scenario == "OBSTACLE" and value == "AHEAD":
                    # The drone stops short, so it never arrives
                    self.arrival_status = None

                if hasattr(self.drone, "simulate_scenario"):
                    self.drone.simulate_scenario(scenario, value)
                    self.get_logger().info(f"Simulated scenario: {scenario} = {value}")

                    # Publish status update
                    self.publish_status(
                        {"action": "simulation", "scenario": scenario, "value": value}
                    )


def main(args=None):
    rclpy.init(args=args)
    node = NavigationBridgeNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
