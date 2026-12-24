#!/usr/bin/env python3

import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, String


class CommandInterfaceNode(Node):
    """
    ROS2 node for receiving natural language commands and forwarding them
    to the LLM agent for processing.
    """

    def __init__(self):
        super().__init__("command_interface_node")

        # Create publisher for forwarding commands
        self.command_publisher = self.create_publisher(
            String, "natural_language_command", 10
        )

        # Create publisher for simulation commands
        self.simulation_publisher = self.create_publisher(
            String, "navigation/simulate", 10
        )

        # Create publisher for the emergency stop, which skips the LLM agent
        self.stop_publisher = self.create_publisher(Float64, "emergency_stop", 10)

        self.last_time = 0.0

        # Create subscriber for receiving commands from web interface
        self.web_command_subscriber = self.create_subscription(
            String, "web_command", self.web_command_callback, 10
        )

        self.get_logger().info("Command Interface Node initialized")

    def now(self):
        """The time, always later than the last answer even if the clock jumps.

        Stops and sentences are told apart by age, so two must never tie.
        """
        self.last_time = max(time.time(), self.last_time + 1e-3)
        return self.last_time

    def web_command_callback(self, msg):
        """Process incoming commands from web interface."""
        command = msg.data
        self.get_logger().info(f"Received command: {command}")

        if command.strip().upper() == "EMERGENCY STOP":
            self.stop_publisher.publish(Float64(data=self.now()))
            self.get_logger().warn("Emergency stop sent")
        elif command.startswith("SIMULATE:"):
            # Forward simulation commands to navigation
            self.simulation_publisher.publish(msg)
            self.get_logger().info(f"Forwarded simulation command: {command}")
        else:
            # Forward regular commands to LLM agent
            sentence = {"text": command, "sent_at": self.now()}
            self.command_publisher.publish(String(data=json.dumps(sentence)))
            self.get_logger().info("Command forwarded to LLM agent")


def main(args=None):
    rclpy.init(args=args)
    node = CommandInterfaceNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Node interrupted by user")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
