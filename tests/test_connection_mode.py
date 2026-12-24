"""The bridge only says "real" once a real drone is connected."""

import json
import unittest
from unittest import mock

import ros_stubs
from flight import FlightTest, NavigationBridgeNode


class ConnectionModeTest(FlightTest):
    def ask(self, mock_drone):
        return self.graph.services["set_connection_mode"](
            ros_stubs.SetBool.Request(data=mock_drone), ros_stubs.SetBool.Response()
        )

    def test_real_is_refused_and_the_flight_goes_on(self):
        self.start()
        self.say("Count cars")
        self.graph.run(8)
        drone = self.bridge.drone
        before = len(self.graph.data("navigation/status"))

        answer = self.ask(mock_drone=False)

        self.assertFalse(answer.success)
        self.assertIn("No real drone is connected", answer.message)
        self.assertIs(self.bridge.drone, drone)
        self.assertTrue(self.bridge.drone.is_armed)
        self.assertEqual(self.graph.data("navigation/status")[before:], [])

    def test_mock_is_accepted(self):
        self.start()
        self.assertTrue(self.ask(mock_drone=True).success)

    def test_status_mode_is_always_a_flight_mode(self):
        """The dashboard shows `mode` as the flight mode."""
        self.start()
        self.ask(mock_drone=False)
        self.ask(mock_drone=True)
        self.say("Count cars")
        self.graph.run(8)

        statuses = [json.loads(text) for text in self.graph.data("navigation/status")]
        modes = {status["mode"] for status in statuses if "mode" in status}
        self.assertEqual(modes, {"GUIDED"})

    def test_starting_without_the_mock_still_gives_a_drone_that_moves(self):
        ros_stubs.new_graph()
        with mock.patch.object(ros_stubs.Node, "parameters", {"use_mock": False}):
            bridge = NavigationBridgeNode()
        bridge.drone.arm()
        bridge.drone.takeoff(20)

        ros_stubs.GRAPH.run(5)

        self.assertGreater(bridge.drone.position["alt"], 5)


if __name__ == "__main__":
    unittest.main()
