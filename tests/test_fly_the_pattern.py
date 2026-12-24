"""The mission lasts as long as the flight, and ends safely when it cannot go on."""

import importlib
import json
import unittest

import ros_stubs
from flight import FlightTest, plan

MissionTemplates = importlib.import_module(
    "llm_agent.mission_templates"
).MissionTemplates


class FlyThePatternTest(FlightTest):
    def setUp(self):
        super().setUp()
        self.start()

    def fly(self, mission, seconds):
        self.graph.publish("mission_plan", ros_stubs.String(data=json.dumps(mission)))
        self.graph.run(seconds)

    def status(self):
        return json.loads(self.graph.data("mission_status")[-1])

    def reached(self):
        statuses = [json.loads(text) for text in self.graph.data("navigation/status")]
        return [s for s in statuses if s["action"] == "waypoint_reached"]

    def simulate(self, command):
        self.graph.publish("web_command", ros_stubs.String(data=command))
        self.graph.deliver()

    def waypoints_sent(self):
        return len(self.graph.messages("navigation/waypoint"))

    def test_quick_search_reaches_all_20_waypoints_then_lands(self):
        self.fly(MissionTemplates.quick_search(), 900)

        self.assertEqual(len(self.reached()), 20)
        farthest = max(
            abs(complex(point.x, point.y))
            for point in self.graph.messages("navigation/current_position")
        )
        self.assertGreater(farthest, 185)
        self.assertEqual(self.waypoints_sent(), 20)
        self.assertEqual(self.status()["message"], "Landed. Reached 20 of 20 waypoints")
        self.assertEqual(self.status()["state"], "COMPLETED")
        self.assertFalse(self.bridge.drone.is_armed)

    def test_one_battery_is_enough_for_every_template(self):
        for name in MissionTemplates.list_templates():
            with self.subTest(template=name):
                self.start()
                self.fly(MissionTemplates.get_template(name), 900)
                self.assertEqual(self.status()["state"], "COMPLETED")

    def test_waypoints_wait_for_the_takeoff_altitude(self):
        self.fly(plan("circle", altitude=60), 20)
        self.assertEqual(self.waypoints_sent(), 0)

        self.graph.run(10)
        self.assertGreater(self.waypoints_sent(), 0)

    def test_a_waypoint_where_the_drone_already_is_counts(self):
        spot = {"x": 0.0, "y": 0.0}
        self.fly(plan("polygon", vertices=[spot, spot, spot]), 60)

        self.assertEqual(len(self.reached()), 4)
        self.assertEqual(self.status()["state"], "COMPLETED")

    def test_waypoints_outside_the_fence_are_skipped(self):
        # The corners are 636 m from home, the fence is 500 m.
        self.fly(plan("perimeter", radius=450), 60)

        messages = [json.loads(m)["message"] for m in self.graph.data("mission_status")]
        self.assertIn("Reached 0 of 5 waypoints, landing", messages)
        self.assertEqual(messages[-1], "Landed. Reached 0 of 5 waypoints")
        self.assertFalse(self.bridge.drone.is_armed)

    def test_gps_loss_lands_where_it_is(self):
        self.fly(plan("circle"), 25)
        spot = self.graph.messages("navigation/current_position")[-1]
        sent = self.waypoints_sent()

        self.simulate("SIMULATE:GPS:LOST")
        self.graph.run(30)

        landed = self.graph.messages("navigation/current_position")[-1]
        self.assertAlmostEqual(landed.x, spot.x, delta=1)
        self.assertAlmostEqual(landed.y, spot.y, delta=1)
        self.assertFalse(self.bridge.drone.is_armed)
        self.assertEqual(self.waypoints_sent(), sent)
        self.assertEqual(self.status()["state"], "ABORTED")

    def test_low_battery_flies_home_and_stays_home(self):
        self.fly(plan("circle"), 40)
        sent = self.waypoints_sent()

        self.simulate("SIMULATE:BATTERY:15")
        self.graph.run(0.5)
        self.assertEqual(self.bridge.drone.mode.value, "RTL")
        self.assertRegex(self.status()["message"], r"home by itself after \d+ of 37 ")
        self.assertFalse(self.bridge.drone.goto(37.4419, -122.1430, 30))
        self.graph.run(90)

        home = self.graph.messages("navigation/current_position")[-1]
        self.assertLess(abs(complex(home.x, home.y)), 1)
        self.assertFalse(self.bridge.drone.is_armed)
        self.assertEqual(self.waypoints_sent(), sent)
        self.assertEqual(self.status()["state"], "ABORTED")

    def test_a_drone_that_stops_moving_is_landed(self):
        self.fly(plan("circle"), 25)
        self.simulate("SIMULATE:OBSTACLE:AHEAD")

        self.graph.run(25)
        self.assertEqual(self.status()["state"], "EXECUTING")
        self.graph.run(40)

        self.assertEqual(self.status()["state"], "ABORTED")
        self.assertFalse(self.bridge.drone.is_armed)

    def test_a_drone_that_cannot_arm_ends_the_mission(self):
        self.simulate("SIMULATE:BATTERY:22")
        self.fly(plan("circle"), 5)

        self.assertEqual(self.status()["state"], "ABORTED")
        self.assertIn("low battery", self.status()["message"])

    def test_gps_loss_wins_from_a_new_sentence_in_the_air(self):
        for wait in (0.5, 1.5):  # still planning, then about to arm
            with self.subTest(wait=wait):
                self.start()
                self.fly(plan("circle"), 25)
                self.fly(plan("spiral"), wait)

                self.simulate("SIMULATE:GPS:LOST")
                self.graph.run(30)

                self.assertFalse(self.bridge.drone.is_armed)
                self.assertLess(self.bridge.drone.position["alt"], 0.1)
                self.assertEqual(self.status()["state"], "ABORTED")

    def test_a_new_sentence_with_too_little_battery_brings_the_drone_down(self):
        self.fly(plan("circle"), 25)
        self.simulate("SIMULATE:BATTERY:24")

        self.fly(plan("spiral"), 30)

        self.assertIn("low battery", self.status()["message"])
        self.assertFalse(self.bridge.drone.is_armed)
        self.assertLess(self.bridge.drone.position["alt"], 0.1)

    def test_a_new_sentence_does_not_stop_the_flight_home(self):
        self.fly(plan("circle"), 40)
        self.simulate("SIMULATE:BATTERY:15")
        self.graph.run(0.5)

        self.fly(plan("spiral"), 90)

        home = self.graph.messages("navigation/current_position")[-1]
        self.assertLess(abs(complex(home.x, home.y)), 1)
        self.assertFalse(self.bridge.drone.is_armed)

    def test_an_obstacle_does_not_stop_the_flight_home(self):
        self.fly(plan("circle"), 40)
        self.simulate("SIMULATE:BATTERY:15")
        self.graph.run(2)
        self.simulate("SIMULATE:OBSTACLE:AHEAD")
        self.graph.run(90)

        self.assertFalse(self.bridge.drone.is_armed)
        self.assertLess(self.bridge.drone.position["alt"], 0.1)

    def test_a_new_plan_in_the_air_replaces_the_old_one(self):
        self.fly(plan("circle"), 25)
        self.fly(plan("polygon", vertices=[{"x": 0.0, "y": 0.0}]), 90)

        self.assertEqual(self.status()["state"], "COMPLETED")


if __name__ == "__main__":
    unittest.main()
