"""The stop button lands the drone, and nothing already on its way undoes it."""

import json
import unittest
from unittest import mock

import ros_stubs
from flight import FlightTest, MissionPlannerNode, plan


class EmergencyStopTest(FlightTest):
    def setUp(self):
        super().setUp()
        self.start(OPENAI_API_KEY="placeholder")
        ros_stubs.FakeOpenAI.reply = json.dumps(plan("spiral"))

    def state(self):
        return json.loads(self.graph.data("mission_status")[-1])["state"]

    def test_stop_never_reaches_the_language_model(self):
        for words in ("EMERGENCY STOP", " emergency stop \n"):
            self.say(words)

        self.assertEqual(self.graph.data("natural_language_command"), [])
        self.assertEqual(len(self.graph.data("emergency_stop")), 2)

    def test_a_sentence_about_stopping_is_still_a_command(self):
        self.say("Check the emergency stop button on the crane")

        self.assertEqual(self.graph.data("emergency_stop"), [])
        self.assertEqual(len(self.graph.data("mission_plan")), 1)

    def test_the_agent_only_takes_sentences_with_a_time(self):
        for text in ("Count cars", "7", '{"text": "Count cars"}'):
            self.graph.publish("natural_language_command", ros_stubs.String(data=text))
        self.graph.deliver()

        self.assertEqual(self.graph.data("mission_plan"), [])

    def test_stop_in_flight_lands_and_ends_the_mission(self):
        self.say("Search for red cars")
        self.graph.run(8)
        self.assertGreater(self.bridge.drone.position["alt"], 5)

        self.say("EMERGENCY STOP")
        sent = len(self.graph.messages("navigation/waypoint"))
        self.graph.run(30)

        self.assertEqual(self.state(), "ABORTED")
        self.assertEqual(len(self.graph.messages("navigation/waypoint")), sent)
        self.assertLess(self.bridge.drone.position["alt"], 0.1)
        self.assertFalse(self.bridge.drone.is_armed)

    def test_a_low_battery_does_not_turn_the_landing_into_a_flight_home(self):
        self.say("Search for red cars")
        self.graph.run(20)
        self.bridge.drone.simulate_scenario("BATTERY", "15")
        self.say("EMERGENCY STOP")
        stopped_at = self.graph.messages("navigation/current_position")[-1]
        self.graph.run(30)

        landed_at = self.graph.messages("navigation/current_position")[-1]
        self.assertAlmostEqual(landed_at.x, stopped_at.x, delta=1)
        self.assertAlmostEqual(landed_at.y, stopped_at.y, delta=1)
        self.assertFalse(self.bridge.drone.is_armed)

    def test_late_commands_from_the_old_mission_are_refused(self):
        self.say("Search for red cars")
        self.graph.run(8)
        self.say("EMERGENCY STOP")

        self.graph.publish("navigation/arm", ros_stubs.Bool(data=True))
        self.graph.publish("navigation/takeoff", ros_stubs.Float32(data=50.0))
        self.graph.publish("navigation/waypoint", ros_stubs.Point(x=9.0, z=50.0))
        self.graph.run(30)

        self.assertFalse(self.bridge.drone.is_armed)

    def hold(self, topic):
        """Keep back what is sent on a topic, to hand it out in another order."""
        held = []
        self.graph.subscribers[topic] = [held.append]
        return held

    def assert_stays_down(self):
        self.graph.run(30)
        self.assertFalse(self.bridge.drone.is_armed)
        self.assertLess(self.bridge.drone.position["alt"], 0.1)

    def test_a_plan_for_an_older_sentence_never_flies(self):
        plans = self.hold("mission_plan")
        self.say("Search for red cars")
        self.say("EMERGENCY STOP")
        self.say("Inspect the roof")
        old, new = plans
        self.assertEqual(
            [json.loads(plan.data)["command"] for plan in plans],
            ["Search for red cars", "Inspect the roof"],
        )

        self.planner.mission_callback(old)
        self.assert_stays_down()
        self.assertEqual(self.state(), "ABORTED")

        self.planner.mission_callback(new)
        self.graph.run(10)
        self.assertTrue(self.bridge.drone.is_armed)

    def test_the_stop_wins_when_messages_arrive_out_of_order(self):
        """ROS keeps order within a topic, not between topics."""
        plans, stops = self.hold("mission_plan"), self.hold("emergency_stop")
        self.say("Search for red cars")
        self.say("EMERGENCY STOP")
        old_plan, stop = plans[0], stops[0]

        # The planner starts the old mission before it hears of the stop...
        self.bridge.stop_callback(stop)
        self.planner.mission_callback(old_plan)
        self.assert_stays_down()

        # ...and then hears of it.
        self.planner.stop_callback(stop)
        self.assert_stays_down()

    def test_a_restarted_planner_can_fly_again_but_not_an_old_plan(self):
        plans = self.hold("mission_plan")
        self.say("Search for red cars")
        self.say("EMERGENCY STOP")
        old_plan = plans[0]
        self.graph.timers = [
            timer
            for timer in self.graph.timers
            if timer.callback != self.planner.execute_mission_step
        ]
        planner = MissionPlannerNode()

        planner.mission_callback(old_plan)
        self.assert_stays_down()

        self.say("Inspect the roof")
        self.graph.run(10)
        self.assertTrue(self.bridge.drone.is_armed)

    def test_the_stop_still_works_when_the_clock_jumps_back(self):
        plans = self.hold("mission_plan")
        with mock.patch("time.time", side_effect=[1000.0, 10.0, 11.0]):
            self.say("Search for red cars")
            self.say("EMERGENCY STOP")
            self.say("Inspect the roof")

        self.planner.mission_callback(plans[0])
        self.assert_stays_down()
        self.planner.mission_callback(plans[1])
        self.graph.run(10)
        self.assertTrue(self.bridge.drone.is_armed)

    def test_an_obstacle_does_not_stop_the_landing(self):
        self.say("Search for red cars")
        self.graph.run(20)
        self.say("EMERGENCY STOP")
        self.graph.run(1)
        self.say("SIMULATE:OBSTACLE:AHEAD")

        self.assert_stays_down()

    def test_a_new_sentence_after_the_stop_flies(self):
        self.say("Search for red cars")
        self.graph.run(8)
        self.say("EMERGENCY STOP")
        self.graph.run(30)

        self.say("Search for blue cars")
        self.graph.run(8)

        self.assertTrue(self.bridge.drone.is_armed)
        self.assertGreater(self.bridge.drone.position["alt"], 5)


if __name__ == "__main__":
    unittest.main()
