"""A sentence from the dashboard has to come out as a flight."""

import json
import math
import os
import sys
import types
import unittest
from unittest import mock

import ros_stubs
from flight import FlightTest, LLMAgentNode, plan

PATTERNS = ("grid", "spiral", "perimeter", "waypoints", "zigzag", "circle", "polygon")


class CommandToMissionTest(FlightTest):
    def test_sentence_becomes_the_models_plan_and_the_drone_takes_off(self):
        for pattern in PATTERNS:
            for radius in (100, 62.5):
                with self.subTest(pattern=pattern, radius=radius):
                    self.start(OPENAI_API_KEY="placeholder")
                    ros_stubs.FakeOpenAI.reply = json.dumps(plan(pattern, radius))

                    plans = self.say("Search for red cars")
                    self.graph.run(8)

                    self.assertEqual(plans[0]["flight_pattern"], pattern)
                    self.assertTrue(self.bridge.drone.is_armed)
                    self.assertGreater(self.bridge.drone.position["alt"], 0)

    def test_gemini_plans_too(self):
        self.start(provider="gemini", GEMINI_API_KEY="placeholder")
        ros_stubs.FakeGeminiModel.reply = f"```json\n{json.dumps(plan('circle'))}\n```"

        self.assertEqual(self.say("Inspect the roof")[0]["flight_pattern"], "circle")

    def test_the_model_can_be_chosen(self):
        self.start(model="my-model", OPENAI_API_KEY="placeholder")
        self.say("Count cars")

        self.assertEqual(ros_stubs.FakeOpenAI.models, ["my-model"])

    def test_no_key_falls_back_to_a_grid_search(self):
        self.start()

        plans = self.say("Count cars")

        self.assertEqual(plans[0]["flight_pattern"], "grid")
        self.assertEqual(plans[0]["target_description"], "Count cars")

    def test_bad_answers_from_the_model_fall_back_to_a_grid_search(self):
        for reply in (
            TimeoutError("slow"),
            "not json",
            json.dumps(plan(altitude=300)),
            json.dumps(plan(radius="wide")),
            json.dumps(plan(radius=None)),
            json.dumps(plan(radius=-5)),
            json.dumps(plan("polygon", vertices=[{"x": "left"}])),
            json.dumps(plan("polygon", vertices=[{"x": math.nan, "y": 0}])),
            json.dumps(plan("polygon", vertices=[{"x": 0, "y": math.inf}])),
        ):
            with self.subTest(reply=reply):
                self.start(OPENAI_API_KEY="placeholder")
                ros_stubs.FakeOpenAI.reply = reply

                plans = self.say("Count cars")
                self.graph.run(4)

                self.assertEqual(plans[0]["flight_pattern"], "grid")
                self.assertTrue(self.bridge.drone.is_armed)

    def test_whole_number_vertices_and_altitude_fly(self):
        self.start()
        corners = [{"x": 0, "y": 0}, {"x": 40, "y": 0}, {"x": 40, "y": 40}]
        self.graph.publish(
            "mission_plan",
            ros_stubs.String(data=json.dumps(plan("polygon", vertices=corners))),
        )

        self.graph.run(15)

        first = self.graph.messages("navigation/waypoint")[0]
        self.assertEqual((first.x, first.y, first.z), (0.0, 0.0, 30.0))

    def test_small_areas_still_get_a_line_to_fly(self):
        self.start()
        for pattern in PATTERNS[:-1]:
            for radius in (1, 4, 9):
                with self.subTest(pattern=pattern, radius=radius):
                    self.graph.publish(
                        "mission_plan",
                        ros_stubs.String(data=json.dumps(plan(pattern, radius))),
                    )
                    self.graph.run(1)
                    self.assertGreater(len(self.planner.waypoints), 0)

    def test_malformed_plans_are_refused_and_the_planner_lives(self):
        good = plan()
        parameters = good["parameters"]
        bad_plans = [
            [],
            None,
            7,
            {},
            {**good, "parameters": None},
            {**good, "parameters": {**parameters, "altitude": "30"}},
            {**good, "parameters": {**parameters, "altitude": math.nan}},
            {**good, "parameters": {"altitude": 30}},
            {**good, "parameters": {"altitude": 30, "coverage_area": []}},
            plan(radius="wide"),
            plan(radius=None),
            plan("polygon", vertices=7),
            plan("polygon", vertices=["corner"]),
            plan("polygon", vertices=[{"x": math.nan, "y": 0}]),
        ]
        for bad in bad_plans:
            with self.subTest(plan=bad):
                self.start()
                self.graph.publish(
                    "mission_plan", ros_stubs.String(data=json.dumps(bad))
                )
                self.graph.run(4)

                self.assertEqual(
                    [
                        json.loads(m)["message"]
                        for m in self.graph.data("mission_status")
                    ],
                    ["Invalid mission plan received"],
                )
                self.assertFalse(self.bridge.drone.is_armed)

    def test_telemetry_is_sent_from_the_ground_and_at_battery_limits(self):
        self.start()
        self.graph.run(0.2)
        for level in ("0", "100"):
            self.bridge.drone.simulate_scenario("BATTERY", level)
            self.graph.run(0.2)

        self.assertEqual(self.graph.messages("navigation/current_position")[0].z, 0.0)


class LaunchFileTest(unittest.TestCase):
    def test_each_provider_reads_its_own_key(self):
        """The launch file once handed the Gemini key to the OpenAI client."""
        nodes = []
        fakes = {
            "launch": types.SimpleNamespace(LaunchDescription=list),
            "launch.actions": types.SimpleNamespace(
                DeclareLaunchArgument=lambda *a, **k: None, LogInfo=lambda **k: None
            ),
            "launch.substitutions": types.SimpleNamespace(
                LaunchConfiguration=lambda name: object()
            ),
            "launch_ros": types.SimpleNamespace(),
            "launch_ros.parameter_descriptions": types.SimpleNamespace(
                ParameterValue=lambda value, value_type: ""
            ),
            "launch_ros.actions": types.SimpleNamespace(
                Node=lambda **options: nodes.append(options)
            ),
        }
        path = ros_stubs.SRC / "skyscout_bringup" / "launch" / "skyscout.launch.py"
        keys = {"OPENAI_API_KEY": "openai-key", "GEMINI_API_KEY": "gemini-key"}
        with mock.patch.dict(sys.modules, fakes), mock.patch.dict(os.environ, keys):
            launch_file = {}
            exec(compile(path.read_text(), str(path), "exec"), launch_file)
            launch_file["generate_launch_description"]()
            agent = next(node for node in nodes if node["package"] == "llm_agent")

            ros_stubs.new_graph()
            settings = {**agent["parameters"][0], "llm_provider": "openai"}
            with mock.patch.object(ros_stubs.Node, "parameters", settings):
                LLMAgentNode()

        self.assertEqual(ros_stubs.FakeOpenAI.keys, ["openai-key"])


if __name__ == "__main__":
    unittest.main()
