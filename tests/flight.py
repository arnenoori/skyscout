"""All four nodes wired together, with a fake model and a fake clock."""

import importlib
import json
import logging
import os
import unittest
from unittest import mock

import ros_stubs

CommandInterfaceNode = importlib.import_module(
    "command_interface.node"
).CommandInterfaceNode
LLMAgentNode = importlib.import_module("llm_agent.node").LLMAgentNode
MissionPlannerNode = importlib.import_module("mission_planner.node").MissionPlannerNode
NavigationBridgeNode = importlib.import_module(
    "navigation_bridge.node"
).NavigationBridgeNode


def plan(pattern="spiral", radius=100, altitude=30, **area):
    return {
        "mission_type": "search",
        "target_description": "red cars",
        "flight_pattern": pattern,
        "parameters": {
            "altitude": altitude,
            "speed": 5,
            "coverage_area": {
                "center": {"lat": 0, "lon": 0},
                "radius": radius,
                **area,
            },
        },
        "safety": {},
    }


class FlightTest(unittest.TestCase):
    def setUp(self):
        # Falling back is logged as an error, which is noise here.
        logging.disable(logging.CRITICAL)
        self.addCleanup(logging.disable, logging.NOTSET)

    def start(self, provider="openai", model="", **keys):
        self.graph = ros_stubs.new_graph()
        environment = {
            name: value
            for name, value in os.environ.items()
            if name not in ("OPENAI_API_KEY", "GEMINI_API_KEY")
        }
        with (
            mock.patch.dict(os.environ, {**environment, **keys}, clear=True),
            mock.patch.object(
                ros_stubs.Node,
                "parameters",
                {"llm_provider": provider, "model": model},
            ),
        ):
            CommandInterfaceNode()
            LLMAgentNode()
        self.planner = MissionPlannerNode()
        self.bridge = NavigationBridgeNode()

    def say(self, sentence):
        self.graph.publish("web_command", ros_stubs.String(data=sentence))
        self.graph.deliver()
        return [json.loads(text) for text in self.graph.data("mission_plan")]
