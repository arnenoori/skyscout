#!/usr/bin/env python3
"""Send five sentences to the real model and print the plans. Costs a few cents.

Needs OPENAI_API_KEY or GEMINI_API_KEY and the packages in requirements.txt:

    python try_llm.py            # openai
    python try_llm.py gemini
"""

import json
import sys

from llm_agent.llm_client import create_llm_client

SENTENCES = [
    "Find all red vehicles in the parking lot",
    "Inspect the solar panels on building 3 for damage",
    "Count how many people are wearing safety helmets",
    "Map the perimeter of the construction site",
    "Search for a blue delivery truck near the loading dock",
]
CONTEXT = {
    "battery_percent": 85,
    "position": {"lat": 37.4419, "lon": -122.1430, "alt": 0},
    "weather": {"conditions": "Clear"},
    "time": "Day",
}


def main():
    client = create_llm_client(sys.argv[1] if len(sys.argv) > 1 else "openai")
    for sentence in SENTENCES:
        plan = client.generate_mission_plan(sentence, CONTEXT)
        print(f"\n{sentence}\n{json.dumps(plan.model_dump(), indent=2)}")


if __name__ == "__main__":
    main()
