# Architecture

```text
dashboard -> rosbridge -> command_interface -> llm_agent -> mission_planner -> navigation_bridge -> mock drone
    ^                                                                                 |
    +------------------------------ telemetry and status -----------------------------+
```

The nodes talk through topics, and one service switches the drone mode. Both are listed in the [API reference](API_REFERENCE.md).

| Part | Job |
|---|---|
| `command_interface` | Sorts what the dashboard sends: emergency stop, simulator command or sentence |
| `llm_agent` | Asks OpenAI or Gemini for a mission plan and checks every value in it |
| `mission_planner` | Turns the plan into waypoints and runs the mission |
| `navigation_bridge` | The only node that knows a drone exists. Today that is always `mock_drone.py` |
| `perception` | A placeholder for object detection. Not in the launch file, and it crashes on its first image on Jazzy |
| `skyscout_bringup` | The launch file |
| `web_frontend` | The Next.js dashboard. When no rosbridge answers it flies its own simulated drone in the browser |

## From a sentence to a flight

1. `llm_agent` sends the sentence to the model with the battery level, position and time of day.
2. The answer has to fit `MissionPlan` in `llm_client.py`. With no API key, a failed call or a bad answer, the agent uses a small fixed grid search instead.
3. `mission_planner` arms, takes off and waits for the altitude.
4. It sends one waypoint at a time and waits for the drone to reach it. Waypoints outside the fence are skipped, and the final message says how many were reached.
5. It lands, and reports COMPLETED once the drone is down.

A mission ends early, as ABORTED:

- on an emergency stop
- when the drone cannot take off, for example below 25% battery
- when the drone starts landing or flying home by itself
- after 30 seconds without getting closer to its target

## Limits

The mock drone keeps these whatever the plan says:

- It will not arm below 25% battery.
- It flies home and lands when the battery drops below 20%.
- Altitudes above 120 m are lowered to 120 m.
- Waypoints more than 500 m from home are refused.
- Once it is landing or flying home, waypoints are refused.

Distances east and west are about 21% shorter than the numbers say. The bridge turns metres into longitude without allowing for the latitude, so the 500 m fence sits near `x` = 630. North and south are right.

## Not built

- Any link to a real drone. There is no MAVLink code.
- Object detection.
- The weather check. `weather_client.py` can fetch the weather, but nothing calls it, and the model is always told the sky is clear.
- The eight presets in `mission_templates.py`. The prompt mentions them by name, but their numbers never reach the model.
- Authentication on rosbridge. Anyone who can reach port 9090 can fly the drone.
