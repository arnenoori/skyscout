# SkyScout audit, 24 December 2026

The dashboard installs, builds and passes lint and types, but a visitor who runs it gets a dead screen: every control waits for a ROS server they do not have. Behind it, no command can become a flight: the agent node crashes on the first sentence, with or without an API key, and once that is fixed the red Emergency stop button would launch a mission. Fix those certain bugs, give the dashboard a drone it can fly by itself, and then redesign it. Arne's page at arne.ai/projects/skyscout links to this repo and its `docs/` folder, so the docs matter as much as the screen.

No open pull requests here, so nothing to stack on.

## Ranked table

| # | Area | What is wrong, with evidence | Fix | What the user gets | Size | Risk | Files | Needs |
|---|---|---|---|---|---|---|---|---|
| 1 | Flight code, certain bug | **Emergency stop is sent to the language model as a sentence.** `CommandInput.tsx:78` publishes "EMERGENCY STOP" to `/web_command`, and `command_interface/node.py:44-47` forwards it to the agent. With the agent crash (row 2) worked around in memory, my run ended armed, taking off and flying waypoints. The planner has no way to abort. | Route it in `command_interface` to `/emergency_stop`. The planner drops its mission and reports ABORTED; the bridge lands. Add a test. | The stop button stops the drone | M | medium | `command_interface/node.py`, `mission_planner/node.py`, `navigation_bridge/node.py`, `tests/` | – |
| 2 | Flight code, certain bugs | **No sentence ever becomes a mission.** (a) `llm_client.py:138` calls `.get` on the string `"Clear"` set at `llm_agent/node.py:65`. (b) The fallback is a dict, and `llm_agent/node.py:102` calls `.dict()` on it, so the node dies. Reproduced with and without a key. (c) With a whole-number radius, grid, zigzag, perimeter and waypoints send ints where ROS asserts floats (`mission_planner/node.py:145, 261, 292, 314`). (d) `skyscout.launch.py:42` compares a launch object with a string, which is always false, so the OpenAI client is given the Gemini key when one is set. | Fix each at its source and make the fallback a `MissionPlan`. Tests run the real nodes against small ROS stand-ins. | Typing a sentence works, and the fallback Arne describes exists | M | low | `llm_agent/node.py`, `llm_client.py`, `mission_planner/node.py`, `skyscout.launch.py`, `tests/` | – |
| 3 | Interface | **Without ROS the whole app is disabled** (`offline-1440-light.png`). Input, send, stop, examples and the mode switch are greyed out, and the only help is a ROS command. | A simulated drone in the browser, used when no rosbridge answers and clearly labelled as simulated. It speaks the same topics, with the patterns and limits copied from the Python and checked against it. Sentences are matched to the eight templates by keywords, and the screen says so. | `npm run dev`, type a sentence, watch it fly | L | medium | `ROSContext.tsx`, new `src/lib/simulator/` | – |
| 4 | Interface | **The dashboard looks like a starter kit.** Seven bordered cards, three with yellow borders; "mock" or "simulated" is said six times; connection is shown twice, position twice and altitude three times. The map, which is the point, starts 916 px down on a 1440x900 screen during a mission (`mission-1440-dark.png`). Card text touches the line above it. Header copy and generic example prompts take the best space. | Redesign: the map is the main surface, with the command bar and a labelled Stop always in reach. One quiet telemetry strip, one mission panel with history, simulation controls behind one menu. Keep the name, the sky blue, light and dark, every feature, and the yellow SIMULATION MODE badge and yellow map border, because Arne's page describes them. | A finished-looking control screen that fits one view | L | medium | all of `src/components`, `globals.css`, `tailwind.config.js` | 5, better after 3 |
| 5 | Interface, bugs | **Full screen shows a 40 px strip of map** (`full-1440-dark.png`). **Phones scroll sideways**: the page is 472 px wide on a 390 px screen and the theme button is cut off (`mission-390-light.png`). Waypoints 11 and 12 are relabelled 9 and 10 because only the last 10 are kept (`DroneMap.tsx:211, 442`), and markers stay after the mission. Altitude prints as `33.333333333333336m`. | Fix each one. Give the map a real height in full screen, close on Escape, wrap the header, keep true waypoint numbers, clear on a new mission, round numbers. | Phone and full screen work | S | low | `DroneMap.tsx`, `SkyScoutDashboard.tsx`, `ConnectionModeSelector.tsx`, `MissionStatus.tsx` | – |
| 6 | Interface, honesty | **Screens state things that are not true.** Offline telemetry says battery 100% in green (`TelemetryDisplay.tsx:24`), and old values stay after a disconnect. Switching to Real removes every simulation warning, though the bridge keeps the mock drone and still answers "set to real" (`navigation_bridge/node.py:265-281`). Send shows a fixed 2 second spinner (`CommandInput.tsx:74`), not real progress. A dropped connection never retries. | Dashes until data arrives. The bridge refuses Real while there is no real link, and the switch follows its answer. Pending ends on the plan or an error. Retry with a growing delay and say so. | What the screen says is what is happening | M | low | `TelemetryDisplay.tsx`, `ROSContext.tsx`, `CommandInput.tsx`, `ConnectionStatus.tsx`, `navigation_bridge/node.py` | – |
| 7 | Security, CI | `npm run audit` finds **13 vulnerable packages, 2 critical** (Next 16.2.6, maplibre-gl 5.24.0). It is a CI step, so the next pull request's web job goes red whatever it changes. | `npm audit fix`, no major versions: Next 16.5.3, maplibre 5.24.2, sharp 0.35.6, postcss 8.5.35. Tried in a copy: 0 left; lint, types and build pass. | Safe install, green web job | S | low | `package.json`, `package-lock.json` | – |
| 8 | CI | The only CI run (31 May) is **red in the ROS job after 5 min 29 s**; web took 44 s, Python 11 s. It targets ROS Iron, unsupported since December 2024. `llm_agent` also needs openai, pydantic and others that `package.xml` never declares, and its one test calls live APIs and hides every failure (`test_llm_integration.py:70, 75`). | Move to Jazzy in a prebuilt container on Ubuntu 24.04, declare the dependencies, turn the live test into a manual script, update the old actions. | A green tick on the repo | M | medium | `ci.yml`, `package.xml` files, `.devcontainer`, `launch_system.sh` | 2 |
| 9 | Docs | **`docs/API_REFERENCE.md` is mostly invented**: nine web endpoints, a `/ws` protocol, four services, error codes and two YAML files, none in the code. See the list below. | Cut it to the topics, the one service and the mission schema that exist. Correct the rest, trim `CLAUDE.md`, delete duplicates. | Docs a visitor can trust | M | low | `README.md`, `CLAUDE.md`, `docs/*`, package READMEs, `web_frontend/README.md` | after 1, 2, 8 |
| 10 | README | The first thing a visitor sees has no picture, and the "Current limitations" miss everything in rows 1, 2 and 11. | A screenshot on top, one-minute start, honest status. | The repo explains itself in ten seconds | S | low | `README.md`, `docs/images/` | 3, 4 |
| 11 | Flight code, simulator | **The mission ends before the drone gets anywhere.** The planner sends one waypoint a second without waiting (`mission_planner/node.py:200`). At 5 m/s, a 200 m spiral reached 0 of 20 waypoints and got 7 m from home. "GPS loss" does not land: after 60 s it was still at 50 m, 222 m away (`mock_drone.py:258`). | Wait for the `waypoint_reached` the bridge already publishes, with a timeout. GPS loss calls `land()`. Tests for both. | The simulated drone flies the pattern, as Arne's page says | M | medium | `mission_planner/node.py`, `mock_drone.py`, `tests/` | 1, 2 |
| 12 | Speed | **451 KB of compressed JavaScript for one page**, 312 KB of it one chunk holding MapLibre and roslib. On a slow phone profile: main thread blocked 447 ms, fully loaded at 3.29 s. First paint is fine at 0.83 s. | Load the map after first paint into a reserved box, and roslib only when connecting. | Quicker to respond on phones | S | low | `DroneMap.tsx`, `SkyScoutDashboard.tsx`, `ROSContext.tsx` | – |
| 13 | Speed, type | **Two Geist fonts (52 KB) are preloaded and never used.** `layout.tsx:6-14` sets variables nothing reads, so the page shows the system font. | Point Tailwind at them, preload only the text face. | The intended look, or 52 KB less | S | low | `layout.tsx`, `tailwind.config.js` | – |
| 14 | Map and privacy | Off localhost the map would be blank: Stadia answers **401** to any other site without a key (localhost gets 200). The page also asks for the visitor's location on load (`DroneMap.tsx:333`) without saying why. | Make the tile address and key a setting, show a plain grid when tiles fail, ask for location from a button. | A map that works if this is ever hosted | S | low | `DroneMap.tsx`, `.env.example` | – |
| 15 | Accessibility | Send and the mode switch have no name for screen readers. White on yellow badges is 1.9:1 and light-mode button text 2.7:1 (4.5 needed). Most buttons are 29 to 36 px. The drone marker floats and pulses forever. | Names, darker text on the same hues, 44 px targets on touch, marker motion only in flight. Do it inside row 4 if that is picked. | Usable by everyone, calmer | S | low | `CommandInput.tsx`, `ConnectionModeSelector.tsx`, `badge-variants.ts`, `globals.css`, `DroneMap.tsx` | – |

**Suggested order:** 7, 5, 2, 1, 6, 3, 4 (with 13 and 15), 12, 14, 11, 8, 9, 10. Rows 1, 2 and 11 are flight code; the bugs are certain, and each is reproduced in simulation only.

## Docs against code

| Doc says | Code says | True |
|---|---|---|
| `GETTING_STARTED.md`: "Without a configured provider, the agent falls back to a conservative default mission." | It crashes (`llm_agent/node.py:102`) | code |
| `API_REFERENCE.md`: `GET /api/health`, `POST /api/command`, `/ws` and more | The frontend has one page and no API routes | code |
| `API_REFERENCE.md`: `/get_system_status`, `/cancel_mission`, `/get_mission_templates`, `/validate_mission` | Only `/set_connection_mode` exists | code |
| `API_REFERENCE.md`: `/weather/current`, `/safety/*`, `/mission_template`; error codes 1001 to 4002; `mission_templates.yaml`, `safety_config.yaml` | None exist | code |
| `command_interface/README.md`: subscribes to `/emergency_stop` | It subscribes only to `/web_command` | code |
| `EXAMPLES.md`: "Commands automatically check weather conditions" | `get_weather_conditions` is never called | code |
| `EXAMPLES.md`: templates used by name | `get_template` is never called; the prompt lists names without their numbers | code |
| `mission_planner/README.md`: states VALIDATING and EMERGENCY_LAND | Neither exists; PAUSED, COMPLETED and ABORTED do but are never set | code |
| `navigation_bridge/README.md`: default `udp://:14540`, "RC override priority" | Default is `mock`; no RC code | code |
| `perception/README.md`: "10 FPS", "model quantization" | Fixed fake detection, and the launch file leaves the node out | code |
| `README.md`: perception "publishes detections back to mission_planner" | Not launched, and detections are only logged | code |
| `CLAUDE.md`: "perception (YOLO)", "PX4 / MAVLink", "Starting with cloud LLM APIs" | Placeholder, mock only | code |
| `CLAUDE.md`: 4 mission types, 4 patterns | 9 and 7 (`llm_client.py:44-58`) | code |
| `web_frontend/README.md`: "Next.js 15", "Node.js 18+", "simple map" | Next 16, Node 22 in the main README and CI, MapLibre | code |
| `HARDWARE_SETUP.md`: serial link to the Pixhawk | No MAVLink code; the guide should say so on top | code |

Arne's own page also differs from the code. I would leave his words alone and close the gap in code where a row above does it: weather is "checked first" (never called), a failed plan falls back to a grid search (row 2), Mock / Real "changes what's on the other end" (row 6), GPS Loss "lands it" (row 11). The weather check is in no row; it is a new behaviour in flight code, so it is his call.

## Already good

- Lint, types, formatting, unused-code check, React Doctor, build, Ruff and all 7 Python tests pass on `main`.
- The page is static: first byte 153 ms (that is the simulated network), first and largest paint 0.83 s, layout shift 0. Five runs, paint times within 25 ms of each other.
- The mock drone's limits (120 m ceiling, 500 m fence, no arming under 25%) hold and are tested.
- The web and Python CI jobs are quick and cached. Leave them.
- React state and subscriptions clean up after themselves. No secrets matched my key-pattern search of the history.
- Tailwind 3, roslib 1 and lucide 0.525 are old but safe after row 7. No reason to jump major versions.
- Small dead code (four unused gradient classes, accordion animation, five starter SVGs) can go with row 4.

## Could not check

- **Real ROS.** It is not installed here. Rows 1 and 2 ran the real node files with small stand-ins for ROS messages, including the float check ROS generates. The agent's reply was a made-up one; no LLM was called.
- **Why the ROS job failed.** GitHub has deleted the log. It only keeps "exit code 2".
- **Hardware, PX4, camera.** Nothing to run them on.
- **A hosted copy.** I found no link to one, so speed is a local production build: 390 px wide, 4x slower processor, 1.6 Mbps, 150 ms delay, median of 5, map tiles blocked.
- **Real mission data.** "mission" pictures use a made-up rosbridge that sends the same topics with a deliberately long target. No picture was taken with the Real switch on.

## Before pictures

In `pr-shots/before/`: `offline` (no ROS) and `mission` (made-up flight), at 390 and 1440 wide, light and dark, plus `full` (full screen) in dark. The app has one route.
