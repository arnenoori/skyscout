# SkyScout

Tell a drone what to do in plain English and watch it fly the mission.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/images/dashboard-dark.webp">
  <img src="docs/images/dashboard-light.webp" alt="The SkyScout dashboard: a street map with a simulated drone flying a spiral search, the mission on the left, and a command bar with a red Stop button below.">
</picture>

A sentence goes to a language model, which turns it into a mission plan. Plain code checks the plan, works out the waypoints and flies them one by one.

## Try it in a minute

You need Node.js 22.

```bash
git clone https://github.com/arnenoori/skyscout.git
cd skyscout/web_frontend
npm ci
npm run dev
```

Open http://localhost:3000, pick an example and press Enter. With no ROS server running, a simulated drone flies inside the page. It uses the same flight patterns and limits as the ROS code, and picks a mission by keywords instead of asking a language model.

To run the ROS nodes with a language model, see [Getting started](docs/GETTING_STARTED.md).

## How it fits together

```text
dashboard (Next.js)
   │  rosbridge
command_interface ──► llm_agent ──► mission_planner ──► navigation_bridge ──► mock drone
   │                                      ▲                     ▲
   └──────────── emergency stop ──────────┴─────────────────────┘
```

The four boxes in the middle are ROS 2 nodes. They pass everything along as topics, apart from one service that switches between the mock and a real drone. [Architecture](docs/ARCHITECTURE.md) explains them, and the [API reference](docs/API_REFERENCE.md) lists every topic.

## What works, and what does not yet

This is a prototype. Every flight so far with this code is simulated.

| Works | Not built |
|---|---|
| Sentence to mission plan, with OpenAI or Gemini | A connection to a real drone (PX4 over MAVLink) |
| Grid, spiral, perimeter, zigzag, circle and polygon flights | Flying to GPS coordinates in a sentence: such missions climb and hover at home |
| Emergency stop, 120 m ceiling, 500 m fence, flight home on a low battery | Finding objects with the camera |
| Simulated low battery, GPS loss and obstacles | Checking the weather before takeoff |

Do not fly a real drone with this. It would need simulator tests, a manual override and a safety review first.

## More

- [Example sentences](docs/EXAMPLES.md)
- [Hardware](docs/HARDWARE_SETUP.md) this is meant for
- [Dashboard code](web_frontend/README.md)

MIT licence, see [LICENSE](LICENSE).
