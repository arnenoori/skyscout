# SkyScout

Type a sentence, get a drone mission. ROS 2 nodes in Python, plus a Next.js dashboard. The only drone is a simulated one.

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md): the parts, how a mission runs, the safety limits, what is not built
- [docs/API_REFERENCE.md](docs/API_REFERENCE.md): topics, the service and the mission plan format
- [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md): setup, running it and every check

## Before you push

```bash
cd web_frontend && npm run verify                    # dashboard
ruff check . && ruff format --check .                # Python, from the root
python -m unittest discover -s tests                 # Python tests, no ROS needed
```

## Rules

- The emergency stop never goes through the language model.
- Everything after `MissionPlan` in `llm_client.py` is plain code. Check a value there, before it reaches the planner.
- ROS float fields refuse whole numbers. Wrap them in `float()`.
- Do not set attributes on a node that rclpy already uses, such as `context`, `publishers` or `timers`.
- A flight bug gets a test in `tests/` that fails without the fix. The tests run the real nodes on `tests/ros_stubs.py`.
- Never let the dashboard or the docs claim a real drone is connected.
- Commit when the user asks for it, after each milestone or larger feature. Messages are descriptive and follow Conventional Commits (`fix:`, `docs:`, `ci:`).

## Where this is going

1. Reliable plans from the language model: check every value, handle made-up ones
2. Simulator tests with Gazebo before any real flight
3. A path from cloud models to models on the drone
