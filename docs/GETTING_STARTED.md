# Getting started

## Dashboard only

Node.js 22 is all you need.

```bash
cd web_frontend
npm ci
npm run dev
```

Open http://localhost:3000. With no rosbridge running, the dashboard flies a simulated drone in the browser.

## With ROS

You need Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) and Node.js 22. The dev container in this repo has both, and runs the installs below for you.

Once per machine:

```bash
sudo apt install python3-pip python3-colcon-common-extensions python3-rosdep
sudo rosdep init
```

Then, from the root of the repo:

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths ros_ws/src --ignore-src -y
pip install --break-system-packages --ignore-installed -r ros_ws/src/llm_agent/requirements.txt
(cd ros_ws && colcon build)
(cd web_frontend && npm ci)
./launch_system.sh
```

The last line starts the nodes, rosbridge on port 9090 and the dashboard.

For real plans from a language model, set `OPENAI_API_KEY` first. Without a key, every sentence becomes the same small grid search.

To use Gemini, set `GEMINI_API_KEY` and start the three parts yourself, each in its own terminal from the root of the repo:

```bash
source ros_ws/install/setup.bash && ros2 launch skyscout_bringup skyscout.launch.py llm_provider:=gemini
source ros_ws/install/setup.bash && ros2 launch rosbridge_server rosbridge_websocket_launch.xml
cd web_frontend && npm run dev
```

Providers switch old models off. Then add `model:=<name>` to the first command.

[EXAMPLES.md](EXAMPLES.md) has sentences to try.

## Checks

| What | Command |
|---|---|
| Dashboard | `cd web_frontend && npm run verify` |
| Python, no ROS needed | `pip install -r requirements-dev.txt`, then `ruff check .`, `ruff format --check .` and `python -m unittest discover -s tests` |
| ROS linters | after `colcon build`, run `colcon test` and `colcon test-result --verbose` in `ros_ws` |
| Real nodes, mock drone | after `colcon build` and `source install/setup.bash`, run `./smoke_test.sh` in `ros_ws` |
| A live model, costs a little | `python try_llm.py` in `ros_ws/src/llm_agent` |

The Python tests run the real nodes on small stand-ins for ROS (`tests/ros_stubs.py`). CI runs the first four.

`python test_system.py "Inspect the roof"` sends one sentence to a running stack and prints what happens.
