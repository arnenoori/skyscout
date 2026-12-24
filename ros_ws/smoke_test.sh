#!/bin/bash
# Start the real nodes, send a sentence and wait for the first waypoint.
# Without an API key the agent uses its fallback grid search, so this is free.
set -eo pipefail
set -m # gives the launch its own process group, so the nodes stop with it

ros2 launch skyscout_bringup skyscout.launch.py &
LAUNCH=$!
trap 'kill -- -$LAUNCH' EXIT

for node in command_interface llm_agent mission_planner navigation_bridge; do
    timeout 30 bash -c "until ros2 node list | grep -qx /$node; do sleep 1; done" ||
        { echo "$node did not start"; exit 1; }
done

# The waypoint only goes out after planning, arming and a real takeoff.
timeout 60 ros2 topic echo --once /navigation/waypoint geometry_msgs/msg/Point &
WAYPOINT=$!
timeout 30 ros2 topic pub --once -w 1 /web_command std_msgs/msg/String "data: Count cars"
wait $WAYPOINT || { echo "No waypoint after 60 s"; exit 1; }
echo "The mock drone took off and is flying the pattern"
