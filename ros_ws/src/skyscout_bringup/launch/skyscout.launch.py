#!/usr/bin/env python3

# Copyright 2026 Arne Noori
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.


"""Launch file for the complete SkyScout system."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Declare launch arguments
    use_mock_arg = DeclareLaunchArgument(
        "use_mock",
        default_value="true",
        description="Use mock drone instead of real MAVLink connection",
    )

    llm_provider_arg = DeclareLaunchArgument(
        "llm_provider",
        default_value="openai",
        description="LLM provider to use (openai or gemini)",
    )

    model_arg = DeclareLaunchArgument(
        "model",
        default_value="",
        description="Model name, if not the provider's default in llm_client.py",
    )

    # Get configurations
    use_mock = LaunchConfiguration("use_mock")
    llm_provider = LaunchConfiguration("llm_provider")
    # Launch would read a name like "4.1" as a number
    model = ParameterValue(LaunchConfiguration("model"), value_type=str)

    # LLM Agent Node
    llm_agent_node = Node(
        package="llm_agent",
        executable="llm_agent_node",
        name="llm_agent",
        output="screen",
        # The agent reads OPENAI_API_KEY or GEMINI_API_KEY itself.
        parameters=[{"llm_provider": llm_provider, "model": model}],
    )

    # Mission Planner Node
    mission_planner_node = Node(
        package="mission_planner",
        executable="mission_planner_node",
        name="mission_planner",
        output="screen",
    )

    # Navigation Bridge Node
    navigation_bridge_node = Node(
        package="navigation_bridge",
        executable="navigation_bridge_node",
        name="navigation_bridge",
        output="screen",
        parameters=[{"use_mock": use_mock, "connection_string": "mock"}],
    )

    # Command Interface Node (optional, mainly for rosbridge integration)
    command_interface_node = Node(
        package="command_interface",
        executable="command_interface_node",
        name="command_interface",
        output="screen",
    )

    # Perception Node (disabled for now as we don't have camera simulation)
    # perception_node = Node(
    #     package='perception',
    #     executable='perception_node',
    #     name='perception',
    #     output='screen'
    # )

    return LaunchDescription(
        [
            # Launch arguments
            use_mock_arg,
            llm_provider_arg,
            model_arg,
            # Log startup message
            LogInfo(msg="Starting SkyScout system..."),
            LogInfo(msg=["Using LLM provider: ", llm_provider]),
            LogInfo(msg=["Using mock drone: ", use_mock]),
            # Nodes
            llm_agent_node,
            mission_planner_node,
            navigation_bridge_node,
            command_interface_node,
        ]
    )
