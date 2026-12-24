# navigation_bridge

The only node that talks to a drone. Today that is always the simulated one in `mock_drone.py`: there is no MAVLink connection, and the `connection_string`, `system_id` and `component_id` parameters are not used.

[The limits the mock drone keeps](../../../docs/ARCHITECTURE.md#limits)
