# API reference

Every ROS topic, service and message format in SkyScout. The dashboard has no HTTP API of its own: it talks to these through rosbridge.

## Topics

| Topic | Type | From | To |
|---|---|---|---|
| `/web_command` | `std_msgs/String` | dashboard | command_interface |
| `/natural_language_command` | `std_msgs/String` (JSON) | command_interface | llm_agent |
| `/emergency_stop` | `std_msgs/Float64` (time) | command_interface | mission_planner, navigation_bridge, dashboard |
| `/mission_plan` | `std_msgs/String` (JSON) | llm_agent | mission_planner, dashboard |
| `/mission_status` | `std_msgs/String` (JSON) | mission_planner | dashboard |
| `/navigation/start_mission` | `std_msgs/Float64` (time) | mission_planner | navigation_bridge |
| `/navigation/arm` | `std_msgs/Bool` | mission_planner | navigation_bridge |
| `/navigation/takeoff` | `std_msgs/Float32` (metres) | mission_planner | navigation_bridge |
| `/navigation/waypoint` | `geometry_msgs/Point` | mission_planner | navigation_bridge, dashboard |
| `/navigation/land` | `std_msgs/Bool` | mission_planner | navigation_bridge |
| `/navigation/rtl` | `std_msgs/Bool` | nothing yet | navigation_bridge |
| `/navigation/simulate` | `std_msgs/String` | command_interface | navigation_bridge |
| `/navigation/current_position` | `geometry_msgs/Point`, 10 Hz | navigation_bridge | llm_agent, mission_planner, dashboard |
| `/navigation/battery_level` | `std_msgs/Float32` (percent), 10 Hz | navigation_bridge | llm_agent, dashboard |
| `/navigation/armed` | `std_msgs/Bool`, 10 Hz | navigation_bridge | dashboard |
| `/navigation/status` | `std_msgs/String` (JSON) | navigation_bridge | mission_planner, dashboard |
| `/camera/image_raw` | `sensor_msgs/Image` | a camera driver, not included | perception |
| `/detected_objects` | `vision_msgs/Detection2DArray` | perception | mission_planner |

Positions are metres from home: `x` east, `y` north, `z` up. `x` is [not quite true to scale](ARCHITECTURE.md#limits).

## What `/web_command` accepts

- `EMERGENCY STOP`, in any case, goes to `/emergency_stop` and never to the language model.
  The dashboard sends it for the Stop button and for any sentence that only asks for a stop, such as "Land now" (`web_frontend/src/lib/drone/stop-request.ts`). Other programs must send the exact words.
- `SIMULATE:BATTERY:<percent>`, `SIMULATE:GPS:LOST` and `SIMULATE:OBSTACLE:AHEAD` change the mock drone. `SIMULATE:WIND:STRONG` is accepted but does nothing yet.
- Anything else is a sentence for the language model.

## Emergency stop

`command_interface` stamps every sentence and every stop with the time, on one clock that never repeats or runs back. The sentence's time travels with its plan as `sent_at`.

- A stop ends the mission and lands the drone where it is. The bridge then refuses to arm, take off or fly to a waypoint.
- The planner ignores a plan whose sentence is older than the last stop.
- When the planner accepts a plan it passes the sentence's time on as `/navigation/start_mission`. The bridge checks it too, and flies again only for a sentence newer than the stop.

So a slow answer to an old sentence cannot take off, whatever order the messages arrive in. After a stop, send sentences through `/web_command`: a plan without `sent_at` is refused.

## Service

`/set_connection_mode` (`std_srvs/SetBool`): `true` asks for the mock drone, `false` for a real one. `false` is refused with `success: false`, because there is no real connection yet.

## Mission plan

```json
{
  "command": "Look for a red car",
  "sent_at": 1798107444.2,
  "mission_type": "search",
  "target_description": "red car",
  "flight_pattern": "spiral",
  "parameters": {
    "altitude": 50,
    "speed": 8,
    "coverage_area": {
      "center": { "lat": 0, "lon": 0 },
      "radius": 200,
      "vertices": []
    }
  },
  "safety": {
    "geofence": { "max_altitude": 120, "max_distance": 500 },
    "rtl_battery_threshold": 20,
    "weather_check": true,
    "max_wind_speed": 10
  }
}
```

| Field | Allowed |
|---|---|
| `command` | the sentence as typed, for the dashboard. The planner does not use it |
| `sent_at` | when the sentence was sent, in seconds |
| `mission_type` | search, inspect, count, map, delivery, patrol, survey, emergency, follow |
| `flight_pattern` | grid, spiral, perimeter, waypoints, zigzag, circle, polygon |
| `altitude` | 10 to 120 m |
| `speed` | 1 to 10 m/s |
| `radius` | 1 to 500 m |
| `vertices` | corners in metres, used by polygon only |
| `rtl_battery_threshold` | 10 to 50 % |

Not used yet: `speed`, `center` and everything under `safety` are checked or stored, but nothing flies by them. The mock drone always flies at 5 m/s around home with [its own limits](ARCHITECTURE.md#limits). `waypoints` is a single point above home.

## Mission status

`{"state": "EXECUTING", "message": "Flying to waypoint 3 of 20"}`

IDLE is the state before the first mission. States then run PLANNING, ARMING, TAKEOFF, EXECUTING, LANDING, COMPLETED. COMPLETED comes with a count, such as "Landed. Reached 20 of 20 waypoints". ABORTED means the mission ended early, and the message says why.

## Navigation status

Each message has an `action`:

- `armed`, `disarmed`, `arm_failed`, `disarm_failed`
- `takeoff_initiated`, `takeoff_complete`, `takeoff_failed`
- `waypoint_accepted`, `waypoint_reached`, `waypoint_rejected`, each with the waypoint's `position`. The exception is a waypoint refused because of an emergency stop, which has only a `reason`
- `landing_initiated`, `rtl_initiated`, `emergency_stop`
- `mode_change`, with `mode`: MANUAL, GUIDED, LAND or RTL
- `simulation`, with `scenario` and `value`

Failed and rejected actions carry a `reason`. `arm_rejected` and `takeoff_rejected` mean the emergency stop is on.
