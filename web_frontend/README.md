# Dashboard

The Next.js page that sends sentences to the drone and shows what it does. The [main README](../README.md) says how to start it.

## Where things are

| Folder              | What it does                                                                                                                                                                    |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `src/components`    | The page: map, mission panel, command bar, telemetry, options                                                                                                                   |
| `src/lib/drone`     | `controller.ts` holds everything the page shows and is the only way to talk to a drone. `rosbridge.ts` connects it to ROS. `stop-request.ts` decides which sentences are a stop |
| `src/lib/simulator` | The drone that flies in the page when no ROS server answers                                                                                                                     |
| `src/lib/map`       | Draws the drone, its trail and its waypoints with MapLibre                                                                                                                      |
| `test`              | `npm test`. `parity.test.ts` runs the Python code (Python 3, no ROS) and fails if the simulator's patterns, templates or limits drift from it                                   |

## When it flies which drone

It looks for rosbridge at `ws://localhost:9090`. If nothing has ever answered, it flies the simulated drone. If a ROS server answered and then goes away, it keeps trying to reconnect and never swaps the drone by itself.

## Settings

Street maps work on localhost without a key. For any other address, copy `.env.example` to `.env.local` and add yours. Without a key the page draws a plain grid.

## Checks

`npm run verify` runs the same checks as the web job in CI: lint, types, formatting, unused code, tests, React Doctor, audit and build.
