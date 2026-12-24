# Example sentences

The language model picks a mission type and a flight pattern, so the same sentence can come out a little differently each time.

| Sentence | Likely mission | Likely pattern |
|---|---|---|
| Search for a missing person in the park using spiral pattern | search | spiral |
| Inspect the building roof for damage | inspect | circle |
| Count cars in the parking lot | count | grid |
| Patrol the property perimeter for security | patrol | perimeter |
| Survey the agricultural field for crop health | survey | zigzag |
| Map the construction site | map | grid |

## Patterns

- **grid**: rows 20 m apart
- **zigzag**: rows 10 m apart, for closer coverage
- **spiral**: starts in the middle and winds out, for a last known position
- **circle**: one lap around the target
- **perimeter**: a square around the area
- **polygon**: your own corners, or a hexagon if the plan has none

## Tips

The first two need a language model. The simulated drone in the page only knows its templates and "grid pattern", "spiral search" and the like.

- Name the pattern if you care which one is flown.
- Give an altitude or a size in metres: "stay at 40 meters", "within 100 meters".
- Every mission is flown around home. Addresses, coordinates and landmarks end up in the target text but do not move the drone.
