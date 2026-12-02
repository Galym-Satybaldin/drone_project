# Missions

One mission = one JSON file here. The panel lists them in the MISSION drop-down.

- `waypoints`: list of `[x, y, altitude]` in metres (city coordinates, the same as the scene; z up).
  The tallest building is 148.3 m: stay at 170 m or higher over the city. START MISSION checks this and warns.
- `speed`: plane speed in m/s (TECS holds it). `takeoff_alt`: VTOL take-off height. `transition_alt`: height of the
  change to plane flight (the drone climbs straight up to it first). `return_alt`: height of the flight back home.
- Sequence: VTOL take-off -> climb -> transition -> waypoints (L1 guidance, smooth turns) -> return home ->
  back-transition -> fly to home in hover -> VTOL landing.
