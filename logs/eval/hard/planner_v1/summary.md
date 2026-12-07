# Evaluation: method `planner_v1`, scenario `hard`

Runs: 4 (survey_south_east), obstacles per run: 40, area: wide, seeds 0, 1, 2, 3

| result | count | share |
|---|---|---|
| success | 4 | 100% |
| crash | 0 | 0% |
| aborted | 0 | 0% |
| touched an obstacle (contact, or wing tip clearance <= 0) | 0 | 0% |
| came closer than 3 m (wing tip) | 0 | 0% |

| metric | mean | std | runs |
|---|---|---|---|
| transition altitude, m | 50.0 | 0.0 | 4 |
| return / hover-home altitude, m | 60.0 | 0.0 | 4 |
| flight time, s | 333.3 | 0.0 | 4 |
| path length, m | 4720.6 | 0.3 | 4 |
| energy, Wh | 72.9 | 0.0 | 4 |
|   lift motors, Wh | 50.2 | 0.0 | 4 |
|   pusher, Wh | 22.7 | 0.0 | 4 |
| min clearance from centre, m | 15.1 | 3.9 | 4 |
| min clearance from wing tip, m | 13.9 | 3.9 | 4 |
| Q-ASSIST events | 0.0 | 0.0 | 4 |
| protection events | 0.0 | 0.0 | 4 |
| overspeed events | 0.0 | 0.0 | 4 |

Successful runs only: flight time 333.3 +- 0.0 s, energy 72.9 +- 0.0 Wh (4 runs).

| seed | outcome | reason | time s | path m | energy Wh | min clear tip m | nearest | Q-ASSIST ev |
|---|---|---|---|---|---|---|---|---|
| 0 | success | MISSION LAND: 0.0 m above home | 333 | 4720 | 72.9 | 9.8 | pole@lowroute h17 | 0 |
| 1 | success | MISSION LAND: 0.0 m above home | 333 | 4720 | 72.9 | 17.5 | tree@lowroute h8 | 0 |
| 2 | success | MISSION LAND: 0.0 m above home | 333 | 4721 | 72.9 | 10.2 | tree@lowroute h19 | 0 |
| 3 | success | MISSION LAND: 0.0 m above home | 333 | 4720 | 72.9 | 17.9 | pole@disk h28 | 0 |

Energy model: see ENERGY in scripts/eval_missions.py (lift: momentum theory, pusher: motor model of drone.py).
Clearance from the wing tip = clearance from the centre - 1.27 m (a simple, slightly optimistic bound).
