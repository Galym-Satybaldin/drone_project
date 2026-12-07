# Evaluation: method `baseline`, scenario `hard`

Runs: 5 (survey_south_east), obstacles per run: 40, area: wide, seeds 0, 1, 2, 3, 4

| result | count | share |
|---|---|---|
| success | 5 | 100% |
| crash | 0 | 0% |
| aborted | 0 | 0% |
| touched an obstacle (contact, or wing tip clearance <= 0) | 0 | 0% |
| came closer than 3 m (wing tip) | 0 | 0% |

| metric | mean | std | runs |
|---|---|---|---|
| transition altitude, m | 175.0 | 0.0 | 5 |
| return / hover-home altitude, m | 180.0 | 0.0 | 5 |
| flight time, s | 301.9 | 0.0 | 5 |
| path length, m | 2770.8 | 0.0 | 5 |
| energy, Wh | 121.3 | 0.0 | 5 |
|   lift motors, Wh | 109.0 | 0.0 | 5 |
|   pusher, Wh | 12.3 | 0.0 | 5 |
| min clearance from centre, m | 13.9 | 4.3 | 5 |
| min clearance from wing tip, m | 12.6 | 4.3 | 5 |
| Q-ASSIST events | 0.0 | 0.0 | 5 |
| protection events | 0.0 | 0.0 | 5 |
| overspeed events | 0.0 | 0.0 | 5 |

Successful runs only: flight time 301.9 +- 0.0 s, energy 121.3 +- 0.0 Wh (5 runs).

| seed | outcome | reason | time s | path m | energy Wh | min clear tip m | nearest | Q-ASSIST ev |
|---|---|---|---|---|---|---|---|---|
| 0 | success | MISSION LAND: 0.0 m above home | 302 | 2771 | 121.3 | 9.8 | pole@lowroute h17 | 0 |
| 1 | success | MISSION LAND: 0.0 m above home | 302 | 2771 | 121.3 | 17.5 | tree@lowroute h8 | 0 |
| 2 | success | MISSION LAND: 0.0 m above home | 302 | 2771 | 121.3 | 10.2 | tree@lowroute h19 | 0 |
| 3 | success | MISSION LAND: 0.0 m above home | 302 | 2771 | 121.3 | 17.9 | pole@disk h28 | 0 |
| 4 | success | MISSION LAND: 0.0 m above home | 302 | 2771 | 121.3 | 7.4 | tree@lowroute h12 | 0 |

Energy model: see ENERGY in scripts/eval_missions.py (lift: momentum theory, pusher: motor model of drone.py).
Clearance from the wing tip = clearance from the centre - 1.27 m (a simple, slightly optimistic bound).
