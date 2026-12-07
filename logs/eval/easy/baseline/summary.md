# Evaluation: method `baseline`, scenario `easy`

Runs: 10 (survey_south_east), obstacles per run: 12, area: mixed, seeds 0, 1, 2, 3, 4, 5, 6, 7, 8, 9

| result | count | share |
|---|---|---|
| success | 10 | 100% |
| crash | 0 | 0% |
| aborted | 0 | 0% |
| touched an obstacle (contact, or wing tip clearance <= 0) | 0 | 0% |
| came closer than 3 m (wing tip) | 1 | 10% |

| metric | mean | std | runs |
|---|---|---|---|
| flight time, s | 300.4 | 0.0 | 10 |
| path length, m | 2768.9 | 0.2 | 10 |
| energy, Wh | 111.6 | 0.0 | 10 |
|   lift motors, Wh | 101.6 | 0.0 | 10 |
|   pusher, Wh | 9.9 | 0.0 | 10 |
| min clearance from centre, m | 6.2 | 1.8 | 10 |
| min clearance from wing tip, m | 4.9 | 1.8 | 10 |
| Q-ASSIST events | 0.0 | 0.0 | 10 |
| protection events | 0.0 | 0.0 | 10 |
| overspeed events | 0.0 | 0.0 | 10 |

Successful runs only: flight time 300.4 +- 0.0 s, energy 111.6 +- 0.0 Wh (10 runs).

| seed | outcome | reason | time s | path m | energy Wh | min clear tip m | nearest | Q-ASSIST ev |
|---|---|---|---|---|---|---|---|---|
| 0 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 3.2 | tree@takeoff h16 | 0 |
| 1 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 3.5 | pole@takeoff h11 | 0 |
| 2 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 7.0 | tree@takeoff h7 | 0 |
| 3 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.5 | 8.5 | tree@takeoff h22 | 0 |
| 4 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 2.2 | tent@takeoff h3 | 0 |
| 5 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 5.4 | tree@takeoff h10 | 0 |
| 6 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 3.7 | pole@takeoff h15 | 0 |
| 7 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 5.8 | tree@takeoff h19 | 0 |
| 8 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.5 | 5.0 | tree@takeoff h9 | 0 |
| 9 | success | MISSION LAND: 0.0 m above home | 300 | 2769 | 111.6 | 4.7 | tree@takeoff h15 | 0 |

Energy model: see ENERGY in scripts/eval_missions.py (lift: momentum theory, pusher: motor model of drone.py).
Clearance from the wing tip = clearance from the centre - 1.27 m (a simple, slightly optimistic bound).
