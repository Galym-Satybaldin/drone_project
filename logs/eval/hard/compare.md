# Scenario `hard`: methods compared on the same seeds (0, 1, 2, 3)

| method | runs | success | crash | aborted | touched | energy Wh | lift Wh | pusher Wh | time s | path m | min clearance (tip) m | transition alt m | return alt m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| baseline | 4 | 4 (100%) | 0 | 0 | 0 | 121.3 +- 0.0 | 109.0 +- 0.0 | 12.3 +- 0.0 | 301.9 +- 0.0 | 2770.8 +- 0.0 | 13.9 +- 3.9 (min 9.8) | 175.0 +- 0.0 | 180.0 +- 0.0 |
| planner_v1 | 4 | 4 (100%) | 0 | 0 | 0 | 72.9 +- 0.0 | 50.2 +- 0.0 | 22.7 +- 0.0 | 333.3 +- 0.0 | 4720.6 +- 0.3 | 13.9 +- 3.9 (min 9.8) | 50.0 +- 0.0 | 60.0 +- 0.0 |

Per seed (outcome, energy Wh, min clearance at the wing tip m):

| seed | baseline | planner_v1 |
|---|---|---|
| 0 | success, 121, 9.8 | success, 73, 9.8 |
| 1 | success, 121, 17.5 | success, 73, 17.5 |
| 2 | success, 121, 10.2 | success, 73, 10.2 |
| 3 | success, 121, 17.9 | success, 73, 17.9 |
