# Plan: transition-aware planner and RL hover avoidance (no code yet)

Written 2026-12-07. Goal: every method is scored by the same `scripts/eval_missions.py`
(same mission, same seeds, so the same unmapped obstacles), so the article can compare them fairly.

## 1. What we have now (the baseline)

- `MissionController` in `drone.py`: TAKEOFF straight up to 40 m, CLIMB straight up to 175 m (still in hover),
  TRANSITION, NAV (plane, L1 guidance, turn-ahead), RETURN, BACK_TRANSITION (starts 130 m from home),
  HOME (hover to the pad), LAND.
- It only knows the buildings (`/World/City/Building*`). It never sees the unmapped obstacles
  (`scripts/modules/obstacles.py`, under `/World/Obstacles`).
- So the baseline is "safe by flying high": everything low happens straight above the pad.
  Its weak points: (1) it climbs 175 m in hover, which costs a lot of energy; (2) it cannot react to anything
  it did not know (a mast on a roof under the route, a tree next to the pad when it drifts on landing).

## 2. How a method plugs into the harness

In `scripts/eval_missions.py` a method is a small class:

```python
class MyMethod:
    name = "my_method"
    def start(self, drone, mission_path, obstacles):   # plan and start; return True if it started
        ...
    def step(self, drone, obstacles):                 # every frame, before the physics update
        ...
METHODS["my_method"] = MyMethod
```

Rules, so the comparison is fair:
1. A method may only learn about the unmapped obstacles from the sensors (the Mid-360 lidar of the sensor horn).
   `obstacles.items` is for scoring only. (Exception: an "oracle" run that knows them, as the best possible case.)
2. The same mission file, seeds, obstacle area and count for every method.
3. The same scoring: outcome, flight time, path, energy, clearance, Q-ASSIST / protection events.

Run: `--method X --seeds 0-9` (two processes at most), then `--summary`. Final article numbers: seeds 0-49.

## 3. Transition-aware planner

### 3.1 Segments

The route becomes a list of typed segments instead of waypoints only:

| segment | flown by | when |
|---|---|---|
| HOVER_LEG | hover controller (position / velocity target) | near the ground, near obstacles, near the pad |
| TRANSITION | TransitionController | a straight, free, slightly climbing corridor |
| PLANE_LEG | plane controller with a Dubins path | open air, far from obstacles |
| BACK_TRANSITION | TransitionController | a straight, free, level corridor before the hover zone |

### 3.2 Plane segments: Dubins paths

- Minimum turn radius at cruise: R = V^2 / (g tan(bank)) = 18^2 / (9.81 x tan 30 deg) = **57 m**
  (the navigation bank limit is 30 deg; the plane limit 35 deg is kept as a margin for wind and errors).
- Between two poses (position + heading) use the shortest Dubins path (LSL, RSR, LSR, RSL, RLR, LRL) with R = 57 m,
  and add altitude as a separate climb rate limit (3D Dubins "low altitude" case: if the climb needs more length,
  add a helix or a longer path).
- Check each Dubins path against the known map (buildings) inflated by the clearance (20 m vertical / 40 m sideways
  now) and against obstacles found by the lidar (inflated by the wing tip 1.27 m + margin).
- The plane controller follows the Dubins path as a dense list of points with L1 guidance (turn-ahead off), so the
  path we check is the path we fly.

### 3.3 Where to transition

- Transition needs a straight corridor: from ~0 to full plane speed (about 1.2 x stall speed) it flies a few hundred
  metres (measure it from the TRANSITION phase in the eval tracks; the back-transition uses 130 m now).
- Search: for each candidate transition heading (every 10 deg) and altitude (e.g. 30, 50, 80, 120, 175 m):
  1. hover climb from the pad to that altitude (HOVER_LEG, straight up),
  2. a straight corridor of the transition length along the heading, which must be free of known obstacles and of
     anything the lidar saw during the climb,
  3. a Dubins path from the end of the transition to waypoint 1.
  Cost = energy (hover climb is expensive, plane flight is cheap) + a risk term (how close the corridor passes
  known/detected obstacles). Pick the cheapest free one.
- The same for the back-transition: choose the heading and the point so the deceleration corridor is free and ends
  above a free spot, then a HOVER_LEG to the pad, then LAND.
- Expected gain over the baseline: transitioning at 30-80 m instead of 175 m saves most of the hover climb energy,
  but it flies lower, closer to the unmapped obstacles. That is the trade-off the article measures.

### 3.4 Lidar replanning in flight

- The lidar (Mid-360, about 40 m useful range on dark targets, 10 Hz) feeds a local obstacle list
  (clusters of points -> cylinders/boxes, kept in world coordinates for the whole mission).
- Every new scan: check the next part of the current path (the next ~10 s) against the local list.
- If blocked, in plane flight, in this order:
  1. sidestep with a new Dubins path, if there is room: moving sideways by d needs about sqrt(2 R d) of forward
     distance (d = 10 m -> 34 m) plus the reaction distance (18 m/s x 0.5 s = 9 m), so about 43 m.
     That is already at the edge of the Mid-360 range. So in plane flight the lidar alone is only good for
     small sidesteps; this is a result to show in the article.
  2. climb (if the obstacle top is known and low),
  3. emergency back-transition and continue as HOVER_LEG (needs the measured stopping distance),
- In hover, the lidar brake (already in `modules/lidar_brake.py`) is the last safety layer; the planner (or the RL
  policy, below) chooses a way around.
- Plan "hover near obstacles, plane in open air": a segment is a HOVER_LEG when it is below the highest obstacle
  seen nearby + margin, or within ~60 m (one turn radius) of the pad or of a detected obstacle.

### 3.5 Code steps (later)

1. A `segments` mission format and a segment runner (in `drone.py`, owner A, or as a method class that drives the
   existing controllers through public calls).
2. `scripts/planning/dubins.py` (pure python, unit tests without Isaac Sim).
3. `scripts/planning/transition_search.py` (corridor check + energy cost, uses the eval energy model).
4. Local lidar obstacle map (reuse the point cloud reading of `lidar_brake.py`).
5. Method `planner` in `eval_missions.py`, then `planner_oracle` (knows the obstacles: best case).

## 4. RL hover-avoidance policy (later)

- Where it acts: only in HOVER_LEG segments (low, slow, near obstacles). The plane parts stay classic.
- Input (observation), all in body-yaw axes:
  - lidar ranges: the Mid-360 scan binned into 36 horizontal sectors x 3 vertical bands (below / level / above),
    minimum range per bin, clipped at 20 m and scaled to 0..1;
  - the drone velocity (3), the vector to the goal of the segment (3), the last action (3).
- Output (action): a velocity command (vx, vy, vz), limited to the hover limits (5 m/s forward, 4 m/s sideways,
  climb speed). It goes into the same place the joystick / lidar brake goes (hover velocity target), so the existing
  hover controller, the protections and the lidar brake stay in the loop.
- Training: Isaac Lab with many parallel envs; obstacles from `obstacles.generate()` (same generator, other seeds
  than the test seeds 0-49); a simple quad model with the same velocity-loop lag first, then fine-tune here.
  Reward: progress to the goal, minus collision, minus being closer than ~3 m, minus jerk, minus energy.
- Evaluation: method `planner_rl` = transition-aware planner with the RL policy in the HOVER_LEGs, in the same
  `eval_missions.py` with the same seeds. Compare with `planner` (straight hover legs + lidar brake).

## 5. Comparison table for the article (planned)

| method | knows obstacles? | success % | touched % | energy Wh | time s | min clearance m |
|---|---|---|---|---|---|---|
| baseline (vertical to 175 m) | no | | | | | |
| baseline + lidar brake | lidar (hover only) | | | | | |
| transition-aware planner | lidar | | | | | |
| planner + RL hover | lidar | | | | | |
| planner (oracle) | yes | | | | | |

Scenarios: obstacles `takeoff`, `route`, `mixed`; also a "low transition corridor" scenario where obstacles are put
around the pad out to ~300 m, where an early transition would fly.

## 6. Status 2026-12-08: planner_v1 (what is built)

Code: `scripts/planning/planner_v1.py` (pure python: `python3 scripts/planning/planner_v1.py` prints the plans) and the
methods `planner_v1` / `planner_v1_noprior` in `scripts/eval_missions.py`.

1. **Hover only as high as needed.** Transition altitude = the highest of: 30 m, the clutter prior (50 m, see 4.),
   the known buildings in the transition corridor (straight 170 m, 15 m to the side), and what the lidar sees
   (step 5).
2. **Plane climb-out.** If the plane cannot climb to waypoint 1 on the direct line (gradient <= 0.12 = 2.2 m/s,
   20 m to the side of buildings, 60 m around a corner), a climb-out waypoint is added. 36 headings are tried; the cost
   is path length + 45 m per metre of hover height (hover ~800 J/m, plane ~17 J/m).
3. **Plane descent loop.** The same at the end: a descent-loop waypoint (if needed) and a final-approach waypoint
   200-250 m from home at the return altitude, so the back-transition and the hover leg home are low and straight.
4. **Clutter prior (an assumption).** Plane flight never goes below 50 m where the lidar has not looked
   (trees / poles / masts are assumed lower than ~45 m). `planner_v1_noprior` drops this to 30 m (ablation).
5. **Lidar in the vertical climb.** The sensor horn lidar looks around the pad while climbing (up to 60 m away).
   Transition altitude >= highest unmapped thing in the departure corridor + 10 m; return / hover-home altitude >=
   highest thing near the pad + 10 m.
6. **Lidar brake in the hover leg home** (mission phase HOME). If it brakes for 2 s, climb 10 m and go on.
7. **Plane turns** with R = 57 m: turn-ahead room is checked at every corner (warnings in the plan).

Not done yet: real Dubins paths (now: L1 + turn-ahead between waypoints, only checked), lidar replanning in plane
flight, choosing the transition heading from the lidar, the RL hover policy.
