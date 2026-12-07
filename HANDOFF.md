# HANDOFF: where the project is now

VTOL quadplane (4 lift motors + pusher + wing) in Isaac Sim 6.2, in a 1 x 1 km city of box buildings (tallest 148.3 m).
All flight code is in `scripts/drone.py`. Start everything with `./start.sh` (it runs `scripts/autostart.py`).

## Stages done

| Stage | What |
|---|---|
| 1-2 | Physics: lift motors, drag, hover control (joystick = speed, position hold) |
| 3 | TRANSITION (hover -> plane) and back, PLANE mode with an autopilot |
| 4 | Flight log: one CSV per Play in `logs/`, `scripts/plot_flight.py` |
| 4.1-4.6 | Real numbers (VT240 class), wing/tail aero, stall, pusher model, plane audit |
| 4.7 | ArduPilot-style protections: bank limit 35 deg, stall prevention (less bank when slow), TECS throttle, Q-ASSIST, PROTECTIONS ON/OFF |
| 4.8 | Old "AUTO" button renamed **TRANSITION**. New **autonomous missions** (MISSION mode) |
| horn | Branch `a/sensor-horn`: **sensor horn** on top (Mid-360 lidar + Insta360 X5, 0.615 kg), SENSORS ON/OFF, ROS 2 topics. `drone.add_payload()`. See `docs/sensor_horn.md` |
| zal2 | Branch `a/zal2-map`: second map, the **scanned hall** (`MAP=zal2 ./start.sh`), hover only, very tight. See `docs/zal2_map.md` |
| brake | Branch `a/lidar-safety`: **LIDAR BRAKE** in HOVER, stops 3 m before obstacles. `drone.set_hover_limiter()`. See `docs/lidar_brake.md` |

## Panel buttons

- **HOVER / TRANSITION / PLANE**: flight modes. TRANSITION = take off, climb, speed up and change to plane flight
  (it was called AUTO before Stage 4.8; in ArduPilot AUTO means mission mode). `set_mode("AUTO")` still works.
- **PROTECTIONS ON/OFF**: all Stage 4.7 protections at once.
- **Mission** drop-down + **START MISSION** + **ABORT (RETURN HOME)**: autonomous missions (below).
  The line under them shows the phase, next waypoint, distance and ETA.
- **LAUNCH AT CRUISE SPEED (TEST)**: start in the air at 18 m/s.
- Page Up / Page Down in plane flight: speed target.
- **OBSTACLES (unmapped)** window (`modules/obstacles.py`): ON/OFF, NEW SEED, area (mixed / takeoff / route / random),
  count. Random trees (cones), poles and a tent with collisions. The mission planner does NOT know them.
  They live on the session layer, so Ctrl+S never saves them into the scene.
- The panel shows STALL and the angle of attack only in plane flight or above 10 m/s airspeed.

## Missions (Stage 4.8)

A mission is a JSON file in `missions/` (see `missions/README.md`): a list of waypoints `[x, y, altitude]`.
Examples: `city_loop.json` (loop around the city, 3.3 km), `survey_south_east.json` (lawnmower, 3 rows 400 m long, 250 m apart).
Plan rows at least 250 m long and wider apart than the U-turn of the plane (about 115 m): it needs room to settle on each line.

How to fly one:
1. `./start.sh`, wait for `[DRONE] Ready.`
2. Choose a mission in the drop-down, press **START MISSION** (Play starts by itself).
3. The route (yellow line), waypoints (orange balls) and home (green) are drawn in the 3D view; the flown path is a
   light blue trail. All of this is on the session layer, never saved into the scene.
4. Watch the phase line. **ABORT (RETURN HOME)** flies home and lands at any time.

Sequence: TAKEOFF (VTOL to 40 m) -> CLIMB (to transition_alt, nose to waypoint 1) -> TRANSITION -> NAV (plane,
L1 guidance, turn-ahead at corners, bank max 30 deg + the normal protections) -> RETURN (to home at return_alt) ->
BACK_TRANSITION (130 m before home) -> HOME (hover to the home point) -> LAND -> DONE.

START MISSION checks the route against every building (20 m above / 40 m beside) and prints a WARNING in the
Console when the route is too close. It still flies (your choice).

Plot a flight log of a mission: `python3 scripts/plot_mission.py logs/flight_XXXX.csv missions/city_loop.json`.
The log has the columns `mission_phase, mission_wp, cross_track_m, wp_dist_m, mission_target_alt_m`.

## Tests (Isaac Sim python, no window). Run at most 2 at the same time (GPU memory)

| Command | What | Result file |
|---|---|---|
| `~/isaacsim62/bin/python3 scripts/test_stage4.py` | logging + TRANSITION button | `logs/stage4_result.txt` |
| `~/isaacsim62/bin/python3 scripts/test_hover_compare.py NAME scripts/drone.py` | hover, step, TRANSITION -> PLANE -> HOVER | `logs/hover_compare/NAME_result.txt` |
| `python3 scripts/plane_audit.py` | 37 plane checks (runs 4 Isaac processes, run it alone) | `logs/plane_audit/report.md` |
| `~/isaacsim62/bin/python3 scripts/test_protections.py` | hard turn + forced stall, protections OFF vs ON | `logs/protections/` |
| `~/isaacsim62/bin/python3 scripts/test_missions.py [NAME]` | flies the missions start to finish | `logs/missions/` |
| `~/isaacsim62/bin/python3 scripts/test_sensor_horn.py` | sensor horn: mass, stall, lidar, ROS 2 (needs /opt/ros/jazzy) | `logs/sensor_horn/` |
| `HORN=off` or `HORN=on` before any test above | the same test with the horn, sensors OFF / ON | as the test |
| `~/isaacsim62/bin/python3 scripts/test_zal2.py` | zal2 hall: hover with SENSORS ON, lidar sees the walls, screenshot | `logs/zal2/` |
| `~/isaacsim62/bin/python3 scripts/test_lidar_brake.py city` (or `zal2`, `zal2 +x`) | lidar brake ON vs OFF towards an obstacle | `logs/lidar_brake/` |
| `~/isaacsim62/bin/python3 scripts/test_panel_fixes.py` | no STALL/AoA in mission takeoff; LIDAR BRAKE ON outside HOVER | `logs/panel_fixes/` |
| `~/isaacsim62/bin/python3 scripts/eval_missions.py --method baseline --seeds 0-4` then `python3 scripts/eval_missions.py --method baseline --summary` | N missions with random unmapped obstacles, scores (see docs/planning_plan.md) | `logs/eval/<method>/` |
| `scripts/run_horn_flight_tests.sh` | all flight tests: no horn / OFF / ON (long, 2 processes) | `logs/sensor_horn/flight_tests/` |

## Mission accuracy (test_missions.py, Stage 4.8)

City loop: straight parts mean 0.3 m / max 4.4 m off the line, 16-20 m overshoot after 90 deg corners, landed 0.03 m from home.
Survey: mean 0.9 m / max 9.1 m, 19-22 m overshoot, landed 0.03 m from home. ABORT works (flies home and lands).

## Known limits

- About 20 m overshoot after each 90 deg corner (L1 period 15 s, roll rate 15 deg/s). Tune `CFG["mission"]`.
- Plane audit WARN: "wing drop 21 deg" at the stall (left from Stage 4.6).
- The 3D trail grows for the whole mission (one point every 0.5 s); fine for missions up to about an hour.
- The route check uses building boxes; it does not know about anything that is not under `/World/City/Building*`.
