# Lidar brake (first small autonomy step)

In **HOVER**, the Mid-360 lidar on the sensor horn stops the drone before it flies into something.
It works like ArduCopter's "simple avoidance": the speed **towards** an obstacle is limited so the drone
can still stop 3 m before it. Speed sideways or away from the obstacle is not limited.

## Use it

1. `./start.sh` (or `MAP=zal2 ./start.sh`).
2. In the **LIDAR BRAKE** window press **LIDAR BRAKE: OFF (press for ON)**. It turns green.
   This also turns the horn's SENSORS ON (the brake needs the lidar).
3. Press Play and fly in HOVER with the joystick. Under the button you see
   `ahead 7.4 m, speed limit 2.1 m/s` and `BRAKING` (red) when it limits your speed.
4. Press the button again for OFF.

It only acts in HOVER. In TRANSITION, PLANE and MISSION it does nothing (those fly high and fast;
70 m of lidar range is far too short for a plane at 18 m/s anyway).

## How it works (`scripts/modules/lidar_brake.py`)

1. It reads the same point cloud as the ROS 2 topic `/livox/lidar` (one full scan every 0.1 s).
2. It puts the points into the drone's axes and drops the points on the drone itself (a box around the drone).
3. It keeps the points at the drone's height (0.6 m below to 0.7 m above the body centre).
4. It looks in the direction the drone wants to go, in a corridor as wide as the drone plus 0.3 m on each side.
5. Distance = from the drone's outline (nose, tail or wing tip, whichever leads) to the nearest point there.
6. Speed limit towards it: `v = -a x lag + sqrt((a x lag)^2 + 2 x a x (distance - 3 m))` with a = 0.8 m/s2 and
   lag = 0.7 s (the hover speed control reacts a bit late; this makes it stop in time).
7. Inside the 3 m: no speed towards it. If it is just inside (up to 1 m), it backs off gently (0.3 m/s) to 3 m.
   If it is deeper inside (it started close to a wall, or the room is small), it only stops: it never pushes the
   drone backwards blindly, because the lidar brake only looks in the direction of motion.

8. It is cheap (fix of 4 Dec 2026, "the window lags with the brake ON"): the point cloud is read only
   10 times per second (once per new lidar scan), only in HOVER and only while the simulation plays.
   Each scan is filtered once (drone height only, drone itself removed); each physics step then only does a few
   numbers: the distance from the last scan minus how far the drone moved since then. The point cloud is searched
   again only when a new scan arrives or the direction of motion turns by more than 10 deg.
9. Pressing LIDAR BRAKE ON while the sensors are OFF shows "loading lidar..." at once and starts the sensors
   one frame later.

`drone.py` got one small hook for this: `drone.set_hover_limiter(fn)` (about 15 lines). Without a limiter
everything is exactly as before.

Settings: `BRAKE` at the top of `scripts/modules/lidar_brake.py` (margin, braking, corridor, body box).

## Tests (`scripts/test_lidar_brake.py`)

| Test | Brake ON | Brake OFF |
|---|---|---|
| city: full stick at 4 m/s towards a building 183 m away | closest 2.55 m, then holds at 3.00 m with the stick still pushed | flies into the wall (0.00 m) |
| zal2, towards the most room (-x, about 3.8 m behind the tail) | moves 0.79 m, stops 3.00 m from the nearest point | moves 3.71 m |
| zal2, towards the close side (+x, 1.4 m in front of the nose) | does not move at all (0.00 m) | moves 1.92 m |

```bash
~/isaacsim62/bin/python3 scripts/test_lidar_brake.py city
~/isaacsim62/bin/python3 scripts/test_lidar_brake.py zal2        # towards the side with the most room
~/isaacsim62/bin/python3 scripts/test_lidar_brake.py zal2 +x     # towards a close wall
```
Results and graphs: `logs/lidar_brake/`.

## Speed of the window (real Isaac Sim window, HOVER, `scripts/gui_brake_fps_check.py`)

| | city before fix | city after | zal2 before fix | zal2 after |
|---|---|---|---|---|
| SENSORS OFF | 60 FPS (16.7 ms) | 60 FPS (16.7 ms) | 60 FPS (16.7 ms) | 60 FPS (16.7 ms) |
| SENSORS ON | 48 FPS (20.8 ms) | 51 FPS (19.5 ms) | 52 FPS (19.4 ms) | 52 FPS (19.2 ms) |
| SENSORS ON + LIDAR BRAKE ON | 48 FPS (21.0 ms) | **52 FPS (19.2 ms)** | 44 FPS (22.8 ms) | **55 FPS (18.1 ms)** |
| brake reads the point cloud | every frame (about 50 per s), 1.1-2.4 ms each | about 9 per s, 1.0-2.0 ms each | | |
| brake work per physics step | 0.01-0.23 ms | 0.01-0.02 ms | | |
| pressing ON with sensors OFF | window blocked 0.21 s, then a 0.35 s frame | button returns at once, "loading lidar...", then one 0.53 s frame (sensor start-up) | | |

The one long frame when the sensors start is the cost of starting the lidar and the 2 cameras (the same as the
SENSORS ON button); it happens once. Numbers move by 2-3 FPS between runs.

```bash
source scripts/config.sh && MAP=zal2 "$ISAAC_SIM/bin/isaacsim" --exec scripts/autostart.py --exec scripts/gui_brake_fps_check.py
```

## Limits (be honest)

- The upright Mid-360 sees from 7 deg below the horizon upwards. A low obstacle close under the drone
  (a table, a car roof) can be missed. A thin pole or wire may give too few points.
- It only looks where the drone is going: not behind, not up or down. It does not stop a climb or descent.
- The camera pole stands right behind the lidar and hides a narrow wedge straight behind the drone.
- No lidar data for 0.5 s -> no limit, and the window shows `NO LIDAR DATA`.
- Only HOVER. A real system would also need it in position-hold drift, missions and landing.
- On the real drone the Mid-360 minimum range is 0.1 m, and dark or shiny surfaces give fewer points
  than in the simulation.
