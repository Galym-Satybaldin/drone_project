# Sensor horn (Livox Mid-360 + Insta360 X5)

A small mast on the top panel of the fuselage, near the nose, with a **Livox Mid-360 lidar** and an
**Insta360 X5 360 camera** (two 200 deg fisheye lenses). Code: `scripts/modules/sensor_horn.py`.
It is loaded by `scripts/autostart.py`, so `./start.sh` gives you the drone with the horn.

Based on (MIT licence, see `assets/sensor_horn/` and `assets/third_party/livox_mid360/`):
Andrey-Arsen/go2-mid360-insta360-mapping (sensor settings, shapes, ROS 2 names, RViz) and
123tthh/Livox_MID360_IsaacSim (the Mid-360 lidar for Isaac Sim 6.2 with the real Livox scan pattern).

## How to use it

1. `./start.sh`, wait for `[DRONE] Ready.` and `[HORN] sensor horn ready.`
2. The **SENSOR HORN** window (top left of the viewport):
   - **SENSORS: OFF / ON** button. OFF at start. OFF = the sensors cost nothing; the horn still has its mass and drag.
   - **Lidar mount**: upright / tilted (30 deg down) / upside down. You can change it any time.
   - The line under it shows the viewport FPS while the sensors are ON (green = 30 or more).
3. Press Play and fly as usual.
4. See the data in RViz (another terminal):
   ```bash
   source /opt/ros/jazzy/setup.bash
   rviz2 -d rviz/vtol_horn.rviz --ros-args -p use_sim_time:=true
   ```

## ROS 2 topics (only while SENSORS ON)

| Topic | Type | Rate | Frame |
|---|---|---|---|
| `/livox/lidar` | sensor_msgs/PointCloud2 (x, y, z) | 10 Hz full scans | `livox_frame` |
| `/insta360/front/image_raw` | sensor_msgs/Image rgb8, 960 x 960, 200 deg fisheye | 5 Hz | `insta360_front` |
| `/insta360/back/image_raw` | sensor_msgs/Image rgb8, 960 x 960, 200 deg fisheye | 5 Hz | `insta360_back` |
| `/tf` | world -> base_link -> livox_frame, insta360_front, insta360_back (+ the moving parts) | every frame | |
| `/clock` | simulation time | every frame | |

Rates are in **simulation time** (the message time stamps). The images are big (2.7 MB): subscribe with
**Reliable** QoS (RViz does this with our file), or some images are lost.
ROS domain: `ROS_DOMAIN_ID` of the terminal that started Isaac Sim (default 0).

## Where it is and what it weighs

Body axes (base_link): X = nose, Y = left, Z = up. [M] = measured, [E] = estimate.

| Part | Mass | Position (x, y, z) m | Drag Cd x area (along nose, side, up) m2 |
|---|---|---|---|
| Mast: plate, standoff, carbon pole | 0.150 kg [E] | centre of mass (0.222, 0, 0.164) | 0.0024, 0.0024, 0.0005 [E] |
| Mid-360 (body centre) | 0.265 kg [M] | (0.250, 0, 0.174) | 0.0031, 0.0031, 0.0033 [E] |
| Insta360 X5 (body centre) | 0.200 kg [M] | (0.205, 0, 0.323); lenses at z 0.364 | 0.0058, 0.0048, 0.0017 [E] |
| **Whole horn** | **0.615 kg** | (0.229, 0, 0.220) | **0.0113** along the nose |

- The foot of the lidar standoff is at x = 0.25 m [E] on the top panel (z = 0.124 m [M]). The nose tip is at x = 0.48 m.
- The pole stands 4.5 cm behind the lidar and carries the camera 19 cm above the lidar centre (as on the Go2 horn).
- No Jetson on the mast. An onboard computer can be added later with `drone.add_payload()` near the centre of mass.
- The horn has no collision shape (it cannot hit buildings by itself; the drone body can).

## Effect on flight (from `scripts/test_sensor_horn.py`)

| | Without horn | With horn |
|---|---|---|
| Total mass | 14.50 kg | 15.12 kg |
| Centre of mass (x, z) | -0.038, 0.041 m | -0.027, 0.048 m (1.1 cm forward, 0.7 cm up) |
| Static margin at cruise | 6.9 % | 10.1 % (more stable, nose-heavier) |
| Stall speed | 15.30 m/s | 15.62 m/s |
| Q-ASSIST speed / stall | 16 / 15.30 = 1.046 (0.70 m/s margin) | 16 / 15.62 = 1.024 (0.38 m/s margin) |
| Cruise 18 m/s: thrust, throttle | 12.1 N, 67 % | 15.0 N, 71 % |
| Cruise: angle of attack, elevator | +6.0 deg, -0.6 deg | +6.5 deg, -2.9 deg |
| Lift / drag | 11.8 | 9.9 |

## What the lidar can see from up there

The Mid-360 looks from -7 deg to +52 deg (upright). On top of the fuselage this means:

| Mount | Hover at 2 m: points per 0.1 s scan | What it sees |
|---|---|---|
| upright (default) | about 107 | a thin ring of ground 18-20 m away, and our own wing and propellers 1 m away |
| tilted (30 deg down) | about 3,600 | the ground in front, up to 60 m |
| upside down | about 7,000 | the ground all around under the drone (but also our own body) |

In plane flight at 160 m nothing is in range (70 m in the sim, 40 m for dark surfaces on the real sensor),
so only the drone itself shows in the scan. For mapping, fly low and use tilted or upside down.
In a closed room every ray hits something: 19,950 points per scan (`scripts/check_mid360_room.py`).

## Tests

```bash
~/isaacsim62/bin/python3 scripts/test_sensor_horn.py        # horn: mass, stall, ROS 2 (needs /opt/ros/jazzy), FPS
HORN=off ~/isaacsim62/bin/python3 scripts/test_stage4.py     # any flight test with the horn, sensors OFF
HORN=on  ~/isaacsim62/bin/python3 scripts/test_stage4.py     # ... sensors ON
scripts/run_horn_flight_tests.sh                             # all flight tests: no horn / OFF / ON (long)
```

## Settings

All in `HORN` at the top of `scripts/modules/sensor_horn.py`: position, masses, drag, lidar mount and tilt,
image size and rate, ROS 2 on/off. `HORN["enabled"] = False` removes the horn completely.
