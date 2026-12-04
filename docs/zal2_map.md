# Map 2: the scanned hall "zal2"

A real room, scanned by the friend's Go2 robot with the Mid-360 lidar (their release `las-2026-11-26`,
file `zal2_test.las`, MIT licence). Turned into a mesh that the drone can collide with and the lidar can see.

## Start it

```bash
MAP=zal2 ./start.sh      # the hall
./start.sh               # the city (default, as before)
```

The drone starts in **HOVER** at 2.0 m, at the spot with the most room. Press Play: it holds still.
Fly very gently (small joystick moves); the hall is small (see "How tight is it").
TRANSITION, PLANE and missions make no sense here (they need 160 m of height and hundreds of metres).

## The numbers

| | |
|---|---|
| Hall size (mesh) | 11.3 x 8.4 m, room height 3.52 m (floor to ceiling); beams/pipes about 3.05 m above the floor |
| Mesh | 500,000 triangles, 12 MB (`assets/maps/zal2/zal2_mesh.usdc`), exact triangle collider |
| Spawn (base_link) | (-0.07, -1.24, 2.0) m, heading 0 deg |
| Nearest obstacle at drone height (0.8-2.8 m above the floor) | 1.35 m from the drone centre |
| Free run from the centre | +x 1.55 m, -x 2.70 m, +y 1.65 m, -y 1.55 m |
| Drone | wingspan 2.44 m (half 1.22 m), nose 0.48 m ahead of the centre, tail about 0.95 m behind |
| Lidar in the hall (upright) | 18,950 of 20,000 rays hit per scan, ranges 0.3-6.8 m |
| Lidar tilted / upside down | 18,270 / 11,400 points per scan |

## How tight is it (honest)

- **Very tight.** With the wing tips 1.22 m from the centre and the nearest obstacle 1.35 m away, there are
  only about **13 cm** between a wing tip and the nearest thing at the drone's height. The best side (-x, backwards)
  has about 1.7 m behind the tail; forwards only about 1 m in front of the nose.
- A 2.44 m VTOL is not meant to fly inside a room this size. Here it can hover, turn slowly on the spot
  (careful: a full turn needs 1.22 m of room all around, there is 1.35 m) and move a few tens of centimetres.
- The room below the drone is full of furniture (chairs, desks, boxes). Landing is only safe straight down
  at the spawn point, and even there the floor under the drone was partly filled in (see below).
- Good use of this map: lidar and camera tests in a real indoor scene, the lidar brake (it stops the drone at once:
  everything is closer than 3 m), and SLAM tests. Not good for: flying around.

## How it was made (`scripts/build_zal2_map.py`)

Runs outside Isaac Sim, in a Python venv with open3d, laspy, scipy and usd-core (`~/ref/venv`).
The LAS file stays in `~/ref/zal2/` (169 MB, never in git).

1. Read the 6.5 M points; 1 cm voxel grid.
2. Floor and ceiling: the lowest and highest strong flat levels (found before the outlier removal, because the floor
   is sparse and the removal deleted 70 % of it). Floor shifted to z = 0.
3. Outlier removal (floor points kept), normals (10 cm radius) turned towards the hall centre.
4. Floor holes filled where the scan saw walls around but no floor (25 m2 filled, 17 m2 seen).
5. Poisson surface (depth 10), parts more than 5 cm from real points cut away, small pieces removed,
   smoothing (Taubin 10), simplified to 500,000 triangles (the friend's settings).
6. USD: the scan colours as the surface colour, a triangle-mesh collider, a light near the ceiling.
   `zal2.usda` uses the city scene as a base layer (drone, physics, render settings), switches the city off and
   moves the drone to the spawn point.

Two traps found on the way (both fixed in the script, good to know for the next map):
- A scene that uses another scene as a sub-layer does NOT get its stage settings (up axis Z, metres). Without them
  Isaac Sim used Y-up and centimetres: gravity pulled the drone sideways at 981 units/s2. The script copies them.
- `/World` in `drone_city.usd` is moved by -62 m in x. The hall gets the opposite move, so it sits at the world
  origin like its points (and the drone's spawn point).

## Files

| File | What |
|---|---|
| `assets/maps/zal2/zal2.usda` | the scene (start.sh opens it with MAP=zal2) |
| `assets/maps/zal2/zal2_mesh.usdc` | the hall mesh with collider |
| `assets/maps/zal2/map.json` | all numbers above |
| `scripts/test_zal2.py` | test: hover with SENSORS ON, lidar sees the walls, screenshot |
| `logs/zal2/` | test result, screenshot, lidar top view and one scan (`lidar_scan.ply`, world axes), camera images, map top view |

Test: `ROS_DOMAIN_ID=24 ~/isaacsim62/bin/python3 scripts/test_zal2.py` (needs /opt/ros/jazzy for the lidar check).
